/******************************************************************************
 * axidma_ddr_to_ddr_fifo.c
 *
 * DDR -> DDR copy using AXI DMA (PG021) in Direct Register (Simple) mode with
 * an AXI4-Stream Data FIFO in the loop-back path.
 *
 *            +-----------+   M_AXIS_MM2S   +-------------+   S_AXIS_S2MM   +-----------+
 *   DDR ---> | MM2S      | --------------> | AXIS Data   | --------------> |      S2MM | ---> DDR
 *  (src)     |  AXI DMA  |   (TDATA/TLAST) | FIFO        |   (TDATA/TLAST) |  AXI DMA  |    (dst)
 *            +-----------+                 +-------------+                 +-----------+
 *              ^  read master (M_AXI_MM2S)                                  write master (M_AXI_S2MM) |
 *              +------------------------ PS / PL DDR controller <-----------------------------------+
 *
 * Vivado assumptions (adjust the macros below if yours differ)
 *   - AXI DMA:  Scatter Gather = OFF (Direct Register mode), MM2S + S2MM enabled
 *               Width of Buffer Length Register = 23 bits  (max 8 MB/transfer)
 *               Stream data width = 32 bits (MM2S and S2MM must match the FIFO)
 *               Allow Unaligned Transfers (DRE) = OFF  -> buffers aligned to bus width
 *   - AXI4-Stream Data FIFO (axis_data_fifo):
 *               M_AXIS_MM2S -> FIFO S_AXIS, FIFO M_AXIS -> S_AXIS_S2MM
 *               TLAST must be enabled on the FIFO (HAS_TLAST = 1) so S2MM sees the packet end
 *               FIFO depth >= largest transfer in words, OR keep the "S2MM first" order below
 *   - M_AXI_MM2S and M_AXI_S2MM both reach DDR through the HP/HPC port / MIG.
 *
 * Target: Xilinx standalone BSP (Zynq-7000 / ZynqMP / MicroBlaze).  Register
 * level only, so no XAxiDma driver is required.
 *
 * Programming sequence (PG021, "Programming Sequence for Direct Register Mode")
 *   1. Reset the DMA (DMACR.Reset).
 *   2. Write DMACR.RS = 1 for the channel, (optionally enable IOC/Err IRQs).
 *   3. Write source / destination address.
 *   4. Write LENGTH (this write starts the transfer).
 *   5. Wait for IOC (or poll Idle), check errors, clear IRQ bits (W1C).
 *
 *  IMPORTANT: start S2MM BEFORE MM2S.  S2MM must be armed and ready to accept
 *  data; otherwise the FIFO fills and back-pressures MM2S (harmless only if
 *  the FIFO is deep enough to hold the whole packet).  S2MM-first is always safe.
 ******************************************************************************/

#include <stdint.h>
#include <string.h>
#include "xil_io.h"
#include "xil_cache.h"
#include "xil_printf.h"
#include "xparameters.h"

/* ------------------------------------------------------------------------- */
/* Configuration                                                             */
/* ------------------------------------------------------------------------- */
#ifdef XPAR_AXI_DMA_0_BASEADDR
#define DMA_BASE            XPAR_AXI_DMA_0_BASEADDR
#else
#define DMA_BASE            0xA0000000UL      /* <-- set to your address map  */
#endif

#define STREAM_BYTES_PER_BEAT   4U            /* AXIS TDATA width / 8         */
#define BUF_ALIGN               64U           /* >= cache line & bus width    */
#define MAX_XFER_BYTES          ((1UL << 23) - 1UL) /* Width of Length Reg=23 */
#define TEST_BYTES              4096U         /* default transfer length      */
#define FIFO_DEPTH_BYTES        (4096U * STREAM_BYTES_PER_BEAT) /* informational */
#define POLL_TIMEOUT            50000000UL    /* iterations                   */
#define RESET_TIMEOUT           10000UL

/* ------------------------------------------------------------------------- */
/* AXI DMA register map (Direct Register mode)  - PG021                       */
/* ------------------------------------------------------------------------- */
#define MM2S_DMACR          0x00U
#define MM2S_DMASR          0x04U
#define MM2S_SA             0x18U
#define MM2S_SA_MSB         0x1CU
#define MM2S_LENGTH         0x28U

#define S2MM_DMACR          0x30U
#define S2MM_DMASR          0x34U
#define S2MM_DA             0x48U
#define S2MM_DA_MSB         0x4CU
#define S2MM_LENGTH         0x58U

/* DMACR bits */
#define DMACR_RS            (1U << 0)
#define DMACR_RESET         (1U << 2)
#define DMACR_IOC_IRQ_EN    (1U << 12)
#define DMACR_DLY_IRQ_EN    (1U << 13)
#define DMACR_ERR_IRQ_EN    (1U << 14)

/* DMASR bits */
#define DMASR_HALTED        (1U << 0)
#define DMASR_IDLE          (1U << 1)
#define DMASR_DMA_INT_ERR   (1U << 4)
#define DMASR_DMA_SLV_ERR   (1U << 5)
#define DMASR_DMA_DEC_ERR   (1U << 6)
#define DMASR_IOC_IRQ       (1U << 12)   /* W1C */
#define DMASR_DLY_IRQ       (1U << 13)   /* W1C */
#define DMASR_ERR_IRQ       (1U << 14)   /* W1C */
#define DMASR_ERR_MASK      (DMASR_DMA_INT_ERR | DMASR_DMA_SLV_ERR | DMASR_DMA_DEC_ERR)
#define DMASR_ALL_IRQ_MASK  (DMASR_IOC_IRQ | DMASR_DLY_IRQ | DMASR_ERR_IRQ)

/* ------------------------------------------------------------------------- */
/* Return codes                                                              */
/* ------------------------------------------------------------------------- */
typedef enum {
    DMA_OK = 0,
    DMA_ERR_PARAM,
    DMA_ERR_RESET_TIMEOUT,
    DMA_ERR_NOT_RUNNING,
    DMA_ERR_TIMEOUT,
    DMA_ERR_HW,
    DMA_ERR_LEN_MISMATCH,
    DMA_ERR_DATA_MISMATCH
} dma_status_t;

typedef enum { CH_MM2S = 0, CH_S2MM = 1 } dma_ch_t;

/* ------------------------------------------------------------------------- */
/* Buffers in DDR (placed in .bss/.data - make sure the linker script puts   */
/* them in DDR, not OCM/BRAM).                                               */
/* ------------------------------------------------------------------------- */
static uint8_t src_buf[TEST_BYTES] __attribute__((aligned(BUF_ALIGN)));
static uint8_t dst_buf[TEST_BYTES] __attribute__((aligned(BUF_ALIGN)));

#define DDR_SRC_ADDR  0x10000000UL
#define DDR_DST_ADDR  0x11000000UL


/* ------------------------------------------------------------------------- */
/* Low level helpers                                                         */
/* ------------------------------------------------------------------------- */
static inline void     dma_wr(uint32_t off, uint32_t v) { Xil_Out32(DMA_BASE + off, v); }
static inline uint32_t dma_rd(uint32_t off)             { return Xil_In32(DMA_BASE + off); }

static inline uint32_t reg_cr (dma_ch_t c) { return c == CH_MM2S ? MM2S_DMACR : S2MM_DMACR; }
static inline uint32_t reg_sr (dma_ch_t c) { return c == CH_MM2S ? MM2S_DMASR : S2MM_DMASR; }
static inline uint32_t reg_len(dma_ch_t c) { return c == CH_MM2S ? MM2S_LENGTH : S2MM_LENGTH; }
static inline const char *ch_name(dma_ch_t c) { return c == CH_MM2S ? "MM2S" : "S2MM"; }

static void dma_dump_status(dma_ch_t ch)
{
    uint32_t sr = dma_rd(reg_sr(ch));
    xil_printf("  [%s] DMASR=0x%08x:%s%s%s%s%s%s%s%s\r\n", ch_name(ch), sr,
        (sr & DMASR_HALTED)      ? " Halted"   : " Running",
        (sr & DMASR_IDLE)        ? " Idle"     : "",
        (sr & DMASR_DMA_INT_ERR) ? " DMAIntErr": "",
        (sr & DMASR_DMA_SLV_ERR) ? " DMASlvErr": "",
        (sr & DMASR_DMA_DEC_ERR) ? " DMADecErr": "",
        (sr & DMASR_IOC_IRQ)     ? " IOC"      : "",
        (sr & DMASR_DLY_IRQ)     ? " Dly"      : "",
        (sr & DMASR_ERR_IRQ)     ? " ErrIrq"   : "");
}

/* ------------------------------------------------------------------------- */
/* Step 1: soft reset. Writing Reset in either DMACR resets BOTH channels.   */
/* ------------------------------------------------------------------------- */
static dma_status_t dma_reset(void)
{
    uint32_t t = RESET_TIMEOUT;

    dma_wr(MM2S_DMACR, DMACR_RESET);
    while (t--) {
        /* Reset bit self-clears when the reset has completed */
        if (!(dma_rd(MM2S_DMACR) & DMACR_RESET) &&
            !(dma_rd(S2MM_DMACR) & DMACR_RESET)) {
            return DMA_OK;
        }
    }
    xil_printf("ERROR: DMA reset timeout\r\n");
    return DMA_ERR_RESET_TIMEOUT;
}

/* ------------------------------------------------------------------------- */
/* Steps 2-4: arm one channel (RS=1, program address, write LENGTH)          */
/* addr = source for MM2S, destination for S2MM.                             */
/* ------------------------------------------------------------------------- */
static dma_status_t dma_start(dma_ch_t ch, uintptr_t addr, uint32_t len)
{
    uint32_t cr = reg_cr(ch);
    uint32_t sr = reg_sr(ch);
    uint32_t t  = RESET_TIMEOUT;

    /* Parameter checks: non-zero, within length register, beat multiple, aligned */
    if (len == 0 || len > MAX_XFER_BYTES ||
        (len % STREAM_BYTES_PER_BEAT) != 0 ||
        (addr % STREAM_BYTES_PER_BEAT) != 0) {
        xil_printf("ERROR: bad param addr=0x%08x len=%u\r\n", (uint32_t)addr, len);
        return DMA_ERR_PARAM;
    }

    /* Clear any stale interrupt flags (W1C) */
    dma_wr(sr, DMASR_ALL_IRQ_MASK);

    /* Run/Stop = 1; polling design, so IRQ enables are left off.
     * To use interrupts also OR in DMACR_IOC_IRQ_EN | DMACR_ERR_IRQ_EN.      */
    dma_wr(cr, dma_rd(cr) | DMACR_RS);

    /* Wait for Halted bit to clear => channel is running */
    while ((dma_rd(sr) & DMASR_HALTED) && t--) { }
    if (dma_rd(sr) & DMASR_HALTED) {
        xil_printf("ERROR: %s did not leave Halted state\r\n", ch_name(ch));
        dma_dump_status(ch);
        return DMA_ERR_NOT_RUNNING;
    }

    /* Program address (lower 32 bits, then upper 32 bits if 64-bit enabled)  */
    if (ch == CH_MM2S) {
        dma_wr(MM2S_SA, (uint32_t)(addr & 0xFFFFFFFFU));
#if UINTPTR_MAX > 0xFFFFFFFFU
        dma_wr(MM2S_SA_MSB, (uint32_t)((uint64_t)addr >> 32));
#endif
    } else {
        dma_wr(S2MM_DA, (uint32_t)(addr & 0xFFFFFFFFU));
#if UINTPTR_MAX > 0xFFFFFFFFU
        dma_wr(S2MM_DA_MSB, (uint32_t)((uint64_t)addr >> 32));
#endif
    }

    /* Writing LENGTH kicks off the transfer (must be the LAST register write) */
    dma_wr(reg_len(ch), len);
    return DMA_OK;
}

/* ------------------------------------------------------------------------- */
/* Step 5: poll one channel for completion or error                          */
/* ------------------------------------------------------------------------- */
static dma_status_t dma_wait(dma_ch_t ch)
{
    uint32_t sr_off = reg_sr(ch);
    uint32_t timeout = POLL_TIMEOUT;
    uint32_t sr;

    while (timeout--) {
        sr = dma_rd(sr_off);

        if (sr & (DMASR_ERR_MASK | DMASR_ERR_IRQ)) {
            xil_printf("ERROR: %s hardware error\r\n", ch_name(ch));
            dma_dump_status(ch);
            return DMA_ERR_HW;
        }
        if (sr & DMASR_IOC_IRQ) {
            dma_wr(sr_off, DMASR_IOC_IRQ);      /* W1C acknowledge */
            return DMA_OK;
        }
    }
    xil_printf("ERROR: %s timeout (no IOC). Check FIFO/TLAST/clocks\r\n", ch_name(ch));
    dma_dump_status(ch);
    return DMA_ERR_TIMEOUT;
}

/* ------------------------------------------------------------------------- */
/* One complete DDR -> DMA(MM2S) -> FIFO -> DMA(S2MM) -> DDR transfer        */
/* ------------------------------------------------------------------------- */
static dma_status_t dma_ddr_to_ddr(uint32_t src, uint32_t dst, uint32_t len)
{
    dma_status_t st;
    uint32_t rx_len;

    /* Cache maintenance: push CPU-written source data to DDR, and drop any
     * stale lines for the destination so the CPU re-reads from DDR.         */
    Xil_DCacheFlushRange((uint32_t)src, len);
    Xil_DCacheInvalidateRange((uint32_t)dst, len);

    /* 1. Reset */
    st = dma_reset();
    if (st != DMA_OK) return st;

    /* 2. Arm S2MM (receive) FIRST so it is ready for incoming stream data   */
    st = dma_start(CH_S2MM, (uint32_t)dst, len);
    if (st != DMA_OK) return st;

    /* 3. Start MM2S (transmit). It emits `len` bytes and asserts TLAST on
     *    the final beat; the FIFO forwards TLAST to S2MM.                   */
   // st = dma_start(CH_MM2S, (uint32_t)src, len);
   // if (st != DMA_OK) return st;

    /* 4. Wait for MM2S, then S2MM completion */
   // st = dma_wait(CH_MM2S);
    //if (st != DMA_OK) return st;

    st = dma_wait(CH_S2MM);
    if (st != DMA_OK) return st;

    /* 5. In Direct mode S2MM_LENGTH holds the number of bytes actually
     *    received after completion - compare with what we asked for.        */
    rx_len = dma_rd(S2MM_LENGTH);

    Xil_DCacheInvalidateRange((UINTPTR)dst, len);

    if (rx_len != len) {
        xil_printf("ERROR: S2MM received %u bytes, expected %u\r\n", rx_len, len);
        return DMA_ERR_LEN_MISMATCH;
    }

    /* Make sure CPU sees the DMA-written data */
    Xil_DCacheInvalidateRange((UINTPTR)dst, len);
    return DMA_OK;
}

/* ------------------------------------------------------------------------- */
/* Test utilities                                                            */
/* ------------------------------------------------------------------------- */
static void fill_pattern(volatile uint32_t  *buf, uint32_t len, uint32_t seed)
{
    for (uint32_t i = 0; i < len; i++)
        buf[i] = (uint32_t)((i * 7U + seed));
}

static dma_status_t verify(const uint8_t *a, const uint8_t *b, uint32_t len)
{
    for (uint32_t i = 0; i < len; i++) {
        if (a[i] != b[i]) {
            xil_printf("MISMATCH @ byte %u: src=0x%02x dst=0x%02x\r\n", i, a[i], b[i]);
            return DMA_ERR_DATA_MISMATCH;
        }
    }
    return DMA_OK;
}

static dma_status_t run_test(uint32_t len, uint32_t seed)
{
    dma_status_t st;

    xil_printf("\r\n--- Test: %u bytes, seed=%u ---\r\n", len, seed);
    fill_pattern((UINTPTR)DDR_SRC_ADDR, len, seed);
    memset(dst_buf, 0xAA, sizeof(dst_buf));            /* poison destination */
    Xil_DCacheFlushRange((UINTPTR)dst_buf, sizeof(dst_buf));

    xil_printf("SRC @0x%08x  DST @0x%08x\r\n", (uint32_t)(uintptr_t)src_buf,
                                                (uint32_t)(uintptr_t)dst_buf);

    st = dma_ddr_to_ddr((UINTPTR)DDR_SRC_ADDR,(UINTPTR) DDR_DST_ADDR, len);

    st = dma_ddr_to_ddr((UINTPTR)DDR_SRC_ADDR,(UINTPTR) DDR_DST_ADDR, len);

    st = dma_ddr_to_ddr((UINTPTR)DDR_SRC_ADDR,(UINTPTR) DDR_DST_ADDR, len);

    st = dma_ddr_to_ddr((UINTPTR)DDR_SRC_ADDR,(UINTPTR) DDR_DST_ADDR, len);


    if (st != DMA_OK) { xil_printf("RESULT: FAIL (dma err %d)\r\n", (int)st); return st; }

    st = verify(src_buf, dst_buf, len);
    xil_printf("RESULT: %s\r\n", st == DMA_OK ? "PASS" : "FAIL");
    return st;
}

/* ------------------------------------------------------------------------- */
/* main                                                                      */
/* ------------------------------------------------------------------------- */
int main(void)
{
    //static const uint32_t sizes[] = { 64, 256, 1024, TEST_BYTES };

    static const uint32_t sizes[] = { TEST_BYTES };

    uint32_t fails = 0;

    xil_printf("\r\n=== AXI DMA DDR->DDR via AXIS FIFO test ===\r\n");
    xil_printf("DMA base 0x%08x, FIFO ~%u bytes\r\n",
               (uint32_t)DMA_BASE, (uint32_t)FIFO_DEPTH_BYTES);

    for (uint32_t i = 0; i < sizeof(sizes) / sizeof(sizes[0]); i++) {
        if (run_test(sizes[i], 0x11U * (i + 1U)) != DMA_OK)
            fails++;
    }

    xil_printf("\r\n=== SUMMARY: %u failure(s) ===\r\n", fails);
    return fails ? -1 : 0;
}
