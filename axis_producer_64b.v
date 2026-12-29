// -----------------------------------------------------------------------------
// axis_producer_64b.v
//
// Simple AXI4-Stream producer (master) for learning how an AXI4-Stream FIFO
// (or any AXI-Stream slave) pulls data.
//
//   * One packet = 64 bytes = 16 words x 32 bits (WORDS parameter).
//   * Word i = BASE + i   ->  A5A50000, A5A50001, ... A5A5000F
//   * TLAST is high on the 16th word.
//   * "When the FIFO requests data" means: the FIFO drives TREADY = 1.
//     A word moves only in a clock where TVALID = 1 AND TREADY = 1.
//
// AXI4-Stream rules this module follows:
//   1. TVALID never depends on TREADY. The producer raises TVALID as soon as
//      it has data and does not wait to be asked.
//   2. Once TVALID is 1, TVALID, TDATA and TLAST stay unchanged until the
//      transfer happens (TREADY = 1). This is how the FIFO "request" works:
//      the data simply waits.
//   3. The index only advances on a handshake (TVALID && TREADY).
//
// Usage: raise `start` (rising edge) to send one packet. `busy` is high while
// the packet is being sent. `done` is a 1-clock pulse after the last word has
// been accepted. A `start` that arrives while busy is ignored.
// -----------------------------------------------------------------------------
`timescale 1ns/1ps

module axis_producer_64b #(
    parameter        WORDS = 16,               // 16 words x 4 bytes = 64 bytes
    parameter [31:0] BASE  = 32'hA5A50000      // first word value
)(
    input  wire        aclk,
    input  wire        aresetn,                // active low

    input  wire        start,                  // rising edge starts one packet
    output wire        busy,
    output reg         done,                   // 1-clock pulse after TLAST accepted

    // AXI4-Stream master -> connect to FIFO S_AXIS
    output wire [31:0] m_axis_tdata,
    output wire [3:0]  m_axis_tkeep,           // all 4 bytes valid
    output wire        m_axis_tvalid,
    input  wire        m_axis_tready,          // the FIFO's "I can take data"
    output wire        m_axis_tlast
);

    reg        sending;                        // 1 = a packet is in progress
    reg [7:0]  idx;                            // word index 0 .. WORDS-1
    reg        start_d;

    wire start_rise = start & ~start_d;
    wire handshake  = m_axis_tvalid & m_axis_tready;
    wire last_word  = (idx == WORDS - 1);

    // Outputs come straight from registers/counters, never from TREADY.
    assign busy          = sending;
    assign m_axis_tvalid = sending;
    assign m_axis_tdata  = BASE + {24'd0, idx};
    assign m_axis_tkeep  = 4'hF;
    assign m_axis_tlast  = sending & last_word;

    always @(posedge aclk) begin
        if (!aresetn) begin
            sending <= 1'b0;
            idx     <= 8'd0;
            start_d <= 1'b0;
            done    <= 1'b0;
        end else begin
            start_d <= start;
            done    <= 1'b0;                   // default: pulse is one clock

            if (!sending) begin
                if (start_rise) begin
                    sending <= 1'b1;           // TVALID goes high next clock
                    idx     <= 8'd0;
                end
            end else if (handshake) begin      // FIFO took the word this clock
                if (last_word) begin
                    sending <= 1'b0;           // packet finished
                    done    <= 1'b1;
                    idx     <= 8'd0;
                end else begin
                    idx <= idx + 8'd1;         // present the next word
                end
            end
            // else: TREADY = 0 -> hold TVALID / TDATA / TLAST unchanged
        end
    end

endmodule
