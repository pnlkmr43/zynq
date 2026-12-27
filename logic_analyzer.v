// gpio_nibble_capture_axis
// Samples 4 GPIO pins on clk_fast, packs 8 samples (nibbles) per 32-bit word,
// and streams num_words words over AXI4-Stream with TLAST on the last word.
// Fixes: m_axis associated to clk_fast (BD 41-967), active-low reset rst_n.
`timescale 1ns / 1ps

module gpio_nibble_capture_axis #(
    parameter integer CW = 24                 // word-count width (max 2^24-1 words)
)(
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk_fast CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF m_axis, ASSOCIATED_RESET rst_n" *)
    input  wire          clk_fast,            // sample clock

    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rst_n RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire          rst_n,               // active-low, sync to clk_fast

    input  wire [3:0]    gpio_in,
    input  wire          arm_async,           // rising edge starts capture
    input  wire [CW-1:0] num_words,           // words per capture (8 samples/word), set before arm
    output reg           done,
    output reg           overflow,            // 1 = a word was lost (back-pressure)

    // AXI4-Stream master (clk_fast domain)
    output wire [31:0]   m_axis_tdata,
    output wire [3:0]    m_axis_tkeep,
    output wire          m_axis_tvalid,
    output wire          m_axis_tlast,
    input  wire          m_axis_tready
);
    // 1) Sample all 4 bits together in the IOB, then synchronize
    (* IOB = "TRUE" *)       reg [3:0] s0;
    (* ASYNC_REG = "TRUE" *) reg [3:0] s1, s2;
    always @(posedge clk_fast) begin
        s0 <= gpio_in;
        s1 <= s0;
        s2 <= s1;
    end

    // 2) Synchronize arm and detect rising edge
    (* ASYNC_REG = "TRUE" *) reg arm_m, arm_s;
    reg arm_d;
    always @(posedge clk_fast) begin
        arm_m <= arm_async;
        arm_s <= arm_m;
        arm_d <= arm_s;
    end
    wire arm_rise = arm_s & ~arm_d;

    // 3) Pack 8 nibbles into one 32-bit word (oldest sample in LSB nibble)
    reg [31:0]   shreg;
    reg [2:0]    ncnt;
    reg [CW-1:0] wcnt, nw_lat;
    reg          capturing;

    wire [31:0] wdata     = {s2, shreg[31:4]};
    wire        word_rdy  = capturing && (ncnt == 3'd7);
    wire        last_word = (wcnt == nw_lat - 1'b1);

    // 4) AXI4-Stream output register
    reg [31:0] tdata_r;
    reg        tvalid_r, tlast_r;

    always @(posedge clk_fast) begin
        if (!rst_n) begin
            capturing <= 1'b0; done <= 1'b0; overflow <= 1'b0;
            ncnt <= 3'd0; wcnt <= {CW{1'b0}}; nw_lat <= {CW{1'b0}};
            shreg <= 32'd0; tdata_r <= 32'd0;
            tvalid_r <= 1'b0; tlast_r <= 1'b0;
        end else begin
            if (tvalid_r && m_axis_tready)
                tvalid_r <= 1'b0;

            if (arm_rise && !capturing) begin
                capturing <= 1'b1; done <= 1'b0; overflow <= 1'b0;
                ncnt <= 3'd0; wcnt <= {CW{1'b0}};
                nw_lat <= (num_words == {CW{1'b0}}) ? {{(CW-1){1'b0}}, 1'b1} : num_words;
            end else if (capturing) begin
                shreg <= wdata;
                ncnt  <= ncnt + 1'b1;
                if (word_rdy) begin
                    if (tvalid_r && !m_axis_tready)
                        overflow <= 1'b1;
                    tdata_r  <= wdata;
                    tvalid_r <= 1'b1;
                    tlast_r  <= last_word;
                    wcnt     <= wcnt + 1'b1;
                    if (last_word) begin
                        capturing <= 1'b0;
                        done      <= 1'b1;
                    end
                end
            end
        end
    end

    assign m_axis_tdata  = tdata_r;
    assign m_axis_tkeep  = 4'hF;
    assign m_axis_tvalid = tvalid_r;
    assign m_axis_tlast  = tlast_r;
endmodule
