// tb_sfx_bank_dl.v -- verification of rtl/sfx_bank_dl.v against a behavioral
// model of sdram.sv channel 2 (write side).
//
// Emulates hps_io: words are presented only while dl_wait is low (latching
// the cart.v idiom the DUT uses), at randomized pacing. Checks:
//   * an EXACTLY-sized download lands byte-exactly in SDRAM and sets
//     bank_ready;
//   * truncated and oversized downloads leave bank_ready low;
//   * no write ever lands outside the bank region;
//   * a re-download after a success works (bank_ready clears, then sets);
//   * bank_ready is low after reset.

`timescale 1ns / 1ps

module tb_sfx_bank_dl;

localparam [24:0] BANK_BYTES = 25'd1034016;
localparam [24:0] SFX_BASE   = 25'h1000000;

reg clk = 1'b0;
always #30 clk = ~clk;
reg clk_ram = 1'b0;
always #15 clk_ram = ~clk_ram;

reg         reset       = 1'b1;
reg         download    = 1'b0;
reg         ioctl_wr    = 1'b0;
reg  [24:0] ioctl_addr  = 25'd0;
reg  [15:0] ioctl_dout  = 16'd0;

wire        dl_wait;
wire        bank_ready;
wire [24:0] ram_addr;
wire        ram_wr;
wire [7:0]  ram_din;
wire        ram_busy;

sfx_bank_dl dut (
    .clk_sys   (clk),
    .reset     (reset),
    .download  (download),
    .ioctl_wr  (ioctl_wr),
    .ioctl_addr(ioctl_addr),
    .ioctl_dout(ioctl_dout),
    .dl_wait   (dl_wait),
    .bank_ready(bank_ready),
    .ram_addr  (ram_addr),
    .ram_wr    (ram_wr),
    .ram_din   (ram_din),
    .ram_busy  (ram_busy)
);

// ---- write capture memory -----------------------------------------------------
reg [7:0] wmem [0:1034015];
reg       oob_write = 1'b0;

// ---- behavioral ch2 model (write side) -------------------------------------------
// ~11% blocked duty: P(start per clk_ram) * E[len] = 0.002 * 60
localparam MAXSTALL       = 120;

reg        m_busy   = 1'b0;
reg [2:0]  m_st     = 3'd0;
reg [24:0] m_a      = 25'd0;
reg [7:0]  m_wd     = 8'd0;
reg        m_old_wr = 1'b0;
integer    m_block  = 0;

assign ram_busy = m_busy;

always @(posedge clk_ram) begin
    m_old_wr <= m_old_wr & ram_wr;
    if (m_st == 3'd0) begin
        m_busy <= 1'b0;
        if (m_block > 0) begin
            m_block <= m_block - 1;
        end else begin
            if ($urandom_range(999) < 2) begin
                m_block <= $urandom_range(1, MAXSTALL);
            end else if (~m_old_wr & ram_wr) begin
                m_old_wr <= ram_wr;
                m_a      <= ram_addr;
                m_wd     <= ram_din;
                m_st     <= 3'd1;
                m_busy   <= 1'b1;
            end
        end
    end else begin
        m_st <= m_st + 3'd1;
        if (m_st == 3'd6) begin
            m_st <= 3'd0;
            if ((m_a >= SFX_BASE) && (m_a < SFX_BASE + BANK_BYTES))
                wmem[m_a - SFX_BASE] <= m_wd;
            else begin
                $display("FAIL: write outside bank: addr=%07x", m_a);
                oob_write = 1'b1;
            end
        end
    end
end

// ---- deterministic data pattern, byte-exactly reproducible ------------------------
function [15:0] pat;
    input [24:0] a;
    reg [24:0] w;
    begin
        w   = a >> 1;
        pat = (w[15:0] * 16'd259) ^ (w[15:0] + 16'h45C3) ^ {w[7:0], w[7:0]};
    end
endfunction

// ---- hps_io emulation: never present a word while dl_wait is high ------------------
integer gap;
task send_word(input [24:0] a, input [15:0] d);
begin
    while (dl_wait) @(negedge clk);
    @(negedge clk);
    ioctl_addr = a;
    ioctl_dout = d;
    ioctl_wr   = 1'b1;
    @(negedge clk);
    ioctl_wr   = 1'b0;
    gap = $urandom_range(0, 7);
    repeat (gap) @(negedge clk);
end
endtask

// ---- helpers ------------------------------------------------------------------------
integer fails = 0;
integer cyc   = 0;
always @(posedge clk) cyc = cyc + 1;

task check_ok(input cond, input [351:0] what);
begin
    if (!cond) begin
        fails = fails + 1;
        $display("FAIL @cyc %0d: %0s", cyc, what);
    end
end
endtask

task dl_open;
begin
    @(negedge clk);
    download = 1'b1;
    repeat (4) @(negedge clk);
end
endtask

task dl_close;
integer t;
begin
    @(negedge clk);
    download = 1'b0;
    // wait for the FSM to drain (the last word may still be mid-write when
    // download falls: bank_ready is set from the latched address, not from
    // the SDRAM write completion)
    for (t = 0; (t < 2000) && (dut.state != 3'd0 || dl_wait); t = t + 1)
        @(negedge clk);
    check_ok(dut.state == 3'd0 && !dl_wait, "dl_close: FSM drained");
    repeat (10) @(negedge clk);
end
endtask

integer w, b;
reg [15:0] pw;

initial begin
    repeat (10) @(negedge clk);
    reset = 1'b0;
    repeat (10) @(negedge clk);

    check_ok(bank_ready == 1'b0, "bank_ready low after reset");

    // ---- 1. full, exactly-sized download ------------------------------------------
    $display("full download: %0d words", BANK_BYTES / 2);
    dl_open;
    for (w = 0; w < BANK_BYTES / 2; w = w + 1) begin
        send_word({2'b00, w[22:0], 1'b0}, pat({2'b00, w[22:0], 1'b0}));
        if ((w & 17'h1FFFF) == 0) $display("  word %0d/%0d", w, BANK_BYTES / 2);
    end
    dl_close;
    check_ok(bank_ready == 1'b1, "full download: bank_ready set");

    // compare every byte against the pattern
    for (w = 0; w < BANK_BYTES / 2; w = w + 1) begin
        pw = pat({2'b00, w[22:0], 1'b0});
        if (wmem[2*w] !== pw[7:0] || wmem[2*w+1] !== pw[15:8]) begin
            fails = fails + 1;
            $display("FAIL: data mismatch at byte %0d: got %02x %02x want %02x %02x",
                     2*w, wmem[2*w], wmem[2*w+1], pw[7:0], pw[15:8]);
            if (fails > 8) begin
                $display("too many mismatches, stopping compare");
                w = BANK_BYTES / 2;   // bail
            end
        end
    end

    // ---- 2. truncated download -------------------------------------------------------
    dl_open;
    for (w = 0; w < 1000; w = w + 1)
        send_word({2'b00, w[22:0], 1'b0}, pat({2'b00, w[22:0], 1'b0}));
    dl_close;
    check_ok(bank_ready == 1'b0, "truncated download: bank_ready low");

    // ---- 3. oversized download ---------------------------------------------------------
    dl_open;
    for (w = 0; w < BANK_BYTES / 2 + 8; w = w + 1)
        send_word({2'b00, w[22:0], 1'b0}, pat({2'b00, w[22:0], 1'b0}));
    dl_close;
    check_ok(bank_ready == 1'b0, "oversized download: bank_ready low");
    check_ok(oob_write == 1'b0,  "no write outside the bank region");

    // ---- 4. re-download after failures ---------------------------------------------------
    dl_open;
    for (w = 0; w < BANK_BYTES / 2; w = w + 1)
        send_word({2'b00, w[22:0], 1'b0}, pat({2'b00, w[22:0], 1'b0}));
    dl_close;
    check_ok(bank_ready == 1'b1, "re-download: bank_ready set again");

    // ---- 5. empty download ------------------------------------------------------------------
    dl_open;
    dl_close;
    check_ok(bank_ready == 1'b0, "empty download: bank_ready low");

    $display("tb_sfx_bank_dl: %0d failures", fails);
    if (fails == 0) $display("TB_DL PASS");
    else            $display("TB_DL FAIL");
    $finish;
end

// watchdog
initial begin
    #(64'd400_000_000 * 64'd60);        // 400M cycles
    $display("TB_DL WATCHDOG timeout at cyc=%0d", cyc);
    $display("TB_DL FAIL");
    $finish;
end

endmodule
