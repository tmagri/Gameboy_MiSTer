// tb_sgb_sfx_play.v -- full-playback verification of rtl/sgb_sfx_play.v
// against a behavioral model of rtl/sdram.sv channel 2.
//
// The bank image is loaded into a byte array via $readmemh. Every emitted
// sample is written to out/fxNNN.raw (s16le) and later compared bit-exactly
// with a pure-python BRR reference decode (tb_check.py).
//
// The ch2 model replicates exactly the sdram.sv semantics the player relies on:
//   * requests are edge-detected ONLY while the controller is idle, so a
//     request must be HELD until busy rises (pulses get dropped);
//   * old_rd <= old_rd & rd every cycle, so a request held across a ch0/ch1/
//     refresh window is still accepted when idle returns;
//   * busy rises 1 clk_ram after acceptance and falls 6 clk_ram later, with
//     dout registered on the same edge busy falls;
//   * random "other channel" windows keep the controller non-idle without
//     raising ch2_busy (contention).
//
// PHASE_INCR is overridden to tick every 32 clk_sys so full-bank playback
// simulates quickly; the decode does not depend on the tick rate.

`timescale 1ns / 1ps

module tb_sgb_sfx_play;

localparam [31:0] FAST_INCR   = 32'd134217728;  // tick every 32 clk_sys
localparam [24:0] BANK_BYTES  = 25'd1034016;
localparam        S_IDLE      = 3'd0;
localparam        S_PLAY      = 3'd5;

reg clk = 1'b0;
always #30 clk = ~clk;                  // clk_sys
reg clk_ram = 1'b0;
always #15 clk_ram = ~clk_ram;          // 2x clk_sys, as in the core

reg        reset     = 1'b1;
reg        run_en    = 1'b0;
reg        sfx_start = 1'b0;
reg        sfx_stop  = 1'b0;
reg  [6:0] sfx_index = 7'd0;

wire [24:0] ram_addr;
wire        ram_rd;
wire [7:0]  ram_dout;
wire        ram_busy;
wire [15:0] pcm_out;

sgb_sfx_play #(.PHASE_INCR(FAST_INCR)) dut (
    .clk_sys  (clk),
    .reset    (reset),
    .run_en   (run_en),
    .sfx_start(sfx_start),
    .sfx_stop (sfx_stop),
    .sfx_index(sfx_index),
    .ram_addr (ram_addr),
    .ram_rd   (ram_rd),
    .ram_dout (ram_dout),
    .ram_busy (ram_busy),
    .pcm_out  (pcm_out)
);

// expected record table (auto-generated)
`include "tb_bank_info.vh"

// ---- bank memory: 1 MiB, byte addressed -------------------------------------
reg [7:0] bmem [0:1048575];
initial begin
    integer k;
    for (k = 0; k < 1048576; k = k + 1) bmem[k] = 8'd0;
    $readmemh("out/sgb_sfx_bank_bytes.hex", bmem);
end

integer fails = 0;
integer cyc   = 0;
always @(posedge clk) cyc = cyc + 1;

// progress-log plumbing (declared early: the monitors below use it)
integer pfd = 0;
reg [511:0] pmsg;

// ---- behavioral ch2 model ------------------------------------------------------
// ~11% blocked duty: P(start per clk_ram) * E[len] = 0.002 * 60
localparam MAXSTALL       = 120;        // clk_ram (~1.8 us)

reg        m_busy    = 1'b0;
reg [2:0]  m_st      = 3'd0;
reg [19:0] m_a       = 20'd0;
reg [7:0]  m_do      = 8'd0;
reg        m_old_rd  = 1'b0;
integer    m_block   = 0;
reg        m_oob     = 1'b0;            // block fetch outside the bank

assign ram_dout = m_do;
assign ram_busy = m_busy;

always @(posedge clk_ram) begin
    m_old_rd <= m_old_rd & ram_rd;
    if (m_st == 3'd0) begin
        m_busy <= 1'b0;
        if (m_block > 0) begin
            m_block <= m_block - 1;
        end else begin
            if ($urandom_range(999) < 2) begin
                // ch0/ch1/refresh wins this idle window
                m_block <= $urandom_range(1, MAXSTALL);
            end else if (~m_old_rd & ram_rd) begin
                m_old_rd <= ram_rd;
                m_a      <= ram_addr[19:0];
                m_st     <= 3'd1;
                m_busy   <= 1'b1;
                if (!dut.fetch_table && ram_addr[19:0] >= BANK_BYTES[19:0]) begin
                    $display("FAIL: block fetch outside bank: addr=%07x @%0d",
                             ram_addr, cyc);
                    m_oob = 1'b1;
                end
            end
        end
    end else begin
        m_st <= m_st + 3'd1;
        if (m_st == 3'd6) begin
            m_st   <= 3'd0;
            m_do   <= bmem[m_a];
        end
    end
end

// ---- fetch monitor: every latched byte must match the reference bank ----------
// (catches any handshake corruption; the latched byte is the previous cycle's
// ram_dout, the latched address is the previous cycle's dut.rd_addr)
reg [24:0] rd_addr_q = 25'd0;
reg  [7:0] dout_q    = 8'd0;
always @(posedge clk) begin
    rd_addr_q <= dut.rd_addr;
    dout_q    <= ram_dout;
end

// stream continuity: within a stream, every block-fetch byte must be exactly
// prev+1; a backward jump is a legal loop, any other discontinuity is a bug.
reg [24:0] prev_latch_addr = 25'd0;
reg        latch_armed     = 1'b0;
integer    disc_n          = 0;

always @(posedge clk) begin
    if (dut.state == 3'd4 /* S_LATCH */) begin
        if (!dut.fetch_table && rd_addr_q[19:0] >= BANK_BYTES[19:0]) begin
            $sformat(pmsg, "FAIL latch addr outside bank: %07x", rd_addr_q);
            plog(pmsg);
            fails = fails + 1;
        end else if (bmem[rd_addr_q[19:0]] !== dout_q) begin
            $sformat(pmsg, "FAIL fetch mismatch addr=%07x got=%02x want=%02x (table=%b fetch_i=%0d)",
                     rd_addr_q, dout_q, bmem[rd_addr_q[19:0]],
                     dut.fetch_table, dut.fetch_i);
            plog(pmsg);
            fails = fails + 1;
            if (fails > 24) begin
                plog("TB_PLAY FAIL (too many fetch mismatches)");
                $finish;
            end
        end

        // address-continuity check (block fetches only)
        if (!dut.fetch_table && latch_armed) begin
            if (rd_addr_q != prev_latch_addr + 25'd1) begin
                if (rd_addr_q < prev_latch_addr) begin
                    // backward jump = loop restart; legal, re-arm silently
                    $sformat(pmsg, "  [loop jump] %07x -> %07x", prev_latch_addr, rd_addr_q);
                    plog(pmsg);
                end else begin
                    disc_n = disc_n + 1;
                    $sformat(pmsg, "FAIL addr discontinuity: prev=%07x now=%07x (gap=%0d) fetch_i=%0d",
                             prev_latch_addr, rd_addr_q,
                             rd_addr_q - prev_latch_addr, dut.fetch_i);
                    plog(pmsg);
                    fails = fails + 1;
                end
            end
        end
        if (!dut.fetch_table) begin
            prev_latch_addr <= rd_addr_q;
            latch_armed     <= 1'b1;
        end else begin
            latch_armed <= 1'b0;   // table fetch breaks stream continuity
        end
    end
end

// ---- capture plumbing -----------------------------------------------------------
wire emit_now = (dut.state == S_PLAY) && dut.tick;
reg  emit_q   = 1'b0;
always @(posedge clk) emit_q <= emit_now;

integer fd        = 0;
reg     fd_open   = 1'b0;
integer cap_count = 0;
integer total_emits = 0;

always @(negedge clk) begin
    if (emit_q) begin
        total_emits = total_emits + 1;
        if (fd_open) begin
            $fwrite(fd, "%c%c", pcm_out[7:0], pcm_out[15:8]);  // s16le
            cap_count = cap_count + 1;
        end
    end
end

// ---- helpers --------------------------------------------------------------------
task check_ok(input cond, input [351:0] what);
begin
    if (!cond) begin
        fails = fails + 1;
        $display("FAIL @cyc %0d: %0s", cyc, what);
    end
end
endtask

// progress log: flushed to disk every line so a hard death leaves a breadcrumb
task plog(input [511:0] msg);
begin
    $display("%0s", msg);
    if (pfd != 0) begin
        $fdisplay(pfd, "%0d: %0s", cyc, msg);
        $fflush(pfd);
    end
end
endtask

task trig(input [6:0] idx);
begin
    @(negedge clk);
    sfx_index = idx;
    sfx_start = 1'b1;
    @(negedge clk);
    @(negedge clk);
    sfx_start = 1'b0;
end
endtask

task stop_pulse;
begin
    @(negedge clk);
    sfx_stop = 1'b1;
    @(negedge clk);
    @(negedge clk);
    sfx_stop = 1'b0;
end
endtask

task open_cap(input integer num);
reg [1023:0] fname;
begin
    $sformat(fname, "out/fx%03d.raw", num);
    fd = $fopen(fname, "wb");
    if (fd == 0) begin
        $display("cannot open %0s", fname);
        $finish;
    end
    fd_open   = 1'b1;
    cap_count = 0;
end
endtask

task close_cap;
begin
    $fclose(fd);
    fd_open = 1'b0;
end
endtask

task wait_idle(input integer timeout);
integer t;
begin
    for (t = 0; (t < timeout) && (dut.state != S_IDLE); t = t + 1)
        @(negedge clk);
end
endtask

task wait_play(input integer timeout);
integer t;
begin
    for (t = 0; (t < timeout) && (dut.state != S_PLAY); t = t + 1)
        @(negedge clk);
end
endtask

task wait_samples(input integer n, input integer timeout);
integer t;
begin
    for (t = 0; (t < timeout) && (cap_count < n); t = t + 1)
        @(negedge clk);
end
endtask

task check_rec(input integer i, input [351:0] tag);
begin
    check_ok(dut.rec_offset == exp_offset[i], {tag, ": rec_offset mismatch"});
    check_ok(dut.rec_length == exp_length[i], {tag, ": rec_length mismatch"});
    check_ok(dut.rec_loop   == exp_loop[i],   {tag, ": rec_loop mismatch"});
end
endtask

integer i, n;

// ---- state-transition log -------------------------------------------------------
reg [2:0] state_q = 3'd0;
always @(posedge clk) state_q <= dut.state;
always @(posedge clk) begin
    if (state_q != dut.state) begin
        if (dut.state == S_IDLE && state_q != S_IDLE)
            $display("  [stop] %0d -> IDLE @cyc %0d", state_q, cyc);
        if (state_q == 3'd1 && dut.state == 3'd0)
            $display("  [reject] ARM -> IDLE @cyc %0d", cyc);
    end
end

initial begin
    pfd = $fopen("out/play_progress.log", "w");
    repeat (10) @(negedge clk);
    reset  = 1'b0;
    run_en = 1'b1;

    // ---- records 0..47 (SFX-A) plus one-shot B records: to natural end ------
    for (i = 0; i < 73; i = i + 1) begin : oneshots
        if (exp_loop[i] == 32'hFFFFFFFF) begin
            $sformat(pmsg, "oneshot record %0d", i);
            plog(pmsg);
            open_cap(i);
            trig(i[6:0]);
            wait_play(100000);
            check_ok(dut.state == S_PLAY, "one-shot: reached PLAY");
            check_rec(i, "one-shot");
            wait_idle(12000000);
            repeat (3) @(negedge clk);
            check_ok(dut.state == S_IDLE, "one-shot: returned to IDLE");
            check_ok(pcm_out == 16'd0,    "one-shot: pcm zero at end");
            close_cap;
            check_ok(cap_count > 0,             "one-shot: emitted samples");
            check_ok((cap_count % 16) == 0,     "one-shot: whole blocks emitted");
        end
    end

    // ---- looping B records: play across the loop jump, then stop --------------
    for (i = 0; i < 73; i = i + 1) begin : loops
        if (exp_loop[i] != 32'hFFFFFFFF) begin
            n = exp_samples[i] + 32'd256;   // guaranteed past the loop jump
            $sformat(pmsg, "loop record %0d: %0d samples", i, n);
            plog(pmsg);
            open_cap(i);
            trig(i[6:0]);
            wait_play(100000);
            check_ok(dut.state == S_PLAY, "loop: reached PLAY");
            check_rec(i, "loop");
            wait_samples(n, 30000000);
            check_ok(cap_count >= n, "loop: capture reached target");
            close_cap;
            stop_pulse;
            repeat (20) @(negedge clk);
            check_ok(dut.state == S_IDLE, "loop: stop returns to IDLE");
            check_ok(pcm_out == 16'd0,    "loop: pcm zero after stop");
        end
    end

    // ---- retrigger A -> B mid-play ---------------------------------------------
    plog("special: retrigger A02 -> B01");
    open_cap(100);
    trig(7'd1);                              // A02
    wait_samples(500, 1000000);
    check_ok(cap_count == 500, "retrig: first segment captured");
    close_cap;
    trig(7'd48);                             // retrigger to B01
    open_cap(101);
    wait_samples(500, 1000000);
    check_ok(cap_count == 500, "retrig: second segment captured");
    close_cap;
    stop_pulse;
    repeat (20) @(negedge clk);
    check_ok(dut.state == S_IDLE, "retrig: stop after segments");

    // ---- stop mid-play ------------------------------------------------------------
    plog("special: stop mid-play");
    open_cap(102);
    trig(7'd48);
    wait_samples(300, 1000000);
    check_ok(cap_count == 300, "stop: 300 samples captured");
    close_cap;
    stop_pulse;
    repeat (50) @(negedge clk);
    check_ok(dut.state == S_IDLE, "stop: returns to IDLE");
    check_ok(pcm_out == 16'd0,    "stop: pcm zero");

    // ---- stop during the table fetch, then recover ----------------------------------
    plog("special: stop-in-fetch + recovery");
    trig(7'd0);
    @(negedge clk);
    stop_pulse;
    repeat (20) @(negedge clk);
    check_ok(dut.state == S_IDLE, "stop-in-fetch: IDLE");
    open_cap(103);
    trig(7'd0);
    wait_idle(12000000);
    repeat (3) @(negedge clk);
    close_cap;
    check_ok(cap_count > 0, "recovery play after stop-in-fetch");

    // ---- run_en gating ---------------------------------------------------------------
    n = total_emits;
    run_en = 1'b0;
    trig(7'd5);
    repeat (300) @(negedge clk);
    check_ok(dut.state == S_IDLE,      "no trigger without run_en");
    check_ok(total_emits == n,         "no emits without run_en");
    run_en = 1'b1;

    // run_en drop mid-play
    plog("special: run_en gating + drop mid-play");
    open_cap(104);
    trig(7'd48);
    wait_samples(200, 1000000);
    check_ok(cap_count == 200, "run_en drop: 200 samples captured");
    close_cap;
    run_en = 1'b0;
    repeat (50) @(negedge clk);
    check_ok(dut.state == S_IDLE, "run_en drop: IDLE");
    check_ok(pcm_out == 16'd0,    "run_en drop: pcm zero");
    run_en = 1'b1;

    // ---- corrupt / out-of-range records are ignored -----------------------------------
    plog("special: corrupt/out-of-range records ignored");
    trig(7'd73);
    wait_idle(40000);
    check_ok(dut.state == S_IDLE, "record 73 rejected");
    trig(7'd100);
    wait_idle(40000);
    check_ok(dut.state == S_IDLE, "record 100 rejected");
    trig(7'd127);
    wait_idle(40000);
    check_ok(dut.state == S_IDLE, "record 127 rejected");
    open_cap(105);
    trig(7'd2);
    wait_idle(12000000);
    repeat (3) @(negedge clk);
    close_cap;
    check_ok(cap_count > 0, "playback ok after corrupt attempts");

    // ---- reset mid-play ------------------------------------------------------------------
    plog("special: reset mid-play");
    open_cap(106);
    trig(7'd48);
    wait_samples(100, 1000000);
    check_ok(cap_count == 100, "reset: 100 samples captured");
    close_cap;
    reset = 1'b1;
    repeat (10) @(negedge clk);
    check_ok(pcm_out == 16'd0,    "reset: pcm zero");
    check_ok(dut.state == S_IDLE, "reset: IDLE");
    reset = 1'b0;

    check_ok(m_oob == 1'b0, "no out-of-bank block fetch");

    $display("tb_sgb_sfx_play: %0d failures, %0d samples emitted",
             fails, total_emits);
    if (fails == 0) $display("TB_PLAY PASS");
    else            $display("TB_PLAY FAIL");
    $finish;
end

// watchdog
initial begin
    #(64'd400_000_000 * 64'd60);        // 400M cycles
    $display("TB_PLAY WATCHDOG timeout at cyc=%0d", cyc);
    $display("TB_PLAY FAIL");
    $finish;
end

endmodule
