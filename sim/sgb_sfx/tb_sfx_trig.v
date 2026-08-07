// tb_sfx_trig.v -- full-bank trigger sweep through the REAL rtl/sgb.v packet
// engine (no logic replica).
//
// Drives SGB SOUND packets ($41) bit-serially on joy_p54 ({p15,p14}, the SGB
// write protocol: from both-high, pull p15 low = bit 1, pull p14 low = bit 0,
// return both high; a both-low pulse resets the packet state) and checks the
// sfx_start / sfx_stop / sfx_index outputs for the full 73-effect bank:
//
//   * SFX-A number n (byte1, 1..48)   -> start, index n-1
//   * SFX-B number m (byte2, 1..25)   -> start, index 47+m
//   * both valid                       -> B wins
//   * bit7 of the byte for the channel that is playing -> stop, never start
//   * out-of-range numbers             -> nothing
//
// Every event is counted at `ce` edges, so a pulse wider or narrower than one
// ce cycle is caught as a count mismatch.

`timescale 1ns / 1ps

module tb_sfx_trig;

reg clk = 1'b0;
always #15 clk = ~clk;                 // ~33 MHz, exact value irrelevant here

reg [2:0] cediv = 3'd0;
always @(posedge clk) cediv <= cediv + 3'd1;
wire ce = (cediv == 3'd0);             // 1 clk_sys enable out of 8

reg clk_vid = 1'b0;
always #15 clk_vid = ~clk_vid;

reg  reset = 1'b1;
reg  [1:0] p54 = 2'b11;                // {p15, p14}

wire        sfx_start, sfx_stop;
wire [6:0]  sfx_index;

sgb dut (
    .reset          (reset),
    .clk_sys        (clk),
    .ce             (ce),

    .clk_vid        (clk_vid),
    .ce_pix         (ce),

    .sgb_en         (1'b1),
    .tint           (1'b0),
    .isGBC_game     (1'b0),

    .lcd_clkena     (1'b0),
    .lcd_data       (15'd0),
    .lcd_data_gb    (2'd0),
    .lcd_mode       (2'd0),
    .lcd_on         (1'b0),
    .lcd_vsync      (1'b0),

    .h_cnt          (9'd0),
    .v_cnt          (9'd0),
    .h_end          (1'b0),

    .joystick_0     (8'hFF),
    .joystick_1     (8'hFF),
    .joystick_2     (8'hFF),
    .joystick_3     (8'hFF),

    .joy_p54        (p54),
    .joy_do         (),

    .border_download(1'b0),
    .ioctl_wr       (1'b0),
    .ioctl_addr     (14'd0),
    .ioctl_dout     (16'd0),

    .sgb_border_pix (),
    .sgb_pal_en     (),
    .sgb_lcd_data   (),
    .sgb_lcd_clkena (),
    .sgb_lcd_mode   (),
    .sgb_lcd_on     (),
    .sgb_lcd_freeze (),
    .sgb_lcd_vsync  (),

    .snd_trig       (),
    .snd_id         (),
    .snd_mute       (),
    .snd_z          (),
    .sou_trn_valid  (),

    .sfx_start      (sfx_start),
    .sfx_stop       (sfx_stop),
    .sfx_index      (sfx_index)
);

// ---------------------------------------------------------------------------
integer fails = 0;
integer tests = 0;
reg tb_is_b = 1'b0;                    // TB-side mirror of dut.sfx_is_b

// event capture, sampled at ce edges exactly like the DUT updates them
integer ev_n = 0, ev_kn = 0;
reg [6:0] ev_idx = 7'd0;
always @(posedge clk) begin
    if (ce) begin
        if (sfx_start) begin
            ev_n   = ev_n + 1;
            ev_idx = sfx_index;
        end
        if (sfx_stop) ev_kn = ev_kn + 1;
    end
end

// one p54 phase, long enough to be seen by >= 1 ce edge
task phase(input [1:0] v);
begin
    p54 = v;
    repeat (12) @(negedge clk);
end
endtask

task send_bit(input b);
begin
    phase(2'b11);
    phase(b ? 2'b01 : 2'b10);          // p15 low = 1, p14 low = 0
    phase(2'b11);
end
endtask

task send_byte(input [7:0] b);
integer k;
begin
    // SGB packet bits go LSB first
    for (k = 0; k < 8; k = k + 1) send_bit(b[k]);
end
endtask

// full 16-byte SOUND packet: header $41, a, b, 0, z, 11 padding bytes
task send_sound(input [7:0] a, input [7:0] b, input [7:0] z);
integer k;
begin
    phase(2'b00);                      // packet reset pulse
    phase(2'b11);
    send_byte(8'h41);
    send_byte(a);
    send_byte(b);
    send_byte(8'h00);
    send_byte(z);
    for (k = 0; k < 11; k = k + 1) send_byte(8'h00);
end
endtask

// expected-event check for one packet
task do_sound(input [7:0] a, input [7:0] b, input [7:0] z,
              input exp_start, input exp_stop, input [6:0] exp_idx);
begin
    ev_n = 0; ev_kn = 0; ev_idx = 7'd0;
    send_sound(a, b, z);
    tests = tests + 1;
    if (ev_n !== exp_start || ev_kn !== exp_stop ||
        (exp_start && ev_idx !== exp_idx)) begin
        fails = fails + 1;
        $display("FAIL: SOUND a=$%02x b=$%02x z=$%02x (is_b=%b): got start=%0d idx=%0d stop=%0d, want start=%0d idx=%0d stop=%0d",
                 a, b, z, tb_is_b, ev_n, ev_idx, ev_kn, exp_start, exp_idx, exp_stop);
    end
    if (exp_start) tb_is_b = (exp_idx >= 7'd48);
end
endtask

integer i;

initial begin
    repeat (4) phase(2'b11);
    reset = 0;
    repeat (2) phase(2'b11);

    // ---- all 48 SFX-A one-shots --------------------------------------------
    for (i = 1; i <= 48; i = i + 1)
        do_sound(i[7:0], 8'd0, 8'd0, 1, 0, i[6:0] - 7'd1);

    // ---- all 25 SFX-B numbers ------------------------------------------------
    for (i = 1; i <= 25; i = i + 1)
        do_sound(8'd0, i[7:0], 8'd0, 1, 0, 7'd47 + i[6:0]);

    // ---- out-of-range / zero numbers: nothing (tb_is_b == 1 here) ------------
    do_sound(8'h00, 8'h00, 8'h00, 0, 0, 7'd0);
    do_sound(8'd49, 8'h00, 8'h00, 0, 0, 7'd0);
    do_sound(8'h7F, 8'h00, 8'h00, 0, 0, 7'd0);
    do_sound(8'h00, 8'd26, 8'h00, 0, 0, 7'd0);
    do_sound(8'h00, 8'h7F, 8'h00, 0, 0, 7'd0);

    // ---- stop semantics ------------------------------------------------------
    // start A01 (is_b=0), then A-side $80 stops it
    do_sound(8'h01, 8'h00, 8'h00, 1, 0, 7'd0);
    do_sound(8'h80, 8'h00, 8'h00, 0, 1, 7'd0);

    // start B01 (is_b=1), then B-side $80 stops it
    do_sound(8'h00, 8'h01, 8'h00, 1, 0, 7'd48);
    do_sound(8'h00, 8'h80, 8'h00, 0, 1, 7'd0);

    // is_b=1: an A-side $80 must NOT stop the B channel (and not start)
    do_sound(8'h00, 8'h01, 8'h00, 1, 0, 7'd48);
    do_sound(8'h80, 8'h00, 8'h00, 0, 0, 7'd0);

    // is_b=0: a B-side $80 must NOT stop the A channel (and not start)
    do_sound(8'h01, 8'h00, 8'h00, 1, 0, 7'd0);
    do_sound(8'h00, 8'h80, 8'h00, 0, 0, 7'd0);

    // a bit-7 byte stops but never starts itself
    do_sound(8'h81, 8'h00, 8'h00, 0, 1, 7'd0);      // is_b=0: A stop
    do_sound(8'h00, 8'h01, 8'h00, 1, 0, 7'd48);     // -> is_b=1
    do_sound(8'h81, 8'h00, 8'h00, 0, 0, 7'd0);      // is_b=1: A stop ignored
    do_sound(8'h00, 8'h82, 8'h00, 0, 1, 7'd0);      // is_b=1: B stop
    do_sound(8'h01, 8'h00, 8'h00, 1, 0, 7'd0);      // -> is_b=0
    do_sound(8'h00, 8'h82, 8'h00, 0, 0, 7'd0);      // is_b=0: B stop ignored

    // ---- B-over-A priority ----------------------------------------------------
    do_sound(8'h01, 8'h01, 8'h00, 1, 0, 7'd48);     // B wins, is_b=1
    do_sound(8'h02, 8'h00, 8'h00, 1, 0, 7'd1);      // plain A next, is_b=0
    do_sound(8'h30, 8'h19, 8'h00, 1, 0, 7'd72);     // A48 + B25 -> record 72

    // both bit-7: stop either way
    do_sound(8'h81, 8'h81, 8'h00, 0, 1, 7'd0);      // is_b=1: b-path stop
    do_sound(8'h01, 8'h00, 8'h00, 1, 0, 7'd0);      // -> is_b=0
    do_sound(8'h81, 8'h81, 8'h00, 0, 1, 7'd0);      // is_b=0: a-path stop

    // ---- retrigger -------------------------------------------------------------
    do_sound(8'h03, 8'h00, 8'h00, 1, 0, 7'd2);
    do_sound(8'h03, 8'h00, 8'h00, 1, 0, 7'd2);

    // ---- Z byte must not affect the SFX path ------------------------------------
    do_sound(8'h01, 8'h00, 8'h01, 1, 0, 7'd0);
    do_sound(8'h01, 8'h00, 8'h03, 1, 0, 7'd0);
    do_sound(8'h01, 8'h00, 8'hFF, 1, 0, 7'd0);

    // ---- stop with nothing playing is still issued (harmless) --------------------
    do_sound(8'h80, 8'h00, 8'h00, 0, 1, 7'd0);

    $display("tb_sfx_trig: %0d tests, %0d failures", tests, fails);
    if (fails == 0) $display("TB_TRIG PASS");
    else            $display("TB_TRIG FAIL");
    $finish;
end

// watchdog
initial begin
    #500_000_000;
    $display("TB_TRIG WATCHDOG timeout");
    $display("TB_TRIG FAIL");
    $finish;
end

endmodule
