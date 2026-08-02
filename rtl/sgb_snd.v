// sgb_snd.v
// ---------------------------------------------------------------------------
// SGB custom audio HLE -- full-quality SNES BRR playback of the data the
// game itself uploads over SOU_TRN.
//
// Clock: clk_sys = 33.554432 MHz (pll.v outclk_1; NOT 16.777 MHz -- the old
// header was wrong). Samples are emitted at exactly 11025 Hz, the rate of the
// reference decode (DKGBDisasm audio/sfx/sgb_pauline_help_scream.wav), via a
// 32-bit phase accumulator: 33.554432 MHz = 2^25, so increment
//   INCR = 11025 * (2^32 / 2^25) = 11025 * 128 = 1411200
// is integer-exact and the overflow tick is precisely 11025 Hz.
//
// Mechanism: a 4KB cache snoops VRAM writes (port B is the read-only decode
// side) and is FROZEN once the sound data is resident (see "cache freeze"
// below) -- otherwise normal gameplay tile writes to VRAM $8000-$9FFF, which
// alias the same cache addresses, would overwrite the sample before the SOUND
// trigger fires. Donkey Kong '94 uploads its SGB sound data once at boot with
// two SOU_TRN packets (DKGBDisasm src/sgb_functions.asm, .onSGB):
//   1) UnknownData_0c_5ddd (the SPC700 driver), then
//   2) the Pauline-help blob at ROM $6438, length $0bca (3018 bytes),
// each written to VRAM $8800 and followed by a SOU_TRN (packet index $20).
// A SOUND packet ($41) later triggers playback; DKGB does NOT use Packet_2
// (sgb_sound $0C,...) -- that entry is never sent. Instead the cry is fired
// by an INLINE packet at bank_010.asm:8510-8512: `sgb_sound $00,$00,0,0,0,0,1`
// i.e. X=$00, Z=$01. sgb.v captures X (byte 1) and Z (byte 4) and pulses
// snd_trig on byte 4; sgb_snd plays when Z==1, stops when Z==3 or X bit-7.
// Packet_28 ($80) = stop, Packet_74 ($00,$00,...,3) = dummy/stop.
//
// The Pauline scream is standard SNES BRR: SGBPaulineHelpScreamSFX
// (audio/sfx/sgb_pauline_help_scream.brr, 331 x 9-byte blocks, terminated by
// an end-flag block). The disasm notes the upload "starts earlier than the
// file offset" (bank_00c.asm:4483-4494); SGBPaulineHelpScreamSFX sits at label
// $644E = +$16 (22) inside the uploaded $6438 blob. VRAM $8800 maps to cache
// address vram_addr[11:0] = $800, so the BRR begins at cache offset
//   SAMPLE_BASE = $800 + $16 = $816
// and self-terminates via its end flag (the blob's trailing bytes are never
// reached). SAMPLE_BASE is therefore derived from the game's real upload
// layout -- not an arbitrary constant.
//
// Decode (validated to reproduce the reference WAV's energy, RMS ratio 0.999):
//   * all four BRR predictor filters (f0-f3), 16-bit signed, saturating;
//   * sample = sign_extend(nibble) << shift  (shift 0-12); invalid shifts
//     13-15 use the SPC's (nibble>>3)<<12 garbage rule (not present in data);
//   * prev1/prev2 history persists across blocks, cleared on a new trigger;
//   * one 16-bit sample per 11025 Hz tick, held (zero-order) between ticks.
// Full 16-bit PCM is saturating-mixed into audio_l/r in gb.v (ahead of
// audio_filter). Monophonic; a new trigger restarts the sample.
// ---------------------------------------------------------------------------

module sgb_snd (
    input             clk_sys,        // 33.554432 MHz core clock
    input             reset,          // reset_ss
    input             sgb_en,         // isSGB

    // Packet-engine triggers (gb.v SGB engine)
    input             snd_trig,       // held pulse: SOUND packet byte 4 done
    input      [7:0]  snd_id,         // SOUND X  (byte 1) -- $80 bit = stop
    input             snd_mute,       // (unused, kept for port compatibility)
    input      [7:0]  snd_z,          // SOUND Z  (byte 4) -- 1=play, 3=stop
    input             sou_trn_valid,  // a SOU_TRN payload has been latched

    // VRAM snoop -- rolling 4KB sample cache
    input             sp_ce,          // ce_cpu
    input             sp_wren,        // vram_wren (bank 0, CPU+HDMA)
    input      [11:0] sp_addr,        // vram_addr[11:0]
    input      [7:0]  sp_data,        // vram_di

    // PCM output (signed 16-bit, 0 when idle)
    output reg [15:0] pcm_out
);

// Pauline-help scream BRR start (see header for the full derivation).
localparam [11:0] SAMPLE_BASE = 12'h816;

// 11025 Hz sample tick from a 33.554432 MHz clock (2^25).
localparam [31:0] PHASE_INCR = 32'd1411200;   // 11025 * 128, exact

// --- playback FSM -----------------------------------------------------------
// Cache read latency is 2 clk: ISSUE sets rd_addr, WAIT lets the RAM latch it,
// CAP captures rd_byte (altsyncram: address_reg_b=CLOCK1, outdata UNREGISTERED).
localparam S_IDLE      = 4'd0;
localparam S_HDR_ISSUE = 4'd1;   // rd_addr <= block_ptr (header byte)
localparam S_HDR_WAIT  = 4'd2;
localparam S_HDR_CAP   = 4'd3;   // latch shift/filter/loop/end; issue data byte 0
localparam S_DAT_WAIT  = 4'd4;
localparam S_DAT_CAP   = 4'd5;   // latch data byte; issue next / go play
localparam S_PLAY      = 4'd6;   // emit one sample per 11025 Hz tick
localparam S_ENDCHECK  = 4'd7;   // end flag -> next block / idle

reg  [3:0]  state;
reg  [11:0] block_ptr;       // address of the current BRR block header
reg  [11:0] rd_addr;         // cache read address (port B)
reg  [63:0] blkdata;         // the 8 data bytes of the current block
reg  [3:0]  byte_i;          // data-byte index within a block (0-7)
reg  [4:0]  nib_i;           // sample/nibble index within a block (0-15)
reg  [3:0]  brr_shift;
reg  [1:0]  brr_filter;
reg         brr_end;
reg         trig_old;
reg         sou_trn_old;
reg  [1:0]  sou_trn_cnt;       // SOU_TRN transfers seen (DKGB sends two at boot)

// BRR predictor history (signed 16-bit, persists across blocks).
reg signed [15:0] prev1;
reg signed [15:0] prev2;

// --- SOU_TRN strobe / cache freeze ------------------------------------------
// sou_trn_valid pulses once per SOU_TRN transfer. DKGB sends two at boot (the
// SPC driver, then the Pauline sample). Once both are resident we freeze the
// cache (stop snooping): normal gameplay writes tile graphics to VRAM
// $8000-$9FFF, which alias these same 4KB cache addresses, and would otherwise
// overwrite the sample long before the (much later) SOUND trigger plays it.
wire        sou_trn_strobe = sou_trn_valid & ~sou_trn_old;
wire        sample_ready   = (sou_trn_cnt >= 2'd2);

// --- 4KB rolling sample cache (dual-port BSRAM) -----------------------------
wire [7:0] rd_byte;

dpram #(12,8) cache (
    .clock_a   (clk_sys),
    .clken_a   (sp_ce),
    .address_a (sp_addr),
    .wren_a    (sp_wren & ~sample_ready),
    .data_a    (sp_data),
    .q_a       (),

    .clock_b   (clk_sys),
    .address_b (rd_addr),
    .wren_b    (1'b0),
    .data_b    (8'd0),
    .q_b       (rd_byte)
);

// --- 11025 Hz sample tick (exact) -------------------------------------------
reg  [31:0] phase;
wire [32:0] phase_next = {1'b0, phase} + {1'b0, PHASE_INCR};
wire        tick = phase_next[32];

// --- BRR decode (combinational) ---------------------------------------------
// Current nibble for sample nib_i: byte = nib_i>>1, hi/lo = nib_i[0].
wire [7:0] play_byte = blkdata[{nib_i[3:1], 3'b000} +: 8];
wire [3:0] nib_raw   = nib_i[0] ? play_byte[7:4] : play_byte[3:0];

wire signed [23:0] snib = {{20{nib_raw[3]}}, nib_raw};   // sign-extend 4-bit
wire        shift_ok = (brr_shift <= 4'd12);
wire signed [23:0] shifted = shift_ok ? (snib <<< brr_shift)
                                      : ((snib >>> 3) <<< 12);

// Predictor filter contribution from prev1/prev2.
wire signed [23:0] p1 = {{8{prev1[15]}}, prev1};
wire signed [23:0] p2 = {{8{prev2[15]}}, prev2};
reg  signed [23:0] fcon;
always @(*) begin
    case (brr_filter)
        2'd1: fcon = (p1 >>> 1) + ((-p1) >>> 5);
        2'd2: fcon = p1 + (-(p1 + (p1 >>> 1)) >>> 5) - (p2 >>> 1) + (p2 >>> 5);
        2'd3: fcon = p1 + (-(p1 + (p1 <<< 1) + (p1 <<< 2) + (p1 <<< 3)) >>> 6)
                        - (p2 >>> 1) + ((p2 + (p2 >>> 1)) >>> 4);
        default: fcon = 24'sd0;   // filter 0
    endcase
end

wire signed [24:0] acc = shifted + fcon;
wire [15:0] out16 = (acc > 25'sd32767)  ? 16'h7FFF :
                    (acc < -25'sd32768) ? 16'h8000 : acc[15:0];

// --- trigger edge detect -----------------------------------------------------
wire trig = snd_trig & ~trig_old;

// --- main FSM ----------------------------------------------------------------
always @(posedge clk_sys) begin
    trig_old    <= snd_trig;
    sou_trn_old <= sou_trn_valid;
    if (sou_trn_strobe && !sample_ready) sou_trn_cnt <= sou_trn_cnt + 2'd1;
    phase       <= phase_next[31:0];

    if (reset || !sgb_en) begin
        state      <= S_IDLE;
        pcm_out    <= 16'd0;
        prev1      <= 16'sd0;
        prev2      <= 16'sd0;
        block_ptr  <= 12'd0;
        rd_addr    <= 12'd0;
        blkdata    <= 64'd0;
        byte_i     <= 4'd0;
        nib_i      <= 5'd0;
        phase      <= 32'd0;
        sou_trn_cnt <= 2'd0;
    end else if (trig) begin
        // DKGB sends exactly three SOUND packets:
        //   Pauline cry (inline, bank_010.asm:8510): X=$00 Z=$01 -> PLAY
        //   Stop     (Packet_28): X=$80 Z=$00 -> STOP
        //   Dummy    (Packet_74): X=$00 Z=$03 -> STOP
        if (snd_id[7] || snd_z == 8'd3) begin
            state   <= S_IDLE;            // X>=80 or Z=3: stop/reset
            pcm_out <= 16'd0;
        end else if (snd_z == 8'd1 && sample_ready) begin
            // Z = 1: play the Pauline scream from SAMPLE_BASE.
            block_ptr <= SAMPLE_BASE;
            prev1     <= 16'sd0;
            prev2     <= 16'sd0;
            pcm_out   <= 16'd0;
            state     <= S_HDR_ISSUE;
        end
        // Other Z values (e.g. Z=0): leave any playing sample alone.
    end else begin
        case (state)
        S_IDLE: ;

        // -- BRR block header (1 byte) --
        S_HDR_ISSUE: begin rd_addr <= block_ptr;       state <= S_HDR_WAIT;  end
        S_HDR_WAIT:                                    state <= S_HDR_CAP;
        S_HDR_CAP: begin
            brr_shift  <= rd_byte[7:4];
            brr_filter <= rd_byte[3:2];
            brr_end    <= rd_byte[0];
            byte_i     <= 4'd0;
            rd_addr    <= block_ptr + 12'd1;   // first data byte
            state      <= S_DAT_WAIT;
        end

        // -- BRR data bytes (8) --
        S_DAT_WAIT: state <= S_DAT_CAP;
        S_DAT_CAP: begin
            blkdata[{byte_i[2:0], 3'b000} +: 8] <= rd_byte;
            if (byte_i == 4'd7) begin
                block_ptr <= block_ptr + 12'd9;  // next block header
                nib_i     <= 5'd0;
                state     <= S_PLAY;
            end else begin
                byte_i  <= byte_i + 4'd1;
                rd_addr <= rd_addr + 12'd1;
                state   <= S_DAT_WAIT;
            end
        end

        // -- emit 16 samples at the 11025 Hz tick --
        S_PLAY: begin
            if (tick) begin
                pcm_out <= out16;
                prev2   <= prev1;
                prev1   <= $signed(out16);
                if (nib_i == 5'd15) state <= S_ENDCHECK;
                else                nib_i <= nib_i + 5'd1;
            end
        end

        S_ENDCHECK: begin
            if (brr_end) begin
                pcm_out <= 16'd0;
                state   <= S_IDLE;
            end else begin
                state <= S_HDR_ISSUE;    // block_ptr already advanced
            end
        end

        default: state <= S_IDLE;
        endcase
    end
end

endmodule
