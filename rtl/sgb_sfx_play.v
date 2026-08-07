// sgb_sfx_play.v -- SGB built-in SFX bank playback engine (full 73-effect bank)
// ---------------------------------------------------------------------------
// Plays the SGB BIOS built-in sound-effect bank (SFX-A A01..A30 + SFX-B
// B01..B19 = 73 effects), BRR-compressed and packed by SGB_SFX/build_bank.py,
// streamed from SDRAM channel 2 (bank 2'b10, written by rtl/sfx_bank_dl.v)
// and decoded on the fly. Ported from the chromatic_fpga_sgb_oc project's
// sgb_sfx_play.v and tailored for MiSTer:
//
//   * chromatic's FPGA had no room, so it stored an 8-effect UNCOMPRESSED
//     PCM subset in PSRAM behind a dual-clock gray-coded CDC FIFO. The
//     Cyclone V has room for the whole bank, so this plays the FULL bank,
//     stored BRR-compressed (~1 MB) and decoded here. Single clock domain
//     (clk_sys) -- no CDC at all.
//   * Storage lives in the core's SDRAM on the otherwise-unused channel 2
//     at bank 2'b10 (see Gameboy.sv); bytes are read through sdram.sv's
//     8-bit ch2 port.
//
// Clock: clk_sys = 33.554432 MHz (pll.v outclk_1) = 2^25 Hz exactly. Samples
// are emitted at exactly 16 kHz (the bank's rate) via a 32-bit phase
// accumulator: INCR = 16000 * (2^32 / 2^25) = 16000 * 128 = 2048000 is
// integer-exact. Same scheme as sgb_snd.v.
//
// Bank layout (SGB_SFX/README.md): [BRR streams, 16-byte aligned][index
// table]; 16-byte LE records {u32 offset, u32 length, u32 loop_offset,
// u32 sample_count}; loop_offset = byte offset of the loop-start block
// within the stream, 0xFFFFFFFF = one-shot. A trigger fetches the record
// from SDRAM (12 useful bytes), then streams the BRR blocks.
//
// DECODE CONTRACT: the BRR decode is bit-exact with
// SGB_SFX/build_bank.py::dec_sample (the ares/SNES-DSP algorithm the bank
// was encoded against). In particular, and in deliberate contrast to
// sgb_snd.v's slightly different HLE math:
//   * nibbles are consumed HIGH-nibble-first within each data byte;
//   * the filter runs in HALF-SCALE state space: t = (n << shift) >> 1
//     (shift <= 12), the garbage rule for shift > 12 is n<0 ? -2048 : 0;
//   * filters 2/3 use the ares coefficients (-3/64, -13/128, +3/16);
//   * clamp16, then out = (t << 1) & 0xFFFF (wrapping: 32767 -> -2);
//   * history prev1/prev2 holds the FULL-SCALE outputs, persists across
//     block boundaries AND loop jumps, cleared only on a (re)trigger.
//
// CONTROL
//   sfx_start pulse -> (re)trigger sfx_index (0..72); restarts any playback.
//   sfx_stop  pulse -> stop immediately (SGB SOUND bit-7 semantics).
//   run_en = 0 (no bank / bank download in progress / not SGB) -> idle.
//
// Loop semantics: at an end-flagged block, jump to the table loop_offset
// when the block's loop bit is set and the table loop is valid; otherwise
// the effect is a one-shot and ends. History is kept across the jump (real
// SNES DSP behavior).
// ---------------------------------------------------------------------------

`include "sgb_sfx_bank.vh"   // SGB_SFX_COUNT / SGB_SFX_TABLE_OFF / SGB_SFX_BANK_BYTES

module sgb_sfx_play #(
    // 16 kHz from clk_sys = 2^25 Hz (see header). Override to speed up sims.
    parameter [31:0] PHASE_INCR = 32'd2048000,
    // SDRAM channel-2 base: bank bits 2'b10, offset 0.
    parameter [24:0] BANK_BASE  = 25'h1000000
)(
    input             clk_sys,      // 33.554432 MHz
    input             reset,
    input             run_en,       // sgb_en & bank_ready & ~bank_download

    input             sfx_start,    // one clk_sys pulse: play sfx_index
    input             sfx_stop,     // one clk_sys pulse: stop
    input      [6:0]  sfx_index,    // bank record 0..72

    // SDRAM ch2 byte-read port (clk_sys side of rtl/sdram.sv)
    output reg [24:0] ram_addr,
    output reg        ram_rd,
    input      [7:0]  ram_dout,
    input             ram_busy,

    // PCM output (signed 16-bit, sample-and-hold, 0 when idle)
    output reg [15:0] pcm_out
);

localparam [24:0] TABLE_BASE = BANK_BASE + `SGB_SFX_TABLE_OFF;
localparam [24:0] BANK_END   = `SGB_SFX_BANK_BYTES; // for the bounds check

// --- states -----------------------------------------------------------------
localparam S_IDLE   = 3'd0;
localparam S_ARM    = 3'd1;  // ensure bus is idle before requesting a byte
localparam S_REQ    = 3'd2;  // hold ram_rd until the controller accepts
localparam S_WAIT   = 3'd3;  // wait for the access to complete (busy fall)
localparam S_LATCH  = 3'd4;  // settle cycle; latch ram_dout
localparam S_PLAY   = 3'd5;  // emit the block's 16 samples at the tick
localparam S_ENDCHK = 3'd6;  // end flag: loop jump / next block / idle

reg [2:0]  state;
reg        fetch_table;      // 1 = fetching 12-byte table record, 0 = 9-byte block
reg [3:0]  fetch_i;          // byte index within the current fetch
reg [24:0] rd_addr;          // address of the byte being fetched

// table record
reg [31:0] tbl_shift;        // little-endian byte assembler
reg [31:0] rec_offset;       // stream byte offset within the bank
reg [31:0] rec_length;       // stream byte length
reg [31:0] rec_loop;         // loop block byte offset, 0xFFFFFFFF = one-shot

// current BRR block
reg [22:0] block_ptr;        // stream-relative offset of the NEXT block header
reg [63:0] blkdata;          // the block's 8 data bytes
reg [3:0]  brr_shift;
reg [1:0]  brr_filter;
reg        brr_loop;
reg        brr_end;
reg [4:0]  nib_i;            // sample/nibble index within the block (0-15)

// BRR predictor history (full-scale signed 16-bit, persists across blocks)
reg signed [15:0] prev1;
reg signed [15:0] prev2;

// --- 16 kHz sample tick (exact) ----------------------------------------------
reg  [31:0] phase;
wire [32:0] phase_next = {1'b0, phase} + {1'b0, PHASE_INCR};
wire        tick = phase_next[32];

// --- SDRAM busy synchronizer (clk_ram -> clk_sys) -----------------------------
reg [1:0] busy_sync;
always @(posedge clk_sys) busy_sync <= {busy_sync[0], ram_busy};

// --- BRR decode (combinational, bit-exact with build_bank.py::dec_sample) ----
// HIGH nibble of each data byte is the first sample of the pair.
wire [7:0] play_byte = blkdata[{nib_i[3:1], 3'b000} +: 8];
wire [3:0] nib_raw   = nib_i[0] ? play_byte[3:0] : play_byte[7:4];

wire signed [23:0] n_se  = {{20{nib_raw[3]}}, nib_raw};  // sign-extend nibble
// half-scale state space: (n << shift) >> 1; garbage rule for shift > 12
wire signed [23:0] t_sh  = (brr_shift <= 4'd12) ? ((n_se <<< brr_shift) >>> 1)
                                                : (nib_raw[3] ? -24'sd2048 : 24'sd0);
wire signed [23:0] p1  = {{8{prev1[15]}}, prev1};
wire signed [23:0] p2  = {{8{prev2[15]}}, prev2};
wire signed [23:0] p2h = p2 >>> 1;

reg signed [23:0] fcon;
always @(*) begin
    case (brr_filter)
        2'd1: fcon = (p1 >>> 1) + ((-p1) >>> 5);
        2'd2: fcon = p1 - p2h + (p2h >>> 4)
                        + ((-(p1 + (p1 <<< 1))) >>> 6);              // (p1*-3)>>6
        2'd3: fcon = p1 - p2h
                        + ((-((p1 <<< 3) + (p1 <<< 2) + p1)) >>> 7)  // (p1*-13)>>7
                        + ((((p2h <<< 1) + p2h)) >>> 4);             // (p2h*3)>>4
        default: fcon = 24'sd0;   // filter 0
    endcase
end

wire signed [24:0] acc     = t_sh + fcon;
wire signed [15:0] clamped = (acc >  25'sd32767) ? 16'sd32767 :
                             (acc < -25'sd32768) ? -16'sd32768 : acc[15:0];
// back to full scale with 16-bit wrap (32767 -> -2, -32768 -> 0), ares rule
wire signed [15:0] out16 = $signed({clamped[14:0], 1'b0});

// --- main FSM ------------------------------------------------------------------
always @(posedge clk_sys) begin
    phase <= phase_next[31:0];

    if (reset || !run_en) begin
        state       <= S_IDLE;
        ram_rd      <= 1'b0;
        pcm_out     <= 16'd0;
        fetch_table <= 1'b0;
        fetch_i     <= 4'd0;
        rd_addr     <= 25'd0;
        tbl_shift   <= 32'd0;
        rec_offset  <= 32'd0;
        rec_length  <= 32'd0;
        rec_loop    <= 32'd0;
        block_ptr   <= 23'd0;
        blkdata     <= 64'd0;
        nib_i       <= 5'd0;
        prev1       <= 16'sd0;
        prev2       <= 16'sd0;
        phase       <= 32'd0;
    end else if (sfx_stop) begin
        state   <= S_IDLE;
        ram_rd  <= 1'b0;
        pcm_out <= 16'd0;
    end else if (sfx_start) begin
        // (re)trigger: fetch the index-table record first
        state       <= S_ARM;
        ram_rd      <= 1'b0;
        fetch_table <= 1'b1;
        fetch_i     <= 4'd0;
        rd_addr     <= TABLE_BASE + {6'd0, sfx_index, 4'b0000};
        tbl_shift   <= 32'd0;
        pcm_out     <= 16'd0;
        prev1       <= 16'sd0;
        prev2       <= 16'sd0;
        phase       <= 32'd0;
        nib_i       <= 5'd0;
    end else begin
        case (state)
        S_IDLE: ;

        // wait for the channel to be idle, then request one byte
        S_ARM: begin
            ram_rd <= 1'b0;
            if (!busy_sync[1]) begin
                ram_addr <= rd_addr;
                state    <= S_REQ;
            end
        end

        // hold ram_rd until the controller accepts (busy rises)
        S_REQ: begin
            ram_rd <= 1'b1;
            if (busy_sync[1]) begin
                ram_rd <= 1'b0;
                state  <= S_WAIT;
            end
        end

        // wait for the access to complete
        S_WAIT: if (!busy_sync[1]) state <= S_LATCH;

        // settle cycle: latch the byte and advance the fetch
        S_LATCH: begin
            if (fetch_table) begin
                tbl_shift <= {ram_dout, tbl_shift[31:8]};
                if      (fetch_i == 4'd3) rec_offset <= {ram_dout, tbl_shift[31:8]};
                else if (fetch_i == 4'd7) rec_length <= {ram_dout, tbl_shift[31:8]};
                if (fetch_i == 4'd11) begin
                    rec_loop <= {ram_dout, tbl_shift[31:8]};
                    if ((rec_offset + rec_length <= BANK_END) &&
                        (rec_length != 32'd0) &&
                        (({ram_dout, tbl_shift[31:8]} == 32'hFFFFFFFF) ||
                         ({ram_dout, tbl_shift[31:8]} < rec_length))) begin
                        fetch_table <= 1'b0;
                        fetch_i     <= 4'd0;
                        block_ptr   <= 23'd0;
                        rd_addr     <= BANK_BASE + rec_offset[22:0];
                        state       <= S_ARM;
                    end else begin
                        state   <= S_IDLE;   // corrupt/absent record: ignore
                        pcm_out <= 16'd0;
                    end
                end else begin
                    fetch_i <= fetch_i + 4'd1;
                    rd_addr <= rd_addr + 25'd1;
                    state   <= S_ARM;
                end
            end else begin
                if (fetch_i == 4'd0) begin
                    brr_shift  <= ram_dout[7:4];
                    brr_filter <= ram_dout[3:2];
                    brr_loop   <= ram_dout[1];
                    brr_end    <= ram_dout[0];
                end else begin
                    blkdata[{(fetch_i[2:0] - 3'd1), 3'b000} +: 8] <= ram_dout;
                end
                if (fetch_i == 4'd8) begin
                    block_ptr <= block_ptr + 23'd9;   // next block header
                    nib_i     <= 5'd0;
                    state     <= S_PLAY;
                end else begin
                    fetch_i <= fetch_i + 4'd1;
                    rd_addr <= rd_addr + 25'd1;
                    state   <= S_ARM;
                end
            end
        end

        // emit the block's 16 samples at the 16 kHz tick
        S_PLAY: begin
            if (tick) begin
                pcm_out <= out16;
                prev2   <= prev1;
                prev1   <= out16;
                if (nib_i == 5'd15) state <= S_ENDCHK;
                else                nib_i <= nib_i + 5'd1;
            end
        end

        S_ENDCHK: begin
            fetch_table <= 1'b0;
            fetch_i     <= 4'd0;
            if (brr_end && !(brr_loop && (rec_loop != 32'hFFFFFFFF))) begin
                state   <= S_IDLE;      // one-shot finished
                pcm_out <= 16'd0;
            end else if (brr_end) begin
                // loop jump: back to the loop-start block, history persists
                block_ptr <= rec_loop[22:0];
                rd_addr   <= BANK_BASE + rec_offset[22:0] + rec_loop[22:0];
                state     <= S_ARM;
            end else begin
                rd_addr <= BANK_BASE + rec_offset[22:0] + block_ptr;
                state   <= S_ARM;       // block_ptr already advanced
            end
        end

        default: state <= S_IDLE;
        endcase
    end
end

endmodule
