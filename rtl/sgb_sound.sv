// ============================================================================
// SGB Audio Controller – "SPC700 Audio Bypass"
// ============================================================================
//
// Implements Super Game Boy audio (SOUND $08 / SOU_TRN $09 commands) for the
// Gameboy_MiSTer core WITHOUT requiring the full SNES (65816 CPU + PPU).
//
// Architecture
// ============
// The real SGB has a SNES 65816 CPU that receives SGB packets via the ICD2
// chip and translates them into SPC700 I/O-port writes.  This module replaces
// that 65816 with a small state machine:
//
//   GB game --SGB packet--> sgb.v --SOUND/SOU_TRN signals--> sgb_sound.sv
//                                                                 |
//                            SPC700 IPL upload state machine <----+
//                                        |
//                                   SMP.vhd  (SPC700 CPU wrapper)
//                                   DSP.vhd  (S-DSP, 8-voice BRR)
//                                        |
//                                 APU RAM (64 KB block RAM)
//                                        |
//                               AUDIO L / AUDIO R --> mix with GB audio
//
// Required RTL files from SGB_MiSTer
// ===================================
// Copy the following into rtl/spc700/ of this project, add to files.qip:
//
//   rtl/SPC700/SPC700_pkg.vhd
//   rtl/SPC700/ALU.vhd
//   rtl/SPC700/AddSub.vhd
//   rtl/SPC700/AddrGen.vhd
//   rtl/SPC700/BCDAdj.vhd
//   rtl/SPC700/MCode.vhd
//   rtl/SPC700/MulDiv.vhd
//   rtl/SPC700/SPC700.vhd
//   rtl/SMP.vhd
//   rtl/DSP.vhd
//   rtl/DSP_PKG.vhd
//   rtl/bram.vhd
//
// Then in Gameboy.sv:
//   1. Instantiate SMP and DSP (see comments near sgb_sound instance).
//   2. Wire spc_pa/spc_do/spc_pawr_n/spc_pard_n to the SMP port bus.
//   3. Drive apu_audio_l/r from DSP OUTL/OUTR outputs.
//   4. Use apu_en_r/apu_en_f to drive SMP EN_R / EN_F.
//
// SOU_TRN data encoding
// =====================
// sgb.v VRAM capture produces one 16-bit word per 8 LCD pixels:
//   sou_trn_data[15:8] = bit-plane 1 (MSB = pixel 0)
//   sou_trn_data[ 7:0] = bit-plane 0 (MSB = pixel 0)
//
// Binary data convention (SGB games):
//   Even byte N   -> sou_trn_data[7:0]  of write N/2  (bit-plane 0)
//   Odd  byte N+1 -> sou_trn_data[15:8] of write N/2  (bit-plane 1)
//
// SOU_TRN payload (Pan Docs section SOU_TRN):
//   Bytes 0-1 : uint16 LE  size N  (0 = jump packet)
//   Bytes 2-3 : uint16 LE  destination address in APU-RAM
//   Bytes 4.. : N data bytes written to APU-RAM at dest addr
//   Jump packet: size=0, bytes 2-3 = exec address ($0400 = restart N-SPC)
//
// SPC700 IPL ROM upload protocol
// ================================
//   1. SPC700 outputs $AA on port 0, $BB on port 1 after reset.
//   2. Host writes dest addr -> ports 2:3, $CC -> port 0.
//   3. Host writes each data byte -> port 1, counter++ -> port 0 (starts at 1).
//   4. New addr block: $00 -> port 1, new addr -> ports 2:3, ctr++ -> port 0.
//   5. Execute: $00 -> port 1, exec addr -> ports 2:3, ctr++ -> port 0.
//
// SOUND command forwarding (N-SPC protocol)
// ==========================================
// After sound engine is running (loaded via SOU_TRN), SOUND ($08) packets:
//   port 1 <- sfx_a    port 2 <- sfx_b
//   port 3 <- attr     port 0 <- incrementing counter (triggers command)
//
// ============================================================================

module sgb_sound (
    input         clk_sys,
    input         reset,
    input         ce,
    input         sgb_en,

    // SOU_TRN inputs
    input         sou_trn_wr,
    input  [15:0] sou_trn_data,
    input         sou_trn_done,

    // SOUND command inputs
    input         sound_cmd_en,
    input   [7:0] sound_sfx_a,
    input   [7:0] sound_sfx_b,
    input   [7:0] sound_attr,
    input   [7:0] sound_score,
    input         sound_fallback_en, // DK94 fallback trigger

    // SPC700 I/O port bus (connect to SMP.vhd)
    output  [1:0] spc_pa,
    output  [7:0] spc_do,
    input   [7:0] spc_di,
    output        spc_pawr_n,
    output        spc_pard_n,

    // Audio (from DSP.vhd OUTL/OUTR; zero until SMP/DSP are added)
    input  [15:0] apu_audio_l,
    input  [15:0] apu_audio_r,
    output [15:0] audio_l,
    output [15:0] audio_r,

    // APU clock enables for SMP.vhd EN_R / EN_F
    output        apu_en_r,
    output        apu_en_f
);

// APU clock enable generation (33.55 MHz / 33 approx 1.017 MHz)
localparam APU_DIV = 33;
reg [4:0] apu_cnt;
reg       apu_ce_r, apu_ce_f;
always @(posedge clk_sys) begin
    if (reset) begin
        apu_cnt  <= 0;
        apu_ce_r <= 0;
        apu_ce_f <= 0;
    end else begin
        apu_ce_r <= 0;
        apu_ce_f <= 0;
        if (apu_cnt == APU_DIV - 1) begin
            apu_cnt  <= 0;
            apu_ce_r <= 1'b1;
        end else begin
            apu_cnt <= apu_cnt + 1'b1;
            if (apu_cnt == APU_DIV/2 - 1) apu_ce_f <= 1'b1;
        end
    end
end
assign apu_en_r = apu_ce_r;
assign apu_en_f = apu_ce_f;
assign audio_l  = apu_audio_l;
assign audio_r  = apu_audio_r;

// SOU_TRN receive flag (we just discard the data; N-SPC is pre-loaded via MIF)
reg buf_valid;
reg buf_consumed;
always @(posedge clk_sys) begin
    if (reset) begin
        buf_valid <= 0;
    end else begin
        if (buf_consumed) buf_valid <= 0;
        if (sou_trn_done) buf_valid <= 1'b1;
    end
end

// SOUND command FIFO (depth 4)
reg [31:0] snd_fifo [0:3];   // {score, attr, sfx_b, sfx_a}
reg  [1:0] snd_wr_ptr, snd_rd_ptr;
reg  [2:0] snd_count;
wire       snd_empty = (snd_count == 3'd0);
wire       snd_full  = (snd_count == 3'd4);
reg        snd_consumed;
always @(posedge clk_sys) begin
    if (reset) begin
        snd_wr_ptr <= 0; snd_rd_ptr <= 0; snd_count <= 0;
    end else begin
        if (sound_fallback_en) begin
            // DK94 scream fallback: force clear FIFO and play an SGB shout/cymbal ($16)
            snd_rd_ptr <= 0;
            snd_wr_ptr <= 1'b1;
            snd_count  <= 3'd1;
            snd_fifo[0]  <= {8'h00, 8'h00, 8'h00, 8'h41};
        end else begin
            if (sound_cmd_en && !snd_full) begin
                snd_fifo[snd_wr_ptr] <= {sound_score, sound_attr, sound_sfx_b, sound_sfx_a};
                snd_wr_ptr <= snd_wr_ptr + 1'b1;
            end
            
            if (snd_consumed && !snd_empty) begin
                snd_rd_ptr <= snd_rd_ptr + 1'b1;
            end
            
            if (sound_cmd_en && !snd_full && !(snd_consumed && !snd_empty))
                snd_count <= snd_count + 1'b1;
            else if (!(sound_cmd_en && !snd_full) && snd_consumed && !snd_empty)
                snd_count <= snd_count - 1'b1;
        end
    end
end
wire [31:0] cur_snd = snd_fifo[snd_rd_ptr];

// SPC700 I/O port state machine
//
// IPL ROM execute protocol (bypass: N-SPC already in RAM via MIF):
//   1. Poll port0 output for $AA, port1 output for $BB (SPC700 signals ready)
//   2. Write: port1=$00, port3=exec_hi, port2=exec_lo, port0=$CC
//      - port1=$00 tells IPL "no data to upload, execute immediately"
//      - port2/3 = destination address ($0400 = N-SPC entry)
//      - port0=$CC = handshake trigger
//   3. IPL reads address from ports 2/3, checks port1==$00 -> JMP [$0000]
//      (jumps to $0400, the N-SPC engine entry point)
//   4. N-SPC starts running; forward SOUND commands via ports
//
localparam [4:0]
    S_WAIT_AA      = 5'd0,
    S_WAIT_BB      = 5'd1,
    S_INIT_P1      = 5'd2,   // write $00 to port1 (execute flag for IPL)
    S_INIT_P3      = 5'd3,   // write exec_addr[15:8] to port3
    S_INIT_P2      = 5'd4,   // write exec_addr[7:0]  to port2
    S_INIT_CC      = 5'd5,   // write $CC to port0 -> IPL jumps to exec_addr
    S_WAIT_CC_ECHO = 5'd6,   // wait for IPL to echo $CC on its output port0
    S_IDLE         = 5'd7,
    // 5'd8-13: unused (SOU_TRN removed — N-SPC pre-loaded via MIF)
    S_SND_P1       = 5'd14,
    S_SND_P2       = 5'd15,
    S_SND_P3       = 5'd16,
    S_SND_P0       = 5'd17,
    S_STROBE_OFF   = 5'd18,
    S_POLL_WAIT    = 5'd19;

// Throttle: one port op per SPC_DIV cycles
// clk_sys=33.554432 MHz, SPC700 runs at 1.024 MHz (~33 clk cycles/SPC cycle).
// IPL ROM needs ~14 SPC700 cycles (~462 clk cycles) to process each byte.
// Gap between P0 write and next P1 write = 4*SPC_DIV clk cycles.
// SPC_DIV=256 => gap = 1024 clk = 30.5 us = ~31 SPC700 cycles (safe margin).
localparam SPC_DIV = 256;
reg [7:0] spc_tick_cnt;
wire      spc_tick = (spc_tick_cnt == 0);
always @(posedge clk_sys)
    if (reset) spc_tick_cnt <= 0;
    else       spc_tick_cnt <= (spc_tick_cnt == SPC_DIV-1) ? 8'd0 : spc_tick_cnt + 1'b1;

// Exec address: N-SPC entry point ($0400)
localparam [15:0] EXEC_ADDR = 16'h0400;

reg [4:0]  state, next_state;
reg [7:0]  ipl_ctr;
reg [1:0]  strobe_cnt;
reg [1:0]  r_pa;
reg [7:0]  r_do;
reg        r_pawr_n, r_pard_n;
assign spc_pa     = r_pa;
assign spc_do     = r_do;
assign spc_pawr_n = r_pawr_n;
assign spc_pard_n = r_pard_n;

always @(posedge clk_sys) begin
    if (reset || !sgb_en) begin
        state <= S_WAIT_AA; next_state <= S_IDLE;
        ipl_ctr <= 0;
        strobe_cnt <= 0;
        buf_consumed <= 0; snd_consumed <= 0;
        r_pa <= 0; r_do <= 0; r_pawr_n <= 1; r_pard_n <= 1;
    end else begin
        buf_consumed <= 0;
        snd_consumed <= 0;

        if (state == S_STROBE_OFF) begin
            r_pawr_n <= 1; r_pard_n <= 1;
            if (strobe_cnt != 0) strobe_cnt <= strobe_cnt - 1'b1;
            else                  state      <= next_state;
        end

        else if (state == S_POLL_WAIT) begin
            r_pard_n <= 1;
            if      (next_state == S_WAIT_AA)      state <= (spc_di == 8'hAA) ? S_WAIT_BB    : S_WAIT_AA;
            else if (next_state == S_WAIT_BB)      state <= (spc_di == 8'hBB) ? S_INIT_P1    : S_WAIT_AA;
            // IPL echoes $CC on its port0 output after latching address; once we see it,
            // the IPL has jumped to EXEC_ADDR and the N-SPC engine is running.
            else if (next_state == S_WAIT_CC_ECHO) state <= (spc_di == 8'hCC) ? S_IDLE        : S_WAIT_CC_ECHO;
            else                                   state <= next_state;
        end

        else if (spc_tick) begin
            case (state)
                // ── IPL handshake ──────────────────────────────────────────────────────
                // Poll SPC700 output ports for $AA (port0) then $BB (port1)
                S_WAIT_AA: begin r_pa<=2'd0; r_pard_n<=1'b0; next_state<=S_WAIT_AA; state<=S_POLL_WAIT; end
                S_WAIT_BB: begin r_pa<=2'd1; r_pard_n<=1'b0; next_state<=S_WAIT_BB; state<=S_POLL_WAIT; end

                // Write port1=$00 FIRST (tells IPL: no data, execute immediately)
                S_INIT_P1: begin r_pa<=2'd1; r_do<=8'h00;             r_pawr_n<=1'b0; strobe_cnt<=2'd2; next_state<=S_INIT_P3; state<=S_STROBE_OFF; end
                // Write exec address to ports 3,2
                S_INIT_P3: begin r_pa<=2'd3; r_do<=EXEC_ADDR[15:8];  r_pawr_n<=1'b0; strobe_cnt<=2'd2; next_state<=S_INIT_P2; state<=S_STROBE_OFF; end
                S_INIT_P2: begin r_pa<=2'd2; r_do<=EXEC_ADDR[7:0];   r_pawr_n<=1'b0; strobe_cnt<=2'd2; next_state<=S_INIT_CC; state<=S_STROBE_OFF; end
                // Write $CC to port0 -> IPL latches address, sees port1=$00, jumps to EXEC_ADDR
                S_INIT_CC: begin
                    r_pa<=2'd0; r_do<=8'hCC; r_pawr_n<=1'b0;
                    strobe_cnt<=2'd2; next_state<=S_WAIT_CC_ECHO; state<=S_STROBE_OFF;
                end

                // IPL echoes $CC on port0 output after latching the address
                // (before executing the JMP). Poll until we see it.
                S_WAIT_CC_ECHO: begin r_pa<=2'd0; r_pard_n<=1'b0; next_state<=S_WAIT_CC_ECHO; state<=S_POLL_WAIT; end

                // ── Idle: dispatch SOUND commands ─────────────────────────────────────
                S_IDLE: begin
                    if (buf_valid)       buf_consumed <= 1'b1; // discard SOU_TRN (MIF handles it)
                    else if (!snd_empty) state <= S_SND_P1;
                end

                // ── SOUND command forwarding (N-SPC port protocol) ────────────────────
                // N-SPC expects: port1=sfx_a, port2=sfx_b, port3=attr, port0=counter
                S_SND_P1: begin r_pa<=2'd1; r_do<=cur_snd[7:0];   r_pawr_n<=1'b0; strobe_cnt<=2'd2; next_state<=S_SND_P2; state<=S_STROBE_OFF; end
                S_SND_P2: begin r_pa<=2'd2; r_do<=cur_snd[15:8];  r_pawr_n<=1'b0; strobe_cnt<=2'd2; next_state<=S_SND_P3; state<=S_STROBE_OFF; end
                S_SND_P3: begin r_pa<=2'd3; r_do<=cur_snd[23:16]; r_pawr_n<=1'b0; strobe_cnt<=2'd2; next_state<=S_SND_P0; state<=S_STROBE_OFF; end
                S_SND_P0: begin
                    // port0 counter: use sound_score if non-zero, else increment ipl_ctr
                    ipl_ctr <= ipl_ctr + 8'd1;
                    r_pa    <= 2'd0;
                    r_do    <= (cur_snd[31:24] != 8'd0) ? cur_snd[31:24] : (ipl_ctr + 8'd1);
                    r_pawr_n    <= 1'b0;
                    strobe_cnt  <= 2'd2; next_state <= S_IDLE; state <= S_STROBE_OFF;
                    snd_consumed <= 1'b1;
                end

                default: state <= S_IDLE;
            endcase
        end // spc_tick
    end
end

endmodule
