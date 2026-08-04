// ============================================================================
// sgb_sound.sv -- SPC700 / S-DSP (LLE) SGB audio controller
// ============================================================================
//
// Drives a real SPC700 (SMP.vhd) + S-DSP (DSP.vhd) + 64 KB APU RAM to produce
// cycle-accurate Super Game Boy audio, WITHOUT the full SNES (no 65C816, no
// PPU, no ICD2, no SGB BIOS ROM).  It replaces only the SGB-BIOS<->APU glue.
//
//   GB game --SGB packet--> sgb.v --SOUND bytes / SOU_TRN stream--> sgb_sound
//                                                                        |
//                                            boot / SOU_TRN / SOUND  FSM |
//                                                                        v
//                                                    SMP.vhd (SPC700 CPU)
//                                                    DSP.vhd (S-DSP, BRR)
//                                                            |
//                                                    APU RAM 64 KB (dual port)
//                                                            |
//                                              AUDIO_L / AUDIO_R -> mix
//
// The DSP is the timing master: it generates SMP_CE / SMP_EN_R / SMP_EN_F from
// clk_sys (33.554432 MHz) using the adapted DSP_PKG constants (MCLK=33554432,
// ACLK=4096000 -> SPC700 = 1.024 MHz, sample rate = 32 kHz).  A port write into
// the SMP is latched when (PAWR_N=0 & CS=1 & CS_N=0 & SYSCLKF_CE=1); SYSCLKF_CE
// is SMP_EN_F, which pulses once per SPC700 cycle (~ every 33 clk_sys), so each
// write strobe is held ~48 cycles to guarantee it spans an EN_F pulse.
//
// Three jobs
// ----------
// 1) BOOT: after reset the SPC700 runs its internal IPL ROM and signals ready
//    ($AA on port0 out, $BB on port1 out).  APU RAM is preloaded with the N-SPC
//    engine (sgb_apu.mif), so we only do the IPL "execute" handshake:
//    port1=0, exec addr -> ports 2:3, $CC -> port0, wait for the $CC echo.
//
// 2) SOU_TRN ($09): the word stream captured by sgb.v is buffered, then written
//    DIRECTLY into APU RAM via port-B of the dual-port RAM while the SPC700/DSP
//    are held in reset, after which the SPC700 is rebooted through the IPL to
//    the transfer's exec address.  (Direct RAM write avoids the timing-critical
//    IPL byte-by-byte transfer protocol.)
//
// 3) SOUND ($08): forward sfx_a/sfx_b/attr/score to the running engine through
//    the four APU ports (N-SPC command interface).
//
// SOU_TRN payload layout (Pan Docs): a run of blocks,
//    [0]=size.lo [1]=size.hi [2]=addr.lo [3]=addr.hi [4..4+size-1]=data
//    size==0 -> exec block, addr = SPC700 jump target.
// ============================================================================

`default_nettype none

module sgb_sound #(
    parameter [15:0] DEFAULT_EXEC = 16'h0400   // N-SPC engine entry
) (
    input             clk_sys,       // 33.554432 MHz
    input             reset,
    input             sgb_en,        // SPC700 path selected & SGB active

    // ---- SOUND ($08) command from sgb.v ----
    input             sound_cmd_en,
    input      [7:0]  sound_sfx_a,   // packet byte1 (X)
    input      [7:0]  sound_sfx_b,   // packet byte2
    input      [7:0]  sound_attr,    // packet byte3
    input      [7:0]  sound_score,   // packet byte4 (Z)

    // ---- SOU_TRN ($09) word stream from sgb.v ----
    input             sou_trn_wr,    // one 16-bit word valid
    input      [15:0] sou_trn_data,  // {byte_odd[15:8], byte_even[7:0]}
    input             sou_trn_done,  // whole transfer captured

    // ---- SPC700 port bus (to SMP.vhd) ----
    output     [1:0]  spc_pa,
    output     [7:0]  spc_do,
    input      [7:0]  spc_di,        // SMP CPU_DO (combinational on PA)
    output            spc_pawr_n,
    output            spc_pard_n,
    output            spc_cs,
    output            spc_cs_n,

    // ---- SPC700/DSP control ----
    output reg        spc_reset_n,   // active-low; held low during SOU_TRN
    output            sou_busy,      // high while SOU_TRN upload in progress

    // ---- APU RAM port-B (direct SOU_TRN writes) ----
    output reg        sou_ram_wr,
    output reg [15:0] sou_ram_addr,
    output reg [7:0]  sou_ram_data,

    // ---- status ----
    output            spc_ready      // engine booted at least once
);

// ---------------------------------------------------------------------------
// Timing constants
// ---------------------------------------------------------------------------
localparam [ 9:0] HOLD_WR   = 10'd48;     // PAWR_N low hold (spans an EN_F)
localparam [ 9:0] GAP_CYC   = 10'd64;     // settle gap between port ops
localparam [15:0] RST_PULSE = 16'd2000;   // SPC700 reset pulse (SOU_TRN)
localparam [15:0] BOOT_DLY  = 16'd6000;   // wait after reset release
localparam [15:0] ECHO_TO   = 16'd60000;  // poll timeout (~1.8 ms)

// ---------------------------------------------------------------------------
// Main FSM states
// ---------------------------------------------------------------------------
localparam [4:0]
    S_RESET     = 5'd0,   // hold SPC700 in reset (power-up)
    S_BOOT_DLY  = 5'd1,   // wait for SPC700 to boot its IPL ROM
    S_POLL_AA   = 5'd2,   // read port0, expect $AA
    S_POLL_BB   = 5'd3,   // read port1, expect $BB
    S_WR_P1     = 5'd4,   // port1 = 0 (execute, no data)
    S_WR_P3     = 5'd5,   // port3 = exec[15:8]
    S_WR_P2     = 5'd6,   // port2 = exec[7:0]
    S_WR_CC     = 5'd7,   // port0 = $CC trigger
    S_POLL_CC   = 5'd8,   // read port0, expect $CC echo
    S_IDLE      = 5'd9,
    S_SND_P0    = 5'd10,  // port0 = score
    S_SND_P1    = 5'd11,  // port1 = sfx_a
    S_SND_P2    = 5'd12,  // port2 = sfx_b
    S_SND_P3    = 5'd13,  // port3 = attr
    S_SND_ECHO  = 5'd14,  // best-effort ack wait
    S_HOLD      = 5'd15,  // hold write strobe for HOLD_WR
    S_GAP       = 5'd16,  // settle gap between port writes
    S_SOU_RST   = 5'd17,  // SOU_TRN: hold reset, let upload FSM run
    S_SOU_WAIT  = 5'd18,  // SOU_TRN: wait for upload FSM done
    S_SOU_BOOT  = 5'd19;  // SOU_TRN: reboot SPC700 to exec addr

// ---------------------------------------------------------------------------
// Shared signals
// ---------------------------------------------------------------------------
reg  [4:0]  state, ret_state;
reg  [15:0] timer;
reg         ready;
reg  [15:0] exec_addr;

reg         up_run, up_done;
reg         sou_pending_q;

wire        start_upload = sou_pending_q && (state == S_IDLE) && !up_run;

assign sou_busy  = (state == S_SOU_RST) || (state == S_SOU_WAIT) ||
                   (state == S_SOU_BOOT);
assign spc_ready = ready;

// ===========================================================================
// SOU_TRN capture buffer : 2048 x 16-bit (4 KB).  Written by the sgb.v word
// stream, read back by the upload FSM.
// ===========================================================================
// A full SOU_TRN capture is 256 tiles x 8 rows = 2048 words (4 KB), so the
// write counter needs 12 bits (it reaches 2048); the RAM itself is 2048 words.
reg  [11:0] cap_waddr;
reg  [11:0] cap_total_words;       // cap_waddr latched at sou_trn_done
wire [15:0] cap_rd_word;
reg  [10:0] up_raddr;

dpram_dif #(.addr_width_a(11), .data_width_a(16),
            .addr_width_b(11), .data_width_b(16)) sou_cap (
    .clock    (clk_sys),
    .address_a(cap_waddr[10:0]), .data_a(sou_trn_data),
    .wren_a   (sou_trn_wr), .q_a(), .enable_a(1'b1), .cs_a(1'b1),
    .address_b(up_raddr),   .data_b(16'd0), .wren_b(1'b0),
    .q_b      (cap_rd_word), .enable_b(1'b1), .cs_b(1'b1)
);

always @(posedge clk_sys) begin
    if (reset || !sgb_en) begin
        cap_waddr       <= 0;
        cap_total_words <= 0;
    end else begin
        // Re-arm the write pointer when an upload begins so the next SOU_TRN
        // capture starts at address 0 (captures and uploads never overlap).
        if (start_upload)      cap_waddr       <= 0;
        else if (sou_trn_wr)   cap_waddr       <= cap_waddr + 12'd1;
        if (sou_trn_done)      cap_total_words <= cap_waddr;
    end
end

// ===========================================================================
// SOUND command latch (depth-2 FIFO so back-to-back packets are not lost)
// ===========================================================================
reg [31:0] snd_fifo [0:1];   // {score, attr, sfx_b, sfx_a}
reg        snd_wptr, snd_rptr;
reg  [1:0] snd_cnt;
wire       snd_empty = (snd_cnt == 2'd0);
wire       snd_full  = (snd_cnt == 2'd2);
reg        snd_pop;

always @(posedge clk_sys) begin
    if (reset || !sgb_en) begin
        snd_wptr <= 0; snd_rptr <= 0; snd_cnt <= 0;
    end else begin
        if (sound_cmd_en && !snd_full) begin
            snd_fifo[snd_wptr] <= {sound_score, sound_attr, sound_sfx_b, sound_sfx_a};
            snd_wptr <= ~snd_wptr;
            snd_cnt  <= snd_cnt + 1'b1;
        end
        if (snd_pop && !snd_empty) begin
            snd_rptr <= ~snd_rptr;
            snd_cnt  <= snd_cnt - 1'b1;
        end
    end
end
wire [31:0] snd_cur = snd_fifo[snd_rptr];

// ===========================================================================
// SOU_TRN upload FSM
//   Runs while the SPC700 is held in reset.  Streams the capture buffer,
//   parses {size,addr,data} blocks, writes data bytes to APU RAM port-B and
//   records the exec address.  Raises up_done once the buffer is consumed.
// ===========================================================================
reg  [1:0]  up_sub;
reg  [15:0] up_word;
reg  [15:0] up_size;           // bytes remaining in current data block
reg  [15:0] up_addr;           // APU RAM destination pointer
reg         up_in_data;
reg  [1:0]  up_hdr_cnt;
reg  [15:0] up_hdr_size;
reg  [7:0]  up_hdr_addr_lo;
reg  [15:0] up_exec;           // resolved exec address
reg  [11:0] up_word_cnt;
reg         up_stop;           // ignore bytes after an exec block (end of xfer)

localparam [1:0] UP_FETCH = 2'd0, UP_WAIT = 2'd1, UP_LO = 2'd2, UP_HI = 2'd3;

// process a single SOU_TRN byte (header parse or APU-RAM data write)
task up_byte;
    input [7:0] b;
    begin
        if (up_stop) begin
            // beyond the final exec block: ignore (VRAM padding)
        end else if (up_in_data) begin
            sou_ram_wr   <= 1'b1;
            sou_ram_addr <= up_addr;
            sou_ram_data <= b;
            up_addr      <= up_addr + 16'd1;
            up_size      <= up_size - 16'd1;
            if (up_size == 16'd1) up_in_data <= 1'b0;
        end else begin
            case (up_hdr_cnt)
            2'd0: begin up_hdr_size[7:0]  <= b; up_hdr_cnt <= 2'd1; end
            2'd1: begin up_hdr_size[15:8] <= b; up_hdr_cnt <= 2'd2; end
            2'd2: begin up_hdr_addr_lo    <= b; up_hdr_cnt <= 2'd3; end
            2'd3: begin
                up_hdr_cnt <= 2'd0;
                if (up_hdr_size == 16'd0) begin
                    up_exec    <= {b, up_hdr_addr_lo};   // jump target
                    up_in_data <= 1'b0;
                    up_stop    <= 1'b1;                  // exec = last block
                end else begin
                    up_addr    <= {b, up_hdr_addr_lo};
                    up_size    <= up_hdr_size;
                    up_in_data <= 1'b1;
                end
            end
            endcase
        end
    end
endtask

always @(posedge clk_sys) begin
    if (reset || !sgb_en) begin
        up_run <= 0; up_done <= 0; up_sub <= UP_FETCH;
        up_word <= 0; up_size <= 0; up_addr <= 0; up_in_data <= 0;
        up_hdr_cnt <= 0; up_hdr_size <= 0; up_hdr_addr_lo <= 0;
        up_exec <= DEFAULT_EXEC; up_word_cnt <= 0; up_stop <= 0;
        sou_ram_wr <= 0; sou_ram_addr <= 0; sou_ram_data <= 0; up_raddr <= 0;
    end else begin
        sou_ram_wr <= 0;

        if (!up_run) begin
            up_done <= 0;
            if (start_upload) begin
                up_run <= 1; up_done <= 0; up_sub <= UP_FETCH;
                up_in_data <= 0; up_hdr_cnt <= 0;
                up_size <= 0; up_addr <= 0; up_word_cnt <= 0;
                up_exec <= DEFAULT_EXEC; up_stop <= 0;
                up_raddr <= 0;
            end
        end else begin
            case (up_sub)
            UP_FETCH: begin
                if (up_word_cnt >= cap_total_words) begin
                    up_run <= 0; up_done <= 1;        // all consumed
                end else begin
                    up_raddr <= up_word_cnt[10:0];
                    up_sub   <= UP_WAIT;
                end
            end
            UP_WAIT: begin
                up_word     <= cap_rd_word;           // RAM output now valid
                up_word_cnt <= up_word_cnt + 12'd1;
                up_sub      <= UP_LO;
            end
            UP_LO: begin up_byte(up_word[7:0]);  up_sub <= UP_HI; end
            UP_HI: begin up_byte(up_word[15:8]); up_sub <= UP_FETCH; end
            endcase
        end
    end
end

// sou_trn_done -> upload request latch (cleared when the upload starts)
always @(posedge clk_sys) begin
    if (reset || !sgb_en) sou_pending_q <= 0;
    else begin
        if (sou_trn_done) sou_pending_q <= 1'b1;
        if (start_upload) sou_pending_q <= 0;
    end
end

// ===========================================================================
// Main control FSM : reset sequencing, IPL boot handshake, SOUND forwarding
// ===========================================================================
reg [1:0]  r_pa;
reg [7:0]  r_do;
reg        r_pawr_n, r_pard_n;

assign spc_pa     = r_pa;
assign spc_do     = r_do;
assign spc_pawr_n = r_pawr_n;
assign spc_pard_n = r_pard_n;
// SMP latches a port write only when CS=1 & CS_N=0.
assign spc_cs     = 1'b1;
assign spc_cs_n   = 1'b0;

always @(posedge clk_sys) begin
    if (reset || !sgb_en) begin
        state       <= S_RESET;
        ret_state   <= S_IDLE;
        timer       <= 16'd200;
        ready       <= 0;
        exec_addr   <= DEFAULT_EXEC;
        snd_pop     <= 0;
        spc_reset_n <= 0;                 // hold in reset initially
        r_pa <= 0; r_do <= 0; r_pawr_n <= 1; r_pard_n <= 1;
    end else begin
        snd_pop <= 0;
        if (timer != 0) timer <= timer - 16'd1;

        case (state)
        // ---- power-up reset --------------------------------------------
        S_RESET: begin
            spc_reset_n <= 0;
            ready       <= 0;
            r_pawr_n    <= 1; r_pard_n <= 1;
            if (timer == 0) begin
                spc_reset_n <= 1;              // release; IPL ROM boots
                timer       <= BOOT_DLY;
                state       <= S_BOOT_DLY;
            end
        end

        S_BOOT_DLY: begin
            spc_reset_n <= 1;
            if (timer == 0) begin
                timer <= ECHO_TO;
                state <= S_POLL_AA;
            end
        end

        // ---- IPL "execute" handshake -----------------------------------
        S_POLL_AA: begin
            r_pa <= 2'd0; r_pard_n <= 0;
            if (spc_di == 8'hAA) begin
                r_pa <= 2'd1; state <= S_POLL_BB;
            end else if (timer == 0) begin
                r_pard_n <= 1; state <= S_RESET; timer <= 16'd200;
            end
        end

        S_POLL_BB: begin
            r_pa <= 2'd1; r_pard_n <= 0;
            if (spc_di == 8'hBB) begin
                r_pard_n <= 1;
                r_pa <= 2'd1; r_do <= 8'h00; r_pawr_n <= 0;   // port1 = 0
                timer <= HOLD_WR; state <= S_HOLD; ret_state <= S_WR_P3;
            end else if (timer == 0) begin
                r_pard_n <= 1; state <= S_RESET; timer <= 16'd200;
            end
        end

        S_WR_P3: begin
            r_pa <= 2'd3; r_do <= exec_addr[15:8]; r_pawr_n <= 0;
            timer <= HOLD_WR; state <= S_HOLD; ret_state <= S_WR_P2;
        end
        S_WR_P2: begin
            r_pa <= 2'd2; r_do <= exec_addr[7:0]; r_pawr_n <= 0;
            timer <= HOLD_WR; state <= S_HOLD; ret_state <= S_WR_CC;
        end
        S_WR_CC: begin
            r_pa <= 2'd0; r_do <= 8'hCC; r_pawr_n <= 0;
            timer <= HOLD_WR; state <= S_HOLD; ret_state <= S_POLL_CC;
        end

        S_POLL_CC: begin
            r_pa <= 2'd0; r_pard_n <= 0;
            if (spc_di == 8'hCC) begin
                r_pard_n <= 1; ready <= 1; state <= S_IDLE;
            end else if (timer == 0) begin
                r_pard_n <= 1; ready <= 1; state <= S_IDLE;   // assume running
            end
        end

        // ---- idle: prefer SOU_TRN, then SOUND --------------------------
        S_IDLE: begin
            if (start_upload) begin
                spc_reset_n <= 0;             // hold SPC700 for RAM write
                timer       <= RST_PULSE;
                state       <= S_SOU_RST;
            end else if (!snd_empty && ready) begin
                // BIOS order: P0(score), P1(sfx_a), P2(sfx_b), P3(attr)
                r_pa <= 2'd0; r_do <= snd_cur[31:24]; r_pawr_n <= 0;
                timer <= HOLD_WR; state <= S_HOLD; ret_state <= S_SND_P1;
            end
        end

        S_SND_P1: begin
            r_pa <= 2'd1; r_do <= snd_cur[7:0]; r_pawr_n <= 0;    // sfx_a
            timer <= HOLD_WR; state <= S_HOLD; ret_state <= S_SND_P2;
        end
        S_SND_P2: begin
            r_pa <= 2'd2; r_do <= snd_cur[15:8]; r_pawr_n <= 0;   // sfx_b
            timer <= HOLD_WR; state <= S_HOLD; ret_state <= S_SND_P3;
        end
        S_SND_P3: begin
            r_pa <= 2'd3; r_do <= snd_cur[23:16]; r_pawr_n <= 0;  // attr
            timer <= HOLD_WR; state <= S_HOLD; ret_state <= S_SND_ECHO;
        end

        // best-effort wait for the engine to acknowledge on the ports
        S_SND_ECHO: begin
            r_pa <= 2'd0; r_pard_n <= 0;
            snd_pop <= 1;
            if (timer == 0) begin
                r_pard_n <= 1;
                timer    <= GAP_CYC;
                state    <= S_GAP; ret_state <= S_IDLE;
            end
        end

        // ---- hold write strobe, then settle gap ------------------------
        S_HOLD: begin
            // r_pawr_n, r_pa, r_do held from the write state
            if (timer == 0) begin
                r_pawr_n <= 1;
                timer    <= GAP_CYC;
                state    <= S_GAP;
            end
        end
        S_GAP: begin
            r_pawr_n <= 1; r_pard_n <= 1;
            if (timer == 0) state <= ret_state;
        end

        // ---- SOU_TRN ----------------------------------------------------
        S_SOU_RST: begin
            spc_reset_n <= 0;
            if (timer == 0) state <= S_SOU_WAIT;
        end
        S_SOU_WAIT: begin
            spc_reset_n <= 0;
            if (up_done) begin
                exec_addr <= up_exec;        // final jump target
                timer     <= BOOT_DLY;
                state     <= S_SOU_BOOT;
            end
        end
        S_SOU_BOOT: begin
            spc_reset_n <= 1;                // release; IPL boots again
            if (timer == 0) begin
                timer <= ECHO_TO;
                state <= S_POLL_AA;
            end
        end

        default: state <= S_IDLE;
        endcase
    end
end

endmodule

`default_nettype wire
