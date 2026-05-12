// sgb_snes.sv
//
// Minimal "headless SNES" for SGB audio support in Gameboy_MiSTer.
//
// Instantiates the real SGB_MiSTer SNES components needed to run the SGB BIOS:
//   - SCPU (65C816)       – runs the SGB BIOS ROM
//   - SWRAM (32 KB)       – SNES Work RAM (enough for BIOS stack/vars)
//   - ICD2                – receives SGB packets / tile data from the GB core
//
// The SGB ROM (256 KB LoROM) lives in SDRAM at SGB_ROM_BASE (supplied by Gameboy.sv).
// When the SCPU reads from ROM, we stall it via ENABLE=0 and issue an SDRAM read
// through the exported rom_rd/rom_addr/rom_q/rom_ack interface.
//
// No PPU is instantiated.  The SPC700/DSP (SMP+DSP) remain in Gameboy.sv and
// are driven via the SMP CPU bus signals exported from this module.

`default_nettype none

module sgb_snes (
    // ------------------------------------------------------------------ clock
    input  wire        clk_sys,     // 33.554432 MHz
    input  wire        reset,       // active-high

    // ------------------------------------------------- GB LCD / joy → ICD2
    input  wire        lcd_clkena,
    input  wire  [1:0] lcd_data,    // 2-bpp GB pixel (from gb.v lcd_data_gb)
    input  wire        lcd_vsync,
    input  wire  [1:0] joy_p54,     // GB joypad select lines
    output wire  [3:0] joy_do,      // GB joypad data (from ICD2)
    output wire        gb_rst_n,    // ICD2-controlled GB reset (active-low)

    // --------------------------------------- SMP CPU port bus (to SMP in Gameboy.sv)
    output wire  [1:0] spc_pa,      // SMP port address  (INT_PA[1:0])
    output wire  [7:0] spc_cpu_di,  // CPU → SMP data    (CPU_DO on bus B writes)
    input  wire  [7:0] spc_cpu_do,  // SMP → CPU data    (SMP_CPU_DO on bus B reads)
    output wire        spc_pawr_n,  // bus B write strobe (PAWR_N)
    output wire        spc_pard_n,  // bus B read  strobe (PARD_N)
    output wire        spc_cs,      // = INT_PA[6]
    output wire        spc_cs_n,    // = INT_PA[7]
    output wire        sysclkf_ce,  // SNES system-clock falling-edge enable → SMP.SYSCLKF_CE
    output wire        sysclkr_ce,  // rising-edge (available for future use)

    // --------------------------------------- SDRAM ROM interface (to Gameboy.sv ch2)
    output wire        rom_rd,      // held high until SDRAM accepts (clk_sys domain)
    output wire [24:0] rom_addr,    // SDRAM byte address
    input  wire  [7:0] rom_q,       // returned byte (valid at rom_ack)
    input  wire        rom_busy,    // synchronised ch2_busy (clk_sys domain)
    input  wire        rom_ack      // one-cycle ack: falling edge of ch2_busy
);

// -----------------------------------------------------------------------
// SNES internal bus signals (from SCPU)
// -----------------------------------------------------------------------
wire [23:0] snes_ca;
wire        snes_cpurd_n, snes_cpuwr_n;
wire  [7:0] snes_pa;          // bus B address
wire        snes_pard_n, snes_pawr_n;
wire  [7:0] snes_do;          // CPU data output
wire  [7:0] snes_di;          // CPU data input (muxed below)
wire        snes_ramsel_n;    // WRAM select
wire        snes_romsel_n;    // ROM  select
wire        sysclk_int;       // SYSCLK (unused externally)

// -----------------------------------------------------------------------
// ICD2 signals
// -----------------------------------------------------------------------
wire  [7:0] icd2_do;
wire        icd2_oe;
wire        icd2_gb_clk_en;   // unused

// -----------------------------------------------------------------------
// WRAM signals  (32 KB single spram)
// -----------------------------------------------------------------------
wire [16:0] wram_addr;
wire  [7:0] wram_d;
wire  [7:0] wram_q;    // read data from physical spram
wire  [7:0] wram_do;   // SWRAM.DO output
wire        wram_we_n, wram_ce_n, wram_oe_n;

// -----------------------------------------------------------------------
// SDRAM ROM fetch state machine
// -----------------------------------------------------------------------
// LoROM byte address: {bank[2:0], offset[14:0]}
localparam SGB_ROM_BASE = 25'h1800000;  // 24 MB in SDRAM

wire [17:0] rom_byte_offset = {snes_ca[18:16], snes_ca[14:0]};
wire        snes_rom_access = ~snes_romsel_n & ~snes_cpurd_n;

reg  rom_req_active;   // request has been issued, waiting for SDRAM
reg  rom_data_valid;   // SDRAM returned data, SCPU may now latch it
reg  [7:0] rom_latched;
reg [17:0] rom_fetched_offset; // which rom_byte_offset the latched data belongs to
reg [15:0] rom_wait_ctr;

always @(posedge clk_sys) begin
    if (reset) begin
        rom_req_active    <= 0;
        rom_data_valid    <= 0;
        rom_latched       <= 8'hFF;
        rom_fetched_offset <= 18'h0;
        rom_wait_ctr      <= 16'd0;
    end else begin
        if (~snes_rom_access) begin
            // ROM access ended – clear for next access
            rom_req_active <= 0;
            rom_data_valid <= 0;
            rom_wait_ctr   <= 16'd0;
        end else if (rom_data_valid && (rom_byte_offset != rom_fetched_offset)) begin
            // SCPU advanced to a new address – stale data, restart the fetch
            rom_req_active <= 0;
            rom_data_valid <= 0;
            rom_wait_ctr   <= 16'd0;
        end else if (rom_ack) begin
            // SDRAM responded – latch data and release the request
            rom_latched        <= rom_q;
            rom_data_valid     <= 1;
            rom_req_active     <= 0;   // drop ch2_rd so SDRAM edge-detect resets
            rom_fetched_offset <= rom_byte_offset;
            rom_wait_ctr       <= 16'd0;
        end else if (rom_req_active & rom_busy) begin
            // SDRAM accepted the request (ch2_busy rose) – drop rom_rd
            // so SDRAM edge-detect won't re-fire if we stall a long time
            rom_req_active <= 0;
        end else if (~rom_req_active & ~rom_data_valid) begin
            // Start a new fetch – hold rom_rd high until SDRAM responds
            rom_req_active <= 1;
            rom_wait_ctr   <= 16'd0;
        end else if (~rom_data_valid) begin
            // Watchdog: if a fetch waits too long, drop/reissue request to recover.
            rom_wait_ctr <= rom_wait_ctr + 1'd1;
            if (&rom_wait_ctr) begin
                rom_req_active <= 0;
                rom_wait_ctr   <= 16'd0;
            end
        end
    end
end

// Hold rom_rd HIGH while request is active (until SDRAM responds).
// NOT a one-cycle pulse: the SDRAM controller uses edge-triggered detection
// (~old_rd & rd). If ch0 is busy when a one-shot fires the edge is missed.
// By holding rom_rd high, the SDRAM will catch the edge the next time it is idle.
assign rom_rd   = rom_req_active & ~rom_data_valid;
assign rom_addr = SGB_ROM_BASE + {7'd0, rom_byte_offset};

// Hold SCPU frozen while waiting for SDRAM data
wire scpu_enable = ~snes_rom_access | rom_data_valid;

// -----------------------------------------------------------------------
// SNES bus data mux  (mirrors SNES.vhd without PPU)
// -----------------------------------------------------------------------
wire busa_sel = (snes_ca[22] == 1'b0 && snes_ca[15:8] != 8'h21)
              || (snes_ca[23:16] >= 8'h40 && snes_ca[23:16] <= 8'h7D)
              || (snes_ca[23:16] >= 8'hC0);

wire busb_sel = (~snes_pa[7]) | (snes_pa[7:2] == 6'b100000);

wire [7:0] busa_do = icd2_oe        ? icd2_do        :
                     snes_rom_access ? rom_latched     :  // data from SDRAM
                                       8'hFF;

wire [7:0] busb_do = (snes_pa[7:6] == 2'b01)       ? spc_cpu_do :
                     (snes_pa[7:2] == 6'b100000)    ? wram_do    :
                                                       8'hFF;

assign snes_di = ~snes_ramsel_n ? wram_do  :
                 busa_sel       ? busa_do  :
                 busb_sel       ? busb_do  :
                                  8'hFF;

wire [7:0] wram_di_w = busa_sel      ? busa_do :
                       ~snes_pard_n  ? busb_do :
                                       snes_do;

// -----------------------------------------------------------------------
// SMP bus exports
// -----------------------------------------------------------------------
assign spc_pa     = snes_pa[1:0];
assign spc_cpu_di = snes_do;
assign spc_pawr_n = snes_pawr_n;
assign spc_pard_n = snes_pard_n;
assign spc_cs     = snes_pa[6];
assign spc_cs_n   = snes_pa[7];

// -----------------------------------------------------------------------
// Free-running ~60 Hz VBLANK for SCPU
// clk_sys = 33,554,432 Hz → period = 559,240 cycles, active-high for 2000 cycles.
// NMI fires on the rising edge (VBLANK 0→1) once per frame.
// Without this the SGB BIOS executes WAI after enabling NMI and stalls forever.
// -----------------------------------------------------------------------
localparam VBLANK_PERIOD = 20'd559240;  // ~33.554 MHz / 60 Hz
localparam VBLANK_PULSE  = 20'd2000;    // active-high pulse width (~60 µs)

reg [19:0] vblank_ctr = 20'd0;
always @(posedge clk_sys) begin
    if (reset)
        vblank_ctr <= 20'd0;
    else if (vblank_ctr == VBLANK_PERIOD - 1'd1)
        vblank_ctr <= 20'd0;
    else
        vblank_ctr <= vblank_ctr + 20'd1;
end
wire scpu_vblank = (vblank_ctr < VBLANK_PULSE);

// -----------------------------------------------------------------------
// SCPU  (65C816 + DMA/HDMA + joystick controller)
// -----------------------------------------------------------------------
SCPU scpu (
    .CLK          (clk_sys),
    .RST_N        (~reset),
    .ENABLE       (scpu_enable),

    // VBLANK drives NMI for the SGB BIOS frame handler
    .HBLANK       (1'b0),
    .VBLANK       (scpu_vblank),
    .IRQ_N        (1'b1),

    .CA           (snes_ca),
    .CPURD_N      (snes_cpurd_n),
    .CPUWR_N      (snes_cpuwr_n),
    .DI           (snes_di),
    .DO           (snes_do),
    .RAMSEL_N     (snes_ramsel_n),
    .ROMSEL_N     (snes_romsel_n),

    .PA           (snes_pa),
    .PARD_N       (snes_pard_n),
    .PAWR_N       (snes_pawr_n),

    .SYSCLK       (sysclk_int),
    .SYSCLKF_CE   (sysclkf_ce),
    .SYSCLKR_CE   (sysclkr_ce),
    .REFRESH      (),
    .JPIO67       (),

    .JOY1_DI      (2'b11),
    .JOY2_DI      (2'b11),
    .JOY_STRB     (),
    .JOY1_CLK     (),
    .JOY2_CLK     (),

    .TURBO        (1'b0),
    .DBG_CPU_EN   (1'b1)
);

// -----------------------------------------------------------------------
// SWRAM  (32 KB Work RAM – one spram, addr_width=15)
// Bit 16 of RAM_A selects upper/lower 64 KB bank in the real design;
// we ignore it and fold everything into 32 KB (adequate for BIOS stack/vars).
// -----------------------------------------------------------------------
SWRAM swram (
    .CLK        (clk_sys),
    .SYSCLK_CE  (sysclkf_ce),
    .RST_N      (~reset),
    .ENABLE     (1'b1),

    .CA         (snes_ca),
    .CPURD_N    (snes_cpurd_n),
    .CPUWR_N    (snes_cpuwr_n),
    .RAMSEL_N   (snes_ramsel_n),

    .PA         (snes_pa),
    .PARD_N     (snes_pard_n),
    .PAWR_N     (snes_pawr_n),

    .DI         (wram_di_w),
    .DO         (wram_do),

    .RAM_A      (wram_addr),
    .RAM_D      (wram_d),
    .RAM_Q      (wram_q),
    .RAM_WE_N   (wram_we_n),
    .RAM_CE_N   (wram_ce_n),
    .RAM_OE_N   (wram_oe_n)
);

// 32 KB WRAM (addr_width=15; bits [16:15] of wram_addr are ignored)
spram #(.addr_width(15), .data_width(8)) sgb_wram (
    .clock  (clk_sys),
    .address(wram_addr[14:0]),
    .data   (wram_d),
    .wren   (~wram_we_n & ~wram_ce_n),
    .q      (wram_q)
);

// -----------------------------------------------------------------------
// ICD2  (SGB packet / tile-data decoder)
// -----------------------------------------------------------------------
ICD2 icd2 (
    .clk          (clk_sys),
    .rst_n        (~reset),

    .ca           (snes_ca),
    .di           (snes_do),
    .icd_do       (icd2_do),
    .cpurd_n      (snes_cpurd_n),
    .cpuwr_n      (snes_cpuwr_n),
    .icd2_oe      (icd2_oe),

    .joy_p54      (joy_p54),
    .joy_do       (joy_do),

    .lcd_ce       (lcd_clkena),
    .lcd_data     (lcd_data),
    .lcd_vs       (lcd_vsync),

    .pal          (1'b0),
    .sgb_speed    (2'd0),

    .gb_rst_n     (gb_rst_n),
    .gb_clk_en    (icd2_gb_clk_en),

    .ss_gb_paused (1'b0)
);

endmodule
`default_nettype wire
