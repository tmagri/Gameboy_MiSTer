// sfx_bank_dl.v -- SGB SFX bank download into SDRAM channel 2 (bank 2'b10)
// ---------------------------------------------------------------------------
// Receives the SGB SFX bank file (SGB_SFX/bank/sgb_sfx_bank.bin) from hps_io
// (OSD entry "Load SGB SFX bank", filetype 8, WIDE=16-bit words) and writes
// it byte-wise into the SDRAM region the playback engine (sgb_sfx_play.v)
// streams from.
//
// Handshake notes (verified against sys/hps_io.sv and rtl/sdram.sv):
//   * ioctl_wait is an HPS-side pacing hint: words are sent exactly once and
//     never re-sent, so we latch {addr,dout} on the ioctl_wr cycle, raise
//     dl_wait the next cycle and release it once the word is stored (same
//     idiom as cart.v's download path).
//   * sdram.sv edge-detects ch2_wr only in its IDLE state, so a request must
//     be HELD until the controller's busy rises (= accepted); pulsing would
//     silently drop the write whenever ch0/ch1 are being serviced. Between
//     the two byte writes of one word we also wait for busy to fall again
//     (busy stays high for the whole first access).
//
// bank_ready lifecycle: cleared when a download starts; set when the download
// ends ONLY if the file was exactly SGB_SFX_BANK_BYTES bytes (a truncated or
// oversized file must not leave a half-overwritten bank marked playable).
// Words beyond the bank size are recorded but not written.

`include "sgb_sfx_bank.vh"   // SGB_SFX_BANK_BYTES

module sfx_bank_dl (
    input             clk_sys,
    input             reset,

    // hps_io download interface
    input             download,      // ioctl_download && (filetype == 8)
    input             ioctl_wr,
    input      [24:0] ioctl_addr,
    input      [15:0] ioctl_dout,
    output reg        dl_wait,       // goes into hps_io .ioctl_wait OR
    output reg        bank_ready,

    // SDRAM ch2 byte-write port (clk_sys side of rtl/sdram.sv)
    output reg [24:0] ram_addr,
    output reg        ram_wr,
    output reg [7:0]  ram_din,
    input             ram_busy
);

localparam [24:0] BANK_BYTES = `SGB_SFX_BANK_BYTES;
localparam [24:0] SFX_BASE   = 25'h1000000;   // SDRAM bank 2'b10, offset 0

// --- states ------------------------------------------------------------------
localparam DL_IDLE  = 3'd0;
localparam DL_W0ARM = 3'd1;   // wait for the channel to be idle
localparam DL_W0REQ = 3'd2;   // hold ch2_wr (low byte) until accepted
localparam DL_W1ARM = 3'd3;   // wait for the first access to finish
localparam DL_W1REQ = 3'd4;   // hold ch2_wr (high byte) until accepted
localparam DL_DONE  = 3'd5;   // release dl_wait

reg [2:0] state;

reg [24:0] lat_addr;
reg [15:0] lat_data;
reg        word_seen;         // any word arrived this download
reg [24:0] last_addr;         // word address of the last word seen
reg        dl_old;

// busy synchronizer (clk_ram -> clk_sys)
reg [1:0] busy_sync;
always @(posedge clk_sys) busy_sync <= {busy_sync[0], ram_busy};

wire dl_start = download & ~dl_old;
wire dl_end   = ~download & dl_old;
wire wr_word  = download & ioctl_wr;

always @(posedge clk_sys) begin
    dl_old <= download;

    if (reset) begin
        state      <= DL_IDLE;
        dl_wait    <= 1'b0;
        bank_ready <= 1'b0;
        ram_wr     <= 1'b0;
        word_seen  <= 1'b0;
        last_addr  <= 25'd0;
        lat_addr   <= 25'd0;
        lat_data   <= 16'd0;
    end else begin
        if (dl_start) begin
            bank_ready <= 1'b0;   // a new load invalidates the previous bank
            word_seen  <= 1'b0;
            last_addr  <= 25'd0;
        end

        if (dl_end)
            bank_ready <= word_seen && (last_addr == BANK_BYTES - 25'd2);

        case (state)
        DL_IDLE: begin
            if (wr_word) begin
                lat_addr  <= ioctl_addr;
                lat_data  <= ioctl_dout;
                word_seen <= 1'b1;
                last_addr <= ioctl_addr;
                // only in-bank, word-aligned words hit the SDRAM
                if (!ioctl_addr[0] && (ioctl_addr + 25'd1 < BANK_BYTES)) begin
                    dl_wait <= 1'b1;
                    state   <= DL_W0ARM;
                end
            end
        end

        // low byte: wait for idle, then hold wr until accepted
        DL_W0ARM: begin
            ram_wr <= 1'b0;
            if (!busy_sync[1]) begin
                ram_addr <= SFX_BASE + {2'b00, lat_addr[22:0]};
                ram_din  <= lat_data[7:0];
                state    <= DL_W0REQ;
            end
        end
        DL_W0REQ: begin
            ram_wr <= 1'b1;
            if (busy_sync[1]) state <= DL_W1ARM;
        end

        // high byte: wait for the first access to finish, then hold wr
        DL_W1ARM: begin
            ram_wr <= 1'b0;
            if (!busy_sync[1]) begin
                ram_addr <= SFX_BASE + {2'b00, lat_addr[22:0]} + 25'd1;
                ram_din  <= lat_data[15:8];
                state    <= DL_W1REQ;
            end
        end
        DL_W1REQ: begin
            ram_wr <= 1'b1;
            if (busy_sync[1]) state <= DL_DONE;
        end

        DL_DONE: begin
            ram_wr  <= 1'b0;
            dl_wait <= 1'b0;
            state   <= DL_IDLE;
        end

        default: state <= DL_IDLE;
        endcase
    end
end

endmodule
