// =============================================================================
//  rom_loader.v
//  Boot-time loader: microSD (raw sectors) -> SDRAM Game Pak aperture.
//
//  Sequence:
//      init card -> read the descriptor sector at DESC_LBA -> check the "GBAR"
//      magic -> take rom_length_bytes -> stream ceil(len/512) blocks from
//      DESC_LBA+1, assembling byte pairs into halfwords and writing them to
//      0x8000000 upwards -> assert loader_done.
//
//  Descriptor sector layout, little-endian:
//      0x00 .. 0x03   magic "GBAR"
//      0x04 .. 0x07   rom_length_bytes
//      0x08 .. 0x0B   save_lba (phase 2; read and held, unused here)
//      0x0C .. 0x0F   rom_sum: 32-bit sum of the ROM halfwords as written to
//                     SDRAM (odd length: last halfword's high byte is 0xFF)
//
//  SPI mode does not check data CRCs, so a bit error on the card link would
//  otherwise corrupt the ROM silently. The loader sums every halfword it writes
//  and refuses to release the CPU (ERR_CHECKSUM) if the sum differs.
//
//  Byte order follows code/assembly_code/gba_to_mif.py exactly:
//  the first byte of a pair is the low half of the halfword. Getting this
//  backwards produces no error anywhere, so it is pinned by the testbench.
//
//  SDRAM host handshake: present addr/data/wr_en, hold them
//  stable, sample `sdram_busy` only from the following cycle, and advance the
//  address only once it is low. `sdram_wr_en` stays high between halfwords --
//  dropping it would make `busy` fall spuriously, since the wrapper computes
//  busy = access && ... . The address changing is what launches the next beat.
//
//  Save type: the ROM stream is scanned for the SDK library tag "FLASH1M_V"
//  (as flashcarts do). If found, `save_flash1m` rises and, after the checksum
//  passes, the loader zero-fills the 128 Ki-halfword FLASH1M tag region of Cart
//  RAM (see code/memory/cart_flash.v) so the emulated chip starts blank. Other
//  ROMs keep the plain SRAM Cart RAM and skip the fill.
//
//  RTC: the Seiko RTC library tag "SIIRTC_V" raises `rtc_present`, which
//  enables the Game Pak GPIO/RTC emulation (code/memory/cart_rtc.v).
//
//  Any failure stops with loader_error and a code, and never asserts
//  loader_done -- releasing the CPU into stale SDRAM must not be possible.
// =============================================================================

`timescale 1ns / 1ps

module rom_loader #(
    parameter [31:0] DESC_LBA   = 32'd2048,
    parameter [27:0] PAK_BASE   = 28'h8000000,
    parameter [27:0] CART_BASE  = 28'hE000000,     // FLASH1M tag region base
    parameter [17:0] FILL_HALFWORDS = 18'h20000,   // 128 KiB flash, 1 byte/halfword
    parameter [31:0] MAX_ROM    = 32'h02000000,   // 32 MiB, the GBA maximum
    parameter [15:0] DIV_INIT   = 16'd21,
    parameter [15:0] DIV_FAST   = 16'd0,
    parameter [15:0] PWRUP_CYCLES = 16'hFFFF
)(
    input  wire        clk,
    input  wire        rst_n,

    // Card pins
    output wire        sd_cs_n,
    output wire        sd_sclk,
    output wire        sd_mosi,
    input  wire        sd_miso,

    // SDRAM host port (muxed into sdram_controller_top by the parent)
    output reg  [27:0] sdram_addr,
    output reg  [31:0] sdram_wdata,
    output reg         sdram_wr_en,
    input  wire        sdram_busy,

    // Status
    output reg         loader_active,
    output reg         loader_done,
    output reg         loader_error,
    output reg  [3:0]  error_code,
    output reg  [31:0] rom_length,     // held valid after loader_done
    output wire [31:0] bytes_loaded,   // ROM bytes accepted so far, for progress display
    output wire [15:0] init_diag,      // {command index, last R1}; see sd_spi_ctrl
    output reg         save_flash1m,   // valid at loader_done
    output reg         save_flash512,
    output wire        save_none,
    output reg         rtc_present     // "SIIRTC_V" tag seen; valid at loader_done
);

// Error codes, surfaced on HEX/LEDR by the parent.
localparam [3:0] ERR_NONE    = 4'd0,
                 ERR_INIT    = 4'd1,   // card init failed
                 ERR_DESCRD  = 4'd2,   // descriptor sector unreadable
                 ERR_MAGIC   = 4'd3,   // magic word wrong
                 ERR_LENGTH  = 4'd4,   // zero or over MAX_ROM
                 ERR_ROMRD   = 4'd5,   // ROM read failed
                 ERR_OVERRUN = 4'd6,   // byte arrived while a write was in flight
                 ERR_CHECKSUM= 4'd7;   // ROM data differs from the descriptor's sum

wire        init_done, init_error, ccs;
wire        rd_busy, rd_done, rd_error;
wire        out_valid;
wire [7:0]  out_byte;
reg         rd_start;
reg  [31:0] rd_lba;
reg  [16:0] rd_blocks;

sd_spi_ctrl #(
    .DIV_INIT     (DIV_INIT),
    .DIV_FAST     (DIV_FAST),
    .PWRUP_CYCLES (PWRUP_CYCLES)
) ctrl (
    .clk(clk), .rst_n(rst_n),
    .cs_n(sd_cs_n), .sclk(sd_sclk), .mosi(sd_mosi), .miso(sd_miso),
    .init_done(init_done), .init_error(init_error), .ccs(ccs),
    .last_cmd_r1(init_diag),
    .rd_start(rd_start), .rd_lba(rd_lba), .rd_blocks(rd_blocks),
    .rd_busy(rd_busy), .rd_done(rd_done), .rd_error(rd_error),
    .out_valid(out_valid), .out_byte(out_byte)
);

localparam [3:0]
    L_INIT   = 4'd0,  L_DESCGO = 4'd1,  L_DESC  = 4'd2,  L_CHECK = 4'd3,
    L_ROMGO  = 4'd4,  L_ROM    = 4'd5,  L_FLUSH = 4'd6,
    L_DONE   = 4'd7,  L_ERROR  = 4'd8,  L_FILL  = 4'd9;

localparam [71:0] FLASH1M_TAG = "FLASH1M_V";

reg        save_sram;
assign save_none = !(save_sram || save_flash1m || save_flash512);
wire [17:0] fill_limit = save_flash1m ? FILL_HALFWORDS :
                        save_flash512 ? 18'h10000 : 18'h04000;

reg [3:0]  lstate;
reg [8:0]  descidx;
reg [31:0] desc_magic;
reg [31:0] desc_len;
reg [31:0] desc_sum;      // expected sum of ROM halfwords
reg [31:0] rom_sum;       // sum of halfwords written so far
reg [31:0] byte_cnt;      // bytes of ROM accepted so far
reg [27:0] wr_off;        // byte offset of the halfword being written
reg [7:0]  lo_byte;
reg        have_lo;
reg [71:0] scan;          // last eight ROM bytes, for the save-type tag
reg [17:0] fill_cnt;      // FLASH1M tag-region halfwords queued so far

// SDRAM write sub-sequence. `wr_state` 0 = idle, 1 = settle, 2 = wait busy low.
reg [1:0]  wr_state;
reg        wr_pending;
reg [31:0] wr_data_q;
reg [27:0] wr_addr_q;

wire stream_done = (byte_cnt >= desc_len);
assign bytes_loaded = byte_cnt;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        lstate        <= L_INIT;
        rd_start      <= 1'b0;
        rd_lba        <= 32'd0;
        rd_blocks     <= 17'd1;
        sdram_addr    <= 28'd0;
        sdram_wdata   <= 32'd0;
        sdram_wr_en   <= 1'b0;
        loader_active <= 1'b1;
        loader_done   <= 1'b0;
        loader_error  <= 1'b0;
        error_code    <= ERR_NONE;
        rom_length    <= 32'd0;
        descidx       <= 9'd0;
        desc_magic    <= 32'd0;
        desc_len      <= 32'd0;
        desc_sum      <= 32'd0;
        rom_sum       <= 32'd0;
        byte_cnt      <= 32'd0;
        wr_off        <= 28'd0;
        lo_byte       <= 8'd0;
        have_lo       <= 1'b0;
        wr_state      <= 2'd0;
        wr_pending    <= 1'b0;
        wr_data_q     <= 32'd0;
        wr_addr_q     <= 28'd0;
        scan          <= 72'd0;
        fill_cnt      <= 18'd0;
        save_flash1m  <= 1'b0;
        save_flash512 <= 1'b0;
        save_sram <= 1'b0;
        rtc_present   <= 1'b0;
    end else begin
        rd_start <= 1'b0;

        // ---------------------------------------------------- SDRAM writes
        // Runs alongside the byte stream. `wr_pending` is raised by the stream
        // states; an overrun (a second halfword before the first completed) is
        // reported rather than silently dropped.
        case (wr_state)
            2'd0: if (wr_pending) begin
                sdram_addr  <= wr_addr_q;
                sdram_wdata <= wr_data_q;
                sdram_wr_en <= 1'b1;      // stays high between beats
                wr_pending  <= 1'b0;
                wr_state    <= 2'd1;
            end
            2'd1: wr_state <= 2'd2;       // one cycle so busy reflects this beat
            2'd2: if (!sdram_busy) wr_state <= 2'd0;
            default: wr_state <= 2'd0;
        endcase

        // ---------------------------------------------------- main sequence
        case (lstate)
        L_INIT: begin
            if (init_error) begin
                error_code <= ERR_INIT;
                lstate     <= L_ERROR;
            end else if (init_done) begin
                lstate <= L_DESCGO;
            end
        end

        L_DESCGO: begin
            rd_lba    <= DESC_LBA;
            rd_blocks <= 17'd1;
            rd_start  <= 1'b1;
            descidx   <= 9'd0;
            lstate    <= L_DESC;
        end

        // Capture the first sixteen bytes; the rest of the sector is ignored.
        L_DESC: begin
            if (rd_error) begin
                error_code <= ERR_DESCRD;
                lstate     <= L_ERROR;
            end else begin
                if (out_valid) begin
                    case (descidx)
                        9'd0: desc_magic[31:24] <= out_byte;   // 'G'
                        9'd1: desc_magic[23:16] <= out_byte;   // 'B'
                        9'd2: desc_magic[15:8]  <= out_byte;   // 'A'
                        9'd3: desc_magic[7:0]   <= out_byte;   // 'R'
                        9'd4: desc_len[7:0]     <= out_byte;   // little-endian
                        9'd5: desc_len[15:8]    <= out_byte;
                        9'd6: desc_len[23:16]   <= out_byte;
                        9'd7: desc_len[31:24]   <= out_byte;
                        9'd12: desc_sum[7:0]    <= out_byte;   // little-endian
                        9'd13: desc_sum[15:8]   <= out_byte;
                        9'd14: desc_sum[23:16]  <= out_byte;
                        9'd15: desc_sum[31:24]  <= out_byte;
                        default: ;
                    endcase
                    descidx <= descidx + 9'd1;
                end
                if (rd_done) lstate <= L_CHECK;
            end
        end

        L_CHECK: begin
            if (desc_magic != 32'h47424152) begin        // "GBAR"
                error_code <= ERR_MAGIC;
                lstate     <= L_ERROR;
            end else if (desc_len == 32'd0 || desc_len > MAX_ROM) begin
                error_code <= ERR_LENGTH;
                lstate     <= L_ERROR;
            end else begin
                rom_length <= desc_len;
                lstate     <= L_ROMGO;
            end
        end

        L_ROMGO: begin
            rd_lba    <= DESC_LBA + 32'd1;
            // ceil(len / 512). L_CHECK capped len at MAX_ROM (32 MiB = 2^25), so
            // len[31:26] is zero and the count fits the 17-bit field exactly.
            rd_blocks <= desc_len[25:9] + {16'd0, |desc_len[8:0]};
            rd_start  <= 1'b1;
            byte_cnt  <= 32'd0;
            rom_sum   <= 32'd0;
            wr_off    <= 28'd0;
            have_lo   <= 1'b0;
            scan      <= 72'd0;
            save_flash1m <= 1'b0;
            save_flash512 <= 1'b0;
            save_sram <= 1'b0;
            rtc_present <= 1'b0;
            lstate    <= L_ROM;
        end

        // Assemble halfwords. Bytes past rom_length are the tail of the final
        // sector and are discarded.
        L_ROM: begin
            if (rd_error) begin
                error_code <= ERR_ROMRD;
                lstate     <= L_ERROR;
            end else begin
                if (out_valid && !stream_done) begin
                    byte_cnt <= byte_cnt + 32'd1;
                    scan     <= {scan[63:0], out_byte};
                    if ({scan[63:0], out_byte} == FLASH1M_TAG)
                        save_flash1m <= 1'b1;
                    if ({scan, out_byte} == "FLASH512_V" ||
                        {scan[47:0], out_byte} == "FLASH_V")
                        save_flash512 <= 1'b1;
                    if ({scan[39:0], out_byte} == "SRAM_V" ||
                        {scan[55:0], out_byte} == "SRAM_F_V")
                        save_sram <= 1'b1;
                    if ({scan[55:0], out_byte} == "SIIRTC_V")
                        rtc_present <= 1'b1;
                    if (!have_lo) begin
                        lo_byte <= out_byte;
                        have_lo <= 1'b1;
                    end else begin
                        have_lo <= 1'b0;
                        if (wr_pending) begin
                            error_code <= ERR_OVERRUN;
                            lstate     <= L_ERROR;
                        end else begin
                            wr_data_q  <= {16'd0, out_byte, lo_byte};
                            rom_sum    <= rom_sum + {16'd0, out_byte, lo_byte};
                            wr_addr_q  <= PAK_BASE + wr_off;
                            wr_pending <= 1'b1;
                            wr_off     <= wr_off + 28'd2;
                        end
                    end
                end
                // The card always delivers whole sectors, so rd_done is the
                // signal that the stream is over.
                if (rd_done) lstate <= L_FLUSH;
            end
        end

        // An odd rom_length leaves one byte unpaired: pad the high half with
        // 0xFF, matching gba_to_mif.py.
        L_FLUSH: begin
            if (have_lo) begin
                if (!wr_pending) begin
                    wr_data_q  <= {16'd0, 8'hFF, lo_byte};
                    rom_sum    <= rom_sum + {16'd0, 8'hFF, lo_byte};
                    wr_addr_q  <= PAK_BASE + wr_off;
                    wr_pending <= 1'b1;
                    wr_off     <= wr_off + 28'd2;
                    have_lo    <= 1'b0;
                end
            end else if (!wr_pending && wr_state == 2'd0) begin
                sdram_wr_en   <= 1'b0;
                if (rom_sum != desc_sum) begin
                    error_code <= ERR_CHECKSUM;
                    lstate     <= L_ERROR;
                end else if (!save_none) begin
                    fill_cnt <= 18'd0;
                    lstate   <= L_FILL;
                end else begin
                    loader_active <= 1'b0;
                    loader_done   <= 1'b1;
                    lstate        <= L_DONE;
                end
            end
        end

        // FLASH1M: zero every tag halfword (tag 0 never matches a generation
        // counter, so the whole chip reads erased). Same write sub-sequence as
        // the ROM, into the Cart RAM aperture's 17-bit halfword index.
        L_FILL: begin
            if (!wr_pending) begin
                if (fill_cnt == fill_limit) begin
                    if (wr_state == 2'd0) begin
                        sdram_wr_en   <= 1'b0;
                        loader_active <= 1'b0;
                        loader_done   <= 1'b1;
                        lstate        <= L_DONE;
                    end
                end else begin
                    wr_addr_q  <= CART_BASE + {9'd0, fill_cnt, 1'b0};
                    wr_data_q  <= (save_flash1m || save_flash512) ? 32'd0 : 32'h0000FFFF;
                    wr_pending <= 1'b1;
                    fill_cnt   <= fill_cnt + 18'd1;
                end
            end
        end

        L_DONE: ;

        L_ERROR: begin
            sdram_wr_en   <= 1'b0;
            loader_active <= 1'b0;   // release the bus; the CPU stays in reset
            loader_error  <= 1'b1;
        end

        default: lstate <= L_ERROR;
        endcase
    end
end

endmodule
