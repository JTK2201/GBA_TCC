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
//      0x08 .. 0x0B   save_lba: first sector of the save region (below)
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
//  Saves on the card. The save region at save_lba holds two slots, A at
//  save_lba and B at save_lba + 257. Each is a header sector followed by the
//  raw .sav image (32/64/128 KiB = 64/128/256 sectors). Header, little-endian:
//      0x00 "GBSV" | 0x04 type (1 SRAM, 2 FLASH512, 3 FLASH1M) | 0x08 size
//      0x0C seq | 0x10 data_sum (32-bit sum of LE halfwords) | 0x14 rom_sum
//  The writer (save_writer.v) writes the data first and the header last, into
//  the slot not holding the newest save, so a power cut mid-write leaves the
//  other slot intact. At boot, after the ROM checksum passes and the save type
//  is known, the newest valid slot (magic, type, size and rom_sum all match;
//  the highest seq) is streamed into Cart RAM: SRAM as byte pairs, flash as
//  {tag 1, byte} per halfword (cart_flash's counters reset to 1, so every byte
//  reads back as programmed). A data_sum mismatch falls back to the other
//  slot, then to the blank fill. A save problem never stops the boot: it
//  raises `save_warn`, and a card error also clears `save_en`.
//
//  After loader_done the card stays initialized for the save writer, which
//  reaches it through the sw_* port. That port refuses (sw_error) any write
//  outside the save region, and the region itself is only enabled when it
//  starts after the ROM image.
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
    parameter [15:0] PWRUP_CYCLES = 16'hFFFF,
    parameter [31:0] SLOT_STRIDE  = 32'd257       // header + 256 data sectors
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
    output reg         rtc_present,    // "SIIRTC_V" tag seen; valid at loader_done

    // Save region state for save_writer, valid from loader_done
    output reg         save_en,        // region usable: save type known, card alive
    output reg         save_warn,      // a save on the card could not be restored
    output reg  [31:0] save_lba,
    output reg         save_slot,      // slot to write next (0 = A, 1 = B)
    output reg  [31:0] save_seq,       // sequence number to write next
    output wire [31:0] rom_sum_out,    // descriptor rom_sum, bound into headers

    // Card write port for save_writer (guarded to the save region)
    input  wire        sw_start,
    input  wire [31:0] sw_lba,
    input  wire [8:0]  sw_blocks,
    output wire        sw_busy,
    output wire        sw_done,
    output wire        sw_error,
    output wire        sw_in_ready,
    input  wire        sw_in_valid,
    input  wire [7:0]  sw_in_byte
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
wire        wr_busy, wr_error;

// Write guard: only whole requests inside [save_lba, save_lba + 2 slots).
wire [32:0] sw_end   = {1'b0, sw_lba} + {24'd0, sw_blocks};
wire [32:0] save_end = {1'b0, save_lba} + {SLOT_STRIDE, 1'b0};
wire        sw_ok    = save_en && loader_done && sw_blocks != 9'd0 &&
                       sw_lba >= save_lba && sw_end <= save_end;
reg         sw_refused;
assign sw_busy  = wr_busy;
assign sw_error = wr_error || sw_refused;
always @(posedge clk or negedge rst_n)
    if (!rst_n)                  sw_refused <= 1'b0;
    else if (sw_start && !sw_ok) sw_refused <= 1'b1;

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
    .out_valid(out_valid), .out_byte(out_byte),
    .wr_start(sw_start && sw_ok), .wr_lba(sw_lba), .wr_blocks(sw_blocks),
    .wr_busy(wr_busy), .wr_done(sw_done), .wr_error(wr_error),
    .in_ready(sw_in_ready), .in_valid(sw_in_valid), .in_byte(sw_in_byte)
);

localparam [3:0]
    L_INIT   = 4'd0,  L_DESCGO = 4'd1,  L_DESC  = 4'd2,  L_CHECK = 4'd3,
    L_ROMGO  = 4'd4,  L_ROM    = 4'd5,  L_FLUSH = 4'd6,
    L_DONE   = 4'd7,  L_ERROR  = 4'd8,  L_FILL  = 4'd9,
    L_SVHGO  = 4'd10, L_SVHDR  = 4'd11, L_SVHCHK = 4'd12,
    L_SVDGO  = 4'd13, L_SVDATA = 4'd14, L_SVCHK  = 4'd15;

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
reg [16:0] rom_blocks;    // ROM sectors after the descriptor

// Save restore. Header fields of the slot being read, then per-slot results.
reg        hslot;         // slot whose header / data is being read
reg [31:0] h_magic, h_type, h_size, h_seq, h_sum, h_rsum;
reg [1:0]  hvalid;        // header of slot A/B matches this ROM and save type
reg [31:0] hseq0, hseq1, hsum0, hsum1;
reg        tried_other;   // the fallback slot has been tried
reg        sv_fail;       // restore stream failed (overrun)
reg [31:0] sv_sum;        // sum of restored LE halfwords
reg [17:0] sv_idx;        // restored bytes so far

assign rom_sum_out = desc_sum;
wire [31:0] sv_type  = save_flash1m ? 32'd3 : save_flash512 ? 32'd2 : 32'd1;
wire [31:0] sv_size  = save_flash1m ? 32'h20000 : save_flash512 ? 32'h10000 : 32'h8000;
wire [16:0] sv_blocks = sv_size[25:9];
wire        sv_flash = save_flash1m || save_flash512;
wire        hdr_ok   = h_magic == 32'h56534247 &&           // "GBSV" read LE
                       h_type == sv_type && h_size == sv_size && h_rsum == desc_sum;
wire [31:0] max_seq  = (hvalid[1] && (!hvalid[0] || hseq1 > hseq0)) ? hseq1 :
                       hvalid[0] ? hseq0 : 32'd0;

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
        rom_blocks    <= 17'd0;
        save_en       <= 1'b0;
        save_warn     <= 1'b0;
        save_lba      <= 32'd0;
        save_slot     <= 1'b0;
        save_seq      <= 32'd1;
        hslot         <= 1'b0;
        h_magic       <= 32'd0;
        h_type        <= 32'd0;
        h_size        <= 32'd0;
        h_seq         <= 32'd0;
        h_sum         <= 32'd0;
        h_rsum        <= 32'd0;
        hvalid        <= 2'b00;
        hseq0         <= 32'd0;
        hseq1         <= 32'd0;
        hsum0         <= 32'd0;
        hsum1         <= 32'd0;
        tried_other   <= 1'b0;
        sv_fail       <= 1'b0;
        sv_sum        <= 32'd0;
        sv_idx        <= 18'd0;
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
                        9'd8:  save_lba[7:0]    <= out_byte;   // little-endian
                        9'd9:  save_lba[15:8]   <= out_byte;
                        9'd10: save_lba[23:16]  <= out_byte;
                        9'd11: save_lba[31:24]  <= out_byte;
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
            rom_blocks <= desc_len[25:9] + {16'd0, |desc_len[8:0]};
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
                end else if (!save_none &&
                             save_lba >= DESC_LBA + 32'd1 + {15'd0, rom_blocks} &&
                             save_lba < 32'hF000_0000) begin
                    // Save region after the ROM: try to restore from it.
                    save_en <= 1'b1;
                    hslot   <= 1'b0;
                    hvalid  <= 2'b00;
                    lstate  <= L_SVHGO;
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

        // ------------------------------------------------- save restore
        L_SVHGO: begin
            rd_lba    <= save_lba + (hslot ? SLOT_STRIDE : 32'd0);
            rd_blocks <= 17'd1;
            rd_start  <= 1'b1;
            descidx   <= 9'd0;
            lstate    <= L_SVHDR;
        end

        L_SVHDR: begin
            if (rd_error) begin                  // card gone: no saves at all
                save_en   <= 1'b0;
                save_warn <= 1'b1;
                fill_cnt  <= 18'd0;
                lstate    <= L_FILL;
            end else begin
                if (out_valid) begin
                    case (descidx[8:2])
                        7'd0: h_magic <= {out_byte, h_magic[31:8]};
                        7'd1: h_type  <= {out_byte, h_type[31:8]};
                        7'd2: h_size  <= {out_byte, h_size[31:8]};
                        7'd3: h_seq   <= {out_byte, h_seq[31:8]};
                        7'd4: h_sum   <= {out_byte, h_sum[31:8]};
                        7'd5: h_rsum  <= {out_byte, h_rsum[31:8]};
                        default: ;
                    endcase
                    descidx <= descidx + 9'd1;
                end
                if (rd_done) lstate <= L_SVHCHK;
            end
        end

        L_SVHCHK: begin
            if (!hslot) begin
                hvalid[0] <= hdr_ok;
                hseq0     <= h_seq;
                hsum0     <= h_sum;
                hslot     <= 1'b1;
                lstate    <= L_SVHGO;
            end else begin
                hvalid[1] <= hdr_ok;
                hseq1     <= h_seq;
                hsum1     <= h_sum;
                if (!hdr_ok && !hvalid[0]) begin     // nothing saved yet
                    save_slot <= 1'b0;
                    save_seq  <= 32'd1;
                    fill_cnt  <= 18'd0;
                    lstate    <= L_FILL;
                end else begin
                    // Newest first: B if only B is valid, or both and B's seq is higher.
                    hslot       <= hdr_ok && (!hvalid[0] || h_seq > hseq0);
                    tried_other <= 1'b0;
                    lstate      <= L_SVDGO;
                end
            end
        end

        L_SVDGO: begin
            rd_lba    <= save_lba + (hslot ? SLOT_STRIDE : 32'd0) + 32'd1;
            rd_blocks <= sv_blocks;
            rd_start  <= 1'b1;
            sv_sum    <= 32'd0;
            sv_idx    <= 18'd0;
            sv_fail   <= 1'b0;
            have_lo   <= 1'b0;
            lstate    <= L_SVDATA;
        end

        // Same write sub-sequence as the ROM. Flash: one halfword {1, byte}
        // per byte; SRAM: one halfword per byte pair. The sum is over byte
        // pairs either way, as the writer computes it.
        L_SVDATA: begin
            if (rd_error) begin
                save_en   <= 1'b0;
                save_warn <= 1'b1;
                lstate    <= L_SVCHK;
            end else begin
                if (out_valid) begin
                    sv_idx <= sv_idx + 18'd1;
                    if (!have_lo) begin
                        lo_byte <= out_byte;
                        have_lo <= 1'b1;
                    end else begin
                        have_lo <= 1'b0;
                        sv_sum  <= sv_sum + {16'd0, out_byte, lo_byte};
                    end
                    if (sv_flash || have_lo) begin
                        if (wr_pending) sv_fail <= 1'b1;
                        wr_data_q  <= sv_flash ? {16'd0, 8'h01, out_byte}
                                               : {16'd0, out_byte, lo_byte};
                        wr_addr_q  <= CART_BASE + {9'd0, sv_flash ? sv_idx : {1'b0, sv_idx[17:1]}, 1'b0};
                        wr_pending <= 1'b1;
                    end
                end
                if (rd_done) lstate <= L_SVCHK;
            end
        end

        L_SVCHK: begin
            if (!wr_pending && wr_state == 2'd0) begin
                sdram_wr_en <= 1'b0;
                if (save_en && !sv_fail && sv_sum == (hslot ? hsum1 : hsum0)) begin
                    save_slot     <= !hslot;
                    save_seq      <= max_seq + 32'd1;
                    loader_active <= 1'b0;
                    loader_done   <= 1'b1;
                    lstate        <= L_DONE;
                end else if (save_en && !tried_other && hvalid[!hslot]) begin
                    save_warn   <= 1'b1;
                    tried_other <= 1'b1;
                    hslot       <= !hslot;
                    lstate      <= L_SVDGO;
                end else begin
                    // Nothing restorable: start blank. The next commit goes
                    // to slot A with a seq above every valid header's.
                    save_warn <= 1'b1;
                    save_slot <= 1'b0;
                    save_seq  <= max_seq + 32'd1;
                    fill_cnt  <= 18'd0;
                    lstate    <= L_FILL;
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
