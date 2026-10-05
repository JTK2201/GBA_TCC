// =============================================================================
//  cart_flash.v
//  Cart RAM (0x0E000000) front end: plain SRAM passthrough, or a 128 KiB
//  FLASH1M chip (Macronix MX29L010 command set) emulated on SDRAM.
//
//  flash_en = 0 (SRAM): every signal passes through unchanged, except that
//  addr[17:16] is zeroed so the 64 KiB window keeps mirroring in the wrapper's
//  17-bit Cart RAM index (sdram_controller_top mapped_addr).
//
//  flash_en = 1 (FLASH1M): each flash byte occupies one SDRAM halfword
//  {tag, data} at index {bank, addr[15:0]}. A sector's contents are valid only
//  while their tag equals that sector's generation counter `gen`; anything else
//  reads as erased (0xFF). Erasing a sector (or the chip) is therefore just a
//  counter increment: no SDRAM traffic and no CPU/DMA stall, so the shared
//  nWAIT / mem_ready paths are untouched. Programming writes {gen, data}.
//  Counters start at 1 and skip 0, so the loader's zero fill (tag 0) never
//  matches: the chip starts blank. Limit: a byte programmed exactly 255 erases
//  of its sector ago, and never reprogrammed since, would read back instead of
//  0xFF. Games that program whole sectors (e.g. Pokemon) are unaffected.
//
//  Commands (byte writes; 5555/2AAA are flash byte addresses):
//    AA@5555 55@2AAA 90@5555      ID mode: bytes 0/1 read MAKER_ID/DEVICE_ID
//    AA@5555 55@2AAA F0@5555, or F0 alone    leave ID mode / cancel
//    AA@5555 55@2AAA 80@5555 AA@5555 55@2AAA 10@5555   chip erase
//    AA@5555 55@2AAA 80@5555 AA@5555 55@2AAA 30@sector sector erase (4 KiB)
//    AA@5555 55@2AAA A0@5555, then data@addr            program one byte
//    AA@5555 55@2AAA B0@5555, then bank@0000            select 64 KiB bank
//  Every other write is swallowed: it reaches the wrapper as a read of the
//  same location, so the host handshake is unchanged and SDRAM is not altered.
//
//  Timing: the command state advances on `clock` edges where the current bus
//  cycle is accepted (`cycle_done`), the same condition that advances the CPU
//  or DMA to its next cycle. The program/swallow decision for a cycle is made
//  from state settled at the previous acceptance, and the wrapper samples on
//  the following inverse-clock edge, when bus and state have both moved on.
//
//  Reads: the 8-bit cartridge bus repeats the byte across the access width
//  (halfword 0xBBBB, word 0xBBBBBBBB); byte and halfword loads are zero- or
//  sign-extended, as the SDRAM wrapper returns them.
//
//  Save writer support (code/sdcard_loader/save_writer.v): `gen_out` reads
//  the generation counter of sector `gen_sel`, so a dump can translate
//  {tag, data} back to raw flash bytes; `save_change` toggles on every
//  accepted store that changes the save contents (an SRAM write, a flash
//  program, a sector or chip erase -- erases touch no SDRAM).
// =============================================================================

module cart_flash #(
    parameter [7:0] MAKER_ID  = 8'hC2,     // Macronix
    parameter [7:0] DEVICE_ID = 8'h09      // MX29L010, 1 Mbit
)(
    input  wire        clock,              // CPU clock (bus cycles accepted here)
    input  wire        nrst,
    input  wire        flash_en,
    input  wire        flash_512,          // 64 KiB flash, bank command disabled
    input  wire        save_none,          // absent chip: reads FF, ignores writes
    input  wire        cycle_done,         // current bus cycle accepted at this edge

    // Bus side (Cart RAM region strobes from bus_controller)
    input  wire [27:0] addr,
    input  wire [1:0]  MAS,
    input  wire        sign_extend,
    input  wire [31:0] wr_data,
    input  wire        rd,
    input  wire        wr,
    output wire [31:0] rd_data,

    // SDRAM wrapper side
    output wire [27:0] sd_addr,
    output wire [1:0]  sd_MAS,
    output wire [31:0] sd_wr_data,
    output wire        sd_rd,
    output wire        sd_wr,
    input  wire [31:0] sd_rd_data,

    // Save writer side
    input  wire [4:0]  gen_sel,
    output wire [7:0]  gen_out,
    output reg         save_change
);

localparam [1:0] C_IDLE = 2'd0, C_AA = 2'd1, C_55 = 2'd2;

reg [1:0] cmd;
reg       id_mode, erase_armed, prog_armed, bank_armed, bank;
reg [7:0] gen [0:31];
integer   i;

wire [15:0] a      = addr[15:0];
// The 8-bit bus stores the byte lane the address selects. This core drives
// store data unrotated from bit 0 (STRB in [7:0], STRH in [15:0]), so: byte
// -> [7:0]; halfword -> lane addr[0]; word -> lane addr[1:0] (0xAABB at +1
// writes 0xAA; 0xAABBCCDD at +2 writes 0xBB).
wire [1:0]  lane    = (MAS == 2'b00) ? 2'b00 :
                      (MAS == 2'b01) ? {1'b0, addr[0]} : addr[1:0];
wire [31:0] wr_lane = wr_data >> {lane, 3'b000};
wire [7:0]  d       = wr_lane[7:0];
wire        active_bank = bank && !flash_512;
wire [4:0]  sector = {active_bank, a[15:12]};
wire [7:0]  gen_s  = gen[sector];

assign gen_out = gen[gen_sel];

// The erase step of the command state below (C_55 with erase armed).
wire erase_cmd = (cmd == C_55) && erase_armed &&
                 ((a == 16'h5555 && d == 8'h10) || d == 8'h30);
wire content_change = cycle_done && wr && !save_none &&
                      (flash_en ? (prog_armed || (!bank_armed && erase_cmd)) : 1'b1);

always @(posedge clock or negedge nrst)
    if (!nrst)               save_change <= 1'b0;
    else if (content_change) save_change <= !save_change;

function [7:0] next_gen;
    input [7:0] g;
    next_gen = (g == 8'hFF) ? 8'h01 : g + 8'h01;
endfunction

// ------------------------------------------------------------ command state
always @(posedge clock or negedge nrst) begin
    if (!nrst) begin
        cmd         <= C_IDLE;
        id_mode     <= 1'b0;
        erase_armed <= 1'b0;
        prog_armed  <= 1'b0;
        bank_armed  <= 1'b0;
        bank        <= 1'b0;
        for (i = 0; i < 32; i = i + 1) gen[i] <= 8'h01;
    end else if (flash_en && cycle_done && wr) begin
        if (prog_armed) begin
            prog_armed <= 1'b0;                     // this write was the data
        end else if (bank_armed) begin
            bank_armed <= 1'b0;
            if (a == 16'h0000 && !flash_512) bank <= d[0];
        end else begin
            case (cmd)
            C_IDLE: begin
                if (a == 16'h5555 && d == 8'hAA)
                    cmd <= C_AA;
                else if (d == 8'hF0) begin          // single-cycle reset
                    id_mode     <= 1'b0;
                    erase_armed <= 1'b0;
                end
            end
            C_AA: cmd <= (a == 16'h2AAA && d == 8'h55) ? C_55 : C_IDLE;
            C_55: begin
                cmd <= C_IDLE;
                if (erase_armed) begin
                    erase_armed <= 1'b0;
                    if (a == 16'h5555 && d == 8'h10) begin
                        for (i = 0; i < 32; i = i + 1) gen[i] <= next_gen(gen[i]);
                    end else if (d == 8'h30) begin
                        gen[sector] <= next_gen(gen_s);
                    end
                end else if (a == 16'h5555) begin
                    case (d)
                        8'h90: id_mode     <= 1'b1;
                        8'hF0: id_mode     <= 1'b0;
                        8'h80: erase_armed <= 1'b1;
                        8'hA0: prog_armed  <= 1'b1;
                        8'hB0: bank_armed  <= !flash_512;
                        default: ;
                    endcase
                end
            end
            default: cmd <= C_IDLE;
            endcase
        end
    end
end

// ---------------------------------------------------------- wrapper request
wire prog_write = wr && prog_armed;

assign sd_addr    = flash_en ? {4'hE, 6'd0, active_bank, a, 1'b0}
                             : {addr[27:18], 3'b000, addr[14:0]};
assign sd_MAS     = flash_en ? 2'b01 : 2'b00;
assign sd_wr_data = flash_en ? {16'd0, gen_s, d} : {24'd0, d};
assign sd_wr      = !save_none && (flash_en ? prog_write : wr);
assign sd_rd      = rd || (wr && (save_none || (flash_en && !prog_armed)));

// ---------------------------------------------------------------- read data
wire [7:0] flash_byte =
    (id_mode && a[15:1] == 15'd0) ? (a[0] ? (flash_512 ? 8'h1C : DEVICE_ID) : MAKER_ID) :
    (sd_rd_data[15:8] == gen_s)   ? sd_rd_data[7:0] : 8'hFF;

// All save chips have an 8-bit bus. Even wide stores touch only one byte;
// wide loads repeat that byte. Absent saves still use the wrapper handshake.
wire [7:0] save_byte = save_none ? 8'hFF : flash_en ? flash_byte : sd_rd_data[7:0];
// Like the SDRAM wrapper, byte and halfword loads arrive zero/sign-extended.
wire [31:0] flash_word =
    (MAS == 2'b00) ? {{24{sign_extend & save_byte[7]}}, save_byte} :
    (MAS == 2'b01) ? {{16{sign_extend & save_byte[7]}}, {2{save_byte}}} :
                     {4{save_byte}};

assign rd_data = flash_word;

endmodule
