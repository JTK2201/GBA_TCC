// =============================================================================
//  bus_controller.v
//  GBA memory-section decoder and read-data mux.
//
//  Decodes `rd_addr[27:24]` into region read/write strobes for BIOS, EWRAM,
//  IWRAM, IO RAM, palette RAM, VRAM, OAM, PAK ROM, and cart RAM. During writes,
//  `data_o` forwards the active master's `data_main`; during reads, it returns
//  the selected region's data bus.
//
//  `request` qualifies every region strobe so DMA-pending and CPU-internal
//  phases cannot repeat a held transaction. Only 0x00000000-0x00003FFF selects
//  BIOS. Unmapped regions, the rest of sections 0/1, addresses at or above
//  0x10000000 (which do not mirror the map), and write-only IO reads fall back
//  to the retained CPU opcode supplied on `data_open_bus`.
// =============================================================================

module bus_controller(
	input  wire [31:0]	rd_addr,
	input  wire 		nRW,
	input  wire        request,

	input  wire [31:0]	data_bios,
	input  wire [31:0]	data_ewram,
	input  wire [31:0]	data_iwram,
	input  wire [31:0]	data_ioram,
	input  wire [31:0]	data_palram,
	input  wire [31:0]	data_vram,
	input  wire [31:0]	data_oam,
	input  wire [31:0]	data_pakrom,
	input  wire [31:0]	data_cartram,
	input  wire [31:0]	data_main,
	input  wire [31:0]	data_open_bus,

	output reg  [31:0]	data_o = 32'b0,

	output reg			rden_bios	 = 0,
	output reg			rden_ewram	 = 0,
	output reg			rden_iwram	 = 0,
	output reg			rden_ioram	 = 0,
	output reg			rden_palram	 = 0,
	output reg			rden_vram	 = 0,
	output reg			rden_oam	 = 0,
	output reg			rden_pakrom	 = 0,
	output reg			rden_cartram = 0,

	output reg	 		we_ewram	 = 0,
	output reg	 		we_iwram	 = 0,
	output reg	 		we_ioram	 = 0,
	output reg	 		we_palram	 = 0,
	output reg	 		we_vram	 	 = 0,
	output reg	 		we_oam	 	 = 0,
	output reg	 		we_pakrom	 = 0,
	output reg	 		we_cartram	 = 0
);

wire [3:0] mem_section = (rd_addr[31:28] != 4'd0) ? 4'h1 : rd_addr[27:24];
wire       bios_address = rd_addr[27:14] == 14'd0;

always @(*) begin
	we_ewram	= 0;
	we_iwram	= 0;
	we_ioram	= 0;
	we_palram	= 0;
	we_vram	 	= 0;
	we_oam	 	= 0;
	we_pakrom	= 0;
	we_cartram	= 0;
	if (request && nRW) begin
		case (mem_section) 
			4'h2: we_ewram	 = 1;	//EWRAM
			4'h3: we_iwram	 = 1;	//IWRAM
			4'h4: we_ioram	 = 1;	//IO_RAM
			4'h5: we_palram	 = 1;	//PAL_RAM
			4'h6: we_vram	 = 1;	//VRAM
			4'h7: we_oam	 = 1;	//OAM
			4'h8: we_pakrom	 = 1;	//PAK_ROM
			4'h9: we_pakrom	 = 1;	//PAK_ROM
			4'hA: we_pakrom	 = 1;	//PAK_ROM
			4'hB: we_pakrom	 = 1;	//PAK_ROM
			4'hC: we_pakrom	 = 1;	//PAK_ROM
			4'hD: we_pakrom	 = 1;	//PAK_ROM
			4'hE: we_cartram = 1;	//CART_RAM
			4'hF: we_cartram = 1;	//CART_RAM
			default:;
		endcase
	end
end

always @(*) begin
	rden_bios	= 0;
	rden_ewram	= 0;
	rden_iwram	= 0;
	rden_ioram	= 0;
	rden_palram	= 0;
	rden_vram	= 0;
	rden_oam	= 0;
	rden_pakrom	= 0;
	rden_cartram= 0;
	if (request && ~nRW) begin
		case (mem_section) 
			4'h0: rden_bios 	= bios_address;	//BIOS (16 KiB only)
			4'h2: rden_ewram 	= 1;	//EWRAM
			4'h3: rden_iwram 	= 1;	//IWRAM
			4'h4: rden_ioram 	= 1;	//IORAM
			4'h5: rden_palram 	= 1;	//PAL_RAM
			4'h6: rden_vram 	= 1;	//VRAM
			4'h7: rden_oam 		= 1;	//OAM
			4'h8: rden_pakrom 	= 1;	//PAK_ROM
			4'h9: rden_pakrom 	= 1;	//PAK_ROM
			4'hA: rden_pakrom 	= 1;	//PAK_ROM
			4'hB: rden_pakrom 	= 1;	//PAK_ROM
			4'hC: rden_pakrom 	= 1;	//PAK_ROM
			4'hD: rden_pakrom 	= 1;	//PAK_ROM
			4'hE: rden_cartram 	= 1;	//CART_RAM
			4'hF: rden_cartram 	= 1;	//CART_RAM
		endcase
	end
end

	always @(*) begin
		if (nRW) begin
			data_o = data_main;
		end else begin
			data_o = data_open_bus;
			case (mem_section)
				4'h0: data_o = bios_address ? data_bios : data_open_bus;
				4'h1: data_o = data_open_bus;
			4'h2: data_o = data_ewram;	//EWRAM
			4'h3: data_o = data_iwram;	//IWRAM
			4'h4: data_o = data_ioram;	//IO_RAM
			4'h5: data_o = data_palram;	//PAL_RAM
			4'h6: data_o = data_vram;	//VRAM
			4'h7: data_o = data_oam;	//OAM
			4'h8: data_o = data_pakrom;	//PAK_ROM
			4'h9: data_o = data_pakrom;	//PAK_ROM
			4'hA: data_o = data_pakrom;	//PAK_ROM
			4'hB: data_o = data_pakrom;	//PAK_ROM
			4'hC: data_o = data_pakrom;	//PAK_ROM
			4'hD: data_o = data_pakrom;	//PAK_ROM
			4'hE: data_o = data_cartram;//CART_RAM
			4'hF: data_o = data_cartram;//CART_RAM
				default: data_o = data_open_bus;
			endcase
		end
	end

endmodule
