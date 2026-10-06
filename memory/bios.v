// =============================================================================
//  bios.v
//  GBA BIOS ROM, 16 KiB at 0x00000000, 32-bit port, read-only, 1-clk read.
//  Init file comes from the top's BIOS_INIT_FILE.
//
//  BIOS read protection: opcode fetches while executing in BIOS update a
//  latch; data/DMA reads made after execution left BIOS return that last
//  fetched opcode instead of ROM contents.
//  ready drops on a misaligned access (combinational).
// =============================================================================

`timescale 1ns / 1ps

module bios #(
    parameter INIT_FILE = "code/assembly_code/bios.mif"
)(
    input  wire        clk,
    input  wire [13:0] addr,        // byte address within the 16 KiB BIOS
    output wire [31:0] rdata,
    input  wire        rden,
    input  wire [1:0]  size,           // 00=byte 01=half 10=word
    input  wire        sign_extend,    // sign-extend on read
    input  wire        access_allowed, // CPU currently executing in BIOS
    input  wire        opcode_fetch,   // successful CPU opcode-side access

    // Status
    output wire        ready,          // 1 unless fault
    output wire        misalign_fault  // alignment error flag
);

        // -------------------------------------------------------------------------
    //  Local parameters
    // -------------------------------------------------------------------------
    localparam DEPTH_POW2 = 12;

    localparam SIZE_BYTE = 2'b00;
    localparam SIZE_HALF = 2'b01;
    localparam SIZE_WORD = 2'b10;

    // -------------------------------------------------------------------------
    //  Address split
    // -------------------------------------------------------------------------
    wire [DEPTH_POW2-1:0] word_addr = addr[DEPTH_POW2+1 : 2];
    wire [1:0]            byte_lane = addr[1:0];

    // -------------------------------------------------------------------------
    //  Alignment check (combinational)
    // -------------------------------------------------------------------------
    wire misalign_comb = (((size == SIZE_HALF) && addr[0]) || ((size == SIZE_WORD) && |addr[1:0])) && (rden);
    assign ready = ~misalign_comb;

    // Storage: altsyncram wrapper (1-clk read)

	wire [31:0] read_data;

    M10K #(
        .WIDTH      (32),
        .DEPTH_POW2 (DEPTH_POW2),
        .INIT_FILE  (INIT_FILE)
    ) bios_mem (
        .addr    (word_addr),
        .byteena (4'b1111),
        .clk     (clk),
        .data    (32'b0),
        .wren    (1'b0),
        .rden    (rden),
        .q       (read_data)
    );

    // Access attributes delayed one clk to line up with the M10K read data
    reg [1:0] size_q = 2'b0;
    reg [1:0] byte_lane_q = 2'b0;
    reg       sign_extend_q = 0;
    reg       misalign_q = 0;
    reg       access_allowed_q = 0;
    reg       capture_opcode_q = 0;
    reg [31:0] protected_opcode = 0;

    always @(posedge clk) begin
        size_q        <= size;
        byte_lane_q   <= byte_lane;
        sign_extend_q <= sign_extend;
        misalign_q    <= misalign_comb;
        if (rden) begin
            access_allowed_q <= access_allowed;
            capture_opcode_q <= access_allowed && opcode_fetch;
        end else begin
            capture_opcode_q <= 1'b0;
        end

        // `capture_opcode_q` and `read_data` both describe the preceding
        // synchronous ROM request at this edge.
        if (capture_opcode_q)
            protected_opcode <= read_data;
    end

    wire [31:0] visible_data = access_allowed_q ? read_data
                                                : protected_opcode;

    // -------------------------------------------------------------------------
    //  Output formatting (combinational on the registered read data)
    // -------------------------------------------------------------------------
    reg [ 7:0] byte_sel = 0;
    reg [15:0] half_sel = 0;
    reg [31:0] rdata_next = 0;

    always @(*) begin
        case (byte_lane_q)
            2'b00: byte_sel = visible_data[ 7: 0];
            2'b01: byte_sel = visible_data[15: 8];
            2'b10: byte_sel = visible_data[23:16];
            2'b11: byte_sel = visible_data[31:24];
        endcase

        half_sel = byte_lane_q[1] ? visible_data[31:16]
                                  : visible_data[15:0];

        case (size_q)
            SIZE_BYTE: rdata_next = sign_extend_q ? {{24{byte_sel[7]}},  byte_sel} : {24'h0, byte_sel};
            SIZE_HALF: rdata_next = sign_extend_q ? {{16{half_sel[15]}}, half_sel} : {16'h0, half_sel};
            SIZE_WORD: rdata_next = visible_data;
            default:   rdata_next = 32'h0;
        endcase
    end

    // Combinational output: no extra register beyond the M10K read
    assign rdata          = rdata_next;
    assign misalign_fault = misalign_q;


endmodule
