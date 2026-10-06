// =============================================================================
//  sram.v
//  Byte-addressed 32-bit RAM on one M10K (byte/half/word, optional sign
//  extension). Used by iwram.v and oam.v.
//
//  Read latency: 1 clk (addr/size/sign_extend in cycle 0, rdata in cycle 1;
//  size/lane/sign are registered to line up with the M10K output).
// =============================================================================

`timescale 1ns / 1ps

module sram #(
    parameter DEPTH_POW2 = 12,                              // 2^DEPTH_POW2 32-bit words
    parameter INIT_FILE  = "assembly_code/instrucoes.mif"
)(
    input  wire                       clk,

    // CPU interface
    input  wire [DEPTH_POW2+1 : 0]    addr,           // byte address
    input  wire [31:0]                wdata,          // write data (right-aligned)
    output reg  [31:0]                rdata,          // read  data (right-aligned)
    input  wire                       we,             // write enable
    input  wire                       rden,           // read enable
    input  wire [1:0]                 size,           // 00=byte 01=half 10=word
    input  wire                       sign_extend,    // sign-extend on read

    // Status
    output wire                       ready,          // 1 unless fault
    output reg                        misalign_fault  // alignment error flag
);

    // -------------------------------------------------------------------------
    //  Local parameters
    // -------------------------------------------------------------------------
    localparam DEPTH = 1 << DEPTH_POW2;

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
    // GBA force-aligns half/word accesses (the core rotates misaligned loads).
    // misalign_fault is informational only: never stall or drop the access.
    wire misalign_comb = (((size == SIZE_HALF) && addr[0]) || ((size == SIZE_WORD) && |addr[1:0])) && (we||rden);
    assign ready = 1'b1;

    // -------------------------------------------------------------------------
    //  Byte-enable generation
    // -------------------------------------------------------------------------
    reg [3:0] byteena;
    always @(*) begin
        case (size)
            SIZE_BYTE: begin
                case (byte_lane)
                    2'b00: byteena = 4'b0001;
                    2'b01: byteena = 4'b0010;
                    2'b10: byteena = 4'b0100;
                    2'b11: byteena = 4'b1000;
                endcase
            end
            SIZE_HALF: byteena = addr[1] ? 4'b1100 : 4'b0011;
            SIZE_WORD: byteena = 4'b1111;
            default:   byteena = 4'b0000;
        endcase
    end

    // -------------------------------------------------------------------------
    //  Write data steered to its lanes; byteena selects which lanes commit
    // -------------------------------------------------------------------------
    reg [31:0] wdata_shifted;
    always @(*) begin
        case (size)
            SIZE_BYTE: wdata_shifted = {4{wdata[7:0]}};
            SIZE_HALF: wdata_shifted = addr[1] ? {wdata[15:0], 16'h0000}
                                               : {16'h0000, wdata[15:0]};
            SIZE_WORD: wdata_shifted = wdata;
            default:   wdata_shifted = 32'h0;
        endcase
    end

    // Misaligned writes commit to the aligned address (see above).
    wire write_en = we;

    // Storage: altsyncram wrapper (1-clk read, native byte enables)

	wire [31:0] read_data;

    M10K #(
        .WIDTH (32),
        .DEPTH_POW2 (DEPTH_POW2),
        .INIT_FILE (INIT_FILE)
    ) sram_inst(
        .addr    (word_addr),
        .byteena (byteena),
        .clk     (clk),
        .data    (wdata_shifted),
        .wren    (write_en),
        .rden    (rden),
        .q       (read_data)
    );

    // Access attributes delayed one clk to line up with the M10K read data
    reg [1:0] size_q = 2'b0;
    reg [1:0] byte_lane_q = 2'b0;
    reg       sign_extend_q = 0;
    reg       misalign_q = 0;
    reg       we_q = 0;

    always @(posedge clk) begin
        size_q        <= size;
        byte_lane_q   <= byte_lane;
        sign_extend_q <= sign_extend;
        misalign_q    <= misalign_comb;
        we_q          <= we;
    end

    // -------------------------------------------------------------------------
    //  Output formatting (combinational on the registered read data)
    // -------------------------------------------------------------------------
    reg [ 7:0] byte_sel = 0;
    reg [15:0] half_sel = 0;
    reg [31:0] rdata_next = 0;

    always @(*) begin
        case (byte_lane_q)
            2'b00: byte_sel = read_data[ 7: 0];
            2'b01: byte_sel = read_data[15: 8];
            2'b10: byte_sel = read_data[23:16];
            2'b11: byte_sel = read_data[31:24];
        endcase

        half_sel = byte_lane_q[1] ? read_data[31:16] : read_data[15:0];

        case (size_q)
            SIZE_BYTE: rdata_next = sign_extend_q ? {{24{byte_sel[7]}},  byte_sel} : {24'h0, byte_sel};
            SIZE_HALF: rdata_next = sign_extend_q ? {{16{half_sel[15]}}, half_sel} : {16'h0, half_sel};
            SIZE_WORD: rdata_next = read_data;
            default:   rdata_next = 32'h0;
        endcase
    end

    // Combinational output: no extra register beyond the M10K read
    always @(*) begin
        rdata          = rdata_next;
        misalign_fault = misalign_q & we_q;
    end

endmodule
