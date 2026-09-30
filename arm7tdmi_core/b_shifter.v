// =============================================================================
//  b_shifter.v
//  ARM/Thumb barrel shifter.
//
//  Performs immediate rotate-right operands and register/immediate LSL, LSR,
//  ASR, ROR, and RRX-style special cases. When `B_shifter_en` is low, the input
//  operand bypasses the shifter; `carry_o` reports the shifter carry-out used by
//  the ALU flag path.
// =============================================================================

module b_shifter (
    input  wire [31:0]  data_i,
    input  wire [7:0]   Rs_shift_ammount,
    input  wire [7:0]   shift_data,
    input  wire         carry_i,
    input  wire         Imm_Operand_f,
    input  wire         B_shifter_en,

    output wire [31:0]  data_o,
    output wire         carry_o
);


reg [63:-32] result = 0;
wire signed [31:-32] intermediate2;
reg  signed [31:-32] intermediate = 0;
wire [7:0] shift;
wire special;

// Register-specified shift (shift_data[0]); ROR by register uses the amount
// modulo 32, with a nonzero multiple of 32 rotating by 0 but setting C = bit 31.
wire reg_shift = ~Imm_Operand_f && shift_data[0];
wire reg_ror   = reg_shift && (shift_data[2:1] == 2'b11);
assign shift = Imm_Operand_f ? (shift_data[3:0] << 1) :
               reg_shift     ? (reg_ror ? {3'b0, Rs_shift_ammount[4:0]} : Rs_shift_ammount) :
                               shift_data[7:3];
assign special = ~shift_data[0] && (shift_data[7:3] == 5'b0);

// No shift at all leaves C unchanged (ARM ARM 5.1): a rotated immediate with
// rotate 0, a register shift by 0, and the immediate LSL #0 (a plain MOV).
// The data path already passes the operand through unchanged in these cases.
wire keep_carry = Imm_Operand_f ? (shift_data[3:0] == 4'd0) :
                  reg_shift     ? (Rs_shift_ammount == 8'd0) :
                                  (shift_data[2:1] == 2'b00) && (shift_data[7:3] == 5'b0);
wire ror_by_32  = reg_ror && (Rs_shift_ammount != 8'd0) && (Rs_shift_ammount[4:0] == 5'd0);

assign intermediate2 = {data_i, 32'd0};

always @(*) begin
    result = 0;
    if (Imm_Operand_f) begin
        // Rotate right
        intermediate  = intermediate2 >> shift;
        result[31:-1] = {intermediate[-1:-32] | intermediate[31:0], intermediate[-1]};
    end else begin
        case (shift_data[2:1])
            2'b00: begin
                // Logical left
				intermediate = 0;
                result[63:0] = data_i << shift;
            end
            2'b01: begin
                // Logical right
                intermediate  = intermediate2 >> shift;
                result[31:-1] = special ? {32'b0, intermediate[31]} : intermediate[31:-1];
            end
            2'b10: begin
                // Arithmetic right
                intermediate  = intermediate2 >>> shift;
                result[31:-1] = special ? {intermediate[31] ? {32{1'b1}} : 32'b0, intermediate[31]} : intermediate[31:-1];
            end
            2'b11: begin
                // Rotate right
                intermediate  = intermediate2 >> shift;
                result[31:-1] = special ? {carry_i, intermediate[31:0]} :  {intermediate[-1:-32] | intermediate[31:0], intermediate[-1]};
            end
        endcase
    end
end

assign data_o  = B_shifter_en ? result[31:0] : data_i;
assign carry_o = keep_carry    ? carry_i    :
                 ror_by_32     ? data_i[31] :
                 Imm_Operand_f ? result[-1] : ((shift_data[2:1] == 2'b00) ? result[32] : result[-1]);

endmodule
