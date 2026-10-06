// =============================================================================
//  alu.v
//  ARM7TDMI 32-bit ALU, combinational (DDI 0029E 4.5, Table 4-3; Thumb format 4
//  reuses it). op_b is the barrel-shifter output; logical ops take C from
//  shifter_carry and leave V to the CPSR logic (v=0 here).
// =============================================================================

module alu (
    input  wire [31:0] op_a,
    input  wire [31:0] op_b,
    input  wire [3:0]  alu_opcode,   // instr[24:21]
    input  wire        cpsr_c,       // CPSR C flag (for ADC/SBC/RSC)
    input  wire        shifter_carry,// Barrel shifter carry-out
    output reg  [31:0] result,
    output reg         n,            // Negative
    output reg         z,            // Zero
    output reg         c,            // Carry / Borrow
    output reg         v             // Overflow (signed)
);

    // Internal signals for unified adder (arithmetic ops only)
    reg [31:0] effective_a;
    reg [31:0] effective_b;
    reg        adder_cin;
    reg        is_arithmetic;

    always @* begin
        result         = 32'b0;
        n              = 1'b0;
        z              = 1'b0;
        c              = shifter_carry;   // default = shifter carry (logical ops)
        v              = 1'b0;
        is_arithmetic  = 1'b0;
        effective_a    = 32'b0;
        effective_b    = 32'b0;
        adder_cin      = 1'b0;

        case (alu_opcode)
            // =========================================================================
            // Logical operations (Section 4.5.1 - C = shifter_carry, V unchanged)
            // =========================================================================
            4'b0000: result = op_a & op_b;                    // AND
            4'b0001: result = op_a ^ op_b;                    // EOR
            4'b1000: result = op_a & op_b;                    // TST (flags only)
            4'b1001: result = op_a ^ op_b;                    // TEQ (flags only)
            4'b1100: result = op_a | op_b;                    // ORR
            4'b1101: result = op_b;                           // MOV
            4'b1110: result = op_a & ~op_b;                   // BIC
            4'b1111: result = ~op_b;                          // MVN

            // =========================================================================
            // Arithmetic operations (use unified adder, C/V from ALU)
            // =========================================================================
            4'b0010: begin // SUB   op_a - op_b
                is_arithmetic = 1'b1;
                effective_a   = op_a;
                effective_b   = ~op_b;
                adder_cin     = 1'b1;
            end
            4'b0011: begin // RSB   op_b - op_a
                is_arithmetic = 1'b1;
                effective_a   = ~op_a;
                effective_b   = op_b;
                adder_cin     = 1'b1;
            end
            4'b0100: begin // ADD
                is_arithmetic = 1'b1;
                effective_a   = op_a;
                effective_b   = op_b;
                adder_cin     = 1'b0;
            end
            4'b0101: begin // ADC
                is_arithmetic = 1'b1;
                effective_a   = op_a;
                effective_b   = op_b;
                adder_cin     = cpsr_c;
            end
            4'b0110: begin // SBC   op_a - op_b - ~C = op_a + ~op_b + C
                is_arithmetic = 1'b1;
                effective_a   = op_a;
                effective_b   = ~op_b;
                adder_cin     = cpsr_c;
            end
            4'b0111: begin // RSC   op_b - op_a - ~C = ~op_a + op_b + C
                is_arithmetic = 1'b1;
                effective_a   = ~op_a;
                effective_b   = op_b;
                adder_cin     = cpsr_c;
            end
            4'b1010: begin // CMP (SUB, flags only)
                is_arithmetic = 1'b1;
                effective_a   = op_a;
                effective_b   = ~op_b;
                adder_cin     = 1'b1;
            end
            4'b1011: begin // CMN (ADD, flags only)
                is_arithmetic = 1'b1;
                effective_a   = op_a;
                effective_b   = op_b;
                adder_cin     = 1'b0;
            end

            default: result = 32'b0; // unreachable in normal operation
        endcase

        // One shared adder: SUB/RSB/SBC/RSC/CMP are a + ~b + cin
        if (is_arithmetic) begin
            {c, result} = effective_a + effective_b + adder_cin;
        end

        n = result[31];
        z = (result == 32'b0);

        // Signed overflow on the effective (possibly inverted) operands
        if (is_arithmetic) begin
            v = (effective_a[31] == effective_b[31]) && (result[31] != effective_a[31]);
        end
    end

endmodule