// =============================================================================
//  multiplier.v
//  Registered 32x32 -> 64-bit multiplier.
//
//  Latches a signed or unsigned product on CLK when `Multiplier_reg_en` is high.
//  `sign_f == 0` zero-extends operands for unsigned multiply; `sign_f == 1`
//  sign-extends operands for signed long multiply variants.
//
//  `carry` is the C flag a flag-setting multiply leaves: the carry out of the
//  ARM7TDMI's Booth/carry-save multiplier array (model by zaydlang and
//  calc84maniac, as in NanoBoyAdvance and mGBA; checked against the mGBA
//  suite's Multiply long table). data_a is the multiplier (Rs; Thumb Rd),
//  data_b the multiplicand (Rm; Thumb Rs), `accum` the accumulate operand read
//  on the Rn port (0 when not accumulating): RdLo/Rn on the enable cycle,
//  RdHi on a long multiply's high-word cycle.
// =============================================================================

module multiplier (
    input wire  [31:0]  data_a,
    input wire  [31:0]  data_b,
    input wire  [31:0]  accum,
    input wire          CLK,
    input wire          Multiplier_reg_en,
    input wire          sign_f,
    input wire          long_f,

    output wire [31:0]  result_lo,
    output wire [31:0]  result_hi,
    output wire         carry
);

reg signed [63:0] result = 0;
wire [63:0] a = !sign_f ? {32'b0, data_a} : {{32{data_a[31]}}, data_a};
wire [63:0] b = !sign_f ? {32'b0, data_b} : {{32{data_b[31]}}, data_b};

// Booth addend: the (odd) multiplicand times a radix-4 digit -2..2 built from
// multiplier bits {hi, mid, lo} = (lo + mid - 2*hi). With an odd multiplicand
// the negation ~m + 1 is exactly ~m | 1, so no adder is needed.
function [31:0] booth_addend(input [31:0] m, input hi, input mid, input lo);
    case ({hi, mid, lo})
        3'b001, 3'b010: booth_addend = m;
        3'b011:         booth_addend = {m[30:0], 1'b0};
        3'b100:         booth_addend = {~m[30:1], 2'b10};
        3'b101, 3'b110: booth_addend = ~m | 32'd1;
        default:        booth_addend = 32'd0;
    endcase
endfunction

// Early termination (also the multiply's cycle count): the array stops after
// the 8-bit chunk beyond which the remaining multiplier bits are all equal
// (signed) or all zero (unsigned). `full` means all four chunks were used.
function mul_full(input [31:0] mr, input signed_f);
    mul_full = !((mr[31:8]  == 24'd0) || (signed_f && (mr[31:8]  == 24'hFFFFFF)) ||
                 (mr[31:16] == 16'd0) || (signed_f && (mr[31:16] == 16'hFFFF)) ||
                 (mr[31:24] ==  8'd0) || (signed_f && (mr[31:24] ==  8'hFF)));
endfunction

// Not full: bit 31 of the carry-save carry after the chunks the multiply ran
// (Booth steps 0..11; step k adds digit k scaled by 2^(2k+1), bit 0 seeds it).
function carry_lo(input [31:0] mcand, input [31:0] mr, input [31:0] acc_in);
    reg [31:0] m, s, c, d, maj;
    reg        done;
    integer    k;
    begin
        m = mcand | 32'd1;
        s = acc_in;
        c = mr[0] ? (~m | 32'd1) : 32'd0;
        done = 1'b0;
        carry_lo = 1'b0;
        for (k = 0; k < 12; k = k + 1) begin
            d   = booth_addend(m, mr[2*k+2], mr[2*k+1], mr[2*k]) << (2*k + 1);
            maj = (s & c) | (s & d) | (c & d);
            s   = s ^ c ^ d;
            c   = {maj[30:0], 1'b0};
            if (!done && ((k == 3 && (mr[31:8]  == 24'd0 || mr[31:8]  == 24'hFFFFFF)) ||
                          (k == 7 && (mr[31:16] == 16'd0 || mr[31:16] == 16'hFFFF)) ||
                          (k == 11))) begin
                done = 1'b1;
                carry_lo = c[31];
            end
        end
    end
endfunction

// Full, long multiply: only the last three Booth steps reach bit 63.
function carry_hi(input [31:0] mcand, input [31:0] mr, input [31:0] acc_hi, input signed_f);
    reg [31:0] m, acc, cm, s, add;
    reg [6:0]  r;
    begin
        m   = (signed_f ? {{6{mcand[31]}}, mcand[31:6]} : {6'd0, mcand[31:6]}) | 32'd1;
        r   = {signed_f & mr[31], mr[31:26]};
        cm  = ~acc_hi & 32'h20000000;
        acc = acc_hi - 32'h08000000;
        add = booth_addend(m, r[2], r[1], r[0]) << 1;
        acc = acc - (add & 32'h10000000);
        add = booth_addend(m, r[4], r[3], r[2]) << 3;
        acc = acc - (add & 32'h40000000);
        s   = acc + (add & 32'h20000000);
        acc = acc - cm;
        add = booth_addend(m, r[6], r[5], r[4]) << 5;
        s   = s + (add & 32'h40000000);
        carry_hi = s[31] ^ acc[31];
    end
endfunction

reg        full_r = 1'b0;
reg        long_r = 1'b0;
reg        sign_r = 1'b0;
reg        carry_lo_r = 1'b0;
reg [31:0] mcand_r = 32'd0;
reg [31:0] mr_r = 32'd0;

always @(posedge CLK) begin
    if (Multiplier_reg_en) begin
        result <= a * b;
        // MUL/MLA and Thumb MUL terminate as signed; long ones by their U bit.
        full_r     <= mul_full(data_a, !long_f || sign_f);
        long_r     <= long_f;
        sign_r     <= sign_f;
        carry_lo_r <= carry_lo(data_b, data_a, accum);
        mcand_r    <= data_b;
        mr_r       <= data_a;
    end
end

assign result_lo = result[31:0];
assign result_hi = result[63:32];
assign carry = !full_r ? carry_lo_r :
               long_r  ? carry_hi(mcand_r, mr_r, accum, sign_r) :
                         (mr_r[31:30] == 2'b10);

endmodule
