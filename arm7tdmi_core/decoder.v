// =============================================================================
//  decoder.v
//  ARM/Thumb instruction decoder and multi-cycle sequencer.
//
//  Holds the fetch/decode registers, checks ARM condition codes, decodes ARM and
//  Thumb instruction classes, and drives the core datapath control signals. The
//  `cycle_count` / `cycles_types` shift registers sequence multi-cycle loads,
//  stores, register shifts, multiplies, branches, block transfers, pipeline
//  refills, and exception entry.
//
//  The same sequence describes the external S/N/I/C bus phases through nMREQ,
//  nOPC, and SEQ. Normal ARM loads preserve the prefetched following opcode;
//  completed data transfers mark the next opcode fetch non-sequential. Branch,
//  BX, load-to-PC, POP-to-PC, and exception refills distinguish the discarded
//  old-address fetch from the target N cycle and following S cycle.
//
//  Active-low IRQ/FIQ plus ABORT/reset requests are sampled here and converted
//  into the vector sequence consumed by `reg_bank` and `arm7tdmi_top`. BX target
//  bit 0 selects both the restored instruction width and refill alignment.
// =============================================================================

module decoder(
	input	wire [31:0]	Data_i,
	input	wire [31:0]	CPSR,
	input	wire [31:0]	SPSR,
	input	wire 		CLK,
	input	wire 		nrst,

    input  	wire        nIRQ,         // Interrupt requests
    input  	wire        nFIQ,
    input  	wire        ABORT,        // Memory abort input

    output 	reg         exc_I_set,
    output 	reg         exc_F_set,

	output 	reg  [2:0]  exception_type 	= 0,   // 0=Reset 1=Undef 2=SWI 3=PAbt 4=DAbt 5=Reserved 6=IRQ 7=FIQ
	output 	reg         exception_req 	= 0,
	output 	reg         exception_entry = 0,
	output 	reg         exception_rst   = 0,

	input	wire [3:0]	nzcv, //nzcv coming directly from ALU
	input	wire [3:0]	reg_cond_field, //reg condition field
	input	wire		bx_target_thumb, // BX operand bit 0 selects the refill width

	// Data coming from memory due to a LDR	
	output	reg [31:0]	Data_o = 0,
	
	output	reg [5:0] 	Inst_decoded_o = 0,
	output	reg [3:0]	cond_o = 4'b1110,
	output	reg [3:0]	opcode_o = 0,
	output	reg [3:0]	Rn_o = 0, // A bus
	output	reg [3:0]	Rd_o = 0,
	output	reg [3:0]	Rs_o = 0,
	output	reg [3:0]	Rm_o = 0, // B bus
	output	reg [23:0]	Imm_o = 0,
	output	reg	[7:0]	Shift_o = 0,
	output	reg			set_thumb_bit = 0, // Activate or Deactivate Thumb instructions by writing into CPSR[5]

	output	reg			cond_valid = 0,

    // To Write Data Register (for stores)
    output  reg         core_nRW = 0,     // nRW to bus control

    // Memory interface (Section 6 + Section 10)
    output reg  [1:0]  MAS = 2'b10,          // Memory access size (word/half/byte)
    output wire        nMREQ,        // Not memory request
    output wire        SEQ,          // Sequential address
    output wire        nOPC,             // Not opcode fetch
    output reg         nTRANS = 0,       // Not translate (user mode indicator)

	// Enable signal for modules and registers
	output	reg			Addr_reg_en = 1,
	output	reg			Wr_Data_reg_en = 0,
	output	reg			Reg_bank_en = 0,
	output	reg			B_shifter_en = 0,
	output	reg			Multiplier_reg_en = 0,	
	output	reg			PSR_wr_en = 0,
	output	reg			PSR_rd_en = 0,
	output  reg			Writeback_en = 0,
	output  wire		pc_we,

	// Bus Selectors
	output	reg	[1:0]	Addr_reg_sel = 0,
	output	reg	[1:0]	Bus_A_sel = 0,
	output	reg	[2:0]   Bus_B_sel = 0,
	output	reg		    Wr_Data_reg_sel = 0,
	output	reg		    increment_sel = 0,
	output	reg		    alu_cin_sel = 0,

	// Control flags
	output reg			Imm_Operand_f = 0,
	output reg			Acumulate_f = 0,
	output reg			Mult_Long_f = 0,
	output reg			Sign_f = 0,
	output reg			Byte_Word_f = 0,
	output reg			HW_Byte_f = 0,
	output reg			Load_f = 0,
	output reg			Pre_Pos_Indx_f = 0,
	output reg			Up_Down_f = 0,
	output reg			Write_Back_f = 0,
	output reg			L_PSR_UserMode_f = 0,
	output reg			Link_f = 0,
	output reg			Transf_len_f = 0,
	output reg			Interrupt_f = 0,
	output reg			PSR_sel_f = 0,
	output reg			set_condition_f = 0,
    output reg          msr_write = 0,
    output reg [1:0]    msr_fields = 0, // {flags, control}; ARMv4 reserved fields ignored
    // ARM data processing with a register-specified shift reads PC as
    // instruction+12 (its extra Rs cycle). This core evaluates it before its
    // fetch cycle advances pc_reg, so the reg bank adds the missing 4.
    output wire         pc_read_ahead,
    // Single-word loads (LDR, Thumb LDR, SWP) rotate misaligned data right by
    // 8 * A[1:0]; block loads (LDM/POP) do not. See arm7tdmi_top.
    output wire         rotate_word_load,
    // LDM/STM: the base writeback value is Rn + block_wb_delta (+-4 per
    // register, +-0x40 for an empty list), written once in the first cycle.
    output reg  [31:0]  block_wb_delta = 0,
    // STM^ reads, and LDM^ without r15 writes, the user-bank r8-r14.
    output wire         user_bank_xfer,
	output reg			H1_f = 0,
	output reg			H2_f = 0,
	output reg			SP_f = 0,
	output reg			PC_LR_f = 0,
	output reg			Low_High_off_f = 0,
	output reg			Shifter_reg_f = 0,
	output reg			signEx_f = 0
);

// Address Register Input Selector Params
parameter	Incrementer_bus = 2'b00;
parameter	ALU_bus = 2'b01;
parameter	PC_bus  = 2'b10;
parameter	Rn_bus	= 2'b11;

// A Bus Input Selector Params
parameter	Rn = 2'b00;
parameter	Rs = 2'b01;
parameter	Writeback  = 2'b10;

// B Bus Input Selector Params
parameter	Rm = 3'b000;
parameter	Immediate  	= 3'b001;
parameter	Multiplier_Lo  = 3'b010;
parameter	Multiplier_Hi  = 3'b011;
parameter	Data_reg_in = 3'b100;

// Write Data Register Selector Params
parameter	Reg_Bank = 1'b0;
parameter	Bus_B = 1'b1;

// Incrementer Input Selector Params
parameter	PC = 1'b0;
parameter	Address_reg = 1'b1;

// Mem Cycle Types
parameter S = 2'b00;
parameter N = 2'b01;
parameter I = 2'b10;
parameter C = 2'b11;

// Opcode Params
parameter AND = 4'b0000;
parameter EOR = 4'b0001;
parameter SUB = 4'b0010;
parameter RSB = 4'b0011;
parameter ADD = 4'b0100;
parameter ADC = 4'b0101;
parameter SBC = 4'b0110;
parameter RSC = 4'b0111;
parameter TST = 4'b1000;
parameter TEQ = 4'b1001;
parameter CMP = 4'b1010;
parameter CMN = 4'b1011;
parameter ORR = 4'b1100;
parameter MOV = 4'b1101;
parameter BIC = 4'b1110;
parameter MVN = 4'b1111;

// Arm Instructions
parameter DP 			= 6'd1;
parameter Mult 			= 6'd2;
parameter Mult_L 		= 6'd3;
parameter SD_Swap 		= 6'd4;
parameter BranchX 		= 6'd5;
parameter HW_LS 		= 6'd7;
parameter SD_LS 		= 6'd8;
parameter Undf 			= 6'd9;
parameter BD_LS 		= 6'd10;
parameter Branch 		= 6'd11;
parameter Co_Data_LS 	= 6'd12;
parameter Co_Data_Op 	= 6'd13;
parameter Co_Reg_LS 	= 6'd14;
parameter Interrupt_A	= 6'd15;
parameter MRS			= 6'd36;
parameter MSR			= 6'd37;

// Thumb Instructions
parameter Mv_Shift_Reg	= 6'd16;
parameter Add_Sub		= 6'd17;
parameter Imm_Op 		= 6'd18;
parameter Alu_OP 		= 6'd19;
parameter Hi_op_BranchX = 6'd20;
parameter Pc_r_L	 	= 6'd21;
parameter LS_Reg_Off 	= 6'd22;
parameter LS_SignEx_HW	= 6'd23;
parameter LS_Imm_Off	= 6'd24;
parameter HW_LS_T		= 6'd25;
parameter SP_rel_LS		= 6'd26;
parameter Load_Addr		= 6'd27;
parameter Add_Off_SP 	= 6'd28;
parameter Push_Pop_Reg 	= 6'd29;
parameter Multi_LS 		= 6'd30;
parameter Cond_Branch 	= 6'd31;
parameter Interrupt_T	= 6'd32;
parameter Uncon_Branch 	= 6'd33;
parameter L_Branch_Link	= 6'd34;

parameter NOP			= 6'd35;
parameter exception 	= 6'd38;

reg [5:0] Inst_decoded	= NOP;

reg [31:0] instruct_reg = 32'hE1A00000; // Fetched instruction
reg [31:0] instruct_dec = 0; // Decoded instruction register

reg [63:0] register_list = 0; // Register list for Block Load/Store

reg [11:0] cycles_types = 0;
reg [19:0] cycle_count = 0;
reg set_multi_cycle = 0;

reg pipeline_halt_r = 0;
reg wait_f = 0;
reg [31:0] load_prefetch_reg = 32'hE1A00000;
reg post_data_nonseq = 0;

wire [1:0] special_flow;
wire [4:0] reg_list_ones;
wire [3:0] thumb_reg_list_ones; // popcount of bits[7:0] for Thumb Push/Pop and Multi_LS

assign reg_list_ones	=	instruct_reg[0]+instruct_reg[1]+instruct_reg[2]+instruct_reg[3]+instruct_reg[4]+instruct_reg[5]+instruct_reg[6]+instruct_reg[7]+instruct_reg[8]+
							instruct_reg[9]+instruct_reg[10]+instruct_reg[11]+instruct_reg[12]+instruct_reg[13]+instruct_reg[14]+instruct_reg[15];

assign thumb_reg_list_ones = instruct_reg[0]+instruct_reg[1]+instruct_reg[2]+instruct_reg[3]+
							 instruct_reg[4]+instruct_reg[5]+instruct_reg[6]+instruct_reg[7];

// Listing registers for Block Load/Store instruction 
reg [3:0]  i15 = 0;
reg [7:0]  i14 = 0;
reg [11:0] i13 = 0;
reg [15:0] i12 = 0;
reg [19:0] i11 = 0;
reg [23:0] i10 = 0;
reg [27:0] i9  = 0;
reg [31:0] i8  = 0;
reg [35:0] i7  = 0;
reg [39:0] i6  = 0;
reg [43:0] i5  = 0;
reg [47:0] i4  = 0;
reg [51:0] i3  = 0;
reg [55:0] i2  = 0;
reg [59:0] i1  = 0;
reg [63:0] i0  = 0;
////////////////////////////////////////////////////////////

assign special_flow = cycle_count[1:0];

// Normal ARM/Thumb loads keep the immediately following instruction in
// instruct_reg while fetching the subsequent opcode ahead of the data cycle.
// Loads which write PC use their separate five-cycle refill sequence.
wire normal_arm_single_load = Load_f &&
                              ((Inst_decoded_o == HW_LS) ||
                               (Inst_decoded_o == SD_LS)) &&
                              (instruct_dec[15:12] != 4'b1111);
wire normal_arm_single_store = !Load_f &&
                               ((Inst_decoded_o == HW_LS) ||
                                (Inst_decoded_o == SD_LS));
wire normal_thumb_single_transfer =
    (Inst_decoded_o == Pc_r_L)       ||
    (Inst_decoded_o == LS_Reg_Off)   ||
    (Inst_decoded_o == LS_SignEx_HW) ||
    (Inst_decoded_o == LS_Imm_Off)   ||
    (Inst_decoded_o == HW_LS_T)      ||
    (Inst_decoded_o == SP_rel_LS);
wire normal_single_load = normal_arm_single_load ||
                         (normal_thumb_single_transfer &&
                          (Load_f || (Inst_decoded_o == Pc_r_L)));
wire normal_block_load = Load_f &&
    (((Inst_decoded_o == BD_LS) && !instruct_dec[15]) ||
     ((Inst_decoded_o == Push_Pop_Reg) && !instruct_dec[8]) ||
     (Inst_decoded_o == Multi_LS));
wire single_pc_load = Load_f && (Inst_decoded_o == SD_LS) &&
                      (instruct_dec[15:12] == 4'b1111);
wire arm_register_shift_decode = !instruct_reg[25] && instruct_reg[4];
wire thumb_register_shift_decode = (instruct_reg[9:6] == 4'd2) ||
                                   (instruct_reg[9:6] == 4'd3) ||
                                   (instruct_reg[9:6] == 4'd4) ||
                                   (instruct_reg[9:6] == 4'd7);
wire arm_register_shift_active = (Inst_decoded_o == DP) &&
                                 !instruct_dec[25] && instruct_dec[4];
assign pc_read_ahead = arm_register_shift_active;
assign user_bank_xfer = (Inst_decoded_o == BD_LS) && L_PSR_UserMode_f &&
                        !(Load_f && instruct_dec[15]);
// ARMv4 LDM/STM with an empty list transfers r15 only and moves the base by
// 0x40; it is sequenced as a list of {r15} (instruct_dec gets bit 15).
wire arm_empty_list = (Inst_decoded == BD_LS) && (instruct_reg[15:0] == 16'd0);
wire [4:0] block_count = arm_empty_list ? 5'd16 : reg_list_ones;
assign rotate_word_load = (Inst_decoded_o == SD_Swap) ||
                          (Load_f && ((Inst_decoded_o == SD_LS)      ||
                                      (Inst_decoded_o == LS_Reg_Off) ||
                                      (Inst_decoded_o == LS_Imm_Off) ||
                                      (Inst_decoded_o == SP_rel_LS)));
wire thumb_register_shift_active = (Inst_decoded_o == Alu_OP) &&
                                    ((instruct_dec[9:6] == 4'd2) ||
                                     (instruct_dec[9:6] == 4'd3) ||
                                     (instruct_dec[9:6] == 4'd4) ||
                                     (instruct_dec[9:6] == 4'd7));
wire register_shift_follow_cycle = (cycle_count == 1) &&
                                   (thumb_register_shift_active ||
                                    (arm_register_shift_active &&
                                     (instruct_dec[15:12] != 4'b1111)));
wire load_opcode_prefetch =
    (normal_single_load && (cycle_count[2:0] == 3'b111)) ||
    (normal_block_load && wait_f);
wire single_pc_prefetch = single_pc_load && (cycle_count == 5'b11111);

// Thumb hi-register ADD/MOV with Rd = PC branches like BX, staying in Thumb.
wire thumb_hi_pc_write = !instruct_dec[8] && instruct_dec[7] &&
                         (instruct_dec[2:0] == 3'b111);

// A data-processing Rd of R15 writes PC and refills the pipeline, except for the
// test ops TST/TEQ/CMP/CMN (opcode 10xx), which have no destination: their Rd
// field must not flush the pipeline (jsmolka arm.gba test 235).
wire dp_writes_pc_reg = (instruct_reg[15:12] == 4'b1111) && (instruct_reg[24:23] != 2'b10);
wire dp_writes_pc_dec = (instruct_dec[15:12] == 4'b1111) && (instruct_dec[24:23] != 2'b10);

wire three_cycle_refill =
    ((Inst_decoded_o == DP) && dp_writes_pc_dec) ||
    (Inst_decoded_o == BranchX) ||
    (Inst_decoded_o == Branch) ||
    ((Inst_decoded_o == Hi_op_BranchX) &&
     ((instruct_dec[9:8] == 2'b11) || thumb_hi_pc_write)) ||
    (Inst_decoded_o == Cond_Branch) ||
    (Inst_decoded_o == Uncon_Branch) ||
    ((Inst_decoded_o == L_Branch_Link) && instruct_dec[11]) ||
    (Inst_decoded_o == exception);
wire refill_old_address = three_cycle_refill &&
                          (cycle_count[2:0] == 3'b111);
wire refill_target_address = three_cycle_refill &&
                             (cycle_count[2:0] == 3'b011);

// The internal cycle tuple also controls the fetch-register hold. Keep that
// sequencing intact, but align the external bus classification with the
// registered address: S at the discarded old prefetch, N at the new target,
// then S at target+width. Exception tuples use I internally on the first phase,
// so explicitly expose the architecturally required old-address prefetch.
assign nMREQ = ((Inst_decoded_o == exception) && refill_old_address)
             ? 1'b0 : cycles_types[1];
assign SEQ = (post_data_nonseq && !nOPC) ? 1'b0 :
             refill_old_address ? 1'b1 :
             refill_target_address ? 1'b0 :
             ((cycles_types[1:0] == S) ||
              (cycles_types[1:0] == C));

// Inherit the next stream phase, excluding the post-data override consumed
// by the current opcode. A preceding load leaves I and a store leaves N;
// both therefore restart the next instruction's prefetch non-sequentially.
wire [1:0] opcode_first_cycle = ((cycles_types[1:0] == S) ||
                                (cycles_types[1:0] == C)) ? S : N;

wire data_memory_sequence = (Inst_decoded_o == SD_Swap)       ||
                            (Inst_decoded_o == HW_LS)         ||
                            (Inst_decoded_o == SD_LS)         ||
                            (Inst_decoded_o == BD_LS)         ||
                            (Inst_decoded_o == Pc_r_L)        ||
                            (Inst_decoded_o == LS_Reg_Off)    ||
                            (Inst_decoded_o == LS_SignEx_HW)  ||
                            (Inst_decoded_o == LS_Imm_Off)    ||
                            (Inst_decoded_o == HW_LS_T)       ||
                            (Inst_decoded_o == SP_rel_LS)     ||
                            (Inst_decoded_o == Push_Pop_Reg)  ||
                            (Inst_decoded_o == Multi_LS);
wire read_data_sequence = Load_f                     ||
                          (Inst_decoded_o == Pc_r_L) ||
                          (Inst_decoded_o == SD_Swap);
wire load_pc_refill = !pipeline_halt_r && Load_f &&
                      ((((Inst_decoded_o == HW_LS) ||
                         (Inst_decoded_o == SD_LS)) &&
                        (instruct_dec[15:12] == 4'b1111)) ||
                       ((Inst_decoded_o == BD_LS) && instruct_dec[15]) ||
                       ((Inst_decoded_o == Push_Pop_Reg) &&
                        instruct_dec[8]));

assign nOPC = register_shift_follow_cycle ? 1'b1 :
              (load_opcode_prefetch || single_pc_prefetch) ? 1'b0 :
              data_memory_sequence &&
              (core_nRW || read_data_sequence) && !load_pc_refill;

wire thumb_state;
assign thumb_state = CPSR[5];
// THUMB is unconditional except for Format 16 (Cond_Branch): bits[15:12]=1101 with bits[11:8]~=1111.
// Bits[15:12]=1101 with bits[11:8]==1111 is SWI (Interrupt_T) which stays unconditional (AL).
wire thumb_cond_branch = (instruct_reg[15:12] == 4'b1101) && (instruct_reg[11:8] != 4'b1111);
wire [3:0] cond = thumb_state ? (thumb_cond_branch ? instruct_reg[11:8] : 4'b1110) : instruct_reg[31:28];

wire       forward_active  = PSR_wr_en & ~PSR_sel_f;
wire [3:0] forwarded_flags = msr_write ? (msr_fields[1] ? reg_cond_field : CPSR[31:28]) :
                            set_condition_f ? ((Rd_o == 4'b1111) ? SPSR[31:28] : nzcv) : reg_cond_field;
wire [3:0] conditional_flags = forward_active ? forwarded_flags : CPSR[31:28];

always @* begin
    case (cond)
        4'b0000: cond_valid <=  conditional_flags[2];           // EQ  Z==1
        4'b0001: cond_valid <= ~conditional_flags[2];           // NE  Z==0
        4'b0010: cond_valid <=  conditional_flags[1];           // CS  C==1
        4'b0011: cond_valid <= ~conditional_flags[1];           // CC  C==0
        4'b0100: cond_valid <=  conditional_flags[3];           // MI  N==1
        4'b0101: cond_valid <= ~conditional_flags[3];           // PL  N==0
        4'b0110: cond_valid <=  conditional_flags[0];           // VS  V==1
        4'b0111: cond_valid <= ~conditional_flags[0];           // VC  V==0
        4'b1000: cond_valid <=  conditional_flags[1] & ~conditional_flags[2]; // HI  C==1 & Z==0
        4'b1001: cond_valid <= ~conditional_flags[1] |  conditional_flags[2]; // LS  C==0 | Z==1
        4'b1010: cond_valid <= (conditional_flags[3] == conditional_flags[0]);// GE
        4'b1011: cond_valid <= (conditional_flags[3] != conditional_flags[0]);// LT
        4'b1100: cond_valid <= ~conditional_flags[2] & (conditional_flags[3] == conditional_flags[0]); // GT
        4'b1101: cond_valid <=  conditional_flags[2] | (conditional_flags[3] != conditional_flags[0]); // LE
        4'b1110: cond_valid <= 1'b1;                // AL
        4'b1111: cond_valid <= 1'b0;                // NV (never)
        default: cond_valid <= 1'b0;
    endcase
end

always @(posedge CLK) begin
	Data_o	<= Data_i;
end

always @(posedge CLK or negedge nrst) begin // Fetch Register
	// Instruction hE1A00000 -> MOV R0, R0 (NOP)
	if (~nrst) begin
		instruct_reg <= 32'hE1A00000;
		load_prefetch_reg <= 32'hE1A00000;
	end else begin
		if (load_opcode_prefetch)
			load_prefetch_reg <= thumb_state ? {16'd0, Data_i[15:0]} : Data_i;

		if (pipeline_halt_r)
			instruct_reg <= instruct_reg;
		else if ((normal_single_load || normal_block_load) && (cycle_count == 1))
			instruct_reg <= load_prefetch_reg;
		else
			instruct_reg <= thumb_state ? Data_i[15:0] : Data_i;
	end
end

// A data transfer breaks the sequential opcode stream. Hold this qualifier
// across internal cycles and nWAIT, including block transfers and PC loads.
// Only the next opcode is forced N; subsequent block data beats remain S.
always @(posedge CLK or negedge nrst) begin
	if (~nrst)
		post_data_nonseq <= 1'b0;
	else if (data_memory_sequence && !nMREQ && nOPC)
		post_data_nonseq <= 1'b1;
	else if (!nMREQ && !nOPC)
		post_data_nonseq <= 1'b0;
end

// Exception registers
reg nIRQ_r	= 1;
reg nFIQ_r	= 1;
reg ABORT_r	= 1;
reg RST_r	= 0;

always @(posedge CLK) begin
	nIRQ_r	<= nIRQ;
	nFIQ_r	<= nFIQ;
	ABORT_r	<= ABORT;
	RST_r   <= ~nrst;
end

reg  pre_abort_pending = 0;
reg  data_abort_pending = 0;
wire irq_pending = ~nIRQ_r & ~CPSR[7];   // CPSR I bit
wire fiq_pending = ~nFIQ_r & ~CPSR[6];   // CPSR F bit
wire exception_take = ((pre_abort_pending | irq_pending | fiq_pending) & (cycle_count[1] == 0) & ~pipeline_halt_r) | data_abort_pending | RST_r;
wire [2:0] exception_type_w =   RST_r 			 	? 3'd0
							  : data_abort_pending 	? 3'd4 
							  : fiq_pending 	 	? 3'd7 
							  : irq_pending		 	? 3'd6 
							  : pre_abort_pending	? 3'd3 
							  : 3'd5;
//////////////////////////

wire single_store_sequence = !Load_f &&
                             ((Inst_decoded_o == HW_LS)      ||
                              (Inst_decoded_o == SD_LS)      ||
                              (Inst_decoded_o == LS_Reg_Off) ||
                              (Inst_decoded_o == LS_SignEx_HW) ||
                              (Inst_decoded_o == LS_Imm_Off) ||
                              (Inst_decoded_o == HW_LS_T)    ||
                              (Inst_decoded_o == SP_rel_LS));
wire multiple_store_sequence = !Load_f &&
                               ((Inst_decoded_o == BD_LS) ||
                                (Inst_decoded_o == Push_Pop_Reg) ||
                                (Inst_decoded_o == Multi_LS));

always @(*) begin
	// Instruction Decoding
	if (thumb_state == 0) begin
	// Modo ARM
		if (instruct_reg[27:25] == 3'b000 && instruct_reg[4] && instruct_reg[7]) begin
			if (instruct_reg[24:22] == 3'b000 && instruct_reg[6:5] == 2'b00) begin 
				// Multiply e Multiply-Acumulate
				Inst_decoded = Mult;
			end else if(instruct_reg[24:23] == 2'b01 && instruct_reg[6:5] == 2'b00) begin
				// Multiply e Multiply-Acumulate Long
				Inst_decoded = Mult_L;
			end else if (instruct_reg[24:23] == 2'b10 && instruct_reg[21:20] == 2'b00 && instruct_reg[6:5] == 2'b00) begin
				// Single Data Swap
				Inst_decoded = SD_Swap;
			end else begin
				//Halfword Load/Store
				Inst_decoded = HW_LS;
			end
		end else if (instruct_reg[27:25] == 3'b000 && instruct_reg[24:20] == 5'b10010 && instruct_reg[4] && instruct_reg[6:5] == 2'b00) begin
			// Brand and Exchange
			Inst_decoded = BranchX;
		end else if (instruct_reg[27:26] == 2'b00) begin
			//Data Processing
			if (instruct_reg[25:23] == 3'b010 && instruct_reg[21:16] == 6'b001111) begin
				Inst_decoded = MRS;
			end else if (instruct_reg[24:23] == 2'b10 && instruct_reg[21:20] == 2'b10 && instruct_reg[15:12] == 4'b1111) begin
				Inst_decoded = MSR;
			end else begin
				Inst_decoded = DP;
			end
		end else if (instruct_reg[27:25] ==3'b011 && instruct_reg[4]) begin
			// Undefined
			Inst_decoded = Undf;
		end else if (instruct_reg[27:26] ==2'b01) begin
			// Single Data Load/Store
			Inst_decoded = SD_LS;
		end else if (instruct_reg[27:25] == 3'b100) begin
			// Block Data Load/Store
			Inst_decoded = BD_LS;
		end	else if (instruct_reg[27:25] == 3'b101) begin
			// Branch
			Inst_decoded = Branch;
		end else if (instruct_reg[27:25] == 3'b110) begin
			// Coprocessor Data Load/Store
			Inst_decoded = Co_Data_LS;
		end else if (instruct_reg[27:24] == 4'b1110 && ~instruct_reg[4]) begin
			// Coprocessor Data Operation
			Inst_decoded = Co_Data_Op;
		end else if (instruct_reg[27:24] == 4'b1110 && instruct_reg[4]) begin
			// Coprocessor Register Load/Store
			Inst_decoded = Co_Reg_LS;
		end else if(instruct_reg[27:24] == 4'b1111) begin
			// Software Interrupt
			Inst_decoded = Interrupt_A;
		end else begin
			Inst_decoded = NOP;
		end
	end else begin
		// Modo Thumb
		if (instruct_reg == 0) begin
			Inst_decoded = NOP;
		end else begin
			case (instruct_reg[15:13])
				3'b000: Inst_decoded = (instruct_reg[12:11] == 2'b11) ? Add_Sub : Mv_Shift_Reg; // Add/Subtract : Move Shifter Register
				3'b001: Inst_decoded = Imm_Op; // Move, compare, add, subtract Immediate
				3'b010:	Inst_decoded = instruct_reg[12] ? (instruct_reg[9] ? LS_SignEx_HW : LS_Reg_Off) // Load/store sign-extended byte/halfword : Load/Store with Register Offset
										: (instruct_reg[11] ? Pc_r_L : (instruct_reg[10] ? Hi_op_BranchX : Alu_OP)); // PC-relative load : Hi Register Operations/Branch Exchange : ALU Operations
				3'b011: Inst_decoded = LS_Imm_Off; // Load/Store with Immediate Offset
				3'b100: Inst_decoded = instruct_reg[12] ? SP_rel_LS : HW_LS_T; // SP-relative Load/Store : Load/Store Halfword
				3'b101: Inst_decoded = instruct_reg[12] ? (instruct_reg[10] ? Push_Pop_Reg : Add_Off_SP) : Load_Addr; // Push/Pop Registers : Add Offset to SP : Load Address
				3'b110: Inst_decoded = (instruct_reg[12:8] == 5'b11111) ? Interrupt_T : (instruct_reg[12] ? Cond_Branch : Multi_LS); // Software Interrupt : Conditional Branch : Multiple Load/Store
				3'b111: Inst_decoded = instruct_reg[12] ? L_Branch_Link : Uncon_Branch; // Long Branch with Link : Unconditional Branch
			endcase
		end
	end
end 

always @(posedge CLK) begin
	if (exception_take) begin // Exception Entry handler
		Inst_decoded_o	<= 0;
		instruct_dec	<= 0;

		Imm_Operand_f	 <= 0;
		Acumulate_f		 <= 0;
		Mult_Long_f		 <= 0;
		Sign_f			 <= 0;
		Byte_Word_f		 <= 0;
		HW_Byte_f		 <= 0;
		Load_f			 <= 0;
		Pre_Pos_Indx_f	 <= 0;
		Up_Down_f		 <= 0;
		Write_Back_f	 <= 0;
		L_PSR_UserMode_f <= 0;
		Link_f			 <= 0;
		Transf_len_f	 <= 0;
		Interrupt_f		 <= 0;
		PSR_sel_f		 <= 0;
		set_condition_f  <= 0;
        msr_write <= 0;
        msr_fields <= 0;
		H1_f			 <= 0;
		H2_f			 <= 0;
		SP_f			 <= 0;
		PC_LR_f			 <= 0;
		Low_High_off_f	 <= 0;
		Shifter_reg_f	 <= 0;
		signEx_f		 <= 0;
		wait_f			 <= 0;
			MAS		 		 <= thumb_state ? 2'b01 : 2'b10;

		Wr_Data_reg_en	<= 0;
		Reg_bank_en		<= 0;
		B_shifter_en	<= 0;
		Multiplier_reg_en <= 0;
		PSR_wr_en		<= 0;
		PSR_rd_en		<= 0;
		Writeback_en	<= 0;

		core_nRW <= 0;

			Addr_reg_sel <= Incrementer_bus;
		Bus_A_sel <= Rn;
		Bus_B_sel <= Rm;
		Wr_Data_reg_sel <= Reg_Bank;
		increment_sel   <= PC;
		alu_cin_sel		<= 0;

		pre_abort_pending  <= 0;
		data_abort_pending <= 0;

		cond_o 			 <= 4'b1110;
		opcode_o		 <= MOV;
		Rn_o			 <= 0;
		Rd_o			 <= 0;
		Rs_o			 <= 0;
		Rm_o			 <= 0;
		Imm_o			 <= 0;
		Shift_o			 <= 0;
		register_list	 <= 0;
		set_thumb_bit	 <= 0;

		exception_type  <= 0;
		exception_req   <= 0;
		exception_entry <= 0;

		cycle_count 	<= 0;
		cycles_types	<= 0;

      	cycle_count    <= 4'b111; // 3 cycles: SPSR/LR save + vector fetch, 2 cycle refill
      	cycles_types   <= {S,S,I};

		// SPSR_<new_mode> <= CPSR;
		PSR_wr_en <= 1;
		PSR_sel_f <= 1;

		// LR_<next_mode> <= PC
		Link_f	  <= 1; 

		Inst_decoded_o  <= exception;
      	exception_type  <= exception_type_w;
		exception_req   <= 1'b1;
		exception_entry <= 1'b1;
		exception_rst   <= RST_r;

		exc_I_set <= 1;
		exc_F_set <= fiq_pending | RST_r;

		// Writes to Addr_reg and PC the exception vector addr
		Reg_bank_en  <= 1;
	    Addr_reg_sel <= ALU_bus;
	    opcode_o     <= MOV;
	    Bus_B_sel    <= Immediate;
		Rd_o		 <= 4'b1111;
	    Imm_o        <= {19'b0, exception_type_w, 2'b00};
	end else if (~pipeline_halt_r && ~special_flow[1]) begin
		Inst_decoded_o	<= Inst_decoded;
		instruct_dec	<= arm_empty_list ? (instruct_reg | 32'h00008000) : instruct_reg;

		Imm_Operand_f	 <= 0;
		Acumulate_f		 <= 0;
		Mult_Long_f		 <= 0;
		Sign_f			 <= 0;
		Byte_Word_f		 <= 0;
		HW_Byte_f		 <= 0;
		Load_f			 <= 0;
		Pre_Pos_Indx_f	 <= 0;
		Up_Down_f		 <= 0;
		Write_Back_f	 <= 0;
		L_PSR_UserMode_f <= 0;
		Link_f			 <= 0;
		Transf_len_f	 <= 0;
		Interrupt_f		 <= 0;
		PSR_sel_f		 <= 0;
		set_condition_f  <= 0;
        msr_write <= 0;
        msr_fields <= 0;
		H1_f			 <= 0;
		H2_f			 <= 0;
		SP_f			 <= 0;
		PC_LR_f			 <= 0;
		Low_High_off_f	 <= 0;
		Shifter_reg_f	 <= 0;
		signEx_f		 <= 0;
		wait_f			 <= 0;
		MAS		 		 <= thumb_state ? 2'b01 : 2'b10;

		Wr_Data_reg_en	<= 0;
		Reg_bank_en		<= 0;
		B_shifter_en	<= 0;
		Multiplier_reg_en <= 0;
		PSR_wr_en		<= 0;
		PSR_rd_en		<= 0;
		Writeback_en	<= 0;

		core_nRW <= 0;

			Addr_reg_sel <= Incrementer_bus;
		Bus_A_sel <= Rn;
		Bus_B_sel <= Rm;
		Wr_Data_reg_sel <= Reg_Bank;
		increment_sel <= PC;
		alu_cin_sel	  <= 0;

		pre_abort_pending <= ~ABORT_r;
		data_abort_pending <= 0;

		cond_o 			 <= thumb_state ? ((Inst_decoded == Cond_Branch) ? instruct_reg[11:8] : 4'b1110) : instruct_reg[31:28];
		opcode_o		 <= MOV;
		Rn_o			 <= 0;
		Rd_o			 <= 0;
		Rs_o			 <= 0;
		Rm_o			 <= 0;
		Imm_o			 <= 0;
		Shift_o			 <= 0;
		register_list	 <= 0;
		set_thumb_bit	 <= 0;

		exception_type  <= exception_type_w;
		exception_req   <= 0;
		exception_entry <= 0;
		exception_rst   <= 0;

		exc_I_set 		<= 0;
		exc_F_set 		<= 0;

		cycle_count 	<= cycle_count >> 1;
		cycles_types	<= cycles_types >> 2;
		if (cond_valid) begin
			case (Inst_decoded)
			// ARM Instructions
				DP: begin
					if (dp_writes_pc_reg) begin
						cycle_count <= arm_register_shift_decode ? 4'b1111 : 3'b111;
						cycles_types <= arm_register_shift_decode ? {S,S,N,I} : {S,S,N};
					end else if (arm_register_shift_decode) begin
						cycle_count <= 2'b11;
						cycles_types <= {S,I};
					end else begin
						cycle_count <= 1'b0;
						cycles_types <= 1'b0;
					end
					if (instruct_reg[20] && (instruct_reg[15:12] == 4'b1111))
						MAS <= SPSR[5] ? 2'b01 : 2'b10;

					set_condition_f <= instruct_reg[20];
					Imm_Operand_f	<= instruct_reg[25];
					Shifter_reg_f	<= instruct_reg[4];
	
					Reg_bank_en		<= arm_register_shift_decode ? 1'b0 :
									   (instruct_reg[24:21] == TST || instruct_reg[24:21] == TEQ || instruct_reg[24:21] == CMP || instruct_reg[24:21] == CMN) ? 1'b0 : 1'b1;
					B_shifter_en	<= 1;
					Bus_B_sel		<= instruct_reg[25] ? Immediate : Rm;
						Addr_reg_sel	<= (dp_writes_pc_reg &&
						                    !arm_register_shift_decode)
						                ? ALU_bus : Incrementer_bus;
					PSR_wr_en 		<= arm_register_shift_decode ? 1'b0 : instruct_reg[20];

					opcode_o		<= instruct_reg[24:21];
					Rn_o			<= instruct_reg[19:16];
					Rd_o			<= instruct_reg[15:12];
					Rs_o			<= instruct_reg[11:8];
					Rm_o			<= instruct_reg[3:0];
					Imm_o			<= instruct_reg[7:0];
					Shift_o			<= instruct_reg[25] ? instruct_reg[11:8] : instruct_reg[11:4];
				end
				MRS: begin
					PSR_sel_f		<= instruct_reg[22];
					
					Reg_bank_en		<= 1;
					PSR_rd_en		<= 1; // Rm <= CPSR
	
					opcode_o		<= MOV;
					Rd_o			<= instruct_reg[15:12];
				end
				MSR: begin
					Imm_Operand_f	<= instruct_reg[25];
					PSR_sel_f		<= instruct_reg[22];
					msr_write <= 1;
                    msr_fields <= {instruct_reg[19], instruct_reg[16]};
	
					B_shifter_en	<= 1;
					Bus_B_sel		<= instruct_reg[25] ? Immediate : Rm;
					PSR_wr_en		<= 1;
	
					opcode_o		<= MOV;
					Rm_o			<= instruct_reg[3:0];
					Imm_o			<= instruct_reg[7:0];
					Shift_o			<= instruct_reg[25] ? instruct_reg[11:8] : instruct_reg[11:4];
				end
				Mult: begin
					cycle_count		<= 2'b11;
					cycles_types	<= {S,I};

					opcode_o		<= MOV; // MOV initial mult result do Rd
					set_condition_f <= instruct_reg[20];
					Acumulate_f		<= instruct_reg[21];

					// Abus <= Rs_o and Bbus <= multiplier_o (Rm_o goes to Multiplier directly)				
					Bus_A_sel 		<= Rs;
					Bus_B_sel 		<= Multiplier_Lo;
					Reg_bank_en 	<= 0;
					Multiplier_reg_en <= 1;
					PSR_wr_en 		<= instruct_reg[20];

					Rd_o			<= instruct_reg[19:16];
					Rn_o			<= instruct_reg[15:12];
					Rs_o			<= instruct_reg[11:8];
					Rm_o			<= instruct_reg[3:0];
				end
				Mult_L: begin
					cycle_count		<= 3'b111;
					cycles_types	<= {S,I,I};

					opcode_o		<= MOV; // MOV initial mult result do Rd
					set_condition_f <= instruct_reg[20];
					Acumulate_f		<= instruct_reg[21];
					Mult_Long_f		<= instruct_reg[23];
					Sign_f			<= instruct_reg[22];
					set_multi_cycle	<= 1;

					// Abus <= Rs_o and Bbus <= multiplier_o (Multiplier receive Rm_o directly)				
					Bus_A_sel 		<= Rs;
					Bus_B_sel 		<= Multiplier_Lo;
					Reg_bank_en 	<= 0;
					Multiplier_reg_en <= 1;
					PSR_wr_en 		<= instruct_reg[20];

					Rd_o			<= instruct_reg[15:12];
					Rn_o			<= instruct_reg[15:12];
					Rs_o			<= instruct_reg[11:8];
					Rm_o			<= instruct_reg[3:0];
				end
				SD_Swap: begin
					cycle_count 	<= 4'b1111;
					cycles_types	<= {S,N,N,I};

					opcode_o		<= MOV;
					Byte_Word_f		<= instruct_reg[22];
					MAS				<= instruct_reg[22] ? 2'b00 : 2'b10;

					Wr_Data_reg_en	<= 1'b1;
					Addr_reg_sel	<= Rn_bus; // Addr_reg receives RN to read mem
					Bus_B_sel 		<= Data_reg_in;
					Wr_Data_reg_sel <= Reg_Bank;

					Rn_o			<= instruct_reg[19:16];
					Rd_o			<= instruct_reg[15:12];
					Rm_o			<= instruct_reg[3:0];
					Rs_o			<= instruct_reg[3:0];
				end
				BranchX: begin
					cycle_count 	<= 3'b111;
					cycles_types	<= {S,S,N};

					opcode_o		<= MOV; // MOV Rd, Rn
					set_thumb_bit	<= 1;
					Reg_bank_en		<= 1;
					Addr_reg_sel	<= ALU_bus; // Load the Addr with new PC

					Rd_o			<= 4'b1111;
					Rm_o			<= instruct_reg[3:0];
				end
				HW_LS: begin
					cycle_count		<= instruct_reg[20] ? ((instruct_reg[15:12] == 15) ? 5'b11111 : 3'b111) : 2'b11;
				cycles_types	<= instruct_reg[20] ? ((instruct_reg[15:12] == 15) ? {S,S,N,N,I} : {I,N,opcode_first_cycle}) : {N,opcode_first_cycle};

					opcode_o		<= instruct_reg[23] ? ADD : SUB; // Rn +- Imm (Offset)
					Sign_f			<= instruct_reg[6];
					HW_Byte_f		<= instruct_reg[5];
					Load_f			<= instruct_reg[20];
					Pre_Pos_Indx_f	<= instruct_reg[24];
					Up_Down_f		<= instruct_reg[23];
					Write_Back_f	<= instruct_reg[21];
				if (instruct_reg[20] &&
				    (instruct_reg[15:12] == 4'b1111))
					MAS				<= instruct_reg[5] ? 2'b01 : 2'b00;

					// Add/Sub Rn +- Offset into Addr register if pre indexing. The sum is always written into a Writeback_reg.
					// If post indexing, Addr register receives Rn through PC_bus
					Wr_Data_reg_en	<= ~instruct_reg[20];
					Addr_reg_sel	<= instruct_reg[24] ? ALU_bus : Rn_bus; // Addr_reg, if post indexing, receives Rn
					Bus_A_sel 		<= Rn;
					Bus_B_sel 		<= instruct_reg[22] ? Immediate : Rm;

					Rn_o			<= instruct_reg[19:16];
					Rd_o			<= instruct_reg[15:12];
					Rs_o			<= instruct_reg[15:12];
					Rm_o			<= instruct_reg[3:0];
					Imm_o			<= {instruct_reg[11:8], instruct_reg[3:0]};
				end
				SD_LS: begin
					cycle_count		<= instruct_reg[20] ? ((instruct_reg[15:12] == 15) ? 5'b11111 : 3'b111) : 2'b11;
				cycles_types	<= instruct_reg[20] ? ((instruct_reg[15:12] == 15) ? {S,N,I,N,opcode_first_cycle} : {I,N,opcode_first_cycle}) : {N,opcode_first_cycle};

					opcode_o		<= instruct_reg[23] ? ADD : SUB; // Rn +- Imm (Offset)
					Imm_Operand_f	<= ~instruct_reg[25];
					Byte_Word_f		<= instruct_reg[22];
					Load_f			<= instruct_reg[20];
					Pre_Pos_Indx_f	<= instruct_reg[24];
					Up_Down_f		<= instruct_reg[23];
					Write_Back_f	<= instruct_reg[21];
				if (instruct_reg[20] &&
				    (instruct_reg[15:12] == 4'b1111))
					MAS				<= instruct_reg[22] ? 2'b00 : 2'b10;

					// Add/Sub Rn +- Offset into Addr register if pre indexing. The sum is always written into a Writeback_reg.
					// If post indexing, Addr register receives Rn through PC_bus
					Wr_Data_reg_en	<= ~instruct_reg[20];
					B_shifter_en 	<= instruct_reg[25] ? 1'b1 : 1'b0;
					Addr_reg_sel	<= instruct_reg[24] ? ALU_bus : Rn_bus; // Addr_reg, if post indexing, receives Rn
					Bus_A_sel 		<= Rn;
					Bus_B_sel 		<= instruct_reg[25] ? Rm : Immediate;

					Rn_o			<= instruct_reg[19:16];
					Rd_o			<= instruct_reg[15:12];
					Rs_o			<= instruct_reg[15:12];
					Rm_o			<= instruct_reg[3:0];
					Imm_o			<= instruct_reg[11:0];
					Shift_o			<= instruct_reg[11:4];
				end
				Undf: begin
					//cycle_count		<= 4'b1111;
					//cycles_types	<= {S,S,I,N};
					
					// Undef instruction
					cycle_count    <= 4'b111; // 3 cycles: SPSR/LR save + vector fetch, 2 cycle refill
      				cycles_types   <= {S,S,I};

					// SPSR_<new_mode> <= CPSR;
					PSR_wr_en <= 1;
					PSR_sel_f <= 1;

					// LR_<next_mode> <= PC
					Link_f	  <= 1; 

					Inst_decoded_o  <= exception;
      				exception_type  <= 3'd1;
					exception_req   <= 1'b1;
					exception_entry <= 1'b1;
					exception_rst   <= RST_r;

					exc_I_set <= 1;
					exc_F_set <= 0;

					// Writes to Addr_reg and PC the exception vector addr
					Reg_bank_en  <= 1;
	    			Addr_reg_sel <= ALU_bus;
	    			opcode_o     <= MOV;
	    			Bus_B_sel    <= Immediate;
					Rd_o		 <= 4'b1111;
	    			Imm_o        <= {19'b0, 3'd1, 2'b00};
				end
				BD_LS: begin
					// Like the ARM7TDMI, every mode transfers the lowest register
					// at the lowest address and counts up: DA/DB start at
					// Rn - 4n (+4 for DA). The base is written back once, with
					// its final value, at the end of this first cycle; that is
					// when the first (lowest) register's store data is latched,
					// so an STM stores the old base only if Rn is lowest in the
					// list, and later LDM data overrides the writeback.
					cycle_count		<=	(instruct_reg[20] ? ((instruct_reg[15] || arm_empty_list) ? 4'b1111 : 4'b0011) : 1'b1) << (arm_empty_list ? 5'd1 : reg_list_ones) |
										((8'b0 | 1'b1) << (arm_empty_list ? 5'd1 : reg_list_ones))-1'b1;
					cycles_types	<=	(instruct_reg[20] && (instruct_reg[15] || arm_empty_list)) ? {S,N,N,I} : {N,opcode_first_cycle};

					opcode_o		<= instruct_reg[23] ? ADD : SUB; // Rn +- Imm (Offset)
					Load_f			<= instruct_reg[20];
					Pre_Pos_Indx_f	<= instruct_reg[24];
					Up_Down_f		<= 1'b1;
					Write_Back_f	<= instruct_reg[21];
					Writeback_en	<= instruct_reg[21];
					block_wb_delta	<= instruct_reg[23] ? {25'd0, block_count, 2'b00} : -{25'd0, block_count, 2'b00};
					L_PSR_UserMode_f<= instruct_reg[22];
					// LDM^ with r15 restores CPSR from SPSR on the r15 write.
					set_condition_f	<= instruct_reg[22] && instruct_reg[20] && (instruct_reg[15] || arm_empty_list);
					wait_f			<= 1;

					// First address: IA Rn, IB Rn + 4, DA Rn - 4n + 4, DB Rn - 4n.
					Wr_Data_reg_en	<= ~instruct_reg[20];
					Addr_reg_sel	<= (instruct_reg[24] || !instruct_reg[23]) ? ALU_bus : Rn_bus;
					Bus_A_sel 		<= Rn;
					Bus_B_sel 		<= Immediate;
					Wr_Data_reg_sel <= Reg_Bank;

					Rd_o			<= i0[3:0];
					Rn_o			<= instruct_reg[19:16];
					Rs_o			<= i0[3:0];
					Imm_o			<= instruct_reg[23] ? 24'd4 :
									   {17'd0, block_count, 2'b00} - (instruct_reg[24] ? 24'd0 : 24'd4);
					register_list	<= instruct_reg[20] ? i0 : i0 >> 4;
				end
				Branch: begin
					cycle_count		<= 3'b111;
					cycles_types	<= {S,S,N};

					Link_f			<= instruct_reg[24];
					signEx_f		<= instruct_reg[23];

					opcode_o		<= ADD; // PC := PC + Imm
					Reg_bank_en		<= 1;
					B_shifter_en	<= 1;
					Bus_B_sel		<= Immediate;
					Addr_reg_sel	<= ALU_bus;

					Rn_o			<= 4'b1111;
					Rd_o			<= 4'b1111;
					Imm_o			<= instruct_reg[23:0];
					Shift_o			<= 8'b00010000; // 2 bits Logical shift left
				end
				Co_Data_LS: begin
					Load_f			<= instruct_reg[20];
					Pre_Pos_Indx_f	<= instruct_reg[24];
					Up_Down_f		<= instruct_reg[23];
					Write_Back_f	<= instruct_reg[21];
					Transf_len_f	<= instruct_reg[22];

					Rn_o			<= instruct_reg[19:16];
					Rd_o			<= instruct_reg[15:12];
					Imm_o			<= instruct_reg[11:0]; // {CP#, Offset}
				end
				Co_Data_Op: begin

					opcode_o		<= instruct_reg[23:20]; // CD opc
					Rn_o			<= instruct_reg[19:16];
					Rd_o			<= instruct_reg[15:12];
					Rm_o			<= instruct_reg[3:0];
					Imm_o			<= instruct_reg[11:5]; // {CP#, CP}
				end
				Co_Reg_LS: begin
					Load_f			<= instruct_reg[20];

					opcode_o		<= instruct_reg[23:21]; // CD opc
					Rn_o			<= instruct_reg[19:16];
					Rd_o			<= instruct_reg[15:12];
					Rm_o			<= instruct_reg[3:0];
					Imm_o			<= instruct_reg[11:5]; // {CP#, CP}
				end
				Interrupt_A: begin
					// SWI instruction
					cycle_count    <= 4'b111; // 3 cycles: SPSR/LR save + vector fetch, 2 cycle refill
      				cycles_types   <= {S,S,I};

					// SPSR_<new_mode> <= CPSR;
					PSR_wr_en <= 1;
					PSR_sel_f <= 1;

					// LR_<next_mode> <= PC
					Link_f	  <= 1; 

					Inst_decoded_o  <= exception;
      				exception_type  <= 3'd2;
					exception_req   <= 1'b1;
					exception_entry <= 1'b1;
					exception_rst   <= RST_r;

					exc_I_set <= 1;
					exc_F_set <= 0;

					// Writes to Addr_reg and PC the exception vector addr
					Reg_bank_en  <= 1;
	    			Addr_reg_sel <= ALU_bus;
	    			opcode_o     <= MOV;
	    			Bus_B_sel    <= Immediate;
					Rd_o		 <= 4'b1111;
	    			Imm_o        <= {19'b0, 3'd2, 2'b00};
				end
				// Thumb Instructions
				Mv_Shift_Reg: begin
					set_condition_f <= 1;
					PSR_wr_en		<= 1;
					Reg_bank_en  	<= 1;
					B_shifter_en 	<= 1;

					opcode_o		<= MOV; // MOV
					Rd_o			<= instruct_reg[2:0];
					Rm_o			<= instruct_reg[5:3]; // Rs in datasheet
					Shift_o			<= {instruct_reg[10:6], instruct_reg[12:11], 1'b0}; // {Offset, shift type, shift immediate sel}
				end
				Add_Sub: begin
					Imm_Operand_f 	<= instruct_reg[10];
					set_condition_f <= 1;	
					PSR_wr_en		<= 1;
					Reg_bank_en  	<= 1;
					Bus_B_sel 		<= instruct_reg[10] ? Immediate : Rm;

					opcode_o		<= instruct_reg[9] ? SUB : ADD; // SUB : ADD
					Rd_o			<= instruct_reg[2:0];
					Rn_o			<= instruct_reg[5:3]; // Rs in datasheet
					Rm_o			<= instruct_reg[8:6]; // Rn in datasheet
					Imm_o			<= instruct_reg[8:6];
				end
				Imm_Op: begin
					case (instruct_reg[12:11])
						'b00: opcode_o <= MOV; // MOV
						'b01: opcode_o <= CMP; // CMP
						'b10: opcode_o <= ADD; // ADD
						'b11: opcode_o <= SUB; // SUB
					endcase

					set_condition_f <= 1;
					PSR_wr_en		<= 1;
					Reg_bank_en  	<= (instruct_reg[12:11] != 2'b01);
					Bus_B_sel 		<= Immediate;

					Rd_o			<= instruct_reg[10:8];
					Rn_o			<= instruct_reg[10:8]; // Rs in datasheet
					Imm_o			<= instruct_reg[7:0];
				end
				Alu_OP: begin
					Reg_bank_en <= 1;
					if (thumb_register_shift_decode) begin
						cycle_count <= 2'b11;
						cycles_types <= {S,I};
						Reg_bank_en <= 0;
					end
					case (instruct_reg[9:6])
						4'd0: opcode_o <= AND;
						4'd1: opcode_o <= EOR;
						4'd2: begin // LSL
							opcode_o 	 <= MOV;
							B_shifter_en <= 1;
							Rs_o	 	 <= instruct_reg[5:3];
							Shift_o		 <= {5'b0, 2'b00, 1'b1}; // {Offset, shift type, shift immediate sel}
						end
						4'd3: begin // LSR
							opcode_o 	 <= MOV;
							B_shifter_en <= 1;
							Rs_o	 	 <= instruct_reg[5:3];
							Shift_o		 <= {5'b0, 2'b01, 1'b1}; // {Offset, shift type, shift immediate sel}
						end
						4'd4: begin // ASR
							opcode_o 	 <= MOV;
							B_shifter_en <= 1;
							Rs_o	 	 <= instruct_reg[5:3];
							Shift_o		 <= {5'b0, 2'b10, 1'b1}; // {Offset, shift type, shift immediate sel}
						end
						4'd5: opcode_o <= ADC;
						4'd6: opcode_o <= SBC;
						4'd7: begin // ROR
							opcode_o 	 <= MOV;
							B_shifter_en <= 1;
							Rs_o	 	 <= instruct_reg[5:3];
							Shift_o		 <= {5'b0, 2'b11, 1'b1}; // {Offset, shift type, shift immediate sel}
						end
						4'd8: begin
							opcode_o <= TST;
							Reg_bank_en <= 0;
						end
						4'd9: begin // NEG Rd, Rs = RSB Rd, Rs, #0
							opcode_o  <= RSB;
							Bus_B_sel <= Immediate; // Imm_o defaults to 0
						end
						4'd10: begin
							opcode_o <= CMP;
							Reg_bank_en <= 0;
						end
						4'd11: begin
							opcode_o <= CMN;
							Reg_bank_en <= 0;
						end
						4'd12: opcode_o <= ORR;
						4'd13: begin // Multiplication
							cycle_count		<= 2'b11;
							cycles_types	<= {S,I};
						
							opcode_o 		<= MOV;
							Bus_A_sel 		<= Rn;
							Bus_B_sel 		<= Multiplier_Lo;
							Multiplier_reg_en <= 1;
							Reg_bank_en 	<= 0;
						end
						4'd14: opcode_o <= BIC;
						4'd15: opcode_o <= MVN;
					endcase
					
					set_condition_f <= 1;
					PSR_wr_en		<= !thumb_register_shift_decode;

					Rd_o			<= instruct_reg[2:0];
					Rn_o			<= (instruct_reg[9:6] == 4'd9) ? instruct_reg[5:3] : instruct_reg[2:0];
					Rm_o			<= ((instruct_reg[9:6] == 4'd2) ||
									(instruct_reg[9:6] == 4'd3) ||
									(instruct_reg[9:6] == 4'd4) ||
									(instruct_reg[9:6] == 4'd7))
									? instruct_reg[2:0] : instruct_reg[5:3];
				end
				Hi_op_BranchX: begin
					H1_f			<= instruct_reg[7];
					H2_f			<= instruct_reg[6];
					
					Rd_o			<= instruct_reg[7] ? instruct_reg[2:0]+4'd8 : instruct_reg[2:0]; // Hd/Rd
					Rn_o			<= instruct_reg[7] ? instruct_reg[2:0]+4'd8 : instruct_reg[2:0]; // Hd/Rd in datasheet
					Rm_o			<= instruct_reg[6] ? instruct_reg[5:3]+4'd8 : instruct_reg[5:3]; // Hs/Rs in datasheet

					case (instruct_reg[9:8])
						2'b00: begin
							opcode_o <= ADD;
							Reg_bank_en <= 1;
							if (instruct_reg[7] && (instruct_reg[2:0] == 3'b111)) begin
								cycle_count 	<= 3'b111;
								cycles_types	<= {S,S,N};
								Addr_reg_sel	<= ALU_bus;
							end
						end
						2'b01: begin
							set_condition_f <= 1;
							PSR_wr_en		<= 1;
							opcode_o <= CMP;
						end
						2'b10: begin
							opcode_o <= MOV;
							Reg_bank_en <= 1;
							if (instruct_reg[7] && (instruct_reg[2:0] == 3'b111)) begin
								cycle_count 	<= 3'b111;
								cycles_types	<= {S,S,N};
								Addr_reg_sel	<= ALU_bus;
							end
						end
						2'b11: begin							
							cycle_count 	<= 3'b111;
							cycles_types	<= {S,S,N};
							
							opcode_o 		<= MOV;
							set_thumb_bit	<= 1;
							Reg_bank_en		<= 1;
							Addr_reg_sel	<= ALU_bus; // Load the Addr with new PC
							
							Rd_o 			<= 4'b1111;
						end
					endcase
				end
				Pc_r_L: begin
					cycle_count		<= 3'b111;
				cycles_types	<= {I,N,opcode_first_cycle};

					opcode_o		<= ADD; // Rn + Rm (Offset)
				Addr_reg_sel	<= ALU_bus;
				Bus_A_sel 		<= Rn;
				Bus_B_sel 		<= Immediate;
				Rd_o			<= instruct_reg[10:8];
					Rn_o			<= 4'b1111;
					Imm_o			<= {instruct_reg[7:0], 2'b00};
				end
				LS_Reg_Off: begin
					cycle_count		<= instruct_reg[11] ? 3'b111 : 2'b11;
				cycles_types	<= instruct_reg[11] ? {I,N,opcode_first_cycle} : {N,opcode_first_cycle};

					opcode_o		<= ADD; // Rn + Rm (Offset)
					Wr_Data_reg_en	<= ~instruct_reg[11];
					Addr_reg_sel	<= ALU_bus;
					Bus_A_sel 		<= Rn;
					Bus_B_sel 		<= Rm;

				Load_f 			<= instruct_reg[11];
				Byte_Word_f 	<= instruct_reg[10];
				Rd_o			<= instruct_reg[2:0];
					Rn_o			<= instruct_reg[5:3];
					Rm_o			<= instruct_reg[8:6];
					Rs_o			<= instruct_reg[2:0];
				end
				LS_SignEx_HW: begin
					cycle_count		<= (instruct_reg[11] || instruct_reg[10]) ? 3'b111 : 2'b11;
				cycles_types	<= instruct_reg[11] || instruct_reg[10] ? {I,N,opcode_first_cycle} : {N,opcode_first_cycle};

					opcode_o		<= ADD; // Rn + Rm (Offset)
					Wr_Data_reg_en	<= ~instruct_reg[11];
					Addr_reg_sel	<= ALU_bus;
					Bus_A_sel 		<= Rn;
					Bus_B_sel 		<= Rm;

				HW_Byte_f		<= ~(~instruct_reg[11] && instruct_reg[10]);
				Load_f 			<= instruct_reg[11] || instruct_reg[10];
				Sign_f			<= instruct_reg[10];
				Rn_o			<= instruct_reg[8:6];
					Rd_o			<= instruct_reg[2:0];
					Rm_o			<= instruct_reg[5:3];
					Rs_o			<= instruct_reg[2:0];
				end
				LS_Imm_Off: begin
					cycle_count		<= instruct_reg[11] ? 3'b111 : 2'b11;
				cycles_types	<= instruct_reg[11] ? {I,N,opcode_first_cycle} : {N,opcode_first_cycle};

					opcode_o		<= ADD; // Rn + Imm (Offset)
					Wr_Data_reg_en	<= ~instruct_reg[11];
					Addr_reg_sel	<= ALU_bus;
					Bus_A_sel 		<= Rn;
					Bus_B_sel 		<= Immediate;

				Load_f 			<= instruct_reg[11];
				Byte_Word_f 	<= instruct_reg[12];
				Rd_o			<= instruct_reg[2:0];
					Rn_o			<= instruct_reg[5:3];
					Imm_o			<= instruct_reg[12] ? instruct_reg[10:6] : {instruct_reg[10:6], 2'b00};
					Rs_o			<= instruct_reg[2:0];
				end
				HW_LS_T: begin
					cycle_count		<= instruct_reg[11] ? 3'b111 : 2'b11;
				cycles_types	<= instruct_reg[11] ? {I,N,opcode_first_cycle} : {N,opcode_first_cycle};

					opcode_o		<= ADD; // Rn + Imm (Offset)
					Wr_Data_reg_en	<= ~instruct_reg[11];
					Addr_reg_sel	<= ALU_bus;
					Bus_A_sel 		<= Rn;
					Bus_B_sel 		<= Immediate;

				Load_f 			<= instruct_reg[11];
				Rd_o			<= instruct_reg[2:0];
					Rn_o			<= instruct_reg[5:3];
					Imm_o			<= {instruct_reg[10:6], 1'b0};
					Rs_o			<= instruct_reg[2:0];
				end
				SP_rel_LS: begin
					cycle_count		<= instruct_reg[11] ? 3'b111 : 2'b11;
				cycles_types	<= instruct_reg[11] ? {I,N,opcode_first_cycle} : {N,opcode_first_cycle};

					opcode_o		<= ADD; // Rn + Imm (Offset)
					Wr_Data_reg_en	<= ~instruct_reg[11];
					Addr_reg_sel	<= ALU_bus;
					Bus_A_sel 		<= Rn;
					Bus_B_sel 		<= Immediate;

				Load_f 			<= instruct_reg[11];
				Rd_o			<= instruct_reg[10:8];
					Rn_o			<= 4'b1101; // R13
					Imm_o			<= {instruct_reg[7:0], 2'b00};
					Rs_o			<= instruct_reg[10:8];
				end
				Load_Addr: begin
					opcode_o		<= ADD; // Rn + Imm (Offset)
					Reg_bank_en 	<= 1;
					Bus_A_sel 		<= Rn;
					Bus_B_sel 		<= Immediate;

					Rd_o			<= instruct_reg[10:8];
					Rn_o			<= instruct_reg[11] ? 4'b1101 : 4'b1111; // R13 : R15
					Imm_o			<= {instruct_reg[7:0], 2'b00};
				end
				Add_Off_SP: begin
					opcode_o		<= instruct_reg[7] ? SUB : ADD;
					Reg_bank_en 	<= 1;
					Bus_A_sel 		<= Rn;
					Bus_B_sel 		<= Immediate;

					Rd_o			<= 4'b1101; // R13
					Rn_o			<= 4'b1101; // R13
					Imm_o			<= {instruct_reg[6:0], 2'b00};
				end
				Push_Pop_Reg: begin
					// Format 14: PUSH (L=0, bit11=0) -> STMFD SP~, {Rlist, [LR]} (pre-decrement)
					//            POP  (L=1, bit11=1) -> LDMFD SP~, {Rlist, [PC]} (post-increment)
					// Number of transfers = popcount(bits[7:0]) + (R bit ? 1 : 0).
					// LR/PC is appended at the end of the chain via the i8 slot (see i0 chain below).
					cycle_count		<=	(instruct_reg[11] ? (instruct_reg[8] ? 4'b1111 : 4'b0011) : 1'b1)
												<< (thumb_reg_list_ones + instruct_reg[8])
											| (((20'b0 | 1'b1) << (thumb_reg_list_ones + instruct_reg[8])) - 1'b1);
					cycles_types	<=	(instruct_reg[11] && instruct_reg[8]) ? {S,N,N,I} : {N,opcode_first_cycle};

					opcode_o		<= instruct_reg[11] ? ADD : SUB; // POP=ADD up, PUSH=SUB down
					Load_f			<= instruct_reg[11];
					Up_Down_f		<= instruct_reg[11];   // POP=up, PUSH=down
					Pre_Pos_Indx_f	<= ~instruct_reg[11];  // PUSH=pre-decrement, POP=post-increment
					Write_Back_f	<= 1;
					PC_LR_f			<= instruct_reg[8];
					wait_f			<= 1;
					if (instruct_reg[11] && instruct_reg[8])
						MAS				<= 2'b10;

					Wr_Data_reg_en	<= ~instruct_reg[11]; // PUSH (L=0): latch register data for store
					Addr_reg_sel	<= instruct_reg[11] ? Rn_bus : ALU_bus;
					Bus_A_sel		<= Rn;
					Bus_B_sel		<= Immediate;
					Wr_Data_reg_sel	<= Reg_Bank;

					Rn_o			<= 4'b1101; // R13 (SP)
					Rd_o			<= i0[3:0];
					Rs_o			<= i0[3:0];
					Imm_o			<= 24'd4;
					register_list	<= instruct_reg[11] ? i0 : (i0 >> 4);
				end
				Multi_LS: begin
					// Format 15: LDMIA/STMIA Rb~, {Rlist}. bit11=L, bits[10:8]=Rb, bits[7:0]=Rlist.
					// Always post-increment, write-back, user-mode (S=0). PC cannot be in Rlist.
					cycle_count		<=	(instruct_reg[11] ? 4'b0011 : 1'b1) << thumb_reg_list_ones
											| (((20'b0 | 1'b1) << thumb_reg_list_ones) - 1'b1);
					cycles_types	<=	{N,opcode_first_cycle};

					opcode_o		<= ADD; // post-increment
					Load_f			<= instruct_reg[11];
					Up_Down_f		<= 1'b1;
					Pre_Pos_Indx_f	<= 1'b0;
					Write_Back_f	<= 1'b1;
					wait_f			<= 1;

					Wr_Data_reg_en	<= ~instruct_reg[11]; // STMIA (L=0): latch register data for store
					Addr_reg_sel	<= Rn_bus; // first cycle: load addr from Rb
					Bus_A_sel		<= Rn;
					Bus_B_sel		<= Immediate;
					Wr_Data_reg_sel	<= Reg_Bank;

					Rn_o			<= {1'b0, instruct_reg[10:8]}; // Rb (R0..R7)
					Rd_o			<= i0[3:0];
					Rs_o			<= i0[3:0];
					Imm_o			<= 24'd4;
					register_list	<= instruct_reg[11] ? i0 : (i0 >> 4);
				end
				Cond_Branch: begin
					// Format 16: B<cond> label, PC := PC + (SOffset8 << 1)
					// cond_o was already loaded from instruct_reg[11:8] in the prologue;
					// the cond wire above feeds cond_valid so the case body only runs when taken.
					cycle_count		<= 3'b111;
					cycles_types	<= {S,S,N};

					opcode_o		<= ADD;
					Reg_bank_en		<= 1;
					Bus_B_sel		<= Immediate;
					Addr_reg_sel	<= ALU_bus;
					signEx_f <= 1;

					Rn_o			<= 4'b1111;
					Rd_o			<= 4'b1111;
					Imm_o			<= {{15{instruct_reg[7]}}, instruct_reg[7:0], 1'b0}; // sign-extend 8b -> 24b
				end
				Interrupt_T: begin
					// Format 17: SWI Value8 (mirrors ARM Interrupt_A timing)
					//cycle_count 	<= 3'b111;
					//cycles_types	<= {S,S,N};
					cycle_count    <= 4'b111; // 3 cycles: SPSR/LR save + vector fetch, 2 cycle refill
					cycles_types   <= {S,S,I};

					// SPSR_<new_mode> <= CPSR;
					PSR_wr_en <= 1;
					PSR_sel_f <= 1;

					// LR_<next_mode> <= PC
					Link_f	  <= 1; 

					Inst_decoded_o  <= exception;
      				exception_type  <= 3'd2;
					exception_req   <= 1'b1;
					exception_entry <= 1'b1;
					exception_rst   <= RST_r;

					exc_I_set <= 1;
					exc_F_set <= 0;

					// Writes to Addr_reg and PC the exception vector addr
					Reg_bank_en  <= 1;
	    			Addr_reg_sel <= ALU_bus;
	    			opcode_o     <= MOV;
	    			Bus_B_sel    <= Immediate;
					Rd_o		 <= 4'b1111;
	    			Imm_o        <= {19'b0, 3'd2, 2'b00};
				end
				Uncon_Branch: begin
					// Format 18: B label, PC := PC + (Offset11 << 1, sign-extended)
					cycle_count		<= 3'b111;
					cycles_types	<= {S,S,N};

					opcode_o		<= ADD;
					Reg_bank_en		<= 1;
					Bus_B_sel		<= Immediate;
					Addr_reg_sel	<= ALU_bus;
					signEx_f <= 1;

					Rn_o			<= 4'b1111;
					Rd_o			<= 4'b1111;
					Imm_o			<= {{12{instruct_reg[10]}}, instruct_reg[10:0], 1'b0}; // sign-extend 11b -> 24b
				end
				L_Branch_Link: begin
					// Format 19: BL label, two-instruction pair (16-bit each).
					// H=0 (bit11=0): LR := PC + (signed_offset << 12). Single-cycle DP-style ADD.
					// H=1 (bit11=1): tmp := next_PC; PC := LR + (offset << 1); LR := tmp | 1 (Thumb return).
					Low_High_off_f	<= instruct_reg[11];
					Link_f			<= instruct_reg[11]; // on H=1, reg_bank captures next_PC into LR

					Reg_bank_en		<= 1;
					//B_shifter_en	<= 1;
					Bus_B_sel		<= Immediate;
					signEx_f 		<= 1;

					opcode_o		<= ADD;
					// OffsetHigh is signed; OffsetLow is the unsigned low part of the same displacement.
					//Shift_o			<= instruct_reg[11] ? 8'b00001000 : 8'b01100000; // H=1: LSL #1, H=0: LSL #12

					if (instruct_reg[11]) begin
						// H=1: PC = LR + (offset << 1). Flush pipeline like ARM Branch.
						cycle_count		<= 3'b111;
						cycles_types	<= {S,S,N};
						Addr_reg_sel	<= ALU_bus;
						//Writeback_en 	<= 1;
						Rn_o			<= 4'b1110; // LR
						Rd_o			<= 4'b1111; // PC
						Imm_o			<= {12'b0, instruct_reg[10:0], 1'b0};
					end else begin
						// H=0: LR = PC + (offset << 12). Plain DP write, no pipeline flush.
						Rn_o			<= 4'b1111; // PC
						Rd_o			<= 4'b1110; // LR
						Imm_o			<= {instruct_reg[10], instruct_reg[10:0], {12{1'b0}}};
					end
				end
				default: begin
				end
			endcase
		end
	end else if (special_flow[0]) begin
		cycle_count 	<= cycle_count >> 1;
		cycles_types	<= cycles_types >> 2;
		// Block loads have a variable number of sequential data beats.
		// Insert their internal completion cycle after the last data beat.
		if (normal_block_load && (cycle_count == 3))
			cycles_types <= I;
		if (normal_block_load && wait_f)
			MAS <= 2'b10;
		if (cycle_count[2:1] == 2'b01) pre_abort_pending <= ~ABORT_r;
		case (Inst_decoded_o)
			DP: begin
				if (arm_register_shift_active) begin
					if (cycles_types[1:0] == I) begin
						Reg_bank_en <= (instruct_dec[24:21] == TST ||
						                instruct_dec[24:21] == TEQ ||
						                instruct_dec[24:21] == CMP ||
						                instruct_dec[24:21] == CMN) ? 1'b0 : 1'b1;
						PSR_wr_en <= instruct_dec[20];
						Addr_reg_sel <= dp_writes_pc_dec
						                ? ALU_bus : Incrementer_bus;
					end else begin
						Reg_bank_en <= 0;
						PSR_wr_en <= 0;
						Addr_reg_sel <= Incrementer_bus;
					end
				end else begin
					Reg_bank_en <= 0;
					PSR_wr_en <= 0;
					Addr_reg_sel <= Incrementer_bus;
				end
			end
			Mult: begin
				Multiplier_reg_en <= 0;
				Reg_bank_en <= 1;
				if (Acumulate_f) begin
					opcode_o <= ADD; // ADD Multi Result + Rn
					Bus_A_sel <= Rn;
				end
			end
			Mult_L: begin
				Multiplier_reg_en <= 0;
				Reg_bank_en <= 1;
				if (Acumulate_f) begin
					opcode_o <= ADD; // ADD Multi Result + Rn
					Bus_A_sel <= Rn;
				end
				if (cycle_count[2:1] == 2'b01) begin
					Bus_B_sel <= Multiplier_Hi;
					Rd_o <= instruct_dec[19:16];
					Rn_o <= instruct_dec[19:16];
					if (Acumulate_f) begin
						opcode_o	<= ADC;
						alu_cin_sel <= 1;
					end
				end
			end
			SD_Swap: begin
				Wr_Data_reg_en	<= 0;
				Reg_bank_en 	<= 0;
				core_nRW 		<= 0;
				data_abort_pending <= ~ABORT_r;

				if (cycle_count[3:2] == 2'b01) begin
					Reg_bank_en  <= 1;
					core_nRW 	 <= 1;
					Addr_reg_sel <= PC_bus;
				end else if (cycle_count[2:1] == 2'b01) begin
					MAS <= 2'b10;
					Addr_reg_sel <= Incrementer_bus;
				end
			end
			BranchX: begin
				Reg_bank_en		<= 0;
				B_shifter_en	<= 0;
				set_thumb_bit	<= 0;
				Addr_reg_sel 	<= Incrementer_bus;
				MAS				<= bx_target_thumb ? 2'b01 : 2'b10;
			end
			Branch: begin
				Link_f			<= 0;
				Reg_bank_en		<= 0;
				B_shifter_en	<= 0;
				Addr_reg_sel 	<= Incrementer_bus;
			end
			HW_LS: begin
				//Writeback_en <= Pre_Pos_Indx_f ? (Write_Back_f ? 1'b1 : 1'b0) : 1'b1;
				data_abort_pending <= ~ABORT_r;
				if (instruct_dec[15:12] == 4'b1111 && Load_f) begin
					case (cycle_count[4:0])
						5'b01111: begin
							opcode_o <= MOV; // Mov Rd <- Data_reg_in
							Reg_bank_en <= 1;
							Writeback_en <= 0;
							B_shifter_en <= 0;					
							Bus_B_sel <= Data_reg_in;
						end
						5'b00111: begin
							// Load pipeline with new instructions after branch
							Reg_bank_en <= 0;
							Writeback_en <= 0;
							Addr_reg_sel <= PC_bus;
						end
						5'b00011: begin
							Writeback_en <= 0;
							Addr_reg_sel <= Incrementer_bus;
						end
						default: begin
						end
					endcase
				end else if (Load_f) begin
					MAS <= HW_Byte_f ? 2'b01 : 2'b00;
					Addr_reg_sel <= PC_bus;
					Reg_bank_en <= Pre_Pos_Indx_f ? (Write_Back_f ? 1'b1 : 1'b0) : 1'b1;
					Rd_o <= Rn_o;
					if (cycle_count[2:1] == 2'b01) begin
						opcode_o <= MOV; // Mov Rd <- Data_reg_in
						MAS <= 2'b10;
						Reg_bank_en <= 1;
						Writeback_en <= 0;
						B_shifter_en <= 0;
						Addr_reg_sel <= Incrementer_bus;
						Bus_B_sel <= Data_reg_in;
						Rd_o <= Rs_o;
					end
				end else if (~Load_f) begin
					core_nRW <= 1;
					MAS <= HW_Byte_f ? 2'b01 : 2'b00;
					Writeback_en <= 0;
					Addr_reg_sel <= PC_bus;
					if (cycle_count[2:1] == 2'b01) begin
						Reg_bank_en <= Pre_Pos_Indx_f ? (Write_Back_f ? 1'b1 : 1'b0) : 1'b1;
						Rd_o <= Rn_o;
					end
				end
			end
			SD_LS: begin
				//Writeback_en <= Pre_Pos_Indx_f ? (Write_Back_f ? 1'b1 : 1'b0) : 1'b1;
				data_abort_pending <= ~ABORT_r;
				if (instruct_dec[15:12] == 4'b1111 && Load_f) begin
					case (cycle_count[4:0])
						5'b11111: begin
							// Base writeback (Rn +- offset, still on the ALU) during
							// the data cycle, as a normal load does.
							Reg_bank_en <= Pre_Pos_Indx_f ? (Write_Back_f ? 1'b1 : 1'b0) : 1'b1;
							Rd_o <= Rn_o;
						end
						5'b01111: begin
							opcode_o <= MOV; // Mov Rd <- Data_reg_in
							Writeback_en <= 0;
							Reg_bank_en  <= 1;
							B_shifter_en <= 0;					
							Bus_B_sel <= Data_reg_in;
							Rd_o <= Rs_o; // r15
							// The loaded PC (MOV result) is the refill address. A
							// post-indexed load still had Rn_bus selected here.
							Addr_reg_sel <= ALU_bus;
						end
						5'b00111: begin
							// Load pipeline with new instructions after branch
							Reg_bank_en  <= 0;
							Writeback_en <= 0;
							Addr_reg_sel <= Incrementer_bus;
						end
						5'b00011: begin
							Writeback_en <= 0;
							Addr_reg_sel <= Incrementer_bus;
						end
						default: begin
						end
					endcase
				end else if (Load_f) begin
					MAS <= Byte_Word_f ? 2'b00 : 2'b10;
					Addr_reg_sel <= PC_bus;
					Reg_bank_en <= Pre_Pos_Indx_f ? (Write_Back_f ? 1'b1 : 1'b0) : 1'b1;
					Rd_o <= Rn_o;
					if (cycle_count[2:1] == 2'b01) begin
						opcode_o <= MOV; // Mov Rd <- Data_reg_in
						MAS <= 2'b10;
						Reg_bank_en <= 1;
						Writeback_en <= 0;
						B_shifter_en <= 0;
						Wr_Data_reg_en <= 0;
						Addr_reg_sel <= Incrementer_bus;
						Bus_B_sel <= Data_reg_in;
						Rd_o <= Rs_o;
					end
				end else if (~Load_f) begin
					core_nRW <= 1;
					MAS <= Byte_Word_f ? 2'b00 : 2'b10;
					Addr_reg_sel <= PC_bus;
					if (cycle_count[2:1] == 2'b01) begin
						Reg_bank_en <= Pre_Pos_Indx_f ? (Write_Back_f ? 1'b1 : 1'b0) : 1'b1;
						Rd_o <= Rn_o;
					end
				end
			end
			BD_LS: begin
				// The base was written back in the first cycle (see decode).
				Writeback_en <= 1'b0;
				PSR_wr_en <= 1'b0;
				Addr_reg_sel <= Incrementer_bus;
				increment_sel <= Address_reg;
				wait_f <= 0;

				if (Load_f && ~wait_f) begin
					opcode_o <= MOV; // Mov Rd <- Data_reg_in
					Reg_bank_en <= 1;
					B_shifter_en <= 0;
					Bus_B_sel <= Data_reg_in;
					Rd_o <= register_list[3:0];
					register_list <= register_list >> 4;
					PSR_wr_en <= L_PSR_UserMode_f && (register_list[3:0] == 4'd15);
				end else if (~Load_f) begin
					Rs_o <= register_list[3:0];
					register_list <= register_list >> 4;
					core_nRW <= 1;
				end

				if (cycle_count[4:3] == 2'b01 && instruct_dec[15] && Load_f) begin
					// Lists run in ascending order, so PC is loaded last and the
					// target is on the ALU now.
					Addr_reg_sel <= ALU_bus;
				end else if ((cycle_count[3:2] == 2'b01) && Load_f) begin
					if (instruct_dec[15] && Load_f) increment_sel <= PC;
					Addr_reg_sel <= (instruct_dec[15] && Load_f) ? Incrementer_bus : PC_bus;
					Reg_bank_en <= Load_f ? (instruct_dec[15] ? 1'b0 : 1'b1) : 1'b0;
					Wr_Data_reg_en <= 0;
				end else if (cycle_count[2:1] == 2'b01) begin
					core_nRW <= Load_f ? 1'b0 : 1'b1;
					Reg_bank_en <= Load_f ? (instruct_dec[15] ? 1'b0 : 1'b1) : 1'b0;
					Writeback_en <= 0;
					Wr_Data_reg_en <= 0;
					Addr_reg_sel <= Incrementer_bus;
					increment_sel <= PC;
					data_abort_pending <= ~ABORT_r;
				end
			end
			Alu_OP: begin
				Multiplier_reg_en <= 0;
				Reg_bank_en <= 1;
				if (thumb_register_shift_active)
					PSR_wr_en <= 1;
			end
			Hi_op_BranchX: begin
				Reg_bank_en		<= 0;
				set_thumb_bit	<= 0;
				Addr_reg_sel 	<= Incrementer_bus;
				// Only BX may leave Thumb; ADD/MOV to PC keep halfword refills.
				MAS				<= (thumb_hi_pc_write || bx_target_thumb) ? 2'b01 : 2'b10;
			end
			Pc_r_L: begin
				MAS <= 2'b10;
				Addr_reg_sel <= PC_bus;
				if (cycle_count[2:1] == 2'b01) begin
					opcode_o <= MOV; // Mov Rd <- Data_reg_in
					MAS		 <= 2'b01;
					Reg_bank_en <= 1;
					Addr_reg_sel <= Incrementer_bus;
					Bus_B_sel <= Data_reg_in;
				end
			end
			LS_Reg_Off: begin
				data_abort_pending <= ~ABORT_r;
				if (Load_f) begin
					MAS <= Byte_Word_f ? 2'b00 : 2'b10;
					Addr_reg_sel <= PC_bus;
					Rd_o <= Rn_o;
					if (cycle_count[2:1] == 2'b01) begin
						opcode_o <= MOV; // Mov Rd <- Data_reg_in
						MAS <= 2'b01;
						Reg_bank_en <= 1;
						Wr_Data_reg_en <= 0;
						Addr_reg_sel <= Incrementer_bus;
						Bus_B_sel <= Data_reg_in;
						Rd_o <= Rs_o;
					end
				end else if (~Load_f) begin
					core_nRW <= 1;
					MAS <= Byte_Word_f ? 2'b00 : 2'b10;
					Addr_reg_sel <= PC_bus;
					if (cycle_count[2:1] == 2'b01) begin
						Rd_o <= Rn_o;
					end
				end
			end
			LS_SignEx_HW: begin
				data_abort_pending <= ~ABORT_r;
				if (Load_f) begin
					MAS <= {1'b0, HW_Byte_f};
					Addr_reg_sel <= PC_bus;
					Rd_o <= Rn_o;
					if (cycle_count[2:1] == 2'b01) begin
						opcode_o <= MOV; // Mov Rd <- Data_reg_in
						MAS <= 2'b01;
						Reg_bank_en <= 1;
						Wr_Data_reg_en <= 0;
						Addr_reg_sel <= Incrementer_bus;
						Bus_B_sel <= Data_reg_in;
						Rd_o <= Rs_o;
					end
				end else if (~Load_f) begin
					core_nRW <= 1;
					MAS <= 2'b01;
					Addr_reg_sel <= PC_bus;
					if (cycle_count[2:1] == 2'b01) begin
						Rd_o <= Rn_o;
					end
				end
			end
			LS_Imm_Off: begin
				data_abort_pending <= ~ABORT_r;
				if (Load_f) begin
					MAS <= Byte_Word_f ? 2'b00 : 2'b10;
					Addr_reg_sel <= PC_bus;
					Rd_o <= Rn_o;
					if (cycle_count[2:1] == 2'b01) begin
						opcode_o <= MOV; // Mov Rd <- Data_reg_in
						MAS <= 2'b01;
						Reg_bank_en <= 1;
						Wr_Data_reg_en <= 0;
						Addr_reg_sel <= Incrementer_bus;
						Bus_B_sel <= Data_reg_in;
						Rd_o <= Rs_o;
					end
				end else if (~Load_f) begin
					core_nRW <= 1;
					MAS <= Byte_Word_f ? 2'b00 : 2'b10;
					Addr_reg_sel <= PC_bus;
					if (cycle_count[2:1] == 2'b01) begin
						Rd_o <= Rn_o;
					end
				end
			end
			HW_LS_T: begin
				data_abort_pending <= ~ABORT_r;
				if (Load_f) begin
					MAS <= 2'b01;
					Addr_reg_sel <= PC_bus;
					Rd_o <= Rn_o;
					if (cycle_count[2:1] == 2'b01) begin
						opcode_o <= MOV; // Mov Rd <- Data_reg_in
						MAS <= 2'b01;
						Reg_bank_en <= 1;
						Wr_Data_reg_en <= 0;
						Addr_reg_sel <= Incrementer_bus;
						Bus_B_sel <= Data_reg_in;
						Rd_o <= Rs_o;
					end
				end else if (~Load_f) begin
					core_nRW <= 1;
					MAS <= 2'b01;
					Addr_reg_sel <= PC_bus;
					if (cycle_count[2:1] == 2'b01) begin
						Rd_o <= Rn_o;
					end
				end
			end
			SP_rel_LS: begin
				if (Load_f) begin
					MAS <= 2'b10;
					Addr_reg_sel <= PC_bus;
					if (cycle_count[2:1] == 2'b01) begin
						opcode_o <= MOV; // Mov Rd <- Data_reg_in
						MAS <= 2'b01;
						Reg_bank_en <= 1;
						Addr_reg_sel <= Incrementer_bus;
						Bus_B_sel <= Data_reg_in;
					end
				end else if (~Load_f) begin
					core_nRW <= 1;
					MAS <= 2'b10;
					Addr_reg_sel <= PC_bus;
					if (cycle_count[2:1] == 2'b01) begin
					end
				end
			end
			Cond_Branch: begin
				// Pipeline cleanup after the ALU drove the new PC into Addr_reg.
				Reg_bank_en		<= 0;
				B_shifter_en	<= 0;
				Addr_reg_sel	<= Incrementer_bus;
			end
			Uncon_Branch: begin
				Reg_bank_en		<= 0;
				B_shifter_en	<= 0;
				Addr_reg_sel	<= Incrementer_bus;
			end
			L_Branch_Link: begin
				// H=1 half (Low_High_off_f=1) does the actual PC change; clean up like Branch.
				Writeback_en <= 0;
				if (Low_High_off_f) begin
					Link_f			<= 0;
					Reg_bank_en		<= 0;
					B_shifter_en	<= 0;
					Addr_reg_sel	<= Incrementer_bus;
				end
			end
			Push_Pop_Reg: begin
				// Mirrors BD_LS special_flow but base register is always SP and direction is fixed.
				Writeback_en <= 1'b1;
				Addr_reg_sel <= Incrementer_bus;
				increment_sel <= Address_reg;
				// POP {...,PC} reaches its final stack word at count 15; the
				// remaining count-7/count-3 phases refill the pipeline and must
				// not advance SP again. Drive the loaded target directly into the
				// address register, as the ARM block-load PC path does.
				if (Load_f && PC_LR_f && !cycle_count[4]) begin
					Writeback_en <= 1'b0;
					Addr_reg_sel <= ALU_bus;
					MAS <= 2'b01;
				end
				wait_f <= 0;

				if (Load_f && ~wait_f) begin
					if (!PC_LR_f || cycle_count[3]) begin
						opcode_o <= MOV;
						Reg_bank_en <= 1;
						B_shifter_en <= 0;
						Bus_B_sel <= Data_reg_in;
						Rd_o <= register_list[3:0];
						register_list <= register_list >> 4;
					end else begin
						Reg_bank_en <= 1'b0;
					end
				end else if (~Load_f) begin
					Rs_o <= register_list[3:0];
					register_list <= register_list >> 4;
					core_nRW <= 1;
					MAS <= 2'b10;
				end

				if ((cycle_count[3:2] == 2'b01) && Load_f) begin
					// A loaded PC already names the first refill halfword.
					// Fetch the next halfword now; ordinary POP resumes at PC.
					Addr_reg_sel <= PC_LR_f ? Incrementer_bus : PC_bus;
					if (PC_LR_f) increment_sel <= PC;
					Wr_Data_reg_en <= 0;
				end else if (cycle_count[2:1] == 2'b01) begin
					core_nRW <= Load_f ? 1'b0 : 1'b1;
					MAS <= Load_f ? 2'b01 : 2'b10;
					if (!Load_f) begin
						Reg_bank_en <= 1'b1;
						Rd_o <= Rn_o;
					end
					Writeback_en <= 0;
					Wr_Data_reg_en <= 0;
					Addr_reg_sel <= Incrementer_bus;
					increment_sel <= PC;
					data_abort_pending <= ~ABORT_r;
				end
			end
			Multi_LS: begin
				Writeback_en <= 1'b1;
				Addr_reg_sel <= Incrementer_bus;
				increment_sel <= Address_reg;
				wait_f <= 0;

				if (Load_f && ~wait_f) begin
					opcode_o <= MOV;
					Reg_bank_en <= 1;
					B_shifter_en <= 0;
					Bus_B_sel <= Data_reg_in;
					Rd_o <= register_list[3:0];
					register_list <= register_list >> 4;
				end else if (~Load_f) begin
					Rs_o <= register_list[3:0];
					register_list <= register_list >> 4;
					core_nRW <= 1;
					MAS <= 2'b10;
				end

				if ((cycle_count[3:2] == 2'b01) && Load_f) begin
					Addr_reg_sel <= PC_bus;
					Wr_Data_reg_en <= 0;
				end else if (cycle_count[2:1] == 2'b01) begin
					core_nRW <= Load_f ? 1'b0 : 1'b1;
					MAS <= Load_f ? 2'b01 : 2'b10;
					if (!Load_f) begin
						Reg_bank_en <= 1'b1;
						Rd_o <= Rn_o;
					end
					Writeback_en <= 0;
					Wr_Data_reg_en <= 0;
					Addr_reg_sel <= Incrementer_bus;
					increment_sel <= PC;
					data_abort_pending <= ~ABORT_r;
				end
			end
			exception: begin
				// The first refill cycle retains the old instruction width. Once it
				// has completed, exception vectors and their refill are ARM words.
				MAS <= 2'b10;
				PSR_wr_en <= 0;
				PSR_sel_f <= 0;
				Link_f	  <= 0; 

				exception_req   <= 0;
				exception_entry <= 0;
				exception_rst   <= 0;

				Reg_bank_en  <= 0;
				Addr_reg_sel <= Incrementer_bus;
			end
			default: begin

			end
			endcase

			// The opcode following a single store was fetched before the write.
			// While DOUT owns the system bus, advance both PC and the registered
			// fetch address so the retained opcode can execute on the next edge.
			if (single_store_sequence ||
			    (multiple_store_sequence &&
			     (cycle_count[2:1] == 2'b01))) begin
				Addr_reg_sel <= Incrementer_bus;
				increment_sel <= PC;
			end

	end
end

always @(*) begin
	case (Inst_decoded_o)
		SD_Swap: Addr_reg_en 		= cycle_count[3] || cycle_count[1] || cycle_count[0];
		HW_LS: Addr_reg_en 			= (Rd_o == 4'b1111) ? ((cycle_count[4:3] == 2'b01) ? 1'b0 : 1'b1) : 1'b1;
		SD_LS: Addr_reg_en 			= (Rd_o == 4'b1111) ? ((cycle_count[4:3] == 2'b01) ? 1'b0 : 1'b1) : 1'b1;
		BD_LS: Addr_reg_en 			= (Load_f && (Rd_o == 4'b1111)) ? ((cycle_count[4:3] == 2'b01) ? 1'b0 : 1'b1) : 1'b1;
		Push_Pop_Reg: Addr_reg_en 	= (Rd_o == 4'b1111) ? ((cycle_count[4:3] == 2'b01) ? 1'b0 : 1'b1) : 1'b1;
		Multi_LS: Addr_reg_en 		= 1'b1;
		Pc_r_L: Addr_reg_en 		= 1'b1;
		LS_Reg_Off: Addr_reg_en 	= 1'b1;
		LS_SignEx_HW: Addr_reg_en 	= 1'b1;
		LS_Imm_Off: Addr_reg_en 	= 1'b1;
		HW_LS_T: Addr_reg_en 		= 1'b1;
		SP_rel_LS: Addr_reg_en 		= 1'b1;
		exception: Addr_reg_en 		= 1'b1;
		default: Addr_reg_en 		= (cycles_types[1:0] == S || cycles_types[1:0] == N) ? 1'b1 : 1'b0;
	endcase

	// Opcode prefetch does not complete the instruction's data transfer.
	if (normal_arm_single_load || normal_arm_single_store ||
	    normal_thumb_single_transfer) begin
		pipeline_halt_r = (~cycle_count[1]) ? 1'b0 : 1'b1;
	end else if (single_pc_load) begin
		pipeline_halt_r = cycle_count[2];
	end else if (Inst_decoded_o == BD_LS) begin
		if (instruct_dec[15] && Load_f) pipeline_halt_r = (~cycle_count[3]) ? 1'b0 : 1'b1;
		else pipeline_halt_r = (~cycle_count[1]) ? 1'b0 : 1'b1;
	end else if (Inst_decoded_o == Push_Pop_Reg) begin
		if (instruct_dec[8] && Load_f) pipeline_halt_r = (~cycle_count[3]) ? 1'b0 : 1'b1;
		else pipeline_halt_r = (~cycle_count[1]) ? 1'b0 : 1'b1;
	end else if (Inst_decoded_o == Multi_LS) begin
		pipeline_halt_r = (~cycle_count[1]) ? 1'b0 : 1'b1;
	end else begin
		pipeline_halt_r = (~cycle_count[1] || cycles_types[1:0] == S) ? 1'b0 : 1'b1;
	end
end

assign	pc_we = !exception_take &&
					((Addr_reg_sel == Incrementer_bus && increment_sel == PC &&
					  Addr_reg_en));

// ARM LDM/STM lists are always sequenced lowest register first (see BD_LS).
always @(*) begin
	if (~thumb_state) begin
		i15 = ((instruct_reg[15] || arm_empty_list) ?  4'd15 : 4'd0);
		i14 = (instruct_reg[14] ? {i15, 4'd14} : i15);
		i13 = (instruct_reg[13] ? {i14, 4'd13} : i14);
		i12 = (instruct_reg[12] ? {i13, 4'd12} : i13);
		i11 = (instruct_reg[11] ? {i12, 4'd11} : i12);
		i10 = (instruct_reg[10] ? {i11, 4'd10} : i11);
		i9  = (instruct_reg[9]  ? {i10, 4'd9}  : i10);
		i8  = (instruct_reg[8]  ? {i9,  4'd8}  : i9);
		i7  = (instruct_reg[7]  ? {i8,  4'd7}  : i8);
		i6  = (instruct_reg[6]  ? {i7,  4'd6}  : i7);
		i5  = (instruct_reg[5]  ? {i6,  4'd5}  : i6);
		i4  = (instruct_reg[4]  ? {i5,  4'd4}  : i5);
		i3  = (instruct_reg[3]  ? {i4,  4'd3}  : i4);
		i2  = (instruct_reg[2]  ? {i3,  4'd2}  : i3);
		i1  = (instruct_reg[1]  ? {i2,  4'd1}  : i2);
		i0  = (instruct_reg[0]  ? {i1,  4'd0}  : i1);
	end else begin
		// THUMB register list: bits[7:0] = R0..R7. For Push/Pop (Format 14, bits[15:12]=1011),
		// bit 8 (R) optionally adds LR (PUSH, L=0 -> r14) or PC (POP, L=1 -> r15) at the END.
		// For Multi_LS (Format 15, bits[15:12]=1100), bit 8 belongs to Rb and must NOT be added.
		i15 = 0;
		i14 = 0;
		i13 = 0;
		i12 = 0;
		i11 = 0;
		i10 = 0;
		i9  = 0;
		i8  = (instruct_reg[11] || instruct_reg[15:12] == 4'b1100) ? ((instruct_reg[15:12] == 4'b1011 && instruct_reg[8]) ? (instruct_reg[11] ? {28'd0, 4'd15} : {28'd0, 4'd14}) : 32'd0) : 4'd0;
		i7  = (instruct_reg[11] || instruct_reg[15:12] == 4'b1100) ? (instruct_reg[7] ? {i8, 4'd7} : i8) : (instruct_reg[1] ? {i8, 4'd1} : i8);
		i6  = (instruct_reg[11] || instruct_reg[15:12] == 4'b1100) ? (instruct_reg[6] ? {i7, 4'd6} : i7) : (instruct_reg[2] ? {i7, 4'd2} : i7);
		i5  = (instruct_reg[11] || instruct_reg[15:12] == 4'b1100) ? (instruct_reg[5] ? {i6, 4'd5} : i6) : (instruct_reg[3] ? {i6, 4'd3} : i6);
		i4  = (instruct_reg[11] || instruct_reg[15:12] == 4'b1100) ? (instruct_reg[4] ? {i5, 4'd4} : i5) : (instruct_reg[4] ? {i5, 4'd4} : i5);
		i3  = (instruct_reg[11] || instruct_reg[15:12] == 4'b1100) ? (instruct_reg[3] ? {i4, 4'd3} : i4) : (instruct_reg[5] ? {i4, 4'd5} : i4);
		i2  = (instruct_reg[11] || instruct_reg[15:12] == 4'b1100) ? (instruct_reg[2] ? {i3, 4'd2} : i3) : (instruct_reg[6] ? {i3, 4'd6} : i3);
		i1  = (instruct_reg[11] || instruct_reg[15:12] == 4'b1100) ? (instruct_reg[1] ? {i2, 4'd1} : i2) : (instruct_reg[7] ? {i2, 4'd7} : i2);
		i0  = (instruct_reg[11] || instruct_reg[15:12] == 4'b1100) ? (instruct_reg[0] ? {i1, 4'd0} : i1) : ((instruct_reg[15:12] == 4'b1011 && instruct_reg[8]) ? (instruct_reg[11] ? {i1, 4'd15} : {i1, 4'd14}) : i1);
	end
end

endmodule
