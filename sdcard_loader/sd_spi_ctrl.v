// =============================================================================
//  sd_spi_ctrl.v
//  SD card initialization and block reading over SPI.
//
//  Initialization:
//      >=74 dummy clocks with CS high -> CMD0 -> CMD8 -> CMD55+ACMD41 (polled)
//      -> CMD58 (capture CCS)
//  CCS selects the addressing mode for reads: SDHC/SDXC take a block address,
//  standard-capacity cards take a byte address. Getting this wrong reads the
//  wrong place with no error, so it is captured and applied, never assumed.
//
//  Reading: one block uses CMD17, several use CMD18 followed by CMD12. Bytes
//  leave on `out_valid`/`out_byte` with no backpressure -- the consumer must
//  keep up. At 8.5 MHz SCLK a byte arrives every 16 clocks against a ~6 clock
//  SDRAM halfword write, so the margin is ample.
//
//  This module owns the PHY and muxes it between the command layer and its own
//  raw byte transfers (dummy clocks, data payload, busy polling).
//
//  Note on structure: init and block read are one sequential FSM because
//  splitting them would only add a handshake. What phase 2's writer needs to reuse is the
//  PHY and the command layer, and those remain separate modules.
// =============================================================================

`timescale 1ns / 1ps

module sd_spi_ctrl #(
    parameter [15:0] DIV_INIT      = 16'd21,
    parameter [15:0] DIV_FAST      = 16'd0,
    parameter [23:0] TOKEN_TIMEOUT = 24'd2_000_000,  // byte polls before giving up
    parameter [15:0] ACMD41_MAX    = 16'd20000,      // ACMD41 attempts before failing
    parameter [7:0]  CMD0_MAX      = 8'd128,          // CMD0 attempts before failing
    parameter [15:0] PWRUP_CYCLES  = 16'hFFFF        // power-on settle before CMD0
)(
    input  wire        clk,
    input  wire        rst_n,

    // Card pins
    output reg         cs_n,
    output wire        sclk,
    output wire        mosi,
    input  wire        miso,

    // Status
    output reg         init_done,
    output reg         init_error,
    output reg         ccs,            // 1 = block addressing (SDHC/SDXC)
    // Bring-up diagnostic: {2'b00, index of the last command, its R1}. R1 reads
    // 0xFF when the card never answered. After init_error it names the command
    // that failed and what the card said.
    output reg  [15:0] last_cmd_r1,

    // Block read request
    input  wire        rd_start,
    input  wire [31:0] rd_lba,
    input  wire [16:0] rd_blocks,      // 1..65536
    output reg         rd_busy,
    output reg         rd_done,        // 1-cycle pulse, all blocks delivered
    output reg         rd_error,

    // Byte stream out
    output reg         out_valid,
    output reg  [7:0]  out_byte
);

// ---------------------------------------------------------------- PHY + CMD
wire       phy_done, phy_busy;
wire [7:0] phy_rx;
reg        ctrl_phy_start;
reg  [7:0] ctrl_phy_tx;
reg        fast;

wire       cmd_phy_start, cmd_busy, cmd_done, cmd_timeout;
wire [7:0] cmd_phy_tx, cmd_r1;
wire [31:0] cmd_resp32;

reg        cmd_start;
reg  [5:0] pc_idx;
reg [31:0] pc_arg;
reg  [7:0] pc_crc;
reg  [2:0] pc_extra;

wire       phy_start_w = cmd_busy ? cmd_phy_start : ctrl_phy_start;
wire [7:0] phy_tx_w    = cmd_busy ? cmd_phy_tx    : ctrl_phy_tx;

sd_spi_phy #(.DIV_INIT(DIV_INIT), .DIV_FAST(DIV_FAST)) phy (
    .clk(clk), .rst_n(rst_n),
    .fast(fast), .start(phy_start_w), .tx_byte(phy_tx_w),
    .rx_byte(phy_rx), .busy(phy_busy), .done(phy_done),
    .sclk(sclk), .mosi(mosi), .miso(miso)
);

sd_spi_cmd cmdl (
    .clk(clk), .rst_n(rst_n),
    .start(cmd_start), .cmd_idx(pc_idx), .cmd_arg(pc_arg),
    .cmd_crc(pc_crc), .resp_extra(pc_extra),
    .r1(cmd_r1), .resp32(cmd_resp32),
    .busy(cmd_busy), .done(cmd_done), .timeout(cmd_timeout),
    .phy_start(cmd_phy_start), .phy_tx(cmd_phy_tx),
    .phy_rx(phy_rx), .phy_done(phy_done)
);

// ---------------------------------------------------------------- states
localparam [4:0]
    S_PWRUP   = 5'd0,  S_DUMMY   = 5'd1,  S_CSLOW  = 5'd2,
    S_PRECMD  = 5'd3,  S_CMDGO   = 5'd4,  S_CMDWT  = 5'd5,
    S_CMD0    = 5'd6,  S_CMD8    = 5'd7,
    S_CMD55   = 5'd8,  S_ACMD41  = 5'd9,  S_CMD58  = 5'd10,
    S_READY   = 5'd11,
    S_RDCMD   = 5'd12, S_TOKEN   = 5'd13, S_DATA   = 5'd14,
    S_CRC1    = 5'd15, S_CRC2    = 5'd16, S_BLKEND = 5'd17,
    S_STOP    = 5'd18, S_BUSYWT  = 5'd19, S_RDEND  = 5'd20,
    S_TOKGO   = 5'd21, S_ERROR  = 5'd22;

reg [4:0]  state, ret;
// `cmd_timeout` is a one-cycle pulse, so it is gone by the time the state that
// asked for the command runs. Latch it and let those states read `cmd_to`.
reg        cmd_to;
reg [7:0]  dummycnt;
reg [7:0]  cmd0cnt;
reg [15:0] acmd41cnt;
reg [23:0] tokencnt;
reg [8:0]  datacnt;
reg [16:0] blkleft;
reg [31:0] blkaddr;      // address of the block currently being read
reg        multi;
reg [15:0] pwrcnt;

// `issue` loads a command and jumps through the pre-command gap byte. Eight
// idle clocks before a command give the card time to finish internal work.
task issue;
    input [5:0]  t_idx;
    input [31:0] t_arg;
    input [7:0]  t_crc;
    input [2:0]  t_extra;
    input [4:0]  t_ret;
    begin
        pc_idx   <= t_idx;
        pc_arg   <= t_arg;
        pc_crc   <= t_crc;
        pc_extra <= t_extra;
        ret      <= t_ret;
        state    <= S_PRECMD;
    end
endtask

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        state          <= S_PWRUP;
        ret            <= S_PWRUP;
        cs_n           <= 1'b1;
        fast           <= 1'b0;
        init_done      <= 1'b0;
        init_error     <= 1'b0;
        ccs            <= 1'b0;
        rd_busy        <= 1'b0;
        rd_done        <= 1'b0;
        rd_error       <= 1'b0;
        out_valid      <= 1'b0;
        out_byte       <= 8'h00;
        ctrl_phy_start <= 1'b0;
        ctrl_phy_tx    <= 8'hFF;
        cmd_start      <= 1'b0;
        pc_idx         <= 6'd0;
        pc_arg         <= 32'd0;
        pc_crc         <= 8'hFF;
        pc_extra       <= 3'd0;
        dummycnt       <= 8'd0;
        cmd0cnt        <= 8'd0;
        acmd41cnt      <= 16'd0;
        tokencnt       <= 24'd0;
        datacnt        <= 9'd0;
        blkleft        <= 17'd0;
        blkaddr        <= 32'd0;
        multi          <= 1'b0;
        pwrcnt         <= 16'd0;
        cmd_to         <= 1'b0;
        last_cmd_r1    <= 16'hFFFF;
    end else begin
        ctrl_phy_start <= 1'b0;
        cmd_start      <= 1'b0;
        out_valid      <= 1'b0;
        rd_done        <= 1'b0;

        case (state)
        // ------------------------------------------------------ init
        S_PWRUP: begin
            cs_n <= 1'b1;
            if (pwrcnt == PWRUP_CYCLES) begin
                dummycnt       <= 8'd0;
                ctrl_phy_tx    <= 8'hFF;
                ctrl_phy_start <= 1'b1;
                state          <= S_DUMMY;
            end else pwrcnt <= pwrcnt + 16'd1;
        end

        // Ten byte times with CS high = 80 clocks, satisfying the >=74 rule.
        S_DUMMY: if (phy_done) begin
            if (dummycnt == 8'd9) state <= S_CSLOW;
            else begin
                dummycnt       <= dummycnt + 8'd1;
                ctrl_phy_tx    <= 8'hFF;
                ctrl_phy_start <= 1'b1;
            end
        end

        S_CSLOW: begin
            cs_n    <= 1'b0;
            cmd0cnt <= 8'd0;
            issue(6'd0, 32'h00000000, 8'h95, 3'd0, S_CMD0);
        end

        // ------------------------------------------------- command helper
        S_PRECMD: begin
            ctrl_phy_tx    <= 8'hFF;
            ctrl_phy_start <= 1'b1;
            state          <= S_CMDGO;
        end
        S_CMDGO: if (phy_done) begin
            cmd_start <= 1'b1;
            state     <= S_CMDWT;
        end
        S_CMDWT: if (cmd_done || cmd_timeout) begin
            cmd_to <= cmd_timeout;
            last_cmd_r1 <= {2'b00, pc_idx, cmd_timeout ? 8'hFF : cmd_r1};
            state  <= ret;
        end

        // ------------------------------------------------------ CMD0
        S_CMD0: begin
            if (!cmd_to && cmd_r1 == 8'h01)
                issue(6'd8, 32'h000001AA, 8'h87, 3'd4, S_CMD8);
            else if (cmd0cnt == CMD0_MAX) begin
                init_error <= 1'b1;
                state      <= S_ERROR;
            end else begin
                cmd0cnt <= cmd0cnt + 8'd1;
                issue(6'd0, 32'h00000000, 8'h95, 3'd0, S_CMD0);
            end
        end

        // CMD8 echoes the check pattern. A card that does not answer it is
        // pre-v2; this loader does not support those, so it is an error.
        S_CMD8: begin
            if (!cmd_to && !cmd_r1[2] && cmd_resp32[7:0] == 8'hAA) begin
                acmd41cnt <= 16'd0;
                issue(6'd55, 32'h00000000, 8'h01, 3'd0, S_CMD55);
            end else begin
                init_error <= 1'b1;
                state      <= S_ERROR;
            end
        end

        S_CMD55: begin
            if (!cmd_to && !cmd_r1[2])
                issue(6'd41, 32'h40000000, 8'h01, 3'd0, S_ACMD41);
            else begin
                init_error <= 1'b1;
                state      <= S_ERROR;
            end
        end

        // ACMD41 returns 0x01 (idle) until the card finishes powering up.
        S_ACMD41: begin
            if (!cmd_to && cmd_r1 == 8'h00)
                issue(6'd58, 32'h00000000, 8'h01, 3'd4, S_CMD58);
            else if (acmd41cnt == ACMD41_MAX) begin
                init_error <= 1'b1;
                state      <= S_ERROR;
            end else begin
                acmd41cnt <= acmd41cnt + 16'd1;
                issue(6'd55, 32'h00000000, 8'h01, 3'd0, S_CMD55);
            end
        end

        // OCR bit 30 is CCS: 1 = block addressing, 0 = byte addressing.
        S_CMD58: begin
            if (!cmd_to && !cmd_r1[2]) begin
                ccs       <= cmd_resp32[30];
                fast      <= 1'b1;       // initialization is over, speed up
                init_done <= 1'b1;
                state     <= S_READY;
            end else begin
                init_error <= 1'b1;
                state      <= S_ERROR;
            end
        end

        // ------------------------------------------------------ idle/read
        S_READY: if (rd_start) begin
            rd_busy  <= 1'b1;
            rd_error <= 1'b0;
            blkleft  <= rd_blocks;
            multi    <= (rd_blocks != 17'd1);
            blkaddr  <= ccs ? rd_lba : (rd_lba << 9);
            state    <= S_RDCMD;
        end

        S_RDCMD: begin
            tokencnt <= 24'd0;
            if (multi) issue(6'd18, blkaddr, 8'h01, 3'd0, S_TOKGO);
            else       issue(6'd17, blkaddr, 8'h01, 3'd0, S_TOKGO);
        end

        // Every path into the token poll goes through S_TOKGO, so exactly one
        // byte transfer is launched per poll and S_TOKEN is purely reactive.
        S_TOKGO: begin
            if (cmd_to) begin
                rd_error <= 1'b1;
                state    <= S_ERROR;
            end else begin
                ctrl_phy_tx    <= 8'hFF;
                ctrl_phy_start <= 1'b1;
                state          <= S_TOKEN;
            end
        end

        // Wait for the 0xFE data token. 0x0X is an error token from the card.
        S_TOKEN: if (phy_done) begin
            if (phy_rx == 8'hFE) begin
                datacnt        <= 9'd0;
                ctrl_phy_tx    <= 8'hFF;
                ctrl_phy_start <= 1'b1;
                state          <= S_DATA;
            end else if (phy_rx[7:4] == 4'h0) begin
                rd_error <= 1'b1;
                state    <= S_ERROR;
            end else if (tokencnt == TOKEN_TIMEOUT) begin
                rd_error <= 1'b1;
                state    <= S_ERROR;
            end else begin
                tokencnt <= tokencnt + 24'd1;
                state    <= S_TOKGO;
            end
        end

        S_DATA: if (phy_done) begin
            out_byte  <= phy_rx;
            out_valid <= 1'b1;
            if (datacnt == 9'd511) begin
                ctrl_phy_tx    <= 8'hFF;
                ctrl_phy_start <= 1'b1;
                state          <= S_CRC1;
            end else begin
                datacnt        <= datacnt + 9'd1;
                ctrl_phy_tx    <= 8'hFF;
                ctrl_phy_start <= 1'b1;
            end
        end

        // The two CRC16 bytes must be clocked even though SPI mode lets us
        // ignore their value.
        S_CRC1: if (phy_done) begin
            ctrl_phy_tx    <= 8'hFF;
            ctrl_phy_start <= 1'b1;
            state          <= S_CRC2;
        end
        S_CRC2: if (phy_done) state <= S_BLKEND;

        S_BLKEND: begin
            if (blkleft == 17'd1) begin
                if (multi) issue(6'd12, 32'h00000000, 8'h01, 3'd0, S_STOP);
                else       state <= S_RDEND;
            end else begin
                blkleft  <= blkleft - 17'd1;
                tokencnt <= 24'd0;
                if (multi) begin
                    // CMD18 keeps streaming; go straight back to the token.
                    state <= S_TOKGO;
                end else begin
                    blkaddr <= ccs ? (blkaddr + 32'd1) : (blkaddr + 32'd512);
                    state   <= S_RDCMD;
                end
            end
        end

        // After CMD12 the card holds MISO low while it finishes.
        S_STOP: begin
            ctrl_phy_tx    <= 8'hFF;
            ctrl_phy_start <= 1'b1;
            state          <= S_BUSYWT;
        end
        S_BUSYWT: if (phy_done) begin
            if (phy_rx == 8'hFF) state <= S_RDEND;
            else begin
                ctrl_phy_tx    <= 8'hFF;
                ctrl_phy_start <= 1'b1;
            end
        end

        S_RDEND: begin
            rd_busy <= 1'b0;
            rd_done <= 1'b1;
            state   <= S_READY;
        end

        S_ERROR: begin
            rd_busy <= 1'b0;
            cs_n    <= 1'b1;
        end

        default: state <= S_ERROR;
        endcase
    end
end

endmodule
