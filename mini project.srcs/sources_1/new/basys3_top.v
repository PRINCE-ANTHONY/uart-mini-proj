`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 16.12.2026 21:16:44
// Design Name: 
// Module Name: basys3_top
// Project Name: 
// Target Devices: 
// Tool Versions: 
// Description: 
// 
// Dependencies: 
// 
// Revision:
// Revision 0.01 - File Created
// Additional Comments:
// 
//////////////////////////////////////////////////////////////////////////////////



// =============================================================================
// basys3_top.v  -- board wrapper for the Digilent Basys 3 (XC7A35T-1CPG236C)
//
// Why this file exists: uart_secded_top has 219 signal ports (64-bit words, 72-bit
// error mask, counters...), far more than the 106 user pins of the XC7A35T, so it
// cannot be implemented as the top module. This wrapper exposes only 37 pins and
// lets a PC (Python, over the on-board USB-UART) drive the design:
//
//   PC --RsRx--> uart_rx -> host_if -> uart_secded_top (txd looped back to rxd inside)
//   PC <--RsTx-- uart_tx <- host_if <-'
//
// Host protocol (115200 8-N-1), every reply is stop-and-wait:
//   'W' + 8 bytes (data[7:0] first)  -> reply 'D' + 8 data bytes + 1 flag byte
//                                        flag byte: bit0 corrected, bit1 uncorrectable,
//                                                   bit2 framing error
//   'M' + 9 bytes (mask[7:0] first)  -> sets the 72-bit error-injection mask (no reply)
//   'C'                              -> reply 'S' + 8 bytes: corrected, uncorrectable,
//                                        resync, overflow counters (16 bit each, LSB first)
// Switch sw0 = 1 enables error injection (mask is forced to 0 when sw0 = 0).
//
// LEDs: [3:0] corrected count, [7:4] uncorrectable count, [8] any resync,
//       [9] output-FIFO overflow seen, [10] host byte lost, [11] injection enabled,
//       [12] heartbeat, [15:13] off.
// ja_link (Pmod JA pin 1) = the serial codeword line, for a logic analyser / scope.
// =============================================================================

module host_if (
    input  wire        clk,
    input  wire        rst,
    // host UART
    input  wire        rx_valid,
    input  wire [7:0]  rx_data,
    output reg         tx_start,
    output reg  [7:0]  tx_data,
    input  wire        tx_busy,
    // to uart_secded_top
    output wire        wr_en,
    output wire [7:0]  wr_data,
    input  wire        wr_full,
    output wire        rd_en,
    input  wire [63:0] rd_data,
    input  wire [2:0]  rd_flags,
    input  wire        rd_empty,
    output reg  [71:0] inject_mask,
    input  wire [15:0] cnt_corrected,
    input  wire [15:0] cnt_uncorrectable,
    input  wire [15:0] cnt_resync,
    input  wire [15:0] cnt_overflow,
    output reg         host_overflow      // sticky: a byte was lost because the TX FIFO was full
);
    localparam [1:0] C_CMD  = 2'd0,
                     C_WORD = 2'd1,
                     C_MASK = 2'd2;
    localparam [1:0] R_IDLE = 2'd0,
                     R_SEND = 2'd1,
                     R_WB   = 2'd2,
                     R_WD   = 2'd3;

    reg [1:0]  cs;                 // command parser state
    reg [3:0]  n;                  // byte counter inside a command
    reg        cnt_req;            // 'C' received, counters reply pending
    reg [1:0]  rs;                 // reply sender state
    reg [3:0]  ridx, rlen;
    reg [7:0]  hdr;
    reg [71:0] pay;

    wire [3:0] pidx = ridx - 4'd1;

    assign wr_en   = (cs == C_WORD) & rx_valid;
    assign wr_data = rx_data;
    assign rd_en   = (rs == R_IDLE) & ~cnt_req & ~rd_empty;

    always @(posedge clk) begin
        if (rst) begin
            cs            <= C_CMD;
            n             <= 4'd0;
            cnt_req       <= 1'b0;
            rs            <= R_IDLE;
            ridx          <= 4'd0;
            rlen          <= 4'd0;
            hdr           <= 8'd0;
            pay           <= 72'd0;
            tx_start      <= 1'b0;
            tx_data       <= 8'd0;
            inject_mask   <= 72'd0;
            host_overflow <= 1'b0;
        end else begin
            tx_start <= 1'b0;

            // ---------------------------------------------------- reply sender
            case (rs)
                R_IDLE: begin
                    if (cnt_req) begin
                        pay     <= {8'd0, cnt_overflow, cnt_resync, cnt_uncorrectable, cnt_corrected};
                        hdr     <= 8'h53;                      // 'S'
                        rlen    <= 4'd8;
                        ridx    <= 4'd0;
                        cnt_req <= 1'b0;
                        rs      <= R_SEND;
                    end else if (!rd_empty) begin              // rd_en is high this cycle
                        pay  <= {5'd0, rd_flags, rd_data};
                        hdr  <= 8'h44;                         // 'D'
                        rlen <= 4'd9;
                        ridx <= 4'd0;
                        rs   <= R_SEND;
                    end
                end

                R_SEND: begin
                    if (!tx_busy) begin
                        tx_data  <= (ridx == 4'd0) ? hdr : pay[{pidx, 3'b000} +: 8];
                        tx_start <= 1'b1;
                        rs       <= R_WB;
                    end
                end

                R_WB: begin
                    if (tx_busy)
                        rs <= R_WD;
                end

                R_WD: begin
                    if (!tx_busy) begin
                        if (ridx == rlen) begin
                            rs <= R_IDLE;
                        end else begin
                            ridx <= ridx + 4'd1;
                            rs   <= R_SEND;
                        end
                    end
                end
            endcase

            // ---------------------------------------------------- command parser
            if (rx_valid) begin
                case (cs)
                    C_CMD: begin
                        if (rx_data == 8'h57) begin                // 'W'
                            cs <= C_WORD; n <= 4'd0;
                        end else if (rx_data == 8'h4D) begin       // 'M'
                            cs <= C_MASK; n <= 4'd0;
                        end else if (rx_data == 8'h43) begin       // 'C'
                            cnt_req <= 1'b1;
                        end
                    end

                    C_WORD: begin                                  // bytes go straight to the TX FIFO
                        if (wr_full)
                            host_overflow <= 1'b1;
                        if (n == 4'd7) cs <= C_CMD;
                        else           n  <= n + 4'd1;
                    end

                    C_MASK: begin
                        inject_mask[{n, 3'b000} +: 8] <= rx_data;
                        if (n == 4'd8) cs <= C_CMD;
                        else           n  <= n + 4'd1;
                    end

                    default: cs <= C_CMD;
                endcase
            end
        end
    end
endmodule


module basys3_top #(
    parameter HOST_CPB = 868,       // 100 MHz / 115200 baud (PC <-> FPGA)
    parameter LINK_CPB = 868        // baud of the UART link under test
)(
    input  wire        clk,         // 100 MHz
    input  wire        btnC,        // reset
    input  wire        RsRx,        // from the PC (USB-UART)
    output wire        RsTx,        // to the PC
    input  wire        sw0,         // 1 = error injection enabled
    output wire [15:0] led,
    output wire        ja_link      // serial codeword line (Pmod JA1)
);
    // ---------------------------------------------------- reset and input synchronisers
    reg [1:0] btn_s;
    reg [1:0] sw_s;
    reg [3:0] por = 4'd0;
    wire      por_done = &por;
    always @(posedge clk) begin
        btn_s <= {btn_s[0], btnC};
        sw_s  <= {sw_s[0], sw0};
        if (!por_done) por <= por + 4'd1;
    end
    wire rst = btn_s[1] | ~por_done;

    // ---------------------------------------------------- host UART (PC side)
    wire       h_rv;
    wire [7:0] h_rd;
    wire       h_ts, h_tb;
    wire [7:0] h_td;

    uart_rx #(.CLKS_PER_BIT(HOST_CPB)) u_hrx (
        .clk(clk), .rst(rst), .rxd(RsRx),
        .rx_valid(h_rv), .rx_frame_err(), .rx_data(h_rd)
    );

    uart_tx #(.CLKS_PER_BIT(HOST_CPB)) u_htx (
        .clk(clk), .rst(rst),
        .tx_start(h_ts), .tx_data(h_td),
        .tx_busy(h_tb), .tx_done(), .txd(RsTx)
    );

    // ---------------------------------------------------- command / reply logic
    wire        wr_en, wr_full, rd_en, rd_empty;
    wire [7:0]  wr_data;
    wire [63:0] rd_data;
    wire [2:0]  rd_flags;
    wire [71:0] mask;
    wire [15:0] c_corr, c_unc, c_rsy, c_ovf;
    wire        host_ovf;

    host_if u_host (
        .clk(clk), .rst(rst),
        .rx_valid(h_rv), .rx_data(h_rd),
        .tx_start(h_ts), .tx_data(h_td), .tx_busy(h_tb),
        .wr_en(wr_en), .wr_data(wr_data), .wr_full(wr_full),
        .rd_en(rd_en), .rd_data(rd_data), .rd_flags(rd_flags), .rd_empty(rd_empty),
        .inject_mask(mask),
        .cnt_corrected(c_corr), .cnt_uncorrectable(c_unc),
        .cnt_resync(c_rsy), .cnt_overflow(c_ovf),
        .host_overflow(host_ovf)
    );

    // ---------------------------------------------------- the design under test (loopback)
    wire link;

    uart_secded_top #(.CLKS_PER_BIT(LINK_CPB), .TX_FIFO_ABITS(4), .OUT_FIFO_ABITS(2)) u_core (
        .clk(clk), .rst(rst),
        .wr_en(wr_en), .wr_data(wr_data), .wr_full(wr_full),
        .txd(link), .rxd(link),
        .rd_en(rd_en), .rd_data(rd_data), .rd_flags(rd_flags), .rd_empty(rd_empty),
        .inject_mask(sw_s[1] ? mask : 72'd0),
        .cnt_corrected(c_corr), .cnt_uncorrectable(c_unc),
        .cnt_resync(c_rsy), .cnt_overflow(c_ovf)
    );

    // ---------------------------------------------------- indicators
    reg [26:0] hb;
    always @(posedge clk) hb <= hb + 27'd1;

    assign led[3:0]   = c_corr[3:0];
    assign led[7:4]   = c_unc[3:0];
    assign led[8]     = |c_rsy;
    assign led[9]     = |c_ovf;
    assign led[10]    = host_ovf;
    assign led[11]    = sw_s[1];
    assign led[12]    = hb[26];
    assign led[15:13] = 3'b000;
    assign ja_link    = link;
endmodule