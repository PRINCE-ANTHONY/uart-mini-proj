`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 16.12.2026 20:30:09
// Design Name: 
// Module Name: uart_secded_system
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
// uart_secded_system.v  -- complete RTL in one file
// UART with (72,64) Hsiao SECDED, TX/RX FIFOs and a 9-byte codeword framer.
//
// Hierarchy
//   uart_secded_top
//     |- sync_fifo            u_txfifo   (8 x 16 byte buffer)
//     |- word_packer          u_packer   (8 bytes -> 64-bit word)
//     |- secded_enc_72_64     u_enc      (64 data bits -> 8 check bits)
//     |- secded_tx_framer     u_framer   (72-bit codeword -> 9 UART bytes)
//     |- uart_tx              u_tx
//     |- uart_rx              u_rx
//     |- secded_rx_assembler  u_asm      (9 bytes -> 72-bit codeword, timeout resync)
//     |- secded_dec_72_64     u_dec      (syndrome decode, single-bit correction)
//     '- sync_fifo            u_ofifo    (67 x 4 output FIFO: data + flags)
//
// Modules in file order: uart_tx, uart_rx, sync_fifo, word_packer, secded_enc_72_64,
// secded_dec_72_64, secded_tx_framer, secded_rx_assembler, uart_secded_top (top).
// Plain Verilog-2001; no include files.
// =============================================================================

// -----------------------------------------------------------------------------
// uart_tx.v  -- 8-N-1 UART transmitter
//   CLKS_PER_BIT = clk_freq / baud   (100 MHz / 115200 = 868, 100 MHz / 9600 = 10417)
//   tx_start: one-cycle pulse, accepted only while tx_busy = 0
//   tx_busy : high from the cycle after tx_start until the stop bit has finished
//   tx_done : one-cycle pulse at the end of the stop bit
// -----------------------------------------------------------------------------
module uart_tx #(
    parameter CLKS_PER_BIT = 868
)(
    input  wire       clk,
    input  wire       rst,        // synchronous, active high
    input  wire       tx_start,
    input  wire [7:0] tx_data,
    output reg        tx_busy,
    output reg        tx_done,
    output reg        txd
);
    localparam [1:0] S_IDLE  = 2'd0,
                     S_START = 2'd1,
                     S_DATA  = 2'd2,
                     S_STOP  = 2'd3;

    reg [1:0]  state;
    reg [15:0] clk_cnt;
    reg [2:0]  bit_idx;
    reg [7:0]  shreg;

    always @(posedge clk) begin
        if (rst) begin
            state   <= S_IDLE;
            clk_cnt <= 16'd0;
            bit_idx <= 3'd0;
            shreg   <= 8'd0;
            tx_busy <= 1'b0;
            tx_done <= 1'b0;
            txd     <= 1'b1;
        end else begin
            tx_done <= 1'b0;
            case (state)
                S_IDLE: begin
                    txd     <= 1'b1;
                    clk_cnt <= 16'd0;
                    bit_idx <= 3'd0;
                    if (tx_start) begin
                        shreg   <= tx_data;
                        tx_busy <= 1'b1;
                        txd     <= 1'b0;              // start bit
                        state   <= S_START;
                    end
                end

                S_START: begin
                    if (clk_cnt == CLKS_PER_BIT - 1) begin
                        clk_cnt <= 16'd0;
                        txd     <= shreg[0];          // data bit 0 (LSB first)
                        shreg   <= {1'b0, shreg[7:1]};
                        bit_idx <= 3'd0;
                        state   <= S_DATA;
                    end else begin
                        clk_cnt <= clk_cnt + 16'd1;
                    end
                end

                S_DATA: begin
                    if (clk_cnt == CLKS_PER_BIT - 1) begin
                        clk_cnt <= 16'd0;
                        if (bit_idx == 3'd7) begin
                            txd   <= 1'b1;           // stop bit
                            state <= S_STOP;
                        end else begin
                            bit_idx <= bit_idx + 3'd1;
                            txd     <= shreg[0];
                            shreg   <= {1'b0, shreg[7:1]};
                        end
                    end else begin
                        clk_cnt <= clk_cnt + 16'd1;
                    end
                end

                S_STOP: begin
                    if (clk_cnt == CLKS_PER_BIT - 1) begin
                        clk_cnt <= 16'd0;
                        tx_busy <= 1'b0;
                        tx_done <= 1'b1;
                        state   <= S_IDLE;
                    end else begin
                        clk_cnt <= clk_cnt + 16'd1;
                    end
                end
            endcase
        end
    end
endmodule

// -----------------------------------------------------------------------------
// uart_rx.v  -- 8-N-1 UART receiver with centre sampling
//   * 2-flop synchroniser on rxd
//   * start bit is re-checked at its mid-point (glitches shorter than half a bit are rejected)
//   * every data bit and the stop bit are sampled at the centre of the bit
//   rx_valid     : one-cycle pulse, rx_data holds a good byte
//   rx_frame_err : one-cycle pulse, stop bit was 0 (rx_data holds the received bits anyway)
// CLKS_PER_BIT must be >= 4.
// -----------------------------------------------------------------------------
module uart_rx #(
    parameter CLKS_PER_BIT = 868
)(
    input  wire       clk,
    input  wire       rst,
    input  wire       rxd,
    output reg        rx_valid,
    output reg        rx_frame_err,
    output reg  [7:0] rx_data
);
    localparam [1:0] S_IDLE  = 2'd0,
                     S_START = 2'd1,
                     S_DATA  = 2'd2,
                     S_STOP  = 2'd3;
    localparam HALF = CLKS_PER_BIT / 2;

    reg rxd_m, rxd_s;                       // synchroniser
    always @(posedge clk) begin
        if (rst) begin
            rxd_m <= 1'b1;
            rxd_s <= 1'b1;
        end else begin
            rxd_m <= rxd;
            rxd_s <= rxd_m;
        end
    end

    reg [1:0]  state;
    reg [15:0] clk_cnt;
    reg [2:0]  bit_idx;
    reg [7:0]  shreg;

    always @(posedge clk) begin
        if (rst) begin
            state        <= S_IDLE;
            clk_cnt      <= 16'd0;
            bit_idx      <= 3'd0;
            shreg        <= 8'd0;
            rx_data      <= 8'd0;
            rx_valid     <= 1'b0;
            rx_frame_err <= 1'b0;
        end else begin
            rx_valid     <= 1'b0;
            rx_frame_err <= 1'b0;
            case (state)
                S_IDLE: begin
                    clk_cnt <= 16'd0;
                    bit_idx <= 3'd0;
                    if (rxd_s == 1'b0)
                        state <= S_START;
                end

                S_START: begin                       // wait until the middle of the start bit
                    if (clk_cnt == HALF - 1) begin
                        clk_cnt <= 16'd0;
                        if (rxd_s == 1'b0)
                            state <= S_DATA;         // valid start bit
                        else
                            state <= S_IDLE;         // glitch
                    end else begin
                        clk_cnt <= clk_cnt + 16'd1;
                    end
                end

                S_DATA: begin
                    if (clk_cnt == CLKS_PER_BIT - 1) begin
                        clk_cnt <= 16'd0;
                        shreg   <= {rxd_s, shreg[7:1]};   // LSB arrives first
                        if (bit_idx == 3'd7)
                            state <= S_STOP;
                        else
                            bit_idx <= bit_idx + 3'd1;
                    end else begin
                        clk_cnt <= clk_cnt + 16'd1;
                    end
                end

                S_STOP: begin
                    if (clk_cnt == CLKS_PER_BIT - 1) begin
                        clk_cnt <= 16'd0;
                        rx_data <= shreg;
                        if (rxd_s)
                            rx_valid <= 1'b1;
                        else
                            rx_frame_err <= 1'b1;
                        state <= S_IDLE;
                    end else begin
                        clk_cnt <= clk_cnt + 16'd1;
                    end
                end
            endcase
        end
    end
endmodule

// -----------------------------------------------------------------------------
// sync_fifo.v  -- single-clock FIFO, first-word-fall-through
//   DEPTH = 2**ADDR_BITS entries of WIDTH bits
//   rd_data shows the oldest entry whenever empty = 0; rd_en pops it.
//   wr_en while full and rd_en while empty are ignored.
// -----------------------------------------------------------------------------
module sync_fifo #(
    parameter WIDTH     = 8,
    parameter ADDR_BITS = 4
)(
    input  wire                 clk,
    input  wire                 rst,
    input  wire                 wr_en,
    input  wire [WIDTH-1:0]     wr_data,
    output wire                 full,
    input  wire                 rd_en,
    output wire [WIDTH-1:0]     rd_data,
    output wire                 empty,
    output wire [ADDR_BITS:0]   count
);
    reg [WIDTH-1:0]   mem [0:(1<<ADDR_BITS)-1];
    reg [ADDR_BITS:0] wptr;
    reg [ADDR_BITS:0] rptr;

    assign count = wptr - rptr;
    assign empty = (wptr == rptr);
    assign full  = (wptr[ADDR_BITS] != rptr[ADDR_BITS]) &&
                   (wptr[ADDR_BITS-1:0] == rptr[ADDR_BITS-1:0]);

    wire do_wr = wr_en & ~full;
    wire do_rd = rd_en & ~empty;

    assign rd_data = mem[rptr[ADDR_BITS-1:0]];

    always @(posedge clk) begin
        if (rst) begin
            wptr <= {(ADDR_BITS+1){1'b0}};
            rptr <= {(ADDR_BITS+1){1'b0}};
        end else begin
            if (do_wr) begin
                mem[wptr[ADDR_BITS-1:0]] <= wr_data;
                wptr <= wptr + 1'b1;
            end
            if (do_rd)
                rptr <= rptr + 1'b1;
        end
    end
endmodule

// -----------------------------------------------------------------------------
// word_packer.v  -- collects 8 bytes from the TX FIFO into one 64-bit word
//   First byte out of the FIFO becomes word[7:0] (little-endian).
//   word_valid stays high until the framer takes the word (word_ready).
// -----------------------------------------------------------------------------
module word_packer (
    input  wire        clk,
    input  wire        rst,
    // TX FIFO side (first-word-fall-through)
    input  wire        fifo_empty,
    input  wire [7:0]  fifo_data,
    output wire        fifo_rd_en,
    // framer side
    output reg         word_valid,
    output reg  [63:0] word,
    input  wire        word_ready
);
    reg [2:0] cnt;

    assign fifo_rd_en = ~fifo_empty & ~word_valid;

    always @(posedge clk) begin
        if (rst) begin
            cnt        <= 3'd0;
            word_valid <= 1'b0;
            word       <= 64'd0;
        end else begin
            if (word_valid) begin
                if (word_ready)
                    word_valid <= 1'b0;
            end else if (!fifo_empty) begin
                word[{cnt, 3'b000} +: 8] <= fifo_data;
                cnt <= cnt + 3'd1;                  // wraps 7 -> 0
                if (cnt == 3'd7)
                    word_valid <= 1'b1;
            end
        end
    end
endmodule

// -----------------------------------------------------------------------------
// secded_72_64.v  -- AUTO-GENERATED by gen_secded.py, do not edit by hand.
// (72,64) Hsiao SECDED code: 64 data bits + 8 check bits.
//   * corrects any single-bit error (in data or in the check bits)
//   * detects any double-bit error
//   * errors of 3 or more bits are detected or (sometimes) miscorrected
// Codeword layout used by the UART framer:  {check[7:0], data[63:0]}
// -----------------------------------------------------------------------------

// ---------------------------------------------------------------- encoder
module secded_enc_72_64 #(
    parameter [63:0] H0 = 64'hF104225844B12CB7,
    parameter [63:0] H1 = 64'hE30844A88952555B,
    parameter [63:0] H2 = 64'hC710893112649A6D,
    parameter [63:0] H3 = 64'h8F2111C22388E38E,
    parameter [63:0] H4 = 64'h1F421E043C0F03F0,
    parameter [63:0] H5 = 64'h3E83E007C00FFC00,
    parameter [63:0] H6 = 64'h7CFC0007FFF00000,
    parameter [63:0] H7 = 64'hF8FFFFF800000000
)(
    input  wire [63:0] data_in,
    output wire [7:0]  check_out
);
    assign check_out[0] = ^(data_in & H0);
    assign check_out[1] = ^(data_in & H1);
    assign check_out[2] = ^(data_in & H2);
    assign check_out[3] = ^(data_in & H3);
    assign check_out[4] = ^(data_in & H4);
    assign check_out[5] = ^(data_in & H5);
    assign check_out[6] = ^(data_in & H6);
    assign check_out[7] = ^(data_in & H7);
endmodule

// ---------------------------------------------------------------- decoder
module secded_dec_72_64 #(
    parameter [63:0] H0 = 64'hF104225844B12CB7,
    parameter [63:0] H1 = 64'hE30844A88952555B,
    parameter [63:0] H2 = 64'hC710893112649A6D,
    parameter [63:0] H3 = 64'h8F2111C22388E38E,
    parameter [63:0] H4 = 64'h1F421E043C0F03F0,
    parameter [63:0] H5 = 64'h3E83E007C00FFC00,
    parameter [63:0] H6 = 64'h7CFC0007FFF00000,
    parameter [63:0] H7 = 64'hF8FFFFF800000000
)(
    input  wire [63:0] data_in,      // received data bits
    input  wire [7:0]  check_in,     // received check bits
    output wire [63:0] data_out,     // data after single-bit correction
    output wire        single_err,   // 1 = single-bit error found and corrected
    output wire        double_err,   // 1 = uncorrectable error detected
    output wire [7:0]  syndrome
);
    wire [7:0] calc;
    assign calc[0] = ^(data_in & H0);
    assign calc[1] = ^(data_in & H1);
    assign calc[2] = ^(data_in & H2);
    assign calc[3] = ^(data_in & H3);
    assign calc[4] = ^(data_in & H4);
    assign calc[5] = ^(data_in & H5);
    assign calc[6] = ^(data_in & H6);
    assign calc[7] = ^(data_in & H7);

    assign syndrome = calc ^ check_in;

    // syndrome equal to column i of H  ->  data bit i is wrong
    wire [63:0] hit;
    genvar i;
    generate
        for (i = 0; i < 64; i = i + 1) begin : g_col
            assign hit[i] = (syndrome == {H7[i], H6[i], H5[i], H4[i],
                                          H3[i], H2[i], H1[i], H0[i]});
        end
    endgenerate

    wire syn_nz   = |syndrome;
    wire syn_odd  = ^syndrome;                                   // odd weight
    wire syn_one  = syn_nz & ((syndrome & (syndrome - 8'd1)) == 8'd0); // weight 1

    // odd weight and matches a data column, or a single check bit
    assign single_err = syn_odd & ((|hit) | syn_one);
    // anything else that is non-zero: even weight (double) or odd without a match (>=3 bits)
    assign double_err = syn_nz & ~single_err;

    assign data_out = data_in ^ hit;
endmodule

// -----------------------------------------------------------------------------
// secded_tx_framer.v  -- sends one 72-bit codeword as 9 UART bytes
//   byte 0..7 = data[7:0] ... data[63:56],   byte 8 = check bits
//   inject_mask (test only): XORed onto the codeword before it is sent, emulating
//   channel errors. Tie to 72'd0 in the real design.
// -----------------------------------------------------------------------------
module secded_tx_framer (
    input  wire        clk,
    input  wire        rst,
    // from word_packer + encoder
    input  wire        word_valid,
    input  wire [63:0] word_data,
    input  wire [7:0]  word_check,
    output wire        word_ready,
    input  wire [71:0] inject_mask,
    // to uart_tx
    output reg         tx_start,
    output reg  [7:0]  tx_data,
    input  wire        tx_busy
);
    localparam [1:0] S_IDLE      = 2'd0,
                     S_SEND      = 2'd1,
                     S_WAIT_BUSY = 2'd2,
                     S_WAIT_DONE = 2'd3;

    reg [1:0]  st;
    reg [3:0]  idx;                 // byte index 0..8
    reg [71:0] cw;

    assign word_ready = (st == S_IDLE);

    always @(posedge clk) begin
        if (rst) begin
            st       <= S_IDLE;
            idx      <= 4'd0;
            cw       <= 72'd0;
            tx_start <= 1'b0;
            tx_data  <= 8'd0;
        end else begin
            tx_start <= 1'b0;
            case (st)
                S_IDLE: begin
                    if (word_valid) begin
                        cw  <= {word_check, word_data} ^ inject_mask;
                        idx <= 4'd0;
                        st  <= S_SEND;
                    end
                end

                S_SEND: begin                           // UART free: launch next byte
                    if (!tx_busy) begin
                        tx_data  <= cw[{idx, 3'b000} +: 8];
                        tx_start <= 1'b1;
                        st       <= S_WAIT_BUSY;
                    end
                end

                S_WAIT_BUSY: begin                      // UART accepted the byte
                    if (tx_busy)
                        st <= S_WAIT_DONE;
                end

                S_WAIT_DONE: begin                      // byte finished
                    if (!tx_busy) begin
                        if (idx == 4'd8) begin
                            st <= S_IDLE;
                        end else begin
                            idx <= idx + 4'd1;
                            st  <= S_SEND;
                        end
                    end
                end
            endcase
        end
    end
endmodule

// -----------------------------------------------------------------------------
// secded_rx_assembler.v  -- collects 9 received bytes into one 72-bit codeword
//   * byte i goes to cw[8*i +: 8]  (byte 8 = check bits)
//   * a byte that arrives with a UART framing error is still stored, but the
//     finished word is flagged with cw_frame_err
//   * if a word is only partly received and no byte arrives for TIMEOUT clocks,
//     the partial word is dropped and the assembler re-synchronises (resync pulse)
//   cw_valid is a one-cycle pulse; cw / cw_frame_err are stable while it is high.
// -----------------------------------------------------------------------------
module secded_rx_assembler #(
    parameter TIMEOUT = 8680        // clock cycles; use about 3 byte times
)(
    input  wire        clk,
    input  wire        rst,
    input  wire        rx_valid,
    input  wire        rx_frame_err,
    input  wire [7:0]  rx_data,
    output reg         cw_valid,
    output reg  [71:0] cw,
    output reg         cw_frame_err,
    output reg         resync
);
    reg [3:0]  idx;
    reg [31:0] tmo;
    reg        bad;

    wire byte_in = rx_valid | rx_frame_err;

    always @(posedge clk) begin
        if (rst) begin
            idx          <= 4'd0;
            tmo          <= 32'd0;
            bad          <= 1'b0;
            cw           <= 72'd0;
            cw_valid     <= 1'b0;
            cw_frame_err <= 1'b0;
            resync       <= 1'b0;
        end else begin
            cw_valid <= 1'b0;
            resync   <= 1'b0;
            if (byte_in) begin
                cw[{idx, 3'b000} +: 8] <= rx_data;
                tmo <= 32'd0;
                if (idx == 4'd8) begin
                    idx          <= 4'd0;
                    cw_valid     <= 1'b1;
                    cw_frame_err <= bad | rx_frame_err;
                    bad          <= 1'b0;
                end else begin
                    idx <= idx + 4'd1;
                    if (rx_frame_err)
                        bad <= 1'b1;
                end
            end else if (idx != 4'd0) begin
                if (tmo == TIMEOUT - 1) begin
                    idx    <= 4'd0;
                    tmo    <= 32'd0;
                    bad    <= 1'b0;
                    resync <= 1'b1;
                end else begin
                    tmo <= tmo + 32'd1;
                end
            end
        end
    end
endmodule

// -----------------------------------------------------------------------------
// uart_secded_top.v  -- UART with (72,64) SECDED and FIFOs
//
//   user bytes -> TX FIFO -> 64-bit packer -> SECDED encoder -> framer (9 bytes)
//              -> UART TX -> txd ........ rxd -> UART RX -> assembler (9 bytes)
//              -> SECDED decoder -> output FIFO -> 64-bit word + flags
//
//   Write side : push 8 bytes per 64-bit word (first byte = data[7:0]).
//   Read side  : rd_data = corrected 64-bit word, rd_flags = {frame_err, uncorrectable, corrected}
//   inject_mask: test-only, XORed onto the 72-bit codeword before transmission.
//                Tie to 72'd0 in the real design.
//   Counters wrap at 65535.
// -----------------------------------------------------------------------------
module uart_secded_top #(
    parameter CLKS_PER_BIT   = 868,   // clk_freq / baud
    parameter TX_FIFO_ABITS  = 4,     // TX FIFO depth = 2**4 = 16 bytes
    parameter OUT_FIFO_ABITS = 2      // output FIFO depth = 2**2 = 4 words
)(
    input  wire        clk,
    input  wire        rst,

    // byte write interface
    input  wire        wr_en,
    input  wire [7:0]  wr_data,
    output wire        wr_full,

    // serial pins
    output wire        txd,
    input  wire        rxd,

    // word read interface (first-word-fall-through)
    input  wire        rd_en,
    output wire [63:0] rd_data,
    output wire [2:0]  rd_flags,      // [0] corrected, [1] uncorrectable, [2] frame error
    output wire        rd_empty,

    // test hook
    input  wire [71:0] inject_mask,

    // status counters
    output reg  [15:0] cnt_corrected,
    output reg  [15:0] cnt_uncorrectable,
    output reg  [15:0] cnt_resync,
    output reg  [15:0] cnt_overflow   // decoded words lost because the output FIFO was full
);
    // ------------------------------------------------------------ transmit path
    wire        tf_empty, pk_rd_en;
    wire [7:0]  tf_data;
    wire        w_valid, w_ready;
    wire [63:0] w_data;
    wire [7:0]  w_check;
    wire        u_start, u_busy;
    wire [7:0]  u_data;

    sync_fifo #(.WIDTH(8), .ADDR_BITS(TX_FIFO_ABITS)) u_txfifo (
        .clk(clk), .rst(rst),
        .wr_en(wr_en), .wr_data(wr_data), .full(wr_full),
        .rd_en(pk_rd_en), .rd_data(tf_data), .empty(tf_empty),
        .count()
    );

    word_packer u_packer (
        .clk(clk), .rst(rst),
        .fifo_empty(tf_empty), .fifo_data(tf_data), .fifo_rd_en(pk_rd_en),
        .word_valid(w_valid), .word(w_data), .word_ready(w_ready)
    );

    secded_enc_72_64 u_enc (
        .data_in(w_data), .check_out(w_check)
    );

    secded_tx_framer u_framer (
        .clk(clk), .rst(rst),
        .word_valid(w_valid), .word_data(w_data), .word_check(w_check),
        .word_ready(w_ready), .inject_mask(inject_mask),
        .tx_start(u_start), .tx_data(u_data), .tx_busy(u_busy)
    );

    uart_tx #(.CLKS_PER_BIT(CLKS_PER_BIT)) u_tx (
        .clk(clk), .rst(rst),
        .tx_start(u_start), .tx_data(u_data),
        .tx_busy(u_busy), .tx_done(), .txd(txd)
    );

    // ------------------------------------------------------------ receive path
    wire        r_valid, r_ferr;
    wire [7:0]  r_data;
    wire        cw_valid, cw_ferr, resync;
    wire [71:0] cw;
    wire [63:0] dec_data;
    wire        single_err, double_err;
    wire        of_full;
    wire [66:0] of_data;

    uart_rx #(.CLKS_PER_BIT(CLKS_PER_BIT)) u_rx (
        .clk(clk), .rst(rst), .rxd(rxd),
        .rx_valid(r_valid), .rx_frame_err(r_ferr), .rx_data(r_data)
    );

    secded_rx_assembler #(.TIMEOUT(30 * CLKS_PER_BIT)) u_asm (
        .clk(clk), .rst(rst),
        .rx_valid(r_valid), .rx_frame_err(r_ferr), .rx_data(r_data),
        .cw_valid(cw_valid), .cw(cw), .cw_frame_err(cw_ferr), .resync(resync)
    );

    secded_dec_72_64 u_dec (
        .data_in(cw[63:0]), .check_in(cw[71:64]),
        .data_out(dec_data), .single_err(single_err), .double_err(double_err),
        .syndrome()
    );

    sync_fifo #(.WIDTH(67), .ADDR_BITS(OUT_FIFO_ABITS)) u_ofifo (
        .clk(clk), .rst(rst),
        .wr_en(cw_valid), .wr_data({cw_ferr, double_err, single_err, dec_data}),
        .full(of_full),
        .rd_en(rd_en), .rd_data(of_data), .empty(rd_empty),
        .count()
    );

    assign rd_data  = of_data[63:0];
    assign rd_flags = of_data[66:64];

    // ------------------------------------------------------------ status counters
    always @(posedge clk) begin
        if (rst) begin
            cnt_corrected     <= 16'd0;
            cnt_uncorrectable <= 16'd0;
            cnt_resync        <= 16'd0;
            cnt_overflow      <= 16'd0;
        end else begin
            if (cw_valid && single_err) cnt_corrected     <= cnt_corrected     + 16'd1;
            if (cw_valid && double_err) cnt_uncorrectable <= cnt_uncorrectable + 16'd1;
            if (resync)                 cnt_resync        <= cnt_resync        + 16'd1;
            if (cw_valid && of_full)    cnt_overflow      <= cnt_overflow      + 16'd1;
        end
    end
endmodule