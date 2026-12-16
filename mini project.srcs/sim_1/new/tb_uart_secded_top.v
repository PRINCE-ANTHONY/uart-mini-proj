`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 16.12.2026 20:42:50
// Design Name: 
// Module Name: tb_uart_secded_top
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


// -----------------------------------------------------------------------------
// tb_uart_secded_top.v  -- end-to-end loopback test (txd -> rxd) with error injection
//   1. clean word            2. all 72 single-bit errors (must be corrected)
//   3. 100 random double-bit errors (must be flagged uncorrectable)
//   4. back-to-back burst of 6 words through the FIFOs
//   5. a dropped byte (assembler must time out, resync, and recover on the next word)
// CLKS_PER_BIT is 8 here to keep the simulation short.
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
module tb_uart_secded_top;
    localparam CPB = 8;

    reg         clk;
    reg         rst;
    reg         wr_en;
    reg  [7:0]  wr_data;
    wire        wr_full;
    wire        txd;
    wire        rxd;
    reg         drop_en;          // forces the line idle (high): simulates a lost byte
    reg         rd_en;
    wire [63:0] rd_data;
    wire [2:0]  rd_flags;
    wire        rd_empty;
    reg  [71:0] inject_mask;
    wire [15:0] cnt_corrected, cnt_uncorrectable, cnt_resync, cnt_overflow;

    assign rxd = txd | drop_en;

    uart_secded_top #(.CLKS_PER_BIT(CPB), .TX_FIFO_ABITS(4), .OUT_FIFO_ABITS(3)) dut (
        .clk(clk), .rst(rst),
        .wr_en(wr_en), .wr_data(wr_data), .wr_full(wr_full),
        .txd(txd), .rxd(rxd),
        .rd_en(rd_en), .rd_data(rd_data), .rd_flags(rd_flags), .rd_empty(rd_empty),
        .inject_mask(inject_mask),
        .cnt_corrected(cnt_corrected), .cnt_uncorrectable(cnt_uncorrectable),
        .cnt_resync(cnt_resync), .cnt_overflow(cnt_overflow)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer seed;
    integer errors;
    integer i, j, k, a, b;
    reg [63:0] w, got;
    reg [2:0]  fl;
    reg        ok;
    reg [63:0] expw [0:5];

    // ---- push one 64-bit word into the TX FIFO as 8 bytes -------------------------
    task send_word;
        input [63:0] word;
        integer bi;
        begin
            @(posedge clk); #1;
            for (bi = 0; bi < 8; bi = bi + 1) begin
                while (wr_full) begin @(posedge clk); #1; end
                wr_data = word[bi*8 +: 8];
                wr_en   = 1'b1;
                @(posedge clk); #1;
            end
            wr_en = 1'b0;
        end
    endtask

    // ---- pop one decoded word (waits up to 20000 clocks) ---------------------------
    task read_word;
        output [63:0] dd;
        output [2:0]  ff;
        output        got_ok;
        integer t;
        begin
            got_ok = 1'b0; dd = 64'd0; ff = 3'd0; t = 0;
            @(posedge clk); #1;
            while (rd_empty && t < 20000) begin @(posedge clk); #1; t = t + 1; end
            if (!rd_empty) begin
                dd = rd_data; ff = rd_flags;
                rd_en = 1'b1;
                @(posedge clk); #1;
                rd_en = 1'b0;
                got_ok = 1'b1;
            end
        end
    endtask

    task rnd64;
        output [63:0] r;
        begin
            r = {$random(seed), $random(seed)};
        end
    endtask

    initial begin
        seed = 32'h0BADCAFE; errors = 0;
        rst = 1'b1; wr_en = 1'b0; wr_data = 8'd0; rd_en = 1'b0;
        inject_mask = 72'd0; drop_en = 1'b0;
        repeat (5) @(posedge clk);
        #1 rst = 1'b0;

        // ---- 1. clean word ----------------------------------------------------------
        send_word(64'h0123456789ABCDEF);
        read_word(got, fl, ok);
        if (!ok || got !== 64'h0123456789ABCDEF || fl !== 3'b000) begin
            errors = errors + 1;
            $display("ERROR clean word: ok=%b got=%h flags=%b", ok, got, fl);
        end else $display("clean word OK");

        // ---- 2. all single-bit errors -------------------------------------------------
        for (k = 0; k < 72; k = k + 1) begin
            rnd64(w);
            inject_mask = 72'd1 << k;
            send_word(w);
            read_word(got, fl, ok);
            if (!ok || got !== w || fl !== 3'b001) begin
                errors = errors + 1;
                $display("ERROR single-bit %0d: ok=%b sent=%h got=%h flags=%b", k, ok, w, got, fl);
            end
        end
        inject_mask = 72'd0;
        $display("single-bit errors done, cnt_corrected=%0d (expect 72)", cnt_corrected);

        // ---- 3. random double-bit errors ------------------------------------------------
        for (i = 0; i < 100; i = i + 1) begin
            rnd64(w);
            a = {$random(seed)} % 72;
            b = {$random(seed)} % 72;
            while (b == a) b = {$random(seed)} % 72;
            inject_mask = (72'd1 << a) | (72'd1 << b);
            send_word(w);
            read_word(got, fl, ok);
            if (!ok || fl[1] !== 1'b1 || fl[0] !== 1'b0) begin
                errors = errors + 1;
                $display("ERROR double-bit %0d,%0d: ok=%b flags=%b", a, b, ok, fl);
            end
        end
        inject_mask = 72'd0;
        $display("double-bit errors done, cnt_uncorrectable=%0d (expect 100)", cnt_uncorrectable);

        // ---- 4. back-to-back burst through the FIFOs --------------------------------------
        for (i = 0; i < 6; i = i + 1) rnd64(expw[i]);
        fork
            begin : writer
                for (i = 0; i < 6; i = i + 1) send_word(expw[i]);
            end
            begin : reader
                for (j = 0; j < 6; j = j + 1) begin
                    read_word(got, fl, ok);
                    if (!ok || got !== expw[j] || fl !== 3'b000) begin
                        errors = errors + 1;
                        $display("ERROR burst word %0d: ok=%b exp=%h got=%h flags=%b", j, ok, expw[j], got, fl);
                    end
                end
            end
        join
        $display("burst test done");

        // ---- 5. dropped byte: timeout, resync, recovery ----------------------------------
        fork
            send_word(64'hDEADBEEF00112233);
            begin : dropper
                wait (dut.u_framer.idx == 4'd3);      // byte 3 is about to be sent
                drop_en = 1'b1;
                wait (dut.u_framer.idx == 4'd4);      // byte 3 has finished
                drop_en = 1'b0;
            end
        join
        read_word(got, fl, ok);                        // must time out: the word is lost
        if (ok) begin
            errors = errors + 1;
            $display("ERROR dropped byte: a word was delivered (%h)", got);
        end
        if (cnt_resync !== 16'd1) begin
            errors = errors + 1;
            $display("ERROR resync counter = %0d (expect 1)", cnt_resync);
        end
        send_word(64'hCAFEF00D12345678);
        read_word(got, fl, ok);
        if (!ok || got !== 64'hCAFEF00D12345678 || fl !== 3'b000) begin
            errors = errors + 1;
            $display("ERROR recovery word: ok=%b got=%h flags=%b", ok, got, fl);
        end else $display("dropped byte handled, next word recovered");

        if (cnt_overflow !== 16'd0) begin
            errors = errors + 1;
            $display("ERROR overflow counter = %0d", cnt_overflow);
        end

        if (errors == 0) $display("tb_uart_secded_top: ALL TESTS PASSED");
        else             $display("tb_uart_secded_top: FAILED, %0d errors", errors);
        $finish;
    end

    initial begin                      // watchdog
        #100_000_000;
        $display("tb_uart_secded_top: TIMEOUT");
        $finish;
    end
endmodule
