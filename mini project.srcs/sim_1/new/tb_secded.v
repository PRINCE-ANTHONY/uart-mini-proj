`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 16.12.2026 20:52:46
// Design Name: 
// Module Name: tb_secded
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
// tb_secded.v  -- self-checking testbench for secded_enc_72_64 / secded_dec_72_64
//   1. encoder vs. golden vectors from the Python model (secded_vectors.mem)
//   2. no-error words, 3. every single-bit error, 4. every double-bit error,
//   5. random triple-bit errors (informational: shows what SECDED cannot do)
// Put secded_vectors.mem in the simulator's working directory (xsim: add it as a
// simulation source / copy into <project>.sim/sim_1/behav/xsim).
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
module tb_secded;
    reg  [63:0] d;
    wire [7:0]  chk;
    reg  [71:0] cw_in;
    wire [63:0] dout;
    wire        sng, dbl;
    wire [7:0]  syn;

    secded_enc_72_64 u_enc (.data_in(d), .check_out(chk));
    secded_dec_72_64 u_dec (.data_in(cw_in[63:0]), .check_in(cw_in[71:64]),
                            .data_out(dout), .single_err(sng), .double_err(dbl),
                            .syndrome(syn));

    integer seed;
    integer errors;
    integer i, k, n, a, b, c;
    integer tri_det, tri_mis, tri_oth;
    reg [71:0] vec [0:255];

    task apply;                       // send {chk,d} ^ mask into the decoder
        input [71:0] mask;
        begin
            #1;
            cw_in = {chk, d} ^ mask;
            #1;
        end
    endtask

    task rnd;
        begin
            d = {$random(seed), $random(seed)};
        end
    endtask

    initial begin
        seed   = 32'h1234_5678;
        errors = 0;
        cw_in  = 72'd0;
        d      = 64'd0;

        // ---- 1. golden vectors -------------------------------------------------
        $readmemh("secded_vectors.mem", vec);
        if ((^vec[0]) === 1'bx) begin
            $display("WARNING: secded_vectors.mem not found, golden-vector test skipped");
        end else begin
            for (i = 0; i < 256; i = i + 1) begin
                d = vec[i][63:0];
                #1;
                if (chk !== vec[i][71:64]) begin
                    errors = errors + 1;
                    $display("ERROR vector %0d: data=%h check=%h expected=%h", i, d, chk, vec[i][71:64]);
                end
            end
            $display("golden vectors checked: 256");
        end

        // ---- 2. no error -------------------------------------------------------
        for (n = 0; n < 1000; n = n + 1) begin
            rnd;
            apply(72'd0);
            if (dout !== d || sng !== 1'b0 || dbl !== 1'b0) begin
                errors = errors + 1;
                $display("ERROR no-error case: data=%h", d);
            end
        end

        // ---- 3. every single-bit error (data and check bits) ----------------------
        for (n = 0; n < 100; n = n + 1) begin
            rnd;
            for (k = 0; k < 72; k = k + 1) begin
                apply(72'd1 << k);
                if (dout !== d || sng !== 1'b1 || dbl !== 1'b0) begin
                    errors = errors + 1;
                    $display("ERROR single-bit: data=%h bit=%0d", d, k);
                end
            end
        end
        $display("single-bit cases checked: %0d", 100 * 72);

        // ---- 4. every double-bit error --------------------------------------------
        for (n = 0; n < 10; n = n + 1) begin
            rnd;
            for (a = 0; a < 71; a = a + 1) begin
                for (b = a + 1; b < 72; b = b + 1) begin
                    apply((72'd1 << a) ^ (72'd1 << b));
                    if (dbl !== 1'b1 || sng !== 1'b0) begin
                        errors = errors + 1;
                        $display("ERROR double-bit: data=%h bits=%0d,%0d", d, a, b);
                    end
                end
            end
        end
        $display("double-bit cases checked: %0d", 10 * 2556);

        // ---- 5. random triple-bit errors (informational) ----------------------------
        tri_det = 0; tri_mis = 0; tri_oth = 0;
        for (n = 0; n < 20000; n = n + 1) begin
            rnd;
            a = {$random(seed)} % 72;
            b = {$random(seed)} % 72;
            while (b == a) b = {$random(seed)} % 72;
            c = {$random(seed)} % 72;
            while (c == a || c == b) c = {$random(seed)} % 72;
            apply((72'd1 << a) ^ (72'd1 << b) ^ (72'd1 << c));
            if (dbl === 1'b1)                         tri_det = tri_det + 1;
            else if (sng === 1'b1 && dout !== d)      tri_mis = tri_mis + 1;
            else                                      tri_oth = tri_oth + 1;
        end
        $display("triple-bit errors (20000): detected=%0d miscorrected=%0d other=%0d",
                 tri_det, tri_mis, tri_oth);

        if (errors == 0) $display("tb_secded: ALL TESTS PASSED");
        else             $display("tb_secded: FAILED, %0d errors", errors);
        $finish;
    end
endmodule
