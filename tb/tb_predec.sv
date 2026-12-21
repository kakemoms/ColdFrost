module tb_predec;
    import ap68060_pkg::*;
    logic [15:0] opcode;
    pd_t decoded;
    logic [11:0] expected [0:65535];
    integer accepted;

    ap68060_predec dut(.op(opcode), .pd(decoded));

    initial begin
        $readmemh("tb/build/dec_expect.hex", expected);
        accepted = 0;
        for (int word_value = 0; word_value < 65536; word_value++) begin
            opcode = word_value[15:0];
            #1;
            if (decoded.legal !== expected[word_value][10] ||
                (decoded.legal && (decoded.ent + 9'd1 !== expected[word_value][8:0] ||
                                   decoded.tot < 1 || decoded.tot > 3 || decoded.slow)))
                $fatal(1, "predecode mismatch %h: %h expected %h", opcode, decoded, expected[word_value]);
            accepted += decoded.legal;
        end
        $display("PASS predecode: 65536 words, %0d accepted", accepted);
    end
endmodule
