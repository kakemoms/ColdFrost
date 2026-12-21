module tb_decode;
    import ap68060_pkg::*;
    import ap68060_upkg::*;
    logic clk = 0, nreset = 0;
    logic [15:0] win [8];
    logic [3:0] available;
    logic [1:0] count;
    logic [2:0] consumed;
    logic [7:0] faults = 0, taken = 0;
    logic allow_pair = 0;
    pd_t decoded;
    dinst_t head;
    integer checks = 0;

    always #5 clk = ~clk;
    ap68060_predec predec(.op(win[0]), .pd(decoded));
    ap68060_decode dut(
        .allow_pair(allow_pair), .consume(consumed),
        .clk(clk), .nreset(nreset), .flush(1'b0), .ras_rv(1'b0), .ras_rtp(3'd0), .ras_rn(4'd0),
        .win(win), .win_flt(faults), .win_fdem(8'd0), .win_fatc(8'd0), .win_bt(taken),
        .bt_tgt(32'd0), .target_bypass(1'b0), .pd0(decoded), .pd0_n(decoded), .qcnt(available), .qpc(32'h1000),
        .q_odd(1'b0), .smode(1'b1), .rq_n(count), .rq0(head), .rq_pop(1'b0), .rq_pop_e(1'b0),
        .bht_we(1'b0), .bht_wa(8'd0), .bht_dis(1'b0), .lp_we(1'b0), .lp_wa(12'd0),
        .lp_tk(1'b0), .lp_mp(1'b0));

    task automatic check(input logic [15:0] opcode, extension,
                         input logic [3:0] words, input logic [7:0] vector);
        @(negedge clk);
        nreset = 0;
        win[0] = opcode;
        win[1] = extension;
        available = 0;
        @(negedge clk);
        nreset = 1;
        for (int supplied = 1; supplied <= words; supplied++) begin
            available = supplied[3:0];
            @(negedge clk);
            if (supplied < words && count !== 0) $fatal(1, "early decode %h", opcode);
        end
        if (count !== 1 || head.exc !== vector || head.ilen !== words ||
            (vector != 0 && head.rt !== UA_DEC_EXC))
            $fatal(1, "%h %h: queued %d vector %d length %d", opcode, extension, count, head.exc, head.ilen);
        checks++;
    endtask

    task automatic check_pair(input logic [15:0] older, younger, input logic expected,
                              input logic enabled = 1, input logic [7:0] fetch_faults = 0,
                              input logic [7:0] predictions = 0, input logic [3:0] supplied = 2);
        @(negedge clk);
        nreset = 0;
        win[0] = older;
        win[1] = younger;
        faults = fetch_faults;
        taken = predictions;
        allow_pair = enabled;
        available = supplied;
        @(negedge clk);
        nreset = 1;
        #1;
        if (consumed !== (expected ? 3'd2 : 3'd1))
            $fatal(1, "pair %h %h consumed %d", older, younger, consumed);
        @(negedge clk);
        if (count !== 1 || head.paired !== expected || head.ilen !== (expected ? 2 : 1) ||
            (expected && (head.ext1 !== (head.move_first ? older : younger) ||
                          head.opw !== (head.move_first ? younger : older) || head.exc !== 0)))
            $fatal(1, "pair %h %h queued incorrectly", older, younger);
        checks++;
    endtask

    initial begin
        for (int slot = 0; slot < 8; slot++) win[slot] = 0;
        available = 0;
        check('h4e71, 0, 1, 0);
        check('h7001, 0, 1, 0);
        check('hd081, 0, 1, 0);
        check('hd041, 0, 1, 4);
        check('h0680, 0, 3, 0);
        check('h0690, 0, 1, 4);
        check('h51c8, 0, 1, 4);
        check('h51fa, 0, 2, 0);
        check('h52fa, 0, 1, 4);
        check('h60ff, 0, 3, 0);
        check('h317c, 0, 3, 0);
        check('h217c, 0, 1, 4);
        check('h2030, 'h0800, 2, 0);
        check('h2230, 'h0c00, 2, 0);
        check('h2030, 'h0000, 2, 3);
        check('h2030, 'h0e00, 2, 4);
        check('h203b, 'h0900, 2, 3);
        check('h2030, 'h0900, 2, 3);
        check('h2180, 'h0900, 2, 3);
        check('h4e60, 0, 1, 0);
        check('h4e6f, 0, 1, 0);
        check('h4e7b, 'h0800, 2, 0);
        check('h48d0, 3, 2, 0);
        check('h48e7, 0, 1, 4);
        check('h4c00, 'h1800, 2, 0);
        check('h4c00, 'h1400, 2, 4);
        check('h4c40, 'h1001, 2, 0);
        check('h4c40, 'h3002, 2, 0);
        check('h4c40, 'h3802, 2, 0);
        check('h4c40, 'h380a, 2, 4);
        check('ha141, 0, 1, 0);
        check('haf48, 0, 1, 0);
        check('haf78, 'h2000, 2, 0);
        check('haf7c, 0, 1, 10);
        check('h7308, 0, 1, 0);
        check('h737c, 'h8001, 2, 0);
        check('h7380, 0, 1, 0);
        check('h73fb, 'h0800, 2, 0);
        check('h73fd, 0, 1, 4);
        check('h4c87, 0, 1, 0);
        check('h4c88, 0, 1, 4);
        check('h4c40, 'h1401, 2, 4);
        check('h4e7a, 0, 1, 4);
        check('h4e7b, 'h0801, 2, 0);
        check('h4e7b, 'h0808, 2, 4);
        check('h4e70, 0, 1, 4);
        check('h4afc, 0, 1, 4);
        check('h4e45, 0, 1, 37);
        check('h4e75, 0, 1, 0);
        check('hf468, 0, 1, 0);
        check('h01bc, 0, 1, 4);
        check('h013c, 0, 1, 4);
        check('h8100, 0, 1, 4);
        check('h0108, 0, 1, 4);
        check('h0ad0, 0, 1, 4);
        check('he8c0, 0, 1, 4);
        check('he398, 0, 1, 4);
        check('hf200, 0, 2, 0);
        check('hf200, 'h4800, 2, 11);
        check('hf200, 'h000e, 2, 11);
        check('hf210, 'h5400, 2, 0);
        check('hf210, 'hd081, 2, 0);
        check('hf228, 'hf081, 3, 0);
        check('hf23a, 'hd081, 3, 0);
        check('hf23a, 'hf081, 3, 11);
        check('hf210, 'hd000, 2, 11);
        check('hf210, 'hd880, 2, 11);
        check('hf218, 'hd081, 2, 11);
        check('hf320, 0, 1, 11);
        check('hf310, 0, 1, 0);
        check('hf368, 0, 2, 0);
        check('hf280, 0, 2, 0);
        check('h4e7b, 'h0008, 2, 0);
        check('h4e7b, 'h0003, 2, 0);
        check('hf620, 0, 1, 11);
        check('hf518, 0, 1, 11);
        check('ha000, 0, 2, 0);
        check('ha200, 'h0900, 2, 0);
        check('ha200, 'h0400, 2, 4);
        check('ha200, 'h0001, 2, 4);
        check('ha498, 'h1820, 2, 0);
        check('ha4a8, 'h1800, 3, 0);
        check('ha498, 'h1810, 2, 0);
        check('ha280, 'h0810, 2, 0);
        check('ha711, 0, 1, 0);
        check('ha5c0, 0, 1, 0);
        check('hab80, 0, 1, 0);
        check('haf3c, 0, 3, 0);
        check('ha13c, 0, 3, 0);
        check('ha9c0, 0, 1, 0);
        check('ha010, 0, 2, 0);
        check('ha030, 0, 1, 10);
        check_pair('h7001, 'h7202, 1);
        check_pair('h7204, 'hd081, 1);
        check_pair('h2602, 'h9083, 1);
        check_pair('h7001, 'hd081, 0);
        check_pair('h7204, 'hd091, 0);
        check_pair('h5280, 'h2202, 1);
        check_pair('hd081, 'ha142, 1);
        check_pair('h7001, 'h2200, 0);
        check_pair('h7001, 'h7002, 0);
        check_pair('h5280, 'h2011, 0);
        check_pair('h2010, 'h7202, 0);
        check_pair('h4e75, 'h7202, 0);
        check_pair('h7001, 'h7202, 0, 0);
        check_pair('h7001, 'h7202, 0, 1, 2);
        check_pair('h7001, 'h7202, 0, 1, 0, 2);
        check_pair('h7001, 'h7202, 0, 1, 0, 0, 1);
        $display("PASS D1: %0d directed cases", checks);
        $finish;
    end
endmodule
