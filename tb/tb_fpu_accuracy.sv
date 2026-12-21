// Isolated V4e operations. See check_fpu.py for the oracle.
// Drive at falling edges and sample after the writeback edge has settled.
module tb_fpu_accuracy #(parameter bit PIPE = 0);
    bit clk, nreset, req, fm_we, cr_we, ce = 1;
    always #5 clk = !clk;
    logic [6:0] op;
    logic [2:0] op_class, fmt;
    logic [2:0] src_index, dst_index;
    logic [63:0] operand;
    wire [63:0] dout;
    logic [2:0] fm_sel;
    logic [1:0] cr_sel;
    logic [31:0] cr_data;
    logic [63:0] fm_data;
    wire done, busy, issued, exc, pending, ready;
    wire [7:0] vector, pending_vector;
    wire [31:0] status;

    cf_fpu #(.PIPE(PIPE)) dut (
        .clk(clk), .ce(ce), .nreset(nreset), .req(req),
        .op_class(op_class), .opmode(op), .src_fmt(fmt), .src_r(src_index), .dst_r(dst_index),
        .din(operand), .ready(ready), .dout(dout),
        .done(done), .busy(busy), .piped(issued),
        .exc_req(exc), .exc_vec(vector), .pending(pending), .pending_vector(pending_vector),
        .fpsr(status),
        .list_we(8'd0), .list_data(512'd0), .fm_sel(fm_sel), .fm_we(fm_we), .fm_wdata(fm_data),
        .cr_sel(cr_sel), .cr_we(cr_we), .cr_wdata(cr_data),
        .bsun_req(1'b0), .ia_we(1'b0), .ia_wdata(32'd0),
        .frestore_we(1'b0), .frestore_wd(64'd0), .restore_control(16'd0),
        .restore_status(32'd0), .fp_reset(1'b0)
    );

    task automatic step(input logic request, input [6:0] operation, input [2:0] source, dest,
                        input logic expect_ready, expect_done);
        req = request; op = operation; src_index = source; dst_index = dest;
        @(posedge clk);
        if (ready !== expect_ready) $fatal(1, "ready %b for op %h at %t",ready,op,$time);
        @(negedge clk);
        if (done !== expect_done) $fatal(1, "done %b for op %h at %t",done,op,$time);
    endtask

    task automatic check_schedule;
        op_class = 0; fmt = 0; operand = 0;
        fm_we = 1;
        for (int i=0; i<4; i++) begin
            fm_sel = i;
            fm_data = i == 0 ? 64'h4008000000000000 :
                      i == 2 ? 64'h4000000000000000 : 64'h3ff0000000000000;
            @(negedge clk);
        end
        fm_we = 0;
        // Three independent operations, followed by a RAW dependency.
        step(1,'h22,1,0,1,0);
        step(PIPE,'h23,2,2,PIPE,0);
        step(PIPE,'h28,1,3,PIPE,0);
        step(1,'h22,0,1,0,1);
        if (dut.regs[0] !== 64'h4010000000000000) $fatal(1, "first write");
        step(1,'h22,0,1,1,PIPE);
        if (PIPE && dut.regs[2] !== 64'h4010000000000000) $fatal(1, "second write");
        step(0,0,0,0,0,PIPE);
        if (PIPE && (dut.regs[3] !== 0 || status !== 'h04000000)) $fatal(1, "third write");
        step(0,0,0,0,0,0);
        step(0,0,0,0,0,1);
        if (dut.regs[1] !== 64'h4014000000000000 || status !== 0) $fatal(1, "RAW result");

        // Clock pauses must not advance the recurrence. A dependent write
        // may see neither a partial root nor an early done pulse.
        step(1,4,0,0,1,0);
        repeat (20) step(0,0,0,0,0,0);
        ce = 0;
        repeat (5) step(0,0,0,0,0,0);
        ce = 1;
        repeat (34) step(0,0,0,0,0,0);
        if (dut.regs[0] !== 64'h4010000000000000) $fatal(1, "early root");
        step(0,0,0,0,0,1);
        if (dut.regs[0] !== 64'h4000000000000000) $fatal(1, "paused root");
        step(1,'h20,1,0,1,0);
        nreset = 0;
        req = 0;
        @(negedge clk);
        nreset = 1;
        repeat (24) step(0,0,0,0,1,0);
        if (dut.fr_valid !== 0 || status !== 0) $fatal(1, "late write after reset");
        $display("PASS FPU schedule PIPE=%b: interlocks, ordered writes, clock enable and reset",PIPE);
    endtask

    integer fd, out_fd, count, cycles, fields;
    logic [63:0] dst, src;
    logic [15:0] control;
    logic piped;
    string output_path;
    initial begin
        if (!$value$plusargs("out=%s", output_path)) $fatal(1, "missing output path");
        fd = $fopen("tb/build/fpu_vectors.txt", "r");
        out_fd = $fopen(output_path, "w");
        if (!fd || !out_fd) $fatal(1, "cannot open FPU test files");
        repeat (3) @(negedge clk);
        nreset = 1;
        check_schedule();
        src_index = 1;
        dst_index = 0;
        count = 0;
        while (!$feof(fd)) begin
            fields = $fscanf(fd, "%h %h %h %h %h %h %h\n",
                             op, control, dst, src, op_class, fmt, operand);
            if (fields != 7) $fatal(1, "bad vector %d", count);
            fm_we = 1; fm_sel = 0; fm_data = dst;
            cr_we = 1; cr_sel = 1; cr_data = 0;
            @(negedge clk);
            fm_sel = 1; fm_data = src;
            cr_sel = 2; cr_data = {16'd0, control};
            @(negedge clk);
            fm_we = 0; cr_we = 0;
            @(negedge clk);
            req = 1;
            @(posedge clk);
            if (ready !== 1) $fatal(1, "unexpected interlock %d", count);
            piped = issued;
            @(negedge clk);
            req = 0;
            cycles = 1;
            while (done !== 1) begin
                if (cycles >= 160) $fatal(1, "stuck vector %d", count);
                @(negedge clk);
                cycles = cycles + 1;
            end
            if (busy !== 0 || dut.fr_valid !== 3) $fatal(1, "bad completion %d", count);
            $fdisplay(out_fd, "%016h %08h %02h %02h %016h %0d %b", dut.regs[0],
                      status, exc ? vector : 8'd0, pending ? pending_vector : 8'd0,
                      op_class == 3 && !exc ? dout : 64'd0, cycles, piped);
            count = count + 1;
        end
        $fclose(fd);
        $fclose(out_fd);
        $display("Captured %0d operations with PIPE=%b", count, PIPE);
        $finish;
    end
endmodule
