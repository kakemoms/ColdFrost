module tb_emac;
    logic clk = 0, nreset = 0, valid = 0, commit = 0, kill = 0;
    logic [3:0] command;
    logic [15:5] control;
    logic [31:0] rx, ry, load_data = 0;
    wire hold, advance;
    wire [31:0] result, address_mask;
    wire [4:0] flags;
    assign advance = valid && !hold;
    always #5 clk = ~clk;
    always @(posedge clk) commit <= nreset && advance && !kill;
    cf_mac dut(.*);

    task automatic issue(input logic [3:0] operation, input logic [1:0] dest,
                         input logic [31:0] left, right, expected, input integer stalls);
        valid = 1;
        command = operation;
        control = {dest, 2'b00, 7'b1000000};
        rx = left;
        ry = right;
        repeat (stalls) begin
            #1;
            if (hold !== 1) $fatal(1, "early EMAC read command=%d dest=%d", command, dest);
            @(negedge clk);
        end
        #1;
        if (hold !== 0 || result !== expected)
            $fatal(1, "command=%d dest=%d hold=%b result=%h expected=%h", command, dest, hold, result, expected);
        @(negedge clk);
    endtask

    initial begin
        repeat (2) @(negedge clk);
        nreset = 1;
        issue(0, 0, 3, 5, 0, 0);
        issue(0, 0, 4, 7, 0, 0);
        issue(4, 1, 0, 0, 0, 0);
        issue(4, 0, 0, 0, 43, 2);
        issue(0, 2, 'h10000, 'h10000, 0, 0);
        issue(10, 3, 0, 0, 1, 3);
        issue(5, 0, 0, 0, 1, 0);
        issue(2, 0, 'h30, 0, 0, 0);
        issue(0, 1, 1, 'h400000, 0, 0);
        issue(10, 1, 0, 0, 0, 3);
        issue(0, 1, 3, 'h400000, 0, 0);
        issue(10, 1, 0, 0, 'h00020000, 3);
        issue(0, 3, 3, 'h40000000, 0, 0);
        issue(4, 3, 0, 0, 2, 4);
        issue(0, 3, 3, 'h40000000, 0, 0);
        issue(4, 3, 0, 0, 3, 4);
        issue(2, 0, 'hc0, 0, 0, 0);
        issue(1, 0, 0, 0, 0, 0);
        issue(9, 0, 0, 0, 0, 0);
        issue(0, 0, 'hffffffff, 'hffffffff, 0, 0);
        issue(4, 0, 0, 0, 'hffffffff, 4);
        issue(10, 0, 0, 0, 0, 0);
        issue(5, 0, 0, 0, 'h1c2, 0);
        kill = 1;
        issue(1, 0, 23, 0, 0, 0);
        kill = 0;
        issue(4, 0, 0, 0, 'hffffffff, 1);
        // Positive value with bit 31 set. A saturated read must leave
        // the raw accumulator and flags intact (demo record 59).
        issue(2, 0, 'h80, 0, 0, 0);
        issue(1, 0, 'h7fffffff, 0, 0, 0);
        issue(9, 0, 'h7fff, 0, 0, 0);
        issue(0, 0, 2, 2, 0, 0);
        issue(4, 0, 0, 0, 'h7fffffff, 4);
        issue(10, 0, 0, 0, 'h7fff, 0);
        issue(5, 0, 0, 0, 'h81, 0);
        issue(2, 0, 0, 0, 0, 0);
        issue(4, 0, 0, 0, 'h80000003, 0);
        // Negative value with bit 31 clear.
        issue(2, 0, 'h80, 0, 0, 0);
        issue(1, 0, 'h7fffffff, 0, 0, 0);
        issue(9, 0, 'hffff, 0, 0, 0);
        issue(4, 0, 0, 0, 'h80000000, 4);
        issue(10, 0, 0, 0, 'hffff, 0);
        issue(2, 0, 0, 0, 0, 0);
        issue(4, 0, 0, 0, 'h7fffffff, 0);
        $display("PASS EMAC: forwarding, read latency, rounding, saturation and kill");
        $finish;
    end
endmodule
