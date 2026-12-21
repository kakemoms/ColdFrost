module tb_mmu;
    logic clk = 0, nreset = 0, mdis = 0;
    logic control_write = 0, accept = 0, adv_dc1 = 0, adv_dc2 = 0, adv_ex = 0, adv_wb = 0, kill = 0;
    logic fetch_valid = 0, fetch_super = 0, data_super = 1, data_write = 1, data_read = 0, data_long = 1;
    logic [7:0] control_number = 8;
    logic [31:0] control_data = 'hffff0001, fetch_va = 0, data_va = 0, store_value = 0;
    wire translate, fetch_fault, fetch_miss, fault_miss, internal_access, data_fault, busy, local_dc2, local_ex, local_wb, fault_pending;
    wire [31:0] fetch_pa, data_pa, read_value, fault_address;
    cf_mmu dut(.*);
    always #5 clk = !clk;

    task automatic access(input logic [31:0] location, value, input logic cancel = 0);
        data_va = location; store_value = value; accept = 1;
        @(negedge clk); accept = 0; adv_dc1 = 1;
        @(negedge clk); adv_dc1 = 0; adv_dc2 = 1; kill = cancel;
        @(negedge clk); adv_dc2 = 0; adv_ex = 1; kill = 0;
        @(negedge clk); adv_ex = 0; adv_wb = 1;
        @(negedge clk); adv_wb = 0;
        if (busy !== 0) $fatal(1, "MMU pipeline did not drain");
    endtask

    task automatic write_reg(input logic [15:0] offset, input logic [31:0] value);
        access({16'hffff, offset}, value);
    endtask

    initial begin
        @(negedge clk); nreset = 1; control_write = 1;
        @(negedge clk); control_number = 3; control_data = 7;
        @(negedge clk); control_write = 0;
        access('hffff0000, 1, 1);
        if (translate !== 0) $fatal(1, "squashed MMUCR write");
        write_reg(20, 'h1230001d); write_reg(24, 'h4560001a); write_reg(4, 3);
        write_reg(20, 'h80000003); write_reg(24, 'h10000204); write_reg(4, 'h13);
        write_reg(20, 'h70000003); write_reg(24, 'h20000338); write_reg(4, 3);
        write_reg(0, 1);
        fetch_va = 'h80001ffe; data_va = 'h123ffffc; #1;
        if (fetch_fault !== 0 || fetch_pa !== 'h10001ffe || data_fault !== 0 || data_pa !== 'h456ffffc)
            $fatal(1, "8K/1M mapping");
        fetch_va = 'h80002000; data_va = 'h700003fc; #1;
        if (fetch_fault !== 1 || data_fault !== 0 || data_pa !== 'h200003fc) $fatal(1, "page sizes");
        data_super = 0; access('h700003fc, 0);
        if (dut.status !== 'h22 || dut.address !== 'h700003fc) $fatal(1, "supervisor fault");
        data_super = 1; access('h70000400, 0);
        if (dut.status !== 0 || dut.address !== 'h70000400) $fatal(1, "DTLB miss");
        write_reg(0, 3); data_va = 'h12300000; #1;
        if (data_fault !== 1) $fatal(1, "supervisor ASID zero");
        write_reg(0, 1); write_reg(4, 'h40); data_va = 'h12300000; #1;
        if (data_fault !== 0) $fatal(1, "locked page cleared");
        data_va = 'h70000000; #1;
        if (data_fault !== 1) $fatal(1, "unlocked page retained");
        write_reg(4, 'h80); data_va = 'h12300000; #1;
        if (data_fault !== 1) $fatal(1, "clear all");
        mdis = 1; #1;
        if (data_fault !== 0 || data_pa !== data_va || fetch_fault !== 0 || fetch_pa !== fetch_va)
            $fatal(1, "translation bypass");
        $display("PASS MMU: page sizes, permissions, ASID, invalidation, kill and bypass");
        $finish;
    end
endmodule
