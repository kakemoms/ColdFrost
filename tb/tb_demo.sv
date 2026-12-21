// Bare-metal test_harness.c memory map, with TRAP #0 as the exit signal.
module tb_demo #(parameter bit FPU_PIPE = 0);
    logic clk = 0, reset_n = 0, acknowledge_n = 1, error_n = 1, avec_n = 1;
    logic [2:0] level = 0;
    logic [31:0] data_in, address, data_out, pc;
    logic [1:0] transfer_type, size;
    logic [2:0] modifier;
    logic address_valid, start_n, read_cycle, data_valid, halted;
    logic [31:0] ram [0:4194303];
    logic [31:0] destination, mask;
    logic store_pending = 0;
    always #5 clk = ~clk;

    ColdFrost #(.FPU_PIPE(FPU_PIPE)) cpu(
        .clk(clk), .rsti_n(reset_n), .bclk_en(1'b1),
        .a_o(address), .a_oe(address_valid), .a_i(32'd0), .ts_n_i(1'b1),
        .d_o(data_out), .d_oe(data_valid), .siz(size), .tt(transfer_type), .tm(modifier),
        .tt_i(2'd0), .snoop_n(1'b1), .d_i(data_in), .rw_n(read_cycle), .ts_n(start_n),
        .ta_n(acknowledge_n), .tea_n(error_n), .tra_n(1'b1), .tci_n(1'b1),
        .tbi_n(1'b1), .cla_n(1'b1), .ipl_n(~level), .avec_n(avec_n),
        .bg_n(1'b0), .bgr_n(1'b1), .bb_n_i(1'b1), .btt_n_i(1'b1),
        .cdis_n(1'b1), .mdis_n(1'b1), .dbg_pc(pc), .dbg_halted(halted));

    string file_name;
    integer cycles=0, retired=0;
    initial begin
        if (!$value$plusargs("image=%s",file_name)) $fatal(1,"missing image");
        $readmemh(file_name,ram);
        ram[0]='h1000000;
        ram[1]='h10000;
        repeat(6) @(negedge clk);
        reset_n=1;
    end
    always @(posedge clk) begin
        acknowledge_n <= 1;
        store_pending <= 0;
        if (store_pending) begin
            if (data_valid !== 1) $fatal(1,"missing write");
            ram[destination[23:2]] <= (ram[destination[23:2]] & ~mask) | (data_out & mask);
            $display("W %08h %08h %08h %08h",destination,data_out,mask,pc);
        end
        if (reset_n && address_valid && !start_n) begin
            if (address >= 'h1000000) $fatal(1,"outside RAM %h pc=%h",address,pc);
            acknowledge_n <= 0;
            if (read_cycle) data_in <= ram[address[23:2]];
            else begin
                store_pending <= 1;
                destination <= address;
                case(size)
                    ap68060_pkg::SIZ_B: mask <= 32'hff000000 >> (8*address[1:0]);
                    ap68060_pkg::SIZ_W: mask <= 32'hffff0000 >> (8*address[1:0]);
                    default: mask <= '1;
                endcase
            end
        end
        if (reset_n) begin
            cycles++;
            if (cpu.be.wb_bound && !cpu.be.wb_u.exr) begin
                retired += cpu.be.wb_u.paired || cpu.be.wb_u.folded_bcc ? 2 : 1;
                if ($test$plusargs("trace")) $display("PC %h",cpu.be.wb_u.pc);
            end
            if (cpu.be.x_go) begin
                $display("EXIT vector=%0d pc=%08h cycles=%0d retired=%0d",cpu.be.x_vec,cpu.be.wb_u.pc,cycles,retired);
                $finish;
            end
            if (halted || cycles > 500000) $fatal(1,"stopped pc=%h",pc);
        end
    end
endmodule
