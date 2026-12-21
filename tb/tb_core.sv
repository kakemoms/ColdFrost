module tb_core #(parameter bit DUAL_ISSUE = 1, BRANCH_FOLD = 1, LOOP_PRED = 0,
                 parameter bit HAS_FPU = 1, HAS_MMU = 1,
                 parameter int BHT_AW = 8, BTB_AW = 8);
    logic clk = 0, reset_n = 0;
    logic [31:0] address, data_in, data_out, pc;
    logic [1:0] size;
    logic data_valid, store_pending = 0;
    logic [15:0] rom [0:255];
    logic [31:0] expected [0:63], halt_pc;
    integer words = 0, stores = 0, planned = 0;

    task automatic emit(input logic [15:0] opcode);
        rom[words] = opcode;
        words++;
    endtask

    task automatic store(input logic [2:0] regnum, input logic [31:0] value);
        emit(16'h21c0 | regnum);
        emit(16'h2000 + planned * 4);
        expected[planned] = value;
        planned++;
    endtask

    task automatic immediate(input logic [15:0] opcode, input logic [31:0] value);
        emit(opcode); emit(value[31:16]); emit(value[15:0]);
    endtask

    task automatic fp_program();
        emit('h7006); emit('h7207);
        emit('hf200); emit('h4000);
        emit('hf201); emit('h4080);
        emit('hf200); emit('h0423);
        emit('hf202); emit('h6000); store(2, 42);
        emit('hf200); emit('h0422);
        emit('hf200); emit('h0004);
        emit('hf203); emit('h6400); store(3, 'h40e00000);
        emit('hf200); emit('h0438);
        emit('hf281); emit(4); emit('h7200); store(1, 7);
        immediate('h207c, 'h3010); immediate('h227c, 'h200c);
        emit('hf210); emit('h5400);
        emit('hf200); emit('h0022);
        emit('hf211); emit('h7400);
        expected[planned] = 'h40000000; planned++;
        expected[planned] = 1; planned++;
        emit('h7080); emit('hf200); emit('h9000);
        emit('hf204); emit('hb000); store(4, 'hff00);
    endtask

    task automatic mmu_write(input logic [15:0] offset, input logic [31:0] value);
        immediate('h203c, value); emit('h2140); emit(offset);
    endtask

    task automatic map_page(input integer slot, input logic [31:0] tag, descriptor);
        mmu_write(16, slot); mmu_write(20, tag); mmu_write(24, descriptor); mmu_write(4, 10);
    endtask

    logic translated_fetch = 0;
    task automatic mmu_program();
        immediate('h207c, 'h10000); immediate('h203c, 'h10001);
        emit('h4e7b); emit(8);
        emit('h7003); emit('h4e7b); emit(3);
        map_page(0, 'h1003, 'h5104);
        map_page(32, 'h2003, 'h2118);
        map_page(33, 'h400d, 'h3110);
        mmu_write(16, 'h4001); mmu_write(4, 'h100);
        emit('h2028); emit(8); store(0, 2);
        emit('h2028); emit(4); store(0, 'h210000);
        mmu_write(0, 1); emit('h4e71);
        emit('h2038); emit('h4000); store(0, 'h80ff1234);
        emit('h2010); store(0, 1);
        if ($test$plusargs("mmu_fault")) begin emit('h21c0); emit('h4000); end
    endtask

    task automatic mac_check(input logic [15:0] opcode, input logic [31:0] value);
        emit(opcode); store(6, value);
    endtask

    task automatic mac_program;
        mac_check('ha986, 0);
        mac_check('had86, 'hffffffff);
        immediate('ha13c, 0);
        emit('h70fe); emit('h7203);
        emit('ha200); emit('h0000);
        emit('ha200); emit('h0000);
        emit('ha200); emit('h0100);
        mac_check('ha186, -6);
        mac_check('ha986, 8);
        emit('ha9c0); emit('h42c7); store(7, 8);
        immediate('h203c, 'h00040002); immediate('h223c, 'h00030005);
        emit('ha200); emit('h0280);
        emit('ha200); emit('h0740);
        mac_check('ha186, -4);
        emit('h7003); emit('h7205); emit('ha100);
        emit('ha200); emit('h0800);
        emit('ha200); emit('h0900);
        mac_check('ha186, 3);
        immediate('ha93c, 'h80);
        immediate('ha13c, 'h7ffffffe);
        emit('ha200); emit(0); emit('ha200); emit('h0100);
        mac_check('ha186, 'h7ffffffe); mac_check('ha986, 'h80);
        emit('ha100); mac_check('ha986, 'h80);
        immediate('ha93c, 'hc0);
        emit('ha200); emit('h0100);
        mac_check('ha186, 0); mac_check('ha986, 'h1c6);
        emit('h7440); emit('ha902); emit('h70ff); emit('h7202);
        emit('ha200); emit(0); mac_check('ha186, 'h1fffe);
        immediate('ha93c, 'h20); immediate('ha13c, 0);
        immediate('h203c, 'h40004000); immediate('h223c, 'h40000000);
        emit('ha200); emit('h0080); mac_check('ha186, 'h20000000);
        emit('ha200); emit('h0800); mac_check('ha186, 'h40002000);
        immediate('ha93c, 'h30); immediate('ha13c, 0);
        emit('h7003); emit('ha200); emit('h0800); mac_check('ha186, 2);
        emit('h7001); emit('ha200); emit('h0800); mac_check('ha186, 2);
        immediate('ha93c, 'h60); immediate('ha13c, 'h00038000);
        mac_check('ha186, 4);
        immediate('ha93c, 0); mac_check('ha186, 'h00038000);
        immediate('ha13c, 0); immediate('had3c, 'hfffb); mac_check('had86, 'hfffffffb);
        immediate('h207c, 'h3000); emit('h7003); emit('h7205);
        emit('ha498); emit('h1820); store(2, 'h80ff1234);
        emit('h2c08); store(6, 'h3000);
        emit('ha4a8); emit('h1820); emit(4); store(2, 'h80ff1234);
        emit('ha498); emit('h1000); emit('h2c08); store(6, 'h3004);
        emit('ha4a0); emit('h1020); store(2, 'h80ff1234);
        emit('ha490); emit('h1100); store(2, 'h80ff1234);
        mac_check('ha186, 45);
        emit('ha189); emit('ha109); mac_check('ha186, 45);
        emit('h7800); emit('h6704); emit('ha200); emit(0);
        mac_check('ha186, 45);
        immediate('ha13c, 'h7fffffff);
        emit('ha200); emit(0); emit('ha200); emit('h0100);
        mac_check('ha186, 'h7fffffff); mac_check('ha986, 0);
        immediate('ha13c, 0);
        emit('h7003); emit('h7205);
        emit('ha098); emit('h1000);
        store(0, 'h80ff1234); mac_check('ha186, 15);
    endtask

    task automatic emac_program;
        emit('h7003); emit('h7205);
        immediate('ha13c, 100); immediate('ha33c, 200);
        immediate('ha53c, 300); immediate('ha73c, 400);
        emit('ha200); emit('h0800); emit('ha280); emit('h0900);
        emit('ha200); emit('h0810); emit('ha280); emit('h0110);
        mac_check('ha186, 115); mac_check('ha386, 185);
        mac_check('ha586, 315); mac_check('ha786, 385);
        immediate('h207c, 'h3000);
        emit('ha410); emit('h1800); store(2, 'h80ff1234);
        emit('ha490); emit('h1810); store(2, 'h80ff1234);
        emit('ha410); emit('h1110); store(2, 'h80ff1234);
        mac_check('ha386, 200); mac_check('ha586, 330); mac_check('ha786, 370);
        immediate('hab3c, 'h1234abcd); immediate('haf3c, 'h9876fedc);
        mac_check('hab86, 'h1234abcd); mac_check('haf86, 'h9876fedc);
        emit('ha711); mac_check('haf86, 'h1234fedc); mac_check('ha7c6, 200);
        mac_check('ha786, 0); mac_check('haf86, 'h0000fedc);
        immediate('ha93c, 'h80); immediate('ha53c, 'hffffffff);
        immediate('haf3c, 'h00007fff); emit('ha200); emit('h0810);
        mac_check('ha986, 'h482); mac_check('ha586, 'h7fffffff);
        emit('ha200); emit('h0910); mac_check('ha586, 'h7fffffff);
        emit('ha712); mac_check('ha986, 'hc82); mac_check('ha7c6, 'h7fffffff);
        mac_check('ha986, 'h482); emit('ha500); mac_check('ha986, 'h80);
        immediate('ha13c, 'h7fffffff); emit('ha200); emit(0);
        mac_check('ha986, 'h81); mac_check('ha186, 'h7fffffff);
        emit('ha9c0); emit('h42c7); store(7, 1);
        immediate('ha93c, 0); mac_check('ha186, 'h8000000e);
        immediate('h203c, 'h100000); immediate('h223c, 'h100000);
        emit('ha280); emit('h0810); mac_check('ha986, 'h806);
        immediate('ha93c, 'h30); immediate('ha33c, 3);
        immediate('hab3c, 'h00800000); mac_check('ha386, 4);
        mac_check('hab86, 'h00800000);
        immediate('ha33c, 2); immediate('hab3c, 'h00800000); mac_check('ha386, 2);
        immediate('h203c, 'h80000000); immediate('ha73c, 0);
        emit('ha080); emit('h0810); mac_check('ha786, 'h80000000); mac_check('ha986, 'h31);
        immediate('ha93c, 'hb0); mac_check('ha786, 'h7fffffff);
        immediate('ha93c, 'he0); mac_check('ha786, 'h7fff);
    endtask

    task automatic check_result(input logic [2:0] regnum, input logic [31:0] value,
                                input logic [4:0] flags);
        emit(16'h42c7);
        store(regnum, value);
        store(7, {27'd0, flags});
    endtask
    logic address_valid, start_n, read_cycle, retire, halted;
    logic acknowledge_n = 1;
    logic retire_pair;
    integer reads = 0, retired = 0, pairs = 0, cycles = 0;
    integer streak = 0, longest = 0;
    integer line_reads = 0, hits = 0, forwarded = 0;
    logic [1:0] beats_left = 0;
    logic [31:0] beat_address;
    logic cache_enabled, fault_test, inhibit_test;
    logic error_n = 1, inhibit_n = 1, injected = 0, recovered = 0;
    logic [31:0] rom_base;
    logic branch_test, recovery_test, stack_pending = 0, stack_slot;
    logic mac_test, mac_fault, mac_fault_seen = 0;
    integer mac_stalls = 0;
    logic [31:0] stack_data [0:1];
    integer folds = 0, exits = 0, last_loop = 0, warm = 0, iterations = 0;
    integer calls = 0, misses = 0;

    function automatic logic [31:0] read_word(input logic [31:0] location);
        case (location)
            0: read_word = 32'h00008000;
            4: read_word = rom_base;
            'h7ff8, 'h7ffc: read_word = stack_data[location[2]];
            'h3000: read_word = 32'h80ff_1234;
            'h3010: read_word = 32'h3ff0_0000;
            'h3014: read_word = 1;
            default: read_word = ((location >= rom_base && location < rom_base + 512) ||
                (location >= 'h5000 && location < 'h5200)) ?
                {rom[location[8:1]], rom[location[8:1]+1]} : 32'h4e71_4e71;
        endcase
    endfunction

    always #5 clk = ~clk;
    ColdFrost #(.DUAL_ISSUE(DUAL_ISSUE), .BRANCH_FOLD(BRANCH_FOLD), .LOOP_PRED(LOOP_PRED),
                .HAS_FPU(HAS_FPU), .HAS_MMU(HAS_MMU),
                .BHT_AW(BHT_AW), .BTB_AW(BTB_AW)) cpu(
        .dbg_retire_pair(retire_pair),
        .clk(clk), .rsti_n(reset_n), .bclk_en(1'b1),
        .a_o(address), .a_oe(address_valid), .a_i(32'd0), .ts_n_i(1'b1),
        .d_o(data_out), .d_oe(data_valid), .siz(size),
        .tt_i(2'd0), .snoop_n(1'b1), .d_i(data_in), .rw_n(read_cycle), .ts_n(start_n),
        .ta_n(acknowledge_n), .tea_n(error_n), .tra_n(1'b1), .tci_n(inhibit_n),
        .tbi_n(1'b1), .cla_n(1'b1), .ipl_n(3'b111), .avec_n(1'b1),
        .bg_n(1'b0), .bgr_n(1'b1), .bb_n_i(1'b1), .btt_n_i(1'b1),
        .cdis_n(cache_enabled), .mdis_n(1'b1), .dbg_pc(pc), .dbg_retire(retire), .dbg_halted(halted));

    always @(posedge clk) begin
        if ($test$plusargs("trace"))
            $display("%t address=%h ts_n=%b pc=%h retire=%b pair=%b halted=%b data=%h",
                     $time, address, start_n, pc, retire, retire_pair, halted, data_out);
        if ($test$plusargs("trace") && cpu.dec.push)
            $display("D1 pc=%h words=%h %h available=%d pair=%b", cpu.qpc, cpu.dec.opw,
                     cpu.dec.win[1], cpu.qcnt, cpu.dec.fold_move);
        acknowledge_n <= 1;
        error_n <= 1;
        inhibit_n <= 1;
        if (stack_pending) begin
            if (data_valid !== 1) $fatal(1, "missing return address");
            stack_data[stack_slot] <= data_out;
            stack_pending <= 0;
            calls <= calls + 1;
        end
        if (store_pending) begin
            if (data_valid !== 1 || data_out !== expected[stores])
                $fatal(1, "store %0d: got %h expected %h pc=%h", stores, data_out, expected[stores], pc);
            stores <= stores + 1;
            store_pending <= 0;
        end
        if (fault_test && !injected && beats_left == 3 && beat_address == 'h1814) begin
            error_n <= 0;
            beats_left <= 0;
            injected <= 1;
        end else if (beats_left != 0) begin
            if (address_valid && !start_n) $fatal(1, "overlapping bus requests");
            acknowledge_n <= 0;
            data_in <= read_word(beat_address);
            beat_address[3:2] <= beat_address[3:2] + 2'd1;
            beats_left <= beats_left - 1'b1;
            reads <= reads + 1;
        end else if (reset_n && address_valid && !start_n) begin
            acknowledge_n <= 0;
            if (mac_fault && read_cycle && address == 'h3000) begin
                error_n <= 0;
                acknowledge_n <= 1;
                injected <= 1;
            end else if (recovery_test && read_cycle === 0 && (address == 'h7ffc || address == 'h7ff8)) begin
                if (size !== ap68060_pkg::SIZ_L) $fatal(1, "bad stack size");
                stack_pending <= 1;
                stack_slot <= address[2];
            end else if (read_cycle === 0) begin
                if (stores >= planned || address !== 32'h2000 + stores * 4 || size !== ap68060_pkg::SIZ_L)
                    $fatal(1, "unexpected store at %h size=%b", address, size);
                store_pending <= 1;
            end else begin
                if (read_cycle !== 1) $fatal(1, "unknown bus direction");
                reads <= reads + 1;
                data_in <= read_word(address);
                if (size == ap68060_pkg::SIZ_LINE) begin
                    if (!cache_enabled) $fatal(1, "unexpected line read");
                    if (inhibit_test && !injected && address == 'h1810) begin
                        inhibit_n <= 0;
                        injected <= 1;
                    end
                    if (injected && !recovered) begin
                        if (address !== 'h1814 || cpu.fetch.ivf[129] !== 0)
                            $fatal(1, "incorrect partial-line recovery at %h", address);
                        recovered <= 1;
                    end
                    beats_left <= 3;
                    beat_address <= {address[31:4], address[3:2] + 2'd1, 2'b00};
                    line_reads <= line_reads + 1;
                end
            end
        end
        if (reset_n) begin
            if (!start_n && read_cycle && address[31:12] == 5) translated_fetch <= 1;
            if (cpu.be.adv_wb && cpu.be.wb_is_exc && ($test$plusargs("nofp") || $test$plusargs("nommu") || $test$plusargs("mmu_fault"))) begin
                if ($test$plusargs("mmu_fault")) begin
                    if (!translated_fetch || stores != 4 || cpu.be.wb_exc !== 2 || cpu.be.mmu_address !== 'h4000 || !cpu.be.mmu_wb)
                        $fatal(1, "wrong MMU fault pc=%h", pc);
                end else if (cpu.be.wb_exc !== ($test$plusargs("nofp") ? 11 : 4) || pc !== rom_base)
                    $fatal(1, "disabled unit exception %d at %h", cpu.be.wb_exc, pc);
                $display("PASS core: exception %d at %h", cpu.be.wb_exc, pc);
                $finish;
            end
            cycles <= cycles + 1;
            if (cpu.be.mac_hold) begin
                if (cpu.be.ex_u.cond == 0) $fatal(1, "EMAC arithmetic stalled");
                mac_stalls <= mac_stalls + 1;
            end
            if (mac_fault && cpu.be.adv_wb && cpu.be.wb_is_exc) begin
                if (!injected || cpu.be.wb_exc !== 2 || cpu.be.wb_u.op !== ap68060_pkg::OP_MAC ||
                    cpu.be.bwe[1:0] !== 0) $fatal(1, "incorrect MAC load exception");
                mac_fault_seen <= 1;
            end
            if (cpu.be.wb_bound && cpu.be.wb_u.folded_bcc) begin
                folds <= folds + 1;
                if (!cpu.be.wb_cof) exits <= exits + 1;
            end
            if (cpu.be.adv_ex && cpu.be.ex_mispred) misses <= misses + 1;
            if (branch_test && cpu.be.wb_bound && cpu.be.wb_u.pc == 'h1010) begin
                if (iterations >= 3) begin
                    warm <= cycles - last_loop;
                    if (cycles - last_loop != (DUAL_ISSUE ? (BRANCH_FOLD ? 17 : 18) : 34))
                        $fatal(1, "warm loop took %0d cycles", cycles - last_loop);
                end
                last_loop <= cycles;
                iterations <= iterations + 1;
            end
            if (cpu.fetch.cnt > cpu.fetch.QN || cpu.consume > cpu.qcnt)
                $fatal(1, "instruction queue overflow or underflow");
            if (cpu.fetch.fill_forward) forwarded <= forwarded + 1;
            if (cpu.fetch.f1_deliver && cpu.fetch.x_hit && !cpu.fetch.x_lb) hits <= hits + 1;
            if (retire) retired <= retired + (retire_pair ? 2 : 1);
            if (retire_pair) begin
                if (!DUAL_ISSUE || !retire) $fatal(1, "invalid pair retirement");
                pairs <= pairs + 1;
                streak <= streak + 1;
                if (streak >= longest) longest <= streak + 1;
            end else streak <= 0;
        end
    end

    initial begin
        data_in = 0;
        branch_test = $test$plusargs("branch");
        recovery_test = $test$plusargs("recovery");
        mac_test = $test$plusargs("mac") || $test$plusargs("emac");
        mac_fault = $test$plusargs("mac_fault");
        cache_enabled = $test$plusargs("cached") || branch_test || recovery_test ||
                        $test$plusargs("mac_cached") || $test$plusargs("emac_cached");
        fault_test = $test$plusargs("cached_fault");
        inhibit_test = $test$plusargs("cached_inhibit");
        rom_base = (fault_test || inhibit_test) ? 'h1800 : 'h1000;
        for (int slot = 0; slot < 256; slot++) rom[slot] = 16'h4e71;
        if (cache_enabled || $test$plusargs("uncached")) begin
            emit('h2c3c); emit((branch_test || recovery_test) ? 'h0080 : 'h0000); emit('h8000);
            emit('h4e7b); emit('h6002);
        end
        if ($test$plusargs("fpu") || $test$plusargs("nofp")) begin
            if ($test$plusargs("nofp")) begin emit('hf200); emit('h4000); end
            else fp_program();
        end else if ($test$plusargs("nommu")) begin
            emit('h4e7b); emit(8);
        end else if ($test$plusargs("mmu")) begin
            mmu_program();
        end else if (mac_fault) begin
            immediate('ha13c, 42); immediate('h207c, 'h3000);
            emit('h7003); emit('h7205); emit('ha498); emit('h1000);
        end else if ($test$plusargs("emac")) begin
            emac_program();
        end else if (mac_test) begin
            mac_program();
        end else if (recovery_test) begin
            emit('h7000); emit('h7200); emit('h7605);
            emit('h7404);
            emit('h5280); emit('h5382); emit('h66fa);
            emit('h5383); emit('h66f4);
            store(0, 20);
            emit('h7606);
            emit('h6102); emit('h600a);
            emit('h5280); emit('h6102); emit('h4e75);
            emit('h5281); emit('h4e75);
            emit('h5383); emit('h66ee);
            store(0, 26); store(1, 6);
            emit('h283c); emit('ha59c); emit('h63a5);
            emit('h7420); emit('h7000);
            emit('hd884); emit('h6402); emit('h5280);
            emit('h5382); emit('h66f6);
            store(0, 16); store(4, 0);
            emit('h7afa); emit('h5285); emit('h6bfc);
            check_result(5, 0, 'h15);
        end else if (cache_enabled || $test$plusargs("uncached")) begin
            emit('h7000); emit('h7608); emit('h4e71);
            repeat (16) begin
                emit('h5280); emit('h7204);
            end
            emit('h5383); emit('h66bc);
            store(0, 128); store(1, 4);
        end else if ($test$plusargs("burst")) begin
            emit('h7064); emit('h7405);
            emit('h4c42); emit('h0000);
            for (int value = 1; value <= 8; value++) begin
                emit('h5280); emit(16'h7200 | value[7:0]);
            end
            store(0, 28); store(1, 8);
        end else if ($test$plusargs("pairs")) begin
            emit('h7e00); emit('h4e71);
            emit('h70ff); emit('h7205);
            emit('h5280); emit('h7400);
            check_result(0, 0, 'h14); store(1, 5); store(2, 0);
            emit('h5281); emit('h2601);
            emit('hd083); emit('h2803);
            check_result(0, 6, 0); store(3, 6); store(4, 6);
            emit('h5284); emit('ha145);
            check_result(4, 7, 8); store(5, 'hffffffff);
            emit('h7001); emit('h7002);
            emit('h5280); emit('h7209);
            emit('hd081); emit('h720a);
            store(0, 12); store(1, 10);
            emit('h7400); emit('h6704);
            emit('h7042); emit('h7243);
            store(0, 12); store(1, 10);
            emit('h4e71);
            repeat (12) begin
                emit('h5280); emit('h7204);
                emit('hd081); emit('h2401);
            end
            store(0, 72); store(1, 4); store(2, 4);
            emit('h72b8); emit('hd081);
            check_result(0, 0, 'h15); store(1, 'hffffffb8);
            emit('h2602); emit('h9083);
            check_result(0, 'hfffffffc, 'h19); store(3, 4);
            emit('h7800); emit('hc084);
            check_result(0, 0, 'h14); store(4, 0);
            emit('haf45); emit('h8085);
            check_result(0, 7, 'h10); store(5, 7);
        end else if ($test$plusargs("integer")) begin
            emit('h7e00);
            emit('haf78); emit('h2000);
            expected[planned] = 7;
            planned++;
            emit('ha141); check_result(1, 'hffffffff, 8);
            emit('h7080);
            emit('h7300); check_result(1, 'hffffff80, 8);
            emit('h737c); emit('h8001); check_result(1, 'hffff8001, 8);
            emit('h7380); check_result(1, 'h80, 0);
            emit('h73f8); emit('h3000); check_result(1, 'h80ff, 0);
            emit('h7200); emit('h4c81); check_result(1, 0, 4);
            emit('h44fc); emit('h12); emit('h4c81); check_result(1, 'h80000000, 'h18);
            emit('h44fc); emit('h02); emit('h4c81); check_result(1, 'h7fffffff, 0);
            emit('h7005); emit('h7603);
            emit('h4c40); emit('h3002); check_result(2, 3, 4); store(3, 3);
            emit('h76ed);
            emit('h4c40); emit('h3802); check_result(2, 'hfffffffc, 8); store(3, 'hffffffed);
            emit('h4c40); emit('h3803); check_result(3, 'hfffffffd, 8);
            emit('h7613);
            emit('h4c40); emit('h3003); check_result(3, 3, 0);
            emit('h5281); emit('h4c81); check_result(1, 'h7fffffff, 0);
            emit('ha148); emit('h7308); check_result(1, 'hffffffff, 8);
            emit('h70ff); emit('h742a);
            emit('h263c); emit('h8000); emit('h0000);
            emit('h4c40); emit('h3802); check_result(2, 42, 2); store(3, 'h80000000);
        end else begin
            emit('h702a); emit('h5280); emit('h4e71); emit('h4e71);
            store(0, 43);
        end
        halt_pc = rom_base + words * 2;
        if (words >= 256) $fatal(1, "program exceeds ROM");
        emit('h4ac8);
        repeat (12) @(negedge clk);
        reset_n = 1;
        repeat (5000) begin
            @(negedge clk);
            if (mac_fault_seen) begin
                if (cpu.be.mac.saved.acc !== 42 || cpu.be.mac.saved.status !== 0)
                    $fatal(1, "faulting MAC changed state");
                $display("PASS core: MAC load bus fault suppressed writeback");
                $finish;
            end
            if (halted === 1) begin
                if ($test$plusargs("mmu") && (!translated_fetch || $test$plusargs("mmu_fault"))) $fatal(1, "MMU test incomplete");
                if (stores != planned || retired < 5 || pc !== halt_pc) $fatal(1, "premature halt pc=%h", pc);
                if ($test$plusargs("pairs")) begin
                    if (DUAL_ISSUE && pairs < 10) $fatal(1, "only %0d pairs", pairs);
                    if (retired != 115) $fatal(1, "retired %0d instead of 115", retired);
                end
                if ($test$plusargs("burst") && (retired != 22 || (DUAL_ISSUE && longest < 3)))
                    $fatal(1, "burst retired=%0d consecutive pairs=%0d", retired, longest);
                if (branch_test) begin
                    $display("branch: %0d cycles/iteration, %0d folds, %0d folded exits", warm, folds, exits);
                    if (iterations != 8 || !warm || (DUAL_ISSUE && BRANCH_FOLD ? (folds < 5 || exits != 1) : folds != 0))
                        $fatal(1, "incorrect branch folding");
                end
                if (mac_test) begin
                    if (mac_fault || !mac_stalls || (cache_enabled && !line_reads))
                        $fatal(1, "EMAC test incomplete, read stalls=%0d", mac_stalls);
                end else if (recovery_test) begin
                    $display("recovery: %0d calls, %0d misses, %0d folds, %0d folded exits", calls, misses, folds, exits);
                    if (retired != 304 || calls != 12 || misses < 5 || (DUAL_ISSUE && BRANCH_FOLD && (!folds || !exits)))
                        $fatal(1, "incomplete recovery coverage");
                end else if (cache_enabled || $test$plusargs("uncached")) begin
                    $display("fetch: %0d line reads, %0d array hits, %0d forwarded beats", line_reads, hits, forwarded);
                    if (retired != 280) $fatal(1, "loop retired %0d", retired);
                    if (cache_enabled && (!line_reads || hits < 100 || !forwarded)) $fatal(1, "cache not exercised");
                    if (cache_enabled && DUAL_ISSUE && longest < 16) $fatal(1, "fetch bubble in warm loop");
                    if ((fault_test || inhibit_test) && (!recovered || cpu.fetch.ivf[129] !== 4'd1))
                        $fatal(1, "upper cache set did not recover");
                    if (!cache_enabled && (hits || forwarded || line_reads)) $fatal(1, "cache disable ignored");
                end
                $display("PASS core: %0d stores, %0d reads, %0d retired, %0d pairs (longest run %0d), %0d cycles, halted pc=%h", stores, reads, retired, pairs, longest, cycles, pc);
                $finish;
            end
        end
        $fatal(1, "timeout pc=%h reads=%0d retired=%0d", pc, reads, retired);
    end
endmodule
