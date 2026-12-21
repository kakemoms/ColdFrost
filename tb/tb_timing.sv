// MCF548xRM Rev.5 section 3.7. Measure occupied execution slots in a
// scalar core. Fetch gaps and older WB backpressure are separate costs.
module tb_timing #(parameter bit FPU_PIPE = 0);
    logic clk = 0, reset_n = 0, acknowledge_n = 1, error_n = 1, avec_n = 1;
    logic [2:0] level = 0;
    logic [31:0] data_in, address, data_out, pc;
    logic [1:0] transfer_type, size, beats = 0;
    logic [15:0] beat_address;
    logic [2:0] modifier;
    logic address_valid, start_n, read_cycle, data_valid, halted;
    logic [31:0] ram [0:16383];
    logic [15:0] cursor, destination;
    logic store_pending = 0;
    always #5 clk = ~clk;

    ColdFrost #(.DUAL_ISSUE(0), .BRANCH_FOLD(0), .FPU_PIPE(FPU_PIPE)) cpu(
        .clk(clk), .rsti_n(reset_n), .bclk_en(1'b1),
        .a_o(address), .a_oe(address_valid), .a_i(32'd0), .ts_n_i(1'b1),
        .d_o(data_out), .d_oe(data_valid), .siz(size), .tt(transfer_type), .tm(modifier),
        .tt_i(2'd0), .snoop_n(1'b1), .d_i(data_in), .rw_n(read_cycle), .ts_n(start_n),
        .ta_n(acknowledge_n), .tea_n(error_n), .tra_n(1'b1), .tci_n(1'b1),
        .tbi_n(1'b1), .cla_n(1'b1), .ipl_n(~level), .avec_n(avec_n),
        .bg_n(1'b0), .bgr_n(1'b1), .bb_n_i(1'b1), .btt_n_i(1'b1),
        .cdis_n(1'b1), .mdis_n(1'b1), .dbg_pc(pc), .dbg_halted(halted));

    always @(posedge clk) begin
        acknowledge_n <= 1;
        error_n <= 1;
        avec_n <= 1;
        store_pending <= 0;
        if (store_pending) begin
            if (data_valid !== 1) $fatal(1, "missing store data");
            ram[destination[15:2]] <= data_out;
            if ($test$plusargs("trace")) $display("write %h = %h", destination, data_out);
        end
        if (beats != 0) begin
            acknowledge_n <= 0;
            data_in <= ram[beat_address[15:2]];
            beat_address[3:2] <= beat_address[3:2]+1'b1;
            beats <= beats-1'b1;
        end else if (reset_n && address_valid && !start_n) begin
            acknowledge_n <= 0;
            if (read_cycle) begin
                data_in <= ram[address[15:2]];
                if (size == ap68060_pkg::SIZ_LINE) begin
                    beats <= 3;
                    beat_address <= {address[15:4],address[3:2]+2'd1,2'd0};
                end
            end
            else begin
                destination <= address[15:0];
                store_pending <= 1;
            end
        end
    end

    task automatic emit(input logic [15:0] word_value);
        if (cursor[1]) ram[cursor[15:2]][15:0] = word_value;
        else ram[cursor[15:2]][31:16] = word_value;
        cursor = cursor + 2;
    endtask
    task automatic immediate(input logic [15:0] opcode, input logic [31:0] value);
        emit(opcode); emit(value[31:16]); emit(value[15:0]);
    endtask

    integer expected [0:32767];
    integer checks = 0, completed = 0, errors = 0, slots = 0, cycle = 0;
    integer last_cycle = 0;
    logic [15:0] loop_start;
    integer loop_checks, iteration = 0, recoveries = 0;
    integer target_cycle = 0, trap_slots = 0;
    logic [31:0] target_pc;
    logic [15:0] trap_pc, indexed_pc, unpredicted_rts, wrong_rts;
    logic indexed_wait = 0;
    task automatic op(input logic [15:0] opcode, input integer clocks);
        expected[cursor[15:1]] = clocks;
        checks++;
        emit(opcode);
    endtask
    task automatic ext(input logic [15:0] opcode, word2, input integer clocks);
        op(opcode, clocks); emit(word2);
    endtask
    always @(posedge clk) begin : monitor
        integer want;
        cycle++;
        // Count redirect time to first arrival at EX. An older stack
        // store can still block WB after the target has arrived.
        if (target_cycle && cpu.be.ex_v && !cpu.be.kill_now && !cpu.be.flush) begin
            if (cycle != target_cycle || cpu.be.ex_u.pc !== target_pc)
                $fatal(1,"redirect to %h expected cycle %0d got %h at %0d",
                       target_pc,target_cycle,cpu.be.ex_u.pc,cycle);
            target_cycle = 0;
            recoveries++;
        end
        if (cpu.be.ag_v && cpu.be.ag_u.pc == indexed_pc && cpu.be.ag_hold &&
            !cpu.be.ag_interlock) indexed_wait = 1;
        if (cycle > 15000 || (reset_n && cpu.be.x_go && cpu.be.x_vec != 32))
            $fatal(1, "timing program stopped at %h vector %d", pc, cpu.be.x_vec);
        if (reset_n && cpu.be.ex_v && !cpu.be.kill_now && !cpu.be.stall_wb) begin
            if ($test$plusargs("trace") && !cpu.be.ex_u.last)
                $display("part %h op=%d addr=%h",cpu.be.ex_u.pc,cpu.be.ex_u.op,cpu.be.ex_ea);
            slots++;
            if (cpu.be.adv_ex && cpu.be.ex_u.last) begin
                want = expected[cpu.be.ex_u.pc[15:1]];
                if (cpu.be.ex_u.pc == trap_pc) begin
                    trap_slots = slots;
                    want = 0;
                end else if (trap_slots && cpu.be.ex_u.exr) begin
                    slots += trap_slots;
                    trap_slots = 0;
                    want = 18;
                end
                if (cpu.be.ex_u.pc == loop_start) iteration++;
                if (iteration >= 2 && cpu.be.ex_u.pc >= loop_start &&
                    cpu.be.ex_u.pc < loop_start+48) begin
                    case (cpu.be.ex_u.pc-loop_start)
                        2: if (cpu.be.ex_mispred) target_cycle = cycle + 8;
                        8: target_cycle = cycle + 8; // plus the first FBcc clock
                        22, 38: target_cycle = cycle + 5;
                        default: ;
                    endcase
                    if (target_cycle) target_pc = cpu.be.ex_next;
                end
                if (iteration >= 2 && cpu.be.ex_u.pc == indexed_pc) begin
                    if (!indexed_wait) $fatal(1,"missing indexed jump AG clock");
                    indexed_wait = 0;
                    target_cycle = cycle + 5;
                    target_pc = cpu.be.ex_next;
                end
                if (iteration >= 2 && (cpu.be.ex_u.pc == unpredicted_rts ||
                    cpu.be.ex_u.pc == wrong_rts)) begin
                    if (!cpu.be.ex_mispred || cpu.be.ex_u.pred !== (cpu.be.ex_u.pc == wrong_rts))
                        $fatal(1, "unexpected RAS state at %h",cpu.be.ex_u.pc);
                    // The wrong prediction already spent a second clock in EX.
                    target_cycle = cycle + 8;
                    target_pc = cpu.be.ex_next;
                end
                if (want > 0) begin
                    completed++;
                    if (slots != want) errors++;
                    if (slots != want || $test$plusargs("trace"))
                        $display("pc=%h opcode=%h slots=%0d expected=%0d interval=%0d miss=%b",
                            cpu.be.ex_u.pc, cpu.be.ex_u.pc[1] ? ram[cpu.be.ex_u.pc[15:2]][15:0] :
                            ram[cpu.be.ex_u.pc[15:2]][31:16], slots, want, cycle-last_cycle, cpu.be.ex_mispred);
                end
                slots = 0;
                last_cycle = cycle;
            end
        end
    end
    initial begin
        ram[0] = 'h8000;
        ram[1] = 'h1000;
        ram['hc00] = 'h00020002;
        ram['hc01] = 0;
        cursor = 'h1000;
        immediate('h207c, 'h3000); immediate('h227c, 'h3100);
        op('h7006,1); op('h7202,1); op('h7400,1);
        op('h2600,1); op('h3600,1); op('h1600,1);
        op('h7612,1); op('h7780,1); op('h7740,1); op('ha740,1);
        op('hd681,1); op('h9681,1); op('hc681,1); op('h8681,1);
        op('hb383,1); op('hb681,1); op('h5283,1); op('h5383,1);
        op('hd781,1); op('h9781,1); op('h4083,1); op('h4483,1);
        op('h4683,1); op('h4283,1); op('h4a83,1); op('h57c3,1);
        op('h4843,1); op('h4883,1); op('h48c3,1); op('h49c3,1); op('h4c83,1);
        op('he383,1); op('he283,1); op('he38b,1); op('he2ab,1);
        ext('h0803,1,1); ext('h0843,1,2); op('h0383,2); op('h03c3,2);
        op('h2610,1); op('h2290,2); ext('h2630,'h2800,2);
        ext('h2390,'h2800,3);
        ext('h45f0,'h2800,2); op('h4850,1); ext('h4870,'h2800,2);
        ext('h4e56,'hfff8,2); op('h4e5e,1);
        ext('h48d1,'h0007,3); ext('h4cd1,'h0007,3);
        op('hc0c1,4); op('hc1c1,4); ext('hc0f0,'h2800,5);
        op('h80c1,20); op('h81c1,20); ext('h80f0,'h2800,21);
        ext('h4c01,0,4); ext('h4c01,'h800,4);
        ext('h4c41,0,35); ext('h4c41,'h800,35);
        ext('h4c41,3,35); ext('h4c41,'h803,35);
        op('h40c3,1); op('h42c3,1); op('h44c2,1); ext('h46fc,'h2700,4);
        op('h4e71,6); op('h4acc,1); op('h51fc,1); ext('h4e7b,'h2801,20);
        op('ha902,8); op('had02,7); op('ha100,1);
        ext('ha001,0,1); ext('ha001,'h900,1); ext('ha610,0,1);
        op('h4e71,6); op('ha183,1); op('ha983,1); op('had83,1);
        op('h7400,1); ext('hf202,'h9000,6); ext('hf203,'hb000,1);
        ext('hf200,0,1); ext('hf200,'h4400,1);
        ext('hf210,'h4400,1); ext('hf210,'h5400,2);
        op('h4e71,6); ext('hf203,'h6400,2);
        ext('hf211,'hf081,5); ext('hf211,'hd081,4);
        op('hf311,7); op('hf351,6);
        ext('hf280,0,2); op('h7001,1); op('h6702,1); op('h6002,1); emit('h4afc);
        op('h6104,1); op('h6004,1); emit('h4afc); op('h4e75,2);
        op('h4e71,6);
        ext('hf211,'hf0ff,17); ext('hf211,'hd0ff,16);
        ext('hf211,'h7400,3); ext('hf211,'h6000,6);
        ext('hf211,'h9000,6); ext('hf211,'ha800,1);
        op('h4e71,6);
        op('hf468,9);
        ram[32] = 'h1200;
        ram['h480] = 'h4e734afc;
        expected['h900] = 15; checks++;
        trap_pc = cursor;
        op('h4e40,18);
        // Exercise An in a load mask before the final beat.
        immediate('h267c,'h3200);
        ram['hc80] = 'h3310; ram['hc81] = 'h3420;
        ext('h4cd3,'h1800,2);
        immediate('h203c,'h8000); ext('hf200,'h9000,6);
        ext('hf280,2,3); ext('hf203,'h6400,3);
        ext('hf202,'h9000,6);
        ext('hf211,'hf080,3); ext('hf211,'hd080,2);
        ext('hf211,'hf0a5,9); ext('hf211,'hd0a5,8);
        ext('hf221,'h7400,3); ext('hf219,'h5400,2);
        op('h4e71,6);
        immediate('h2c3c,'h00808000); ext('h4e7b,'h6002,20);
        emit('h7a03);
        while (cursor[3:0]) emit('h7000);
        loop_start = cursor;
        loop_checks = checks;
        op('h7001,1); op('h6602,1); emit('h4afc); op('h7201,1);
        ext('hf28f,4,2); emit('h4afc); op('h7400,1);
        immediate('h247c,cursor+10); op('h4ed2,1); emit('h4afc); op('h7601,1);
        while (cursor[3:0]) emit('h7000);
        immediate('h247c,cursor+10); op('h4e92,1); emit('h6004);
        op('h7601,1); op('h4e75,2); op('h7000,1);
        emit('h7000); emit('h7000);
        immediate('h247c,cursor+12);
        indexed_pc = cursor;
        ext('h4ef2,'h2800,1); emit('h4afc);
        op('h283c,1); emit('h1234); emit('h5678);
        // Empty RAS, then a deliberately replaced return address.
        immediate('h2f3c,cursor+10);
        unpredicted_rts = cursor;
        op('h4e75,1); emit('h4afc); op('h7601,1);
        op('h6102,1); emit('h4afc);
        immediate('h2ebc,cursor+10);
        wrong_rts = cursor;
        op('h4e75,2); emit('h4afc); op('h7601,1);
        checks = checks + 2*(checks-loop_checks);
        emit('h5385); emit('h6600); emit(loop_start-cursor);
        op('h7c11,1); op('h7eef,1); op('h7203,1);
        op('h8cc1,20); op('h8fc1,20);
        ext('h4e57,'hfff8,2);
        op('h4e71,6); ext('h4e72,'h2700,6);
        repeat (6) @(negedge clk);
        reset_n = 1;
        wait(cpu.be.stopped);
        if (halted || recoveries != 13 || target_cycle || iteration != 3)
            $fatal(1, "incomplete recovery coverage %d %d",recoveries,iteration);
        if (cpu.be.rfb.committed[11] !== 'h3310 || cpu.be.rfb.committed[12] !== 'h3420 ||
            cpu.be.rfb.committed[4] !== 'h12345678 || cpu.be.rfb.committed[9] !== 'h3100)
            $fatal(1,"MOVEM or target data mismatch %h %h %h %h",cpu.be.rfb.committed[11],
                cpu.be.rfb.committed[12],cpu.be.rfb.committed[4],cpu.be.rfb.committed[9]);
        if (cpu.be.rfb.committed[6] !== 'h00020005 || cpu.be.rfb.committed[7] !== 'hfffefffb ||
            cpu.be.supervisor_sp !== 'h7fec)
            $fatal(1, "DIV.W or LINK A7 data mismatch %h %h %h",
                cpu.be.rfb.committed[6],cpu.be.rfb.committed[7],cpu.be.supervisor_sp);
        if (errors || completed != checks)
            $fatal(1, "%0d mismatches, checked %0d of %0d", errors, completed, checks);
        $display("PASS V4e instruction timing pipe=%b checks=%0d",FPU_PIPE,completed);
        $finish;
    end
endmodule
