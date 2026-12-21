module tb_exceptions #(parameter bit FPU_PIPE = 0);
    logic clk = 0, reset_n = 0, acknowledge_n = 1, error_n = 1, avec_n = 1;
    logic [2:0] level = 0;
    logic [31:0] data_in, address, data_out, pc;
    logic [31:0] retired_pc;
    logic [1:0] transfer_type;
    logic [2:0] modifier;
    logic address_valid, start_n, read_cycle, data_valid, halted;
    logic [31:0] ram [0:16383];
    logic [15:0] cursor, destination;
    logic store_pending = 0;
    integer scenario, entries, acknowledges, frame_index;
    integer overlap;
    logic catastrophic;
    always #5 clk = ~clk;

    ColdFrost #(.FPU_PIPE(FPU_PIPE)) cpu(
        .clk(clk), .rsti_n(reset_n), .bclk_en(1'b1),
        .a_o(address), .a_oe(address_valid), .a_i(32'd0), .ts_n_i(1'b1),
        .d_o(data_out), .d_oe(data_valid), .tt(transfer_type), .tm(modifier),
        .tt_i(2'd0), .snoop_n(1'b1), .d_i(data_in), .rw_n(read_cycle), .ts_n(start_n),
        .ta_n(acknowledge_n), .tea_n(error_n), .tra_n(1'b1), .tci_n(1'b1),
        .tbi_n(1'b1), .cla_n(1'b1), .ipl_n(~level), .avec_n(avec_n),
        .bg_n(1'b0), .bgr_n(1'b1), .bb_n_i(1'b1), .btt_n_i(1'b1),
        .cdis_n(1'b0), .mdis_n(1'b1), .dbg_pc(pc), .dbg_halted(halted));

    always @(posedge clk) begin
        acknowledge_n <= 1;
        error_n <= 1;
        avec_n <= 1;
        store_pending <= 0;
        if (cpu.be.wb_bound) retired_pc <= pc;
        if (reset_n && scenario == 55 && cpu.be.wb_bound &&
            cpu.be.wb_u.op != ap68060_pkg::OP_FPU && cpu.be.floating_point.fpif.busy)
            overlap <= overlap + 1;
        if (reset_n && cpu.be.dbl_fault) catastrophic <= 1;
        if (reset_n && cpu.be.x_go) begin
            entries <= entries + 1;
            if ($test$plusargs("trace")) $display("entry %d vec=%d fs=%d pc=%h sr=%h sp=%h", scenario,
                cpu.be.x_vec, cpu.be.x_fs, cpu.be.x_pc, cpu.be.x_osr, cpu.be.supervisor_sp);
        end
        if (store_pending) begin
            if (data_valid !== 1) $fatal(1, "missing store data");
            ram[destination[15:2]] <= data_out;
            if ($test$plusargs("trace")) $display("write %h = %h", destination, data_out);
        end
        if (reset_n && address_valid && !start_n) begin
            acknowledge_n <= 0;
            if (transfer_type == 3) begin
                if (modifier !== level) $fatal(1, "wrong interrupt level");
                if (cpu.sr !== {5'b00100, level, 8'd0}) $fatal(1, "interrupt SR %h", cpu.sr);
                acknowledges <= acknowledges + 1;
                data_in <= scenario == 8 ? 0 : 'h40404040;
                if (scenario == 7 || scenario == 10) avec_n <= 0;
                if (scenario == 9) begin acknowledge_n <= 1; error_n <= 0; end
                if (scenario != 10) level <= 0;
            end else if ((scenario == 11 && address == 'h80) || (scenario == 20 && address == 'h1200) ||
                         (scenario == 21 && address == 'h3000) || (scenario == 22 && address == 'h3004) ||
                         ((scenario == 32 || scenario == 33) && address == 'h300c)) begin
                acknowledge_n <= 1;
                error_n <= 0;
            end else if (read_cycle) data_in <= ram[address[15:2]];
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
    task automatic mmu_write(input logic [15:0] offset, input logic [31:0] value);
        immediate('h203c, value); emit('h2140); emit(offset);
    endtask
    task automatic map_page(input integer slot, input logic [31:0] tag, descriptor);
        mmu_write(16, slot); mmu_write(20, tag); mmu_write(24, descriptor); mmu_write(4, 10);
    endtask
    task automatic run_case(input integer number);
        logic [31:0] stack, saved_pc, halt_pc, header, final_sp;
        logic [15:0] saved_sr, final_sr;
        logic [7:0] vector_number;
        logic [3:0] status;
        reset_n = 0;
        level = 0;
        repeat (12) @(negedge clk);
        scenario = number;
        overlap = 0;
        entries = 0;
        acknowledges = 0;
        catastrophic = 0;
        frame_index = 'h1ffe;
        stack = 'h8000 + (number < 4 ? number : 0);
        ram[0] = stack;
        ram[1] = 'h1000;
        for (int slot = 2; slot < 256; slot++) ram[slot] = 'h1400;
        ram['h500] = 'h4ac84e71;
        ram['h1ffe] = 0;
        ram['h1fff] = 0;
        ram['h480] = 'h4ac84e71;
        cursor = 'h1000;
        status = 0;
        saved_sr = 'h2700;
        final_sr = 'h2700;
        halt_pc = 'h1200;
        final_sp = 'h7ff8;
        case (number)
            0,1,2,3,11,20: begin
                emit('h4e40); saved_pc = cursor; vector_number = 32;
                if (number < 4) begin
                    ram['h480] = 'h4e734e71;
                    final_sp = stack; halt_pc = cursor;
                end
            end
            4: begin
                immediate('h207c, 'h6000); emit('h4e60); emit('h4e69);
                emit('h46fc); emit('h0011); saved_pc = cursor; emit('h4e73);
                saved_sr = 'h0011; final_sr = 'h2011; vector_number = 8;
            end
            5: begin
                ram['h2000] = 'h30002700;
                saved_pc = cursor; emit('h4e73); vector_number = 14;
            end
            6,7,8,9,10: begin
                emit('h4e72); emit('h3000); saved_pc = cursor;
                saved_sr = 'h3000; final_sr = 'h3000;
                vector_number = number == 6 ? 64 : number == 7 ? 27 : number == 8 ? 15 : number == 9 ? 24 : 31;
                ram['h480] = 'h4e734e71;
                final_sp = stack; halt_pc = cursor;
            end
            12: begin
                emit('h4e72); emit('ha000); saved_pc = cursor;
                saved_sr = 'ha000; final_sr = 'h2000; vector_number = 9;
            end
            13,14: begin
                immediate('h207c, 'h10000); immediate('h203c, 'h10001);
                emit('h4e7b); emit(8);
                map_page(0, 3, 4); map_page(32, 3, 'h18);
                mmu_write(0, 1); emit('h4e71);
                immediate('h227c, number == 13 ? 'h100000 : 'h3000);
                immediate('h247c, 'h100000);
                ram['hc00] = 'h12345678; ram['h1000] = 'h456789ab;
                saved_pc = cursor; emit(number == 13 ? 'h2619 : 'h24d9);
                halt_pc = cursor; emit('h4ac8);
                cursor = 'h1200; map_page(33, 'h100003, 'h4118); emit('h4e73);
                vector_number = 2; status = number == 13 ? 14 : 10;
                final_sp = stack; final_sr = 'h2700;
            end
            15,16,17,18: begin
                immediate('h207c, 'h10000); immediate('h203c, 'h10001);
                emit('h4e7b); emit(8);
                map_page(0, 'h1003, 'h1104); map_page(32, 3, 'h18);
                mmu_write(0, 1); emit('h4e71);
                vector_number = 2;
                if (number <= 16) begin
                    saved_pc = number == 15 ? 'h2000 : 'h1ffe;
                    immediate('h4ef9, saved_pc);
                    ram['h7ff] = 'h4e71203c;
                    status = number == 15 ? 5 : 6;
                end else begin
                    map_page(33, 'h100003, number == 17 ? 'h4110 : 'h4108);
                    immediate('h227c, 'h100000); saved_pc = cursor;
                    emit(number == 17 ? 'h2280 : 'h2211);
                    status = number == 17 ? 9 : 13;
                end
            end
            19: begin
                saved_pc = cursor; emit('h6001); vector_number = 3; status = 4;
            end
            21: begin
                immediate('h227c, 'h3000); saved_pc = cursor; emit('h2219);
                vector_number = 2; status = 12;
            end
            22: begin
                immediate('h227c, 'h3000); emit('h7011); emit('h7222);
                ram['hc00] = 'h12345678;
                saved_pc = cursor; emit('h4cd1); emit(3);
                vector_number = 2; status = 12;
            end
            23,24: begin
                if (number == 24) immediate('h227c, 'h1301);
                saved_pc = cursor;
                if (number == 23) immediate('h4eb9, 'h1301);
                else emit('h4e91);
                vector_number = 3; status = 4; final_sp = 'h7ff4; frame_index = 'h1ffd;
            end
            25: begin
                ram['h2000] = 'h1235;
                saved_pc = cursor; emit('h4e75); vector_number = 3; status = 4;
            end
            26: begin
                immediate('h207c, 'h6000); emit('h4e60);
                emit('h46fc); emit('h0011); emit('h4e41);
                ram[33] = 'h1300; ram['h4c0] = 'h4e734e71;
                emit('h244f); saved_pc = cursor; emit('h4ac8);
                saved_sr = 'h0011; final_sr = 'h2011; vector_number = 8;
            end
            27: begin
                immediate('h207c, 'h3000); immediate('h227c, 'h3100);
                emit('hf310);
                emit('h7030); emit('hf200); emit('h9000);
                emit('hf328); emit(16);
                emit('hf201); emit('hb000);
                emit('hf368); emit(16);
                emit('hf202); emit('hb000);
                emit('hf350); emit('hf311);
                emit('h4e40); saved_pc = cursor; vector_number = 32;
            end
            28: begin
                immediate('h207c, 'h3100); immediate('h203c, 'h400);
                emit('hf200); emit('h9000);
                emit('h7206); emit('hf201); emit('h4000);
                emit('h7400); emit('hf202); emit('h4020);
                emit('hf203); emit('ha800); emit('hf204); emit('ha400);
                emit('hf210); emit('hf080);
                saved_pc = cursor; emit('hf200); emit('h0018); vector_number = 50;
                saved_sr = 'h2704; final_sr = saved_sr;
                ram['h480] = 'hf3280010; ram['h481] = 'h4ac84e71; halt_pc = 'h1204;
            end
            29,34: begin
                immediate('h207c, 'h3000); immediate('h227c, 'h3100);
                ram['hc00] = 'h3ff80000; ram['hc01] = 0; ram['hc40] = 'h12345678;
                immediate('h203c, 'h200); emit('hf200); emit('h9000);
                emit('hf210); emit('h5400); emit(number == 29 ? 'hf211 : 'hf200); emit('h6000);
                saved_pc = cursor; vector_number = 49;
            end
            30,31,32,33: begin
                immediate('h207c, 'h3000); immediate('h227c, 'h3100);
                ram['hc00] = number == 30 ? 'h60000000 : number == 33 ? 'h05000030 : 'h80000000;
                ram['hc01] = 1; ram['hc02] = 'h7ff81234; ram['hc03] = 'habcd1234;
                saved_pc = cursor;
                if (number == 30 || number == 33) emit('hf350);
                else begin emit('hf210); emit('hd081); end
                if (number == 31) begin
                    emit('hf211); emit('hf081);
                    emit('h4e40); saved_pc = cursor; vector_number = 32;
                end else if (number == 30) vector_number = 14;
                else begin vector_number = 2; status = 12; end
            end
            35,36,37,38: begin
                immediate('h207c, 'h3000);
                ram['hc00] = 'h3ff00000; ram['hc01] = 'h10000000;
                immediate('h203c, 'h40 + (number-35)*16); emit('hf200); emit('h9000);
                emit('hf210); emit('h5400); emit('hf202); emit('ha800);
                emit('hf201); emit('h6400);
                emit('h4e40); saved_pc = cursor; vector_number = 32;
            end
            39,40: begin
                immediate('h207c, 'h3000);
                ram['hc00] = number == 39 ? 0 : 'hfff80000; ram['hc01] = 1;
                emit('hf210); emit('h5400); emit('hf202); emit('ha800);
                emit('hf210); emit('hf080);
                emit('h4e40); saved_pc = cursor; vector_number = 32;
            end
            41: begin
                immediate('h207c, 'h3000);
                ram['hc00] = 'he502ffff; ram['hc01] = 0; ram['hc02] = 0; ram['hc03] = 'hffff4300;
                emit('hf350); emit('hf201); emit('ha800);
                saved_pc = cursor; emit('hf200); emit('h0018); vector_number = 54;
            end
            42,43,44,45,47,48: begin
                immediate('h207c, 'h3000);
                case (number)
                    42: begin immediate('h203c, 'h840); ram['hc00] = 'h00100000; vector_number = 51; end
                    43: begin immediate('h203c, 'h2000); ram['hc00] = 'hbff00000; vector_number = 52; end
                    44: begin immediate('h203c, 'h1240); ram['hc00] = 'h7fe00000; vector_number = 53; end
                    45: begin immediate('h203c, 'h100); ram['hc00] = 0; vector_number = 55; end
                    47: begin immediate('h203c, 'h70); ram['hc00] = 'h00100000; vector_number = 32; end
                    48: begin immediate('h203c, 'h50); ram['hc00] = 'h7fe00000; vector_number = 32; end
                endcase
                ram['hc01] = number == 45 ? 1 : 0;
                emit('hf200); emit('h9000);
                emit('hf210); emit(number == 43 ? 'h5404 : 'h5400);
                emit('hf202); emit('ha800); emit('hf210); emit('hf080);
                if (number >= 47) begin emit('h4e40); saved_pc = cursor; end
                else begin saved_pc = cursor; emit('hf200); emit('h0018); end
            end
            46: begin
                immediate('h203c, 'h8000); emit('hf200); emit('h9000);
                immediate('h203c, 'h01000000); emit('hf200); emit('h8800);
                saved_pc = cursor; emit('hf290); emit(4); vector_number = 48;
            end
            49: begin
                immediate('h207c, 'h3000); emit('hf310); emit('hf200); emit('hb000);
                emit('hf228); emit('hf080); emit(32); emit('hf328); emit(16);
                emit('h4e40); saved_pc = cursor; vector_number = 32;
            end
            50,51: begin
                emit('h46fc); emit('h0000); saved_pc = cursor; emit(number == 50 ? 'hf310 : 'hf350);
                saved_sr = 0; final_sr = 'h2000; vector_number = 8;
            end
            52,53,54: begin
                // Load raw +denorm into FP0, compare before deferred delivery.
                immediate('h207c, 'h3000);
                ram['hc00] = 0; ram['hc01] = 1; ram['hc02] = 0; ram['hc03] = 2;
                immediate('h203c, 'h200); emit('hf200); emit('h9000);
                emit('hf210); emit('hd080);
                case (number)
                    52: begin emit('hf200); emit('h0038); end
                    53: begin emit('hf210); emit('h5438); end
                    54: begin emit('hf228); emit('h5438); emit(8); end
                endcase
                emit('hf201); emit('ha800);
                saved_pc = cursor; emit('hf200); emit('h0018);
                if (number == 54) vector_number = 49;
                else begin emit('h4e40); saved_pc = cursor; vector_number = 32; end
            end
            55: begin
                // sqrt(9) runs while D3 advances. Then consume FP0 twice
                // and read the quotient through a dependent integer store.
                emit('h7009); emit('h7203);
                emit('hf200); emit('h4000);
                emit('hf201); emit('h4080);
                emit('hf200); emit('h0004);
                emit('h7601); emit('h5283); emit('h5283);
                emit('hf200); emit('h0022);
                emit('hf200); emit('h0420);
                emit('hf202); emit('h6000);
                emit('h4e40); saved_pc = cursor; vector_number = 32;
            end
            56: begin
                // An enabled arithmetic exception must block the next fused
                // operation even if that operation has independent registers.
                immediate('h203c, 'h200); emit('hf200); emit('h9000);
                emit('h7001); emit('h7203);
                emit('hf200); emit('h4000);
                emit('hf201); emit('h4080);
                emit('hf200); emit('h0420);
                saved_pc = cursor; emit('hf200); emit('h0518);
                vector_number = 49;
            end
            default: $fatal(1, "unknown case");
        endcase
        emit('h4ac8); emit('h4e71); emit('h4e71);
        ram[vector_number] = 'h1200;
        header = {2'b01, stack[1:0], status[3:2], vector_number, status[1:0], saved_sr};
        reset_n = 1;
        repeat (3000) begin
            @(negedge clk);
            if (cpu.be.stopped && number >= 6 && number <= 10 && !acknowledges) level = number == 10 ? 7 : 3;
            if (halted) begin
                if (catastrophic !== (number == 11 || number == 20)) $fatal(1, "case %d catastrophic halt mismatch", number);
                if (entries != (number == 26 ? 2 : 1) || ram[frame_index] !== header || ram[frame_index+1] !== saved_pc)
                    $fatal(1, "case %d entries=%d frame %h %h expected %h %h", number, entries, ram[frame_index], ram[frame_index+1], header, saved_pc);
                if (number != 11 && number != 20 && (retired_pc !== halt_pc || cpu.sr !== final_sr || cpu.be.rfb.committed[16] !== final_sp))
                    $fatal(1, "case %d pc=%h sr=%h sp=%h", number, retired_pc, cpu.sr, cpu.be.rfb.committed[16]);
                if (number == 4 && (cpu.be.rfb.committed[15] !== 'h6000 || cpu.be.rfb.committed[9] !== 'h6000)) $fatal(1, "USP transfer");
                if (number == 5 && ram['h2000] !== 'h30002700) $fatal(1, "invalid frame overwritten");
                if (number == 21 && cpu.be.rfb.committed[9] !== 'h3000) $fatal(1, "faulting postincrement");
                if (number == 22 && (cpu.be.rfb.committed[0] !== 'h11 || cpu.be.rfb.committed[1] !== 'h22)) $fatal(1, "partial MOVEM");
                if ((number == 23 || number == 24) && ram['h1fff] !== saved_pc + (number == 23 ? 6 : 2)) $fatal(1, "JSR push");
                if (number == 25 && ram['h2000] !== 'h1235) $fatal(1, "RTS pop");
                if (number == 26 && cpu.be.rfb.committed[10] !== 'h6000) $fatal(1, "user stack after RTE");
                if (number == 27 && (ram['hc00] !== 0 || ram['hc04] !== 'h05000030 || ram['hc40] !== 0 ||
                    cpu.be.rfb.committed[1] !== 0 || cpu.be.rfb.committed[2] !== 'h30)) $fatal(1, "state frame round trip");
                if (number == 28 && (cpu.be.rfb.committed[3] !== 'h02000410 || cpu.be.rfb.committed[4] !== 'h1018 ||
                    ram['hc40] !== 'h7ff00000 || ram['hc44] !== 'he5020400 || ram['hc45] !== 'h40180000 ||
                    ram['hc46] !== 0 || ram['hc47] !== 'h02000410)) $fatal(1, "DZ frame, FPIAR=%h",cpu.be.rfb.committed[4]);
                if ((number == 29 || number == 34) && (ram['hc40] !== 'h12345678 || cpu.be.rfb.committed[0] !== 'h200)) $fatal(1, "FMOVE OUT changed destination");
                if (number == 31) for (int index = 0; index < 4; index++)
                    if (ram['hc40+index] !== ram['hc00+index]) $fatal(1, "FMOVEM word %d", index);
                if (number == 32 && cpu.be.floating_point.fpif.fpu.fr_valid !== 0) $fatal(1, "partial FMOVEM");
                if (number == 33 && cpu.be.floating_point.fpif.fpu.fpcr !== 0) $fatal(1, "partial FRESTORE");
                if (number >= 35 && number <= 38 && (cpu.be.rfb.committed[1] !== (number == 38 ? 'h3f800001 : 'h3f800000) ||
                    cpu.be.rfb.committed[2] !== 'h208)) $fatal(1, "rounding %d %h %h",number,cpu.be.rfb.committed[1],cpu.be.rfb.committed[2]);
                if (number == 39 && ({ram['hc00],ram['hc01]} !== 0 || cpu.be.rfb.committed[2] !== 'h04000308)) $fatal(1, "IDE %h",cpu.be.rfb.committed[2]);
                if (number == 40 && ({ram['hc00],ram['hc01]} !== 64'h7fff_ffff_ffff_ffff || cpu.be.rfb.committed[2] !== 'h01004080)) $fatal(1, "INAN %h",cpu.be.rfb.committed[2]);
                if (number == 41 && cpu.be.rfb.committed[1] !== 'h0f004300) $fatal(1, "FPSR reserved bits");
                case (number)
                    42: if (cpu.be.rfb.committed[2] !== 'h04000800 || ram['hc00] !== 0) $fatal(1, "UNFL");
                    43: if (cpu.be.rfb.committed[2] !== 'h01002080 || ram['hc00] !== 'h7fffffff) $fatal(1, "OPERR");
                    44: if (cpu.be.rfb.committed[2] !== 'h02001248 || ram['hc00] !== 'h7ff00000) $fatal(1, "OVFL");
                    45: if (cpu.be.rfb.committed[2] !== 'h04000100 || ram['hc00] !== 0) $fatal(1, "IDE enabled");
                    46: if (!cpu.be.floating_point.fpif.fpu.fpsr[15]) $fatal(1, "BSUN");
                    47: if (cpu.be.rfb.committed[2] !== 'ha28 || ram['hc00] !== 'h38100000) $fatal(1, "UNFL directed");
                    48: if (cpu.be.rfb.committed[2] !== 'h1248 || ram['hc00] !== 'h47efffff || ram['hc01] !== 'he0000000) $fatal(1, "OVFL directed");
                    49: if (ram['hc04] !== 0 || ram['hc08] !== 'h7fffffff || ram['hc09] !== 'hffffffff) $fatal(1, "NULL preservation");
                    default: ;
                endcase
                if (number >= 6 && number <= 10 && acknowledges != 1) $fatal(1, "IACK count");
                if (number == 13 && (cpu.be.rfb.committed[3] !== 'h456789ab || cpu.be.rfb.committed[9] !== 'h100004)) $fatal(1, "load restart");
                if (number == 14 && (ram['h1000] !== 'h12345678 || cpu.be.rfb.committed[9] !== 'h3004 || cpu.be.rfb.committed[10] !== 'h100004)) $fatal(1, "move restart");
                if (number >= 52 && number <= 54 && cpu.be.rfb.committed[1] !== (number == 54 ? 'h04000308 : 'h04000100))
                    $fatal(1, "FCMP case %0d FPSR=%h", number, cpu.be.rfb.committed[1]);
                if (number == 55 && (overlap < 1 || cpu.be.rfb.committed[3] !== 3 || cpu.be.rfb.committed[2] !== 2))
                    $fatal(1, "FPU dependency or integer overlap %0d", overlap);
                if (number == 56 && (cpu.be.floating_point.fpif.fpu.regs[0] !== 64'h3fd5555555555555 ||
                                     cpu.be.floating_point.fpif.fpu.fpiar !== saved_pc-4))
                    $fatal(1, "deferred inexact result or FPIAR");
                disable run_case;
            end
        end
        $fatal(1, "case %d timeout pc=%h sr=%h", number, pc, cpu.sr);
    endtask
    initial begin
        for (int number = FPU_PIPE ? 27 : 0; number <= 56; number++) run_case(number);
        $display("PASS FPU_PIPE=%b: state frames, FMOVEM, vectors 48-55, special inputs and rounding", FPU_PIPE);
        if (!FPU_PIPE) $display("PASS exceptions: aligned frames, privilege, format, IRQ, double fault, trace and MMU restart");
        $finish;
    end
endmodule
