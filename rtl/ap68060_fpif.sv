// ColdFrost V4e FPU interface. D1 checks opcodes, extensions and privilege.
// The microsequencer moves memory operands and the backend supplies a safe
// issue boundary. Register operations issue directly from the fused CHK uop.
module ap68060_fpif #(parameter bit FPU_PIPE = 0, CYCLE_ACCURATE = 1) (
    input logic clk, nreset, ex_v, fuse, last, safe, adv, kill, dfp,
    input logic [3:0] sub,
    input logic [3:0] beat,
    input logic [31:0] av, pc,
    input logic [15:0] aw, bw,
    output logic hold, dkill, taken,
    output logic [31:0] res,
    output logic [7:0] xvec
);
    localparam [3:0] CHK=0, DISP=1, END_OP=3, COND=9, SV0=11, SVW=12, RS0=13, RSW=14;
    logic [15:0] opword;
    wire [15:0] opw = sub == CHK || sub == DISP ? bw : opword;
    wire [15:0] ext = aw;
    wire [2:0] cls = ext[15:13];
    wire [2:0] fmt = ext[12:10];
    wire saving = opw[15:6] == 10'b1111_0011_00;
    wire restoring = opw[15:6] == 10'b1111_0011_01;
    wire arithmetic = (sub == DISP && cls < 4) ||
                      (sub == CHK && (fuse || opw[15:7] == 9'b1111_0010_1));
    wire store = sub == DISP && cls == 3;
    wire [2:0] slot = beat[3:1];
    wire second = beat[0];
    wire [1:0] cr_sel = fmt == 4 ? 2 : fmt == 2 ? 1 : 0;
    logic [511:0] staged, list_data;
    logic [7:0] list_we;
    logic [31:0] high_word, low_word;
    logic [127:0] frame;
    logic [7:0] pending_vector, store_exception;
    logic [63:0] raw, saved, out_data;
    logic [31:0] status, cr_data;
    logic [15:0] control;
    logic ready, busy, used, pending, storing, store_valid, bsun_waited;
    wire [3:0] cc = status[27:24];
    wire signaling = opw[4] && cc[0];
    wire [63:0] in_data = fmt == 6 ? {av[7:0],56'd0} :
                          fmt == 4 ? {av[15:0],48'd0} :
                          fmt == 5 ? {high_word,av} : {av,32'd0};
    wire [7:0] frame_type = !used ? 8'h00 : pending ? 8'he5 : 8'h05;
    wire [2:0] frame_code = used && pending ? pending_vector[2:0] : 3'd0;
    wire save_end = sub == END_OP && saving;
    wire restore_end = sub == END_OP && restoring;
    wire consume = ex_v && adv && !kill;
    wire checking = sub == CHK || (sub == DISP && !second);
    wire issue_store = ex_v && safe && !kill && store && !second && !storing &&
                       !pending && !dfp && ready;
    wire input_op = (sub == CHK && fuse) || (sub == DISP && cls == 2 && last);
    wire request = issue_store || (consume && input_op && !dfp && !pending);
    always @* begin
        list_we = 0;
        list_data = staged;
        list_data[slot*64 +: 64] = {high_word,av};
        if (consume && sub == DISP && cls == 6 && last && !dfp)
            for (int i=0; i<8; i++) list_we[i] = ext[7-i];
    end

    // IEEE predicate over the FPSR condition codes {N, Z, I, NAN}
    function automatic logic fp_cond(input logic [5:0] pred, input logic [3:0] cc);
        logic n, z, nan;
        n = cc[3]; z = cc[2]; nan = cc[0];
        case (pred[3:0])
            4'h0: fp_cond = 1'b0;
            4'h1: fp_cond = z;
            4'h2: fp_cond = !(nan | z | n);
            4'h3: fp_cond = z | !(nan | n);
            4'h4: fp_cond = n & !(nan | z);
            4'h5: fp_cond = z | (n & !nan);
            4'h6: fp_cond = !(nan | z);
            4'h7: fp_cond = !nan;
            4'h8: fp_cond = nan;
            4'h9: fp_cond = nan | z;
            4'hA: fp_cond = nan | !(n | z);
            4'hB: fp_cond = nan | z | !n;
            4'hC: fp_cond = nan | (n & !z);
            4'hD: fp_cond = nan | z | n;
            4'hE: fp_cond = !z;
            default: fp_cond = 1'b1;
        endcase
    endfunction

    cf_fpu #(.PIPE(FPU_PIPE), .SPLIT_DOUBLE(1), .CYCLE_ACCURATE(CYCLE_ACCURATE)) fpu (
        .clk(clk), .nreset(nreset), .ce(1'b1), .req(request), .ready(ready),
        .busy(busy), .done(), .piped(), .op_class(cls), .opmode(ext[6:0]),
        .src_fmt(fmt), .src_r(store ? ext[9:7] : ext[12:10]), .dst_r(ext[9:7]),
        .din(in_data), .dout(), .exc_req(), .exc_vec(),
        .store_valid(store_valid), .store_data(out_data), .store_exception(store_exception),
        .pending(pending), .pending_vector(pending_vector),
        .fpcr(control), .fpsr(status), .fpu_used(used),
        .ia_we(consume && checking && arithmetic && !pending && !dfp), .ia_wdata(pc),
        .bsun_req(consume && sub == COND && signaling),
        .cr_sel(save_end ? 2'd2 : cr_sel),
        .cr_we(consume && ((sub == DISP && cls == 4 && !dfp) || (save_end && used))),
        .cr_wdata(save_end ? 32'd0 : av), .cr_rdata(cr_data),
        .fm_sel(slot), .fm_we(1'b0), .fm_wdata(64'd0), .fm_rdata(raw),
        .list_we(list_we), .list_data(list_data),
        .fstate_et(saved), .frestore_we(consume && restore_end && frame[127:120] != 0),
        .fp_reset(consume && restore_end && frame[127:120] == 0),
        .restore_control(frame[111:96]), .frestore_wd(frame[95:32]), .restore_status(frame[31:0])
    );

    // A store issues once, then forwards the result on the rounding edge.
    // Only the last beat of a double load requests arithmetic.
    always @* begin
        hold = 0;
        dkill = 0;
        taken = 0;
        xvec = 0;
        if (ex_v) begin
            if (!safe) hold = 1;
            else if (checking && !storing && busy && !(input_op && ready)) hold = 1;
            else if (checking && dfp) xvec = 11;
            else if (checking && arithmetic && !storing && pending) xvec = pending_vector;
            else case (sub)
                CHK: if (fuse) hold = !ready;
                DISP: if (store && !second) begin
                    hold = !storing || !store_valid;
                    if (storing && store_valid) begin
                        xvec = store_exception;
                        dkill = |store_exception;
                    end
                end else if (input_op) hold = !ready;
                COND: if (CYCLE_ACCURATE && control[15] && !bsun_waited) hold = 1;
                      else if (signaling && control[15]) xvec = 48;
                      else taken = fp_cond(opw[5:0],cc);
                RS0: if (av[31:24] != 0 && av[31:24] != 5 && av[31:24] != 8'he5)
                         xvec = 14;
                default: ;
            endcase
        end
    end

    always @* begin
        res = 0;
        case (sub)
            DISP: case (cls)
                3: case (fmt)
                    4: res = {av[31:16],out_data[63:48]};
                    6: res = {av[31:8],out_data[63:56]};
                    default: res = second ? low_word : out_data[63:32];
                endcase
                5: res = cr_data;
                7: res = second ? raw[31:0] : raw[63:32];
                default: ;
            endcase
            SVW: res = frame[127-32*aw[3:2] -: 32];
            default: ;
        endcase
    end

    always_ff @(posedge clk) begin
        if (!nreset || kill) begin
            opword <= 0;
            storing <= 0;
            bsun_waited <= 0;
        end else begin
            bsun_waited <= ex_v && sub == COND && safe && !adv;
            if (issue_store) storing <= 1;
            if (consume) case (sub)
                CHK: opword <= bw;
                DISP: begin
                    if (!second) high_word <= av;
                    if (store && !second) begin
                        storing <= 0;
                        low_word <= out_data[31:0];
                    end
                    if (cls == 6 && second) staged[slot*64 +: 64] <= {high_word,av};
                end
                SV0: frame <= {frame_type,5'd0,frame_code,control,saved,status};
                RS0: frame[127:96] <= av;
                RSW: frame[127-32*bw[3:2] -: 32] <= av;
                default: ;
            endcase
        end
    end
endmodule
