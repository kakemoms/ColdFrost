// ColdFrost V4e floating-point execute engine. MCF548x RM rev. 5, ch. 6.
// All state, including the writeback interval, advances on enabled edges.
// A command transfers on req && ready. Its first edge counts as cycle 1.
module cf_fpu #(parameter bit PIPE = 0, SPLIT_DOUBLE = 0, CYCLE_ACCURATE = 1) (
    input logic clk, nreset, ce,
    input logic req,
    output logic ready, busy, piped, done,
    input logic [2:0] op_class, src_fmt, src_r, dst_r,
    input logic [6:0] opmode,
    input logic [63:0] din,             // external data, left aligned
    output logic [63:0] dout,
    output logic exc_req, pending,
    output logic [7:0] exc_vec, pending_vector,
    input logic [1:0] cr_sel,
    input logic cr_we, ia_we, bsun_req,
    input logic [31:0] cr_wdata, ia_wdata,
    output logic [31:0] cr_rdata, fpsr,
    output logic [15:0] fpcr,
    input logic [2:0] fm_sel,
    input logic fm_we,
    input logic [7:0] list_we,
    input logic [511:0] list_data,
    output logic store_valid,
    output logic [63:0] store_data,
    output logic [7:0] store_exception,
    input logic [63:0] fm_wdata,
    output logic [63:0] fm_rdata,
    output logic fpu_used,
    input logic fp_reset, frestore_we,
    input logic [63:0] frestore_wd,
    input logic [15:0] restore_control,
    input logic [31:0] restore_status,
    output logic [63:0] fstate_et
);
    localparam [6:0] MOV=0, INT_R=1, TRUNC=3, SQRT=4, ABS=24, NEG=26,
                     DIV=32, ADD=34, MUL=35, SUB=40, CMP=56, TST=58;
    localparam [7:0] INAN=64, OPERR=32, OVFL=16, UNFL=8, DZ=4, INEX=2, IDE=1;
    localparam [63:0] NAN_VALUE=64'h7fff_ffff_ffff_ffff, INF=64'h7ff0_0000_0000_0000;
    logic [63:0] regs [0:7];
    logic [7:0] fr_valid;
    logic [31:0] fpiar;
    wire [63:0] src_value = fr_valid[src_r] ? regs[src_r] : NAN_VALUE;
    wire [63:0] dst_value = fr_valid[dst_r] ? regs[dst_r] : NAN_VALUE;
    assign fm_rdata = fr_valid[fm_sel] ? regs[fm_sel] : NAN_VALUE;
    assign cr_rdata = cr_sel == 0 ? fpiar : cr_sel == 1 ? fpsr : {16'd0,fpcr};

    function automatic [7:0] vector_for(input [7:0] ex);
        if (ex[7]) vector_for = 48;
        else if (ex[6]) vector_for = 54;
        else if (ex[0]) vector_for = 55;
        else if (ex[5]) vector_for = 52;
        else if (ex[4]) vector_for = 53;
        else if (ex[3]) vector_for = 51;
        else if (ex[2]) vector_for = 50;
        else vector_for = 49;
    endfunction
    wire [7:0] enabled = fpsr[15:8] & fpcr[15:8];
    assign pending = |enabled;
    assign pending_vector = vector_for(enabled);

    function automatic [6:0] base_op(input [6:0] op);
        case (op)
            'h40,'h44: base_op = MOV;
            'h41,'h45: base_op = SQRT;
            'h58,'h5c: base_op = ABS;
            'h5a,'h5e: base_op = NEG;
            'h60,'h64: base_op = DIV;
            'h62,'h66: base_op = ADD;
            'h63,'h67: base_op = MUL;
            'h68,'h6c: base_op = SUB;
            default: base_op = op;
        endcase
    endfunction

    function automatic binary_op(input [6:0] op);
        binary_op = op == ADD || op == SUB || op == MUL || op == DIV || op == CMP;
    endfunction
    function automatic [3:0] flags(input [63:0] v);
        flags = {v[63], !v[62:0], v[62:0] == INF[62:0], v[62:0] > INF[62:0]};
    endfunction
    function automatic denorm(input [63:0] v);
        denorm = v[62:52] == 0 && |v[51:0];
    endfunction

    // Shift right with sticky. Keep the guard and round bits independent.
    function automatic [55:0] jam(input [55:0] v, input integer distance);
        if (distance >= 56) jam = {55'd0, |v};
        else if (distance <= 0) jam = v;
        else jam = (v >> distance) | {55'd0, |(v << (56-distance))};
    endfunction
    function automatic increment(input [1:0] mode, input sign, lsb, guard_bit, tail);
        case (mode)
            0: increment = guard_bit && (lsb || tail);
            1: increment = 0;
            2: increment = sign && (guard_bit || tail);
            3: increment = !sign && (guard_bit || tail);
        endcase
    endfunction

    function automatic [63:0] from_integer(input sign, input [52:0] magnitude);
        integer high;
        logic [10:0] exponent;
        logic [52:0] normalized;
        high = 0;
        for (integer i=0; i<53; i=i+1)
            if (magnitude[i]) high = i;
        normalized = magnitude << (52-high);
        exponent = magnitude == 0 ? 0 : 1023 + high;
        from_integer = {sign, exponent, normalized[51:0]};
    endfunction

    function automatic [63:0] external_value(input [2:0] fmt, input [63:0] d);
        logic [31:0] num;
        logic [10:0] exponent;
        case (fmt)
            5: external_value = d;
            1: begin
                // Retain a denormal tag until exception classification.
                exponent = d[62:55] == 255 ? 2047 : d[62:55] == 0 ? 0 : 11'd896 + d[62:55];
                external_value = {d[63],exponent,d[54:32],29'd0};
            end
            default: begin
                case (fmt)
                    6: num = {{24{d[63]}},d[63:56]};
                    4: num = {{16{d[63]}},d[63:48]};
                    default: num = d[63:32];
                endcase
                external_value = from_integer(d[63], {21'd0, d[63] ? -num : num});
            end
        endcase
    endfunction

    typedef struct packed {
        logic [6:0] op;
        logic [2:0] dest, fmt;
        logic store, single_prec;
        logic [1:0] mode;
        logic [7:0] ex;
        logic [63:0] a, b, saved;
    } command_t;
    typedef struct packed {
        logic [63:0] value;
        logic [7:0] ex;
        logic [3:0] cc;
        logic [2:0] dest;
        logic write_reg, store;
        logic [63:0] saved;
    } result_t;
    typedef struct packed {
        result_t r;
        logic round_result;
        logic sign;
        logic signed [12:0] exponent;
        logic [55:0] sig; // hidden bit, 52 fraction bits, guard, round, sticky
    } intermediate_t;

    function automatic command_t prepare(input [6:0] op, input [2:0] cls, fmt, dest,
                                         input [63:0] left, right, input [15:0] control);
        command_t c;
        c = '0;
        c.op = base_op(op);
        c.dest = dest;
        c.fmt = fmt;
        c.store = cls == 3;
        c.single_prec = c.store ? fmt == 1 : op[6] ? !op[2] : control[6];
        c.mode = control[5:4];
        c.saved = c.store ? right : left;
        c.a = denorm(left) ? {left[63],63'd0} : left;
        c.b = denorm(right) ? {right[63],63'd0} : right;
        if (denorm(right) || (binary_op(c.op) && denorm(left))) begin
            c.ex = IDE;
            // CFPRM p. 7-16 compares the original denormal payloads.
            if (!control[8] && !(c.op == CMP && left == right && (cls == 0 || fmt == 5)))
                c.ex = IDE | INEX;
        end
        prepare = c;
    endfunction

    // Integer stores saturate after rounding. FINT and FINTRZ return an
    // exact binary64 integer regardless of FPCR precision.
    function automatic result_t integer_result(input command_t c, input result_t initial_result);
        result_t r;
        logic [55:0] shifted;
        logic [52:0] magnitude;
        logic [31:0] encoded;
        logic [52:0] limit;
        integer e;
        logic up;
        r = initial_result;
        e = int'(c.b[62:52]) - 1023;
        shifted = jam({|c.b[62:0], c.b[51:0], 3'b000}, 52-e);
        up = c.op != TRUNC && increment(c.mode,c.b[63],shifted[3],shifted[2],|shifted[1:0]);
        magnitude = shifted[55:3] + up;
        if (c.store) begin
            limit = c.fmt == 6 ? 53'd128 : c.fmt == 4 ? 53'd32768 : 53'd2147483648;
            if (c.b[62:0] > INF[62:0]) begin
                encoded = '1;
                r.ex = r.ex | OPERR | INAN;
            end else if (e > 31 || magnitude > limit || (magnitude == limit && !c.b[63])) begin
                encoded = c.b[63] ? limit[31:0] : limit[31:0]-1;
                r.ex = r.ex | OPERR;
            end else begin
                encoded = c.b[63] ? -magnitude[31:0] : magnitude[31:0];
                if (|shifted[2:0]) r.ex = r.ex | INEX;
            end
            case (c.fmt)
                6: r.value = {encoded[7:0],56'd0};
                4: r.value = {encoded[15:0],48'd0};
                default: r.value = {encoded,32'd0};
            endcase
        end else if (e >= 52) r.value = c.b;
        else begin
            r.value = from_integer(c.b[63],magnitude);
            if (|shifted[2:0]) r.ex = r.ex | INEX;
        end
        integer_result = r;
    endfunction

    // The one-cycle path only needs classification and sign changes
    // before rounding. Keep normalization and multiplication off this path.
    function automatic intermediate_t move_or_test(input command_t c);
        intermediate_t t;
        t = '0;
        t.r.dest = c.dest;
        t.r.ex = c.ex;
        t.r.saved = c.saved;
        t.r.write_reg = !c.store && c.op != TST;
        t.r.store = c.store;
        t.r.cc = flags(c.b);
        if (c.b[62:0] > INF[62:0]) begin
            t.r.ex = t.r.ex | INAN;
            t.r.value = NAN_VALUE;
        end else if (c.op != TST) begin
            t.sign = c.op == ABS ? 1'b0 : c.b[63] ^ (c.op == NEG);
            t.r.value = {t.sign,c.b[62:0]};
            t.round_result = c.single_prec && c.b[62:52] != 0 && c.b[62:52] != 2047;
            t.exponent = int'(c.b[62:52]) - 1023;
            t.sig = {1'b1,c.b[51:0],3'd0};
        end
        move_or_test = t;
    endfunction

    function automatic intermediate_t execute(input command_t c);
        intermediate_t t;
        logic [63:0] a, b, big, small_value;
        logic [56:0] sum;
        logic [55:0] lhs, rhs;
        logic [105:0] product;
        logic az,bz,ai,bi,nan,invalid,sign,less,equal;
        integer ea,eb,shift;
        t = '0;
        t.r.dest = c.dest;
        t.r.ex = c.ex;
        t.r.write_reg = !c.store && c.op != TST && c.op != CMP;
        t.r.store = c.store;
        t.r.saved = c.saved;
        a = c.a;
        b = c.b;
        az = !a[62:0];
        bz = !b[62:0];
        ai = a[62:0] == INF[62:0];
        bi = b[62:0] == INF[62:0];
        nan = b[62:0] > INF[62:0] || (binary_op(c.op) && a[62:0] > INF[62:0]);
        sign = a[63] ^ b[63];
        ea = int'(a[62:52]) - 1023;
        eb = int'(b[62:52]) - 1023;
        if (c.op == SUB) b[63] = ~b[63];
        invalid = ((c.op == ADD || c.op == SUB) && ai && bi && a[63] != b[63]) ||
                  (c.op == MUL && ((ai && bz) || (bi && az))) ||
                  (c.op == DIV && ((az && bz) || (ai && bi))) ||
                  (c.op == SQRT && b[63] && !bz);
        if (nan) t.r.ex = t.r.ex | INAN;
        if (c.op == CMP) begin
            equal = a == b || (az && bz);
            less = a[63] != b[63] ? a[63] : (a[62:0] < b[62:0]) ^ a[63];
            t.r.cc = nan ? 4'd1 : {equal ? (az || ai) && a[63] : less, equal, 2'b00};
        end else if (c.store && c.fmt != 1 && c.fmt != 5)
            t.r = integer_result(c,t.r);
        else if (c.op == MOV || c.op == ABS || c.op == NEG || c.op == TST)
            t = move_or_test(c);
        else if (nan || invalid) begin
            t.r.value = NAN_VALUE;
            if (!nan) t.r.ex = t.r.ex | OPERR;
        end else case (c.op)
            INT_R, TRUNC: t.r = integer_result(c,t.r);
            ADD, SUB: begin
                big = a[62:0] >= b[62:0] ? a : b;
                small_value = a[62:0] >= b[62:0] ? b : a;
                t.sign = big[63];
                if (ai || bi) t.r.value = big;
                else if (az && bz)
                    t.r.value = {a[63] == b[63] ? a[63] : c.mode == 2,63'd0};
                else begin
                    lhs = {1'b1,big[51:0],3'd0};
                    rhs = jam({|small_value[62:0],small_value[51:0],3'd0},
                              int'(big[62:52])-int'(small_value[62:52]));
                    sum = a[63] == b[63] ? {1'b0,lhs}+rhs : {1'b0,lhs}-rhs;
                    t.round_result = |sum;
                    if (!sum) t.r.value = {c.mode == 2,63'd0};
                    else if (sum[56]) begin
                        t.sig = {sum[56:2],|sum[1:0]};
                        t.exponent = int'(big[62:52]) - 1022;
                    end else begin
                        shift = 0;
                        for (integer i=0; i<56; i=i+1)
                            if (sum[i]) shift = 55-i;
                        t.sig = sum[55:0] << shift;
                        t.exponent = int'(big[62:52]) - 1023 - shift;
                    end
                end
            end
            MUL: begin
                if (ai || bi) t.r.value = {sign,INF[62:0]};
                else if (az || bz) t.r.value = {sign,63'd0};
                else begin
                    product = {1'b1,a[51:0]} * {1'b1,b[51:0]};
                    t.sign = sign;
                    t.round_result = 1;
                    t.exponent = ea + eb + int'(product[105]);
                    t.sig = product[105] ? {product[105:51],|product[50:0]} :
                                           {product[104:50],|product[49:0]};
                end
            end
            DIV: begin
                if (ai || bz) begin
                    t.r.value = {sign,INF[62:0]};
                    if (!ai) t.r.ex = t.r.ex | DZ;
                end else if (az || bi) t.r.value = {sign,63'd0};
                else begin
                    t.round_result = 1;
                    t.sign = sign;
                    t.exponent = ea - eb - int'(a[51:0] < b[51:0]);
                end
            end
            SQRT: begin
                t.r.value = b;
                t.round_result = !bz && !bi;
                t.exponent = eb >>> 1;
            end
            default: t.r.ex = OPERR;
        endcase
        execute = t;
    endfunction

    function automatic result_t finish(input intermediate_t t, input command_t c, input unfl_enable);
        result_t r;
        integer low, high, e;
        logic [53:0] rounded;
        logic up, inexact, away;
        logic [10:0] exp_bits;
        logic [7:0] single_exp;
        r = t.r;
        low = c.single_prec ? -126 : -1022;
        high = c.single_prec ? 127 : 1023;
        e = $signed(t.exponent);
        away = c.mode == (t.sign ? 2 : 3);
        if (t.round_result) begin
            if (c.single_prec) begin
                up = increment(c.mode,t.sign,t.sig[32],t.sig[31],|t.sig[30:0]);
                inexact = |t.sig[31:0];
                rounded = {1'b0,t.sig[55:32],29'd0} + (up ? 54'd536870912 : 54'd0);
            end else begin
                up = increment(c.mode,t.sign,t.sig[3],t.sig[2],|t.sig[1:0]);
                inexact = |t.sig[2:0];
                rounded = {1'b0,t.sig[55:3]} + up;
            end
            // Detect tininess before rounding, overflow after rounding.
            if (e < low) begin
                exp_bits = away ? low + 1023 : 0;
                r.value = {t.sign,exp_bits,52'd0};
                r.ex = r.ex | UNFL | (unfl_enable ? 8'd0 : INEX);
            end else if (e + int'(rounded[53]) > high) begin
                r.ex = r.ex | OVFL | INEX;
                if (away || c.mode == 0) r.value = {t.sign,INF[62:0]};
                else r.value = {t.sign,c.single_prec ? 63'h47efffffe0000000 : 63'h7fefffffffffffff};
            end else begin
                exp_bits = e + 1023 + int'(rounded[53]);
                r.value = {t.sign,exp_bits,rounded[51:0]};
                if (inexact) r.ex = r.ex | INEX;
            end
        end
        if (r.write_reg) r.cc = flags(r.value);
        if (c.store && c.fmt == 1) begin
            single_exp = r.value[62:52] == 2047 ? 255 : r.value[62:52] == 0 ? 0 :
                         r.value[62:52] - 896;
            r.value = {r.value[63],single_exp,r.value[51:29],32'd0};
        end
        finish = r;
    endfunction

    // Table 6-25. Extension-word precision overrides leave the schedule intact.
    function automatic [5:0] latency(input [6:0] op, input [2:0] cls, fmt, input traps);
        integer clocks;
        case (op)
            MOV,ABS,NEG,TST: clocks = 1;
            // One launch, 18 quotient steps and one rounding edge.
            DIV: clocks = CYCLE_ACCURATE ? 23 : 20;
            SQRT: clocks = 56;
            default: clocks = 4;
        endcase
        if (cls == 3) clocks = CYCLE_ACCURATE && traps ? 3 : 2;
        if (cls == 2 || cls == 3) begin
            // The core supplies the additional beat in D2 for a split bus.
            if (fmt == 5 && !SPLIT_DOUBLE) clocks = clocks + 1;
            if (CYCLE_ACCURATE && (fmt == 0 || fmt == 4 || fmt == 6)) clocks = clocks + 4;
        end
        latency = clocks[5:0];
    endfunction

    wire [63:0] operand = op_class == 2 ? external_value(src_fmt,din) : src_value;
    command_t cmd, stage1, stage2_cmd, serial;
    intermediate_t stage2, serial_math;
    result_t stage3, completion;
    assign cmd = prepare(opmode,op_class,src_fmt,dst_r,dst_value,operand,fpcr);
    wire [5:0] clocks = latency(base_op(opmode),op_class,src_fmt,|fpcr[15:8]);
    logic [5:0] remaining;
    logic v1, v2, v3;
    wire four = clocks == 4 && op_class != 3;
    wire writer1 = v1 && stage1.op != CMP;
    wire writer2 = v2 && stage2.r.write_reg;
    wire writer3 = v3 && stage3.write_reg;
    function automatic waiting(input [2:0] regnum, input [2:0] d1,d2,d3, input w1,w2,w3);
        waiting = (w1 && regnum == d1) || (w2 && regnum == d2) || (w3 && regnum == d3);
    endfunction
    wire src_wait = op_class == 0 && waiting(src_r,stage1.dest,stage2.r.dest,stage3.dest,
                                             writer1,writer2,writer3);
    wire dst_wait = binary_op(base_op(opmode)) && waiting(dst_r,stage1.dest,stage2.r.dest,
                                                           stage3.dest,writer1,writer2,writer3);
    assign busy = remaining != 0 || v1 || v2 || v3;
    // Only equal-latency, independent operations may overlap. The single
    // write port therefore always commits in program order. Enabled traps
    // serialize so a younger instruction observes the pending vector.
    wire can_stream = PIPE && four && !fpcr[15:8] && !src_wait && !dst_wait;
    // State-port writes are separate micro-operations. Keep their enables
    // (which depend on EX advance) off the combinational ready/hold path.
    assign ready = ce && nreset && remaining == 0 && (!(v1 || v2 || v3) || can_stream);
    wire launch = req && ready;
    assign piped = launch && can_stream;
    // synthesis translate_off
    always @(posedge clk) begin
        if (ce && nreset && (fm_we || |list_we || cr_we || frestore_we || fp_reset || bsun_req) &&
            (busy || launch)) $fatal(1, "FP state access during arithmetic");
    end
    // synthesis translate_on

    // DIV starts with a normalized quotient of 1 and emits three more
    // bits per edge for 18 edges. SQRT takes one bit from each pair of
    // radicand bits for 54 edges after the leading 1. In both cases
    // a nonzero final remainder is exactly the sticky bit.
    logic [54:0] digits;
    logic [56:0] remainder;
    logic [107:0] radicand;
    logic [5:0] steps;
    wire [52:0] numerator = {1'b1,cmd.a[51:0]};
    wire [52:0] divisor = {1'b1,cmd.b[51:0]};
    wire [109:0] rad = cmd.b[52] ? {1'b0,divisor,56'd0} : {divisor,57'd0};

    function automatic [111:0] divide_step(input [56:0] rem_in, input [54:0] q_in,
                                           input [52:0] den);
        logic [56:0] rem;
        logic [54:0] q;
        rem = rem_in;
        q = q_in;
        for (integer i=0; i<3; i=i+1) begin
            rem = rem << 1;
            q = {q[53:0],rem >= den};
            if (rem >= den) rem = rem - den;
        end
        divide_step = {rem,q};
    endfunction
    wire [56:0] trial = {digits,2'b01};
    wire [56:0] brought_down = {remainder[54:0],radicand[107:106]};
    wire iterative = serial.op == SQRT || serial.op == DIV;

    // One-cycle operations bypass the four-stage path. Serialized
    // conversions retain the operands until their final rounding edge.
    wire instant = launch && clocks == 1;
    wire commit = instant || v3 || remaining == 1;
    // A serial operation can only start with an empty pipeline. Share
    // the arithmetic stage and the rounding stage across both schedules.
    intermediate_t math, final_math;
    result_t rounded_result;
    assign math = execute(v1 ? stage1 : cmd);
    always @* begin
        final_math = serial_math;
        if (iterative) final_math.sig = {digits,|remainder};
        if (instant) final_math = move_or_test(cmd);
        if (v2) final_math = stage2;
    end
    assign rounded_result = finish(final_math, v2 ? stage2_cmd : instant ? cmd : serial, fpcr[11]);
    assign completion = v3 ? stage3 : rounded_result;
    wire [7:0] raised = completion.ex & fpcr[15:8];
    // Bypass the output register for a CPU store on its completion edge.
    assign store_valid = remaining == 1 && serial.store;
    assign store_data = completion.value;
    assign store_exception = |raised ? vector_for(raised) : 0;
    wire [4:0] accrued = {|completion.ex[7:5],completion.ex[4],
                          completion.ex[3] && completion.ex[1],completion.ex[2:1]};

    always_ff @(posedge clk) begin
        if (!nreset || (ce && fp_reset)) begin
            v1 <= 0;
            v2 <= 0;
            v3 <= 0;
            remaining <= 0;
            steps <= 0;
            done <= 0;
            exc_req <= 0;
            exc_vec <= 0;
            fr_valid <= 0;
            fpu_used <= 0;
            fpsr <= 0;
            fpcr <= 0;
            fpiar <= 0;
            fstate_et <= 0;
            dout <= 0;
        end else if (ce) begin
            v1 <= launch && four;
            v2 <= v1;
            v3 <= v2;
            if (launch && four) stage1 <= cmd;
            if (v1) begin
                stage2 <= math;
                stage2_cmd <= stage1;
            end
            if (v2) stage3 <= rounded_result;
            if (launch && !four && clocks != 1) begin
                remaining <= clocks - 1'b1;
                serial <= cmd;
                serial_math <= math;
                digits <= 55'd1;
                if (cmd.op == DIV) begin
                    steps <= 18;
                    remainder <= ({4'd0,numerator} << (numerator < divisor)) - divisor;
                end else if (cmd.op == SQRT) begin
                    steps <= 54;
                    radicand <= rad[107:0];
                    remainder <= {55'd0,rad[109:108]} - 1'b1;
                end else steps <= 0;
            end else if (remaining != 0) begin
                remaining <= remaining - 1'b1;
                if (steps != 0) begin
                    steps <= steps - 1'b1;
                    if (serial.op == DIV)
                        {remainder,digits} <= divide_step(remainder,digits,{1'b1,serial.b[51:0]});
                    else begin
                        radicand <= radicand << 2;
                        digits <= {digits[53:0],brought_down >= trial};
                        remainder <= brought_down >= trial ? brought_down-trial : brought_down;
                    end
                end
            end

            done <= commit;
            exc_req <= commit && |raised;
            if (commit) begin
                fpu_used <= 1;
                if (completion.write_reg) begin
                    regs[completion.dest] <= completion.value;
                    fr_valid[completion.dest] <= 1;
                end
                if (completion.store) dout <= completion.value;
                else fpsr[27:24] <= completion.cc;
                fpsr[15:8] <= completion.ex;
                fpsr[7:3] <= fpsr[7:3] | accrued;
                if (|raised) begin
                    exc_vec <= vector_for(raised);
                    fstate_et <= completion.saved;
                end
            end
            if (ia_we) fpiar <= ia_wdata;
            if (bsun_req) begin
                fpsr[15] <= 1;
                fpsr[7] <= 1;
                fpu_used <= 1;
            end
            if (cr_we) begin
                fpu_used <= 1;
                case (cr_sel)
                    0: fpiar <= cr_wdata;
                    1: fpsr <= cr_wdata & 32'h0f00_fff8;
                    default: fpcr <= cr_wdata[15:0] & 16'hff70;
                endcase
            end
            // FMOVEM becomes visible only when its last read succeeds.
            for (int k=0; k<8; k++) if (list_we[k]) begin
                regs[k] <= list_data[k*64 +: 64];
                fr_valid[k] <= 1;
                fpu_used <= 1;
            end
            if (fm_we) begin
                regs[fm_sel] <= fm_wdata;
                fr_valid[fm_sel] <= 1;
                fpu_used <= 1;
            end
            if (frestore_we) begin
                fstate_et <= frestore_wd;
                fpcr <= restore_control & 16'hff70;
                fpsr <= restore_status & 32'h0f00_fff8;
                fpu_used <= 1;
            end
        end
    end
endmodule
