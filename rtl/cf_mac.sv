module cf_mac #(parameter bit CYCLE_ACCURATE = 1) (
    input logic clk, nreset, valid, advance, commit, kill,
    input logic [3:0] command,
    input logic [15:5] control,
    input logic [31:0] rx, ry, load_data,
    output logic hold,
    output logic [31:0] result, address_mask,
    output logic [4:0] flags
);
    localparam logic [3:0] MAC = 0, TO_ACC = 1, TO_STATUS = 2, TO_MASK = 3,
        FROM_ACC = 4, FROM_STATUS = 5, FROM_MASK = 6, TO_CCR = 7,
        COPY_ACC = 8, TO_EXT = 9, FROM_EXT = 10, CLEAR_ACC = 11;
    typedef struct packed {
        logic [191:0] acc;
        logic [11:0] status;
        logic [15:0] mask;
    } mac_state_t;

    mac_state_t saved, pending, current, updated;
    assign current = commit ? pending : saved;
    assign address_mask = {16'hffff, saved.mask};
    assign flags = {1'b0, current.status[3:0]};
    wire [1:0] dest = control[15:14];
    wire [1:0] source = control[13:12];
    wire [191:0] bank = current.acc;
    wire [3:0] pav = current.status[11:8];
    wire saturate = current.status[7];
    wire fractional = current.status[5];
    wire unsigned_mode = !fractional && current.status[6];
    wire narrow = fractional && current.status[6];
    wire rounding = fractional && current.status[4];
    wire long_op = control[11];
    wire subtract = control[8];
    wire [3:0] selected = 4'b0001 << dest;
    wire [3:0] pair_mask = dest[1] ? 4'b1100 : 4'b0011;
    wire [47:0] raw = bank[48*dest +: 48];
    wire [47:0] copy_raw = bank[48*source +: 48];
    wire [47:0] acc = fractional ? {raw[47:40], raw[31:0], raw[39:32]} : raw;
    wire [47:0] copy_value = fractional ? {copy_raw[47:40], copy_raw[31:0], copy_raw[39:32]} : copy_raw;

    function automatic logic signed [32:0] operand(input logic [31:0] value,
            input logic upper, wide, is_unsigned);
        logic [15:0] halfword;
        halfword = upper ? value[31:16] : value[15:0];
        operand = wide ? {value[31] && !is_unsigned, value} :
                         {{17{halfword[15] && !is_unsigned}}, halfword};
    endfunction

    function automatic logic extension_overflow(input logic [47:0] value, input logic frac, uns);
        if (frac) extension_overflow = value[47:40] != {8{value[39]}};
        else extension_overflow = value[47:32] != {16{!uns && value[31]}};
    endfunction

    wire signed [32:0] left = operand(rx, control[7], long_op, unsigned_mode);
    wire signed [32:0] right = operand(ry, control[6], long_op, unsigned_mode);
    wire signed [63:0] product = left * right;
    wire product_overflow = !fractional && product[63:40] != {24{!unsigned_mode && product[39]}};
    wire increment = rounding && product[22] && (product[23] || |product[21:0]);
    wire signed [48:0] integer_product = {{9{!unsigned_mode && product[39]}}, product[39:0]};
    logic signed [48:0] scaled;
    always @* begin
        if (fractional) begin
            if (long_op) scaled = {{8{product[63]}}, product[63:23]} + 49'(increment);
            else scaled = integer_product <<< 9;
        end else case (control[10:9])
            2'b01: scaled = integer_product <<< 1;
            2'b11: scaled = integer_product >>> 1;
            default: scaled = integer_product;
        endcase
    end
    wire signed [48:0] accumulator = {!unsigned_mode && acc[47], acc};
    wire signed [48:0] total = subtract ? accumulator - scaled : accumulator + scaled;
    wire overflow = product_overflow || (unsigned_mode ? total[48] : total[48] != total[47]);
    wire negative_limit = product_overflow ? (subtract ^ (!unsigned_mode && product[63])) :
                          (unsigned_mode ? subtract : total[48]);
    // MCF548xRM 4.2.1: integer saturation stores a 32-bit limit.
    // Zero-extend the unsigned maximum before deriving N and EV.
    wire [47:0] limit = unsigned_mode ? (negative_limit ? 48'd0 : 48'h0000ffffffff) :
                        fractional ? (negative_limit ? 48'hff8000000000 : 48'h007fffffff00) :
                                     (negative_limit ? 48'hffff80000000 : 48'h00007fffffff);
    wire [47:0] sum = saturate && pav[dest] ? acc : saturate && overflow ? limit : total[47:0];
    wire [47:0] value = command == COPY_ACC ? copy_value : sum;
    wire new_pav = command == COPY_ACC ? pav[source] : pav[dest] || overflow;
    wire ev = extension_overflow(value, fractional, unsigned_mode);

    wire round16 = acc[23] && (acc[24] || |acc[22:0]);
    wire round32 = rounding && acc[7] && (acc[8] || |acc[6:0]);
    wire [48:0] rounded = {acc[47], acc} + (narrow ? {24'd0, round16, 24'd0} : {40'd0, round32, 8'd0});
    wire clip = fractional ? rounded[48:40] != {9{rounded[39]}} : extension_overflow(acc, 0, unsigned_mode);
    wire [31:0] clipped = unsigned_mode ? 32'hffffffff :
                          narrow ? (acc[47] ? 32'h8000 : 32'h7fff) :
                                   (acc[47] ? 32'h80000000 : 32'h7fffffff);
    wire [31:0] readback = saturate && clip ? clipped : narrow ? {16'd0, rounded[39:24]} :
                           fractional ? rounded[39:8] : acc[31:0];

    logic [191:0] next_bank;
    logic [3:0] next_pav, writes, reads;
    logic [3:0] busy1, busy2, busy3;
    logic extra_done;
    wire read_acc = command == FROM_ACC || command == CLEAR_ACC;
    wire waiting = |(reads & (busy1 | busy2 | busy3));
    // The modeled accumulator pipeline adds latency. The datapath already
    // forwards the committing state through current and stalls with WB.
    assign hold = CYCLE_ACCURATE && valid &&
                  (waiting || (read_acc && !extra_done && (saturate || narrow || rounding)));
    always @* begin
        updated = current;
        next_bank = bank;
        next_pav = pav;
        result = load_data;
        writes = 0;
        reads = 0;
        case (command)
            MAC, COPY_ACC: begin
                writes = selected;
                next_bank[48*dest +: 48] = fractional ? {value[47:40], value[7:0], value[39:8]} : value;
                next_pav[dest] = new_pav;
                updated.status[3:0] = {value[47], value == 0, new_pav, ev};
            end
            TO_ACC: begin
                writes = selected;
                next_bank[48*dest +: 48] = {{8{!unsigned_mode && rx[31]}}, {8{!fractional && !unsigned_mode && rx[31]}}, rx};
                next_pav[dest] = 0;
                updated.status[3:0] = {!unsigned_mode && rx[31], rx == 0, 2'd0};
            end
            TO_STATUS: begin
                next_pav = rx[11:8];
                updated.status[7:0] = rx[7:0];
            end
            TO_MASK: updated.mask = rx[15:0];
            FROM_ACC, CLEAR_ACC: begin
                reads = selected;
                result = readback;
                if (command == CLEAR_ACC) begin
                    next_bank[48*dest +: 48] = 0;
                    next_pav[dest] = 0;
                end
            end
            FROM_STATUS, TO_CCR: begin
                reads = 4'hf;
                result = {20'd0, current.status};
            end
            FROM_MASK: result = {16'hffff, current.mask};
            TO_EXT: begin
                writes = pair_mask;
                next_bank[96*dest[1]+32 +: 16] = rx[15:0];
                next_bank[96*dest[1]+80 +: 16] = rx[31:16];
            end
            FROM_EXT: begin
                reads = pair_mask;
                result = {bank[96*dest[1]+80 +: 16], bank[96*dest[1]+32 +: 16]};
            end
            default: ;
        endcase
        updated.acc = next_bank;
        updated.status[11:8] = next_pav;
    end

    always_ff @(posedge clk) begin
        if (!nreset) begin
            saved <= {192'd0, 12'd0, 16'hffff};
            pending <= '0;
            busy1 <= 0;
            busy2 <= 0;
            busy3 <= 0;
            extra_done <= 0;
        end else begin
            if (commit) saved <= pending;
            if (advance && valid && !kill) pending <= updated;
            busy1 <= advance && valid && !kill ? writes : 0;
            busy2 <= busy1;
            busy3 <= busy2;
            if (kill || advance || !valid) extra_done <= 0;
            else if (!waiting) extra_done <= 1;
        end
    end
endmodule
