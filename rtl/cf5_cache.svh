// Private ColdFrostV5e cache hierarchy. Include once after ap68060_pkg.
// cf5_fetch, cf5_dmu and cf5_snoop derive from the respective ColdFrost
// AP68060 stages and share the 32-byte geometry throughout.
//
// Unified, direct-mapped write-through L2. The shared external BIU speaks
// four-beat wrapping bursts. A native 256-bit cache line uses two bursts,
// critical half first. Never install a partial, inhibited or cancelled fill.
// Single transfers (including IACK and MMIO) bypass both lookup and fill.
module cf5_l2
    import ap68060_pkg::*;
#(parameter int INDEX_BITS = 11) (
    input logic clk, nreset, enable, invalidate, snooping, drop,
    input logic [1:0] req,
    input busreq_t breq [2],
    input logic [255:0] wdata [2],
    output logic [1:0] gnt, done, err,
    output logic rvalid, rclient, rtci,
    output logic [31:0] rdata,
    output logic [2:0] rbeat,
    output logic [1:0] mem_req,
    output busreq_t mem_breq [2],
    output logic [127:0] mem_wdata [2],
    input logic [1:0] mem_gnt, mem_done, mem_err,
    input logic mem_idle, mem_rvalid, mem_rclient, mem_rtci,
    input logic [31:0] mem_rdata,
    input logic [1:0] mem_rbeat
);
    localparam int LINES = 1 << INDEX_BITS;
    localparam int TAG = 27 - INDEX_BITS;
    typedef enum logic [2:0] {IDLE, LOOKUP, SERVE, REQUEST, TRANSFER} state_t;
    state_t state;
    logic [LINES-1:0] valid;
    logic [255:0] data_ram [0:LINES-1];
    logic [TAG-1:0] tag_ram [0:LINES-1];
    logic [255:0] line, hit_data;
    logic [TAG-1:0] hit_tag;
    logic owner, half, last_half, poisoned, line_valid;
    logic [2:0] beat;
    busreq_t saved;
    wire busreq_t d = breq[0];
    wire busreq_t i = breq[1];
    wire pick = !req[0];
    wire busreq_t incoming = pick ? i : d;
    wire [INDEX_BITS-1:0] incoming_set = incoming.addr[INDEX_BITS+4:5];
    wire [INDEX_BITS-1:0] index = saved.addr[INDEX_BITS+4:5];
    wire [TAG-1:0] tag = saved.addr[31:INDEX_BITS+5];
    wire [1:0] client = owner ? 2'b10 : 2'b01;
    wire [1:0] native = {i.siz == SIZ_LINE && i.tt == TT_NORMAL,
                         d.siz == SIZ_LINE && d.tt == TT_NORMAL};
    wire busy_mem = !mem_idle || |mem_gnt || |mem_done || |mem_err;
    wire start = state == IDLE && |req && native[pick] && !busy_mem && !snooping;
    wire hit = state == LOOKUP && saved.rd && line_valid && hit_tag == tag &&
               enable && !poisoned && !invalidate && !snooping;
    wire [2:0] pos = {half,mem_rbeat};
    wire cancel = drop && !owner;
    wire finish = mem_done[owner] && (last_half || cancel);
    wire can_install = enable && !poisoned && !invalidate && !snooping &&
                       !cancel && !(mem_rvalid && mem_rtci);
    logic [255:0] completed;
    busreq_t part;

    always @* begin
        completed = line;
        if (mem_rvalid && saved.rd) completed[255 - 32*pos -: 32] = mem_rdata;
        part = saved;
        part.addr[4] = half;
        if (last_half) part.addr[3:2] = 0;
        mem_req = 0;
        mem_breq[0] = d;
        mem_breq[1] = i;
        mem_wdata[0] = wdata[0][127:0];
        mem_wdata[1] = wdata[1][127:0];
        gnt = 0;
        done = 0;
        err = 0;
        rvalid = 0;
        rclient = owner;
        rdata = mem_rdata;
        rbeat = pos;
        rtci = 0;
        if (state == IDLE) begin
            // Preserve the BIU's original arbitration and response timing
            // for uncached transfers. A pending D fill has priority.
            mem_req = (req[0] && native[0]) || start ? 0 : req & ~native;
            gnt = start ? (pick ? 2'b10 : 2'b01) : mem_gnt;
            done = mem_done;
            err = mem_err;
            rvalid = mem_rvalid;
            rclient = mem_rclient;
            rbeat = {1'b0,mem_rbeat};
            rtci = mem_rtci;
        end else if (state == SERVE) begin
            rvalid = 1;
            rbeat = saved.addr[4:2] + beat;
            rdata = hit_data[255 - 32*rbeat -: 32];
            if (beat == 7) done = client;
        end else if (state == REQUEST || state == TRANSFER) begin
            mem_breq[owner] = part;
            mem_wdata[owner] = half ? line[127:0] : line[255:128];
            if (state == REQUEST && !mem_gnt[owner] && !cancel) mem_req = client;
            rvalid = mem_rvalid && mem_rclient == owner;
            rtci = mem_rtci;
            if (finish || (state == REQUEST && cancel && !mem_gnt[owner])) done = client;
            err = mem_err;
        end
    end

    always_ff @(posedge clk) begin
        if (!nreset) begin
            state <= IDLE;
            valid <= '0;
            poisoned <= 0;
            owner <= 0;
            saved <= '0;
            half <= 0;
            last_half <= 0;
            beat <= 0;
        end else begin
            case (state)
                IDLE: begin
                    // A scalar store may alias either cache. Invalidate
                    // before publishing it, including failed store attempts.
                    if (req[0] && !d.rd && d.tt != TT_ACK)
                        valid[d.addr[INDEX_BITS+4:5]] <= 0;
                    if (start) begin
                        saved <= incoming;
                        owner <= pick;
                        half <= incoming.addr[4];
                        last_half <= 0;
                        beat <= 0;
                        line <= wdata[pick];
                        line_valid <= valid[incoming_set];
                        hit_tag <= tag_ram[incoming_set];
                        hit_data <= data_ram[incoming_set];
                        poisoned <= incoming.ci || incoming.lock || !enable;
                        state <= LOOKUP;
                    end
                end
                LOOKUP: state <= hit ? SERVE : REQUEST;
                SERVE: begin
                    beat <= beat + 1'b1;
                    if (beat == 7) state <= IDLE;
                end
                REQUEST, TRANSFER: begin
                    if (mem_gnt[owner]) state <= TRANSFER;
                    if (mem_rvalid) begin
                        line <= completed;
                        if (mem_rtci) poisoned <= 1;
                    end
                    if (mem_err[owner] || (state == REQUEST && cancel && !mem_gnt[owner]))
                        state <= IDLE;
                    else if (finish) begin
                        if (can_install) begin
                            valid[index] <= 1;
                            data_ram[index] <= completed;
                            tag_ram[index] <= tag;
                        end
                        state <= IDLE;
                    end else if (mem_done[owner]) begin
                        half <= !half;
                        last_half <= 1;
                        state <= REQUEST;
                    end
                end
                default: state <= IDLE;
            endcase
            // Conservatively discard all clean secondary lines on a
            // snoop or configuration change, even during a refill.
            if (invalidate || snooping || !enable) begin
                valid <= '0;
                poisoned <= 1;
            end
        end
    end
endmodule

//--------------------------------------------------------------------------//
// ColdFrostV5e - cf5_fetch                                                //
//                                                                          //
// ap68060_fetch.sv - instruction fetch: I-ATC, instruction cache and the   //
// instruction queue                                                        //
//                                                                          //
// ColdFire instruction cache: four ways, 2**IS sets of 32-byte lines.     //
// The tag retains PA12 for page invalidation at both cache sizes.          //
// a valid bit per line, replacement by the first invalid way, else a      //
// 2-bit counter (CACR.FIC, the 1/2-cache mode: ways 0 and 1).  Lines are   //
// filled by two bursts (critical word first, TBI handled by the BIU,     //
// TCI, or CACR.NAI: the line is not allocated).  Cache-inhibited pages    //
// and CACR.EIC = 0 fetch long words.                                       //
//                                                                          //
// I-ATC (MC68060UM 4.3): 64 entries like the D-ATC, translating          //
// supervisor and user program space; ITT0/ITT1 transparent translation,  //
// the TCR's DCI/DUI without paging.  An ATC miss asks the DMU's engine   //
// for a table walk; the walk installs the entry here (iatc_wr), and its   //
// result -- the entry, or the failure: no entry is made for one -- is     //
// kept for the page (wf_*) until the next redirect, so the fetch that     //
// looks again uses it (also in the no-allocate mode, TCR NAI).           //
//                                                                          //
// Pipeline, one aligned long word (two words) per cycle -- D1 decodes at  //
// most two instructions a cycle, and the queue absorbs long ones:         //
//   F0  fpc: I-ATC and ITT lookup, cache tag and data RAM read            //
//   F1  translation, tag compare; a hit is the long word's words from    //
//       the fetch address on.  Anything else rolls fpc back and runs in   //
//       miss engine (walk, line fill, cache-inhibited stream, fault)      //
//   F2  predecode                                                          //
//   F3  append to the queue                                                //
//                                                                          //
// The queue holds QN words: slot 0 is always the next word D1 decodes.    //
// A redirect (D1 branch or WB) empties the queue and the pipeline.  A     //
// faulted fetch marks its words; D1 raises the fault only if it uses them //
// (8.2.1).  Only the first fetch of a redirected stream is a demand       //
// fetch; a fault on the lookahead after it is speculative, and the back   //
// end refetches it on demand before it becomes an access error.           //
//                                                                          //
// Branch target buffer: 256 entries (BTB_AW) looked up with the F0       //
// address; a hit (the long word holds the last word of a branch D1        //
// predicted taken) ends the chunk at that word, flags it, and sends F0 to //
// the target in F1 (one bubble): the entry's, or for a return the top of //
// the fetch's return stack (pushed by the calls it takes, resynchronized //
// from D1's on every redirect).  The flagged word's target travels in a  //
// FIFO; D1 checks every flagged word against its own decode.              //
//                                                                          //
// CINV/CPUSH of the instruction cache arrive from the DMU (ic_inv): all   //
// in one cycle, a line in two, a page by a scan of the 64 sets.  Bus     //
// snooping (sn_inv) invalidates a line the same way (MC68040UM table   //
// 4-3, V5/V6).                                                            //
//--------------------------------------------------------------------------//

module cf5_fetch
	import ap68060_pkg::*;
#(parameter bit ZEBRA = 1, parameter int IS = 8, parameter int BTB_AW = 8, parameter bit DIRECT_TARGET = 1, localparam int BTB_TW = 30 - BTB_AW)
(
	input  logic        clk,
	input  logic        nreset,

	input  logic        redir_v,      // highest priority
	input  logic [31:0] redir_pc,
	input  logic        d_redir_v,    // decoder (predicted branch)
	input  logic [31:0] d_redir_pc,
	input  logic        stop,         // do not start new fetches

	input  logic        smode,        // S bit: program space and TM 6/2
	input  logic [31:0] cacr,
	input  logic [31:0] tc,
	input  logic [31:0] itt0,
	input  logic [31:0] itt1,
	input  logic        cdis,         // CDIS: the cache is disabled (contents kept)
	input  logic        mdis,         // MDIS: no page translation
	output logic [31:0] fetch_va,
	output logic        fetch_valid, fetch_super,
	input  logic [31:0] fetch_pa,
	input  logic        fetch_fault, fetch_miss, translate,

	// decoder side
	output logic [15:0] win [8],
	output logic  [7:0] win_flt,      // the word came from a faulted fetch
	output logic  [7:0] win_fdem,     // ... the first of a redirected stream
	output logic  [7:0] win_fatc,     // ... an ATC (MMU) fault, else bus error
	output logic  [7:0] win_bt,       // ... ends a branch the BTB took
	output logic [31:0] bt_tgt,       // the target of the first such word
	output pd_t         pd0,          // predecode of win[0]
	output pd_t         pd0_n,        // ... as it will be next cycle
	output logic        target_bypass,
	output logic  [3:0] qcnt,         // words available in win (0..8)
	output logic [31:0] qpc,
	input  logic  [2:0] consume,
	output logic        q_odd,        // the stream starts at an odd address
	input  logic        bc_clr,       // CACR.CABC/CUBC: clear the branch cache
	input  logic        btb_we,       // D1 writes a BTB entry
	input  logic [BTB_AW-1:0] btb_wi,
	input  logic        btb_wv,       // valid (0 drops the entry)
	input  logic [BTB_TW-1:0] btb_wtag,
	input  logic        btb_wslot,    // the branch ends at word 1 of the long word
	input  logic  [1:0] btb_wkind,    // 0 branch, 1 call, 2 return (target from the stack)
	input  logic [30:0] btb_wtgt,     // target[31:1]
	input  logic [30:0] d_ras,        // D1's return stack, its top entry: the
	input  logic  [2:0] d_ras_tp,     // ... fetch's pointer and top entry are
	input  logic  [3:0] d_ras_n,      // ... resynchronized on every redirect

	// DMU: table walks for the I-ATC, I-ATC maintenance, cache invalidation
	output logic        iw_req,
	output logic [31:0] iw_va,
	output logic        iw_fc2,
	input  logic        iw_done,
	input  atce_t       iw_ent,       // the walk's entry (r clear: it failed)
	input  logic [31:0] iw_cause,     // ... and the failure's FSLW cause
	output logic [31:0] if_cause,     // FSLW cause of the last faulted fetch (its translation
	                                  // fault; a bus error: TTR when an ITT maps it)
	input  logic        iatc_wr,
	input  logic [31:0] iatc_wla,
	input  logic        iatc_wfc2,
	input  atce_t       iatc_went,
	input  logic        iatc_flush_all,
	input  logic        iatc_flush_page,
	input  logic        iatc_flush_ng,
	input  logic [31:0] iatc_flush_la,
	input  logic        iatc_flush_fc2,
	input  logic        ic_inv,
	input  logic  [1:0] ic_inv_scope,  // 1 line, 2 page, 3 all
	input  logic [31:0] ic_inv_pa,
	output logic        ic_inv_done,
	input  logic        sn_inv,        // snooper: invalidate the line at sn_inv_pa
	input  logic [31:0] sn_inv_pa,
	input  logic        sn_inv_all,    // ... or every line
	output logic        sn_inv_done,
	output logic        sn_ihit,       // ... and removed a valid line (or the line buffer)

	// BIU client
	output logic        b_req,
	output busreq_t     b_breq,
	input  logic        b_gnt,
	input  logic        b_done,
	input  logic        b_err,
	input  logic        b_rvalid,
	input  logic [31:0] b_rdata,
	input  logic  [2:0] b_rbeat,
	input  logic        b_rtci
);

localparam int QN = 12;

wire tc_e  = tc[15] && !mdis;
wire tc_p  = tc[14];
wire ic_en = cacr[15] && !cdis;


//--------------------------------------------------------------------------
// queue
//--------------------------------------------------------------------------
logic [15:0]   qw [QN];
// the words' predecode: D1 reads only the head's, so it is a ring (no
// shift) with the head in a register (qp0) -- loaded as D1 consumes from
// the ring, or from F3 when the queue empties into it
// (two LUT RAM banks by slot parity: F3's two words land in consecutive
// slots, one per bank, so each bank has one write a cycle)
(* ramstyle = "MLAB, no_rw_check" *) logic [$bits(pd_t)-1:0] qpr_e [8];
(* ramstyle = "MLAB, no_rw_check" *) logic [$bits(pd_t)-1:0] qpr_o [8];
logic  [3:0]   qh;             // the ring's head
pd_t           qp0;
// synthesis translate_off
pd_t           qps [QN];       // (simulation: the shifting model, checked)
// synthesis translate_on
logic [QN-1:0] qf, qd, qa;     // faulted, demand fetch, ATC fault
logic [QN-1:0] qb;             // ends a branch the BTB took
logic [30:0]   tq [4];         // their targets, in queue order
logic  [2:0]   tq_n;
logic  [4:0]   cnt;
logic [31:0]   qpc_r;
logic          odd;

// A redirect empties the queue. On a cache hit, D1 can use any words
// remaining in the target line. A split instruction still goes through
// the ordinary fetch path. Only words consumed by D1 bypass the queue.
logic target_lookup;
logic [255:0] hit_line;
logic [127:0] target_line;
logic [15:0] target_word;
pd_t target_pd;
ap68060_predec target_decoder (.op(target_word), .pd(target_pd));
wire [2:0] queue_pop = target_bypass ? 3'd0 : consume;
assign qcnt  = target_bypass ? 4'd8 - {1'b0,qpc_r[3:1]} : (cnt > 5'd8) ? 4'd8 : cnt[3:0];
assign qpc   = qpc_r;
assign q_odd = odd;
assign pd0   = target_bypass ? target_pd : qp0;
// the head's predecode as it will be next cycle (qp0's load): D1's
// attribute ROM reads it a cycle ahead
wire [3:0] qh_n = qwrap(5'(qh) + {2'b00, queue_pop});        // the head next cycle
pd_t       qpr_rd;
assign qpr_rd = qh_n[0] ? qpr_o[qh_n[3:1]] : qpr_e[qh_n[3:1]];
assign pd0_n = (cnt == {2'b00, queue_pop}) ? f3_p[0] : qpr_rd;
function automatic logic [3:0] qwrap(input logic [4:0] x);   // x mod QN, x < 2*QN
	qwrap = (x >= 5'(QN)) ? 4'(x - 5'(QN)) : x[3:0];
endfunction

always_comb begin
	for (int i = 0; i < 8; i++) begin
		win[i]      = qw[i];
		win_flt[i]  = qf[i];
		win_fdem[i] = qd[i];
		win_fatc[i] = qa[i];
		win_bt[i]   = qb[i];
		if (target_bypass) begin
			win[i] = target_line[127-16*i -: 16];
			win_flt[i] = 0; win_fdem[i] = 1; win_fatc[i] = 0; win_bt[i] = 0;
		end
	end
end
assign bt_tgt = {tq[0], 1'b0};

// F2: the words of a chunk, predecoded into F3; F3: appended this cycle
logic  [1:0]  f2_n;
logic [15:0]  f2_w [2];
logic         f2_f, f2_d, f2_a;
pd_t          f2_p [2];
logic  [1:0]  f2_b;            // the word ends a BTB-taken branch
logic [30:0]  f2_t;
logic  [1:0]  f3_n;
logic [15:0]  f3_w [2];
pd_t          f3_p [2];
logic         f3_f, f3_d, f3_a;
logic  [1:0]  f3_b;
logic [30:0]  f3_t;
genvar gp;
generate
	for (gp = 0; gp < 2; gp++) begin : g_pd
		ap68060_predec pd (.op(f2_w[gp]), .pd(f2_p[gp]));
	end
endgenerate

//--------------------------------------------------------------------------
// I-ATC
//--------------------------------------------------------------------------
logic [31:0] fpc;              // F0 fetch address (A0 clear)

// Two-way branch target buffer. One tag includes both the high PC bits
// and the halfword slot, so adjacent branches can occupy the same set.
localparam int SETS = 1 << (BTB_AW-1);
localparam int KEY = BTB_TW+2;
logic [31:0] f1_pc, lookup_pc;
logic [KEY-1:0] keys0 [0:SETS-1], keys1 [0:SETS-1];
logic [32:0] targets0 [0:SETS-1], targets1 [0:SETS-1];
logic [SETS-1:0] v0, v1, victim;
logic [KEY-1:0] key0, key1;
logic [32:0] target0, target1;
logic live0, live1;
wire bc_go = bc_clr || (ic_inv && !inv_busy && !inv_hold && st != S_FILL && !c_we);
wire [BTB_AW-2:0] rset = lookup_pc[BTB_AW:2], wset = btb_wi[BTB_AW-2:0];
wire [KEY-1:0] wkey = {btb_wtag, btb_wi[BTB_AW-1], btb_wslot};
wire match0 = v0[wset] && keys0[wset] == wkey;
wire match1 = v1[wset] && keys1[wset] == wkey;
wire write1 = match1 || (!match0 && v0[wset] && (!v1[wset] || victim[wset]));
always_ff @(posedge clk) begin
	key0 <= keys0[rset]; key1 <= keys1[rset];
	target0 <= targets0[rset]; target1 <= targets1[rset];
	live0 <= v0[rset] && !(btb_we && wset == rset);
	live1 <= v1[rset] && !(btb_we && wset == rset);
	if (!nreset || bc_go) begin
		v0 <= '0; v1 <= '0; victim <= '0;
		live0 <= 0; live1 <= 0;
	end else if (btb_we) begin
		if (!btb_wv) begin
			if (match0) v0[wset] <= 0;
			if (match1) v1[wset] <= 0;
		end else begin
			victim[wset] <= !write1;
			if (write1) begin
				keys1[wset] <= wkey;
				targets1[wset] <= {btb_wkind,btb_wtgt};
				v1[wset] <= 1;
			end else begin
				keys0[wset] <= wkey;
				targets0[wset] <= {btb_wkind,btb_wtgt};
				v0[wset] <= 1;
			end
		end
	end
end
wire btb_hit0 = live0 && key0[KEY-1:1] == f1_pc[31:BTB_AW+1] && (!f1_pc[1] || key0[0]);
wire btb_hit1 = live1 && key1[KEY-1:1] == f1_pc[31:BTB_AW+1] && (!f1_pc[1] || key1[0]);
wire btb_hit = cacr[23] && (btb_hit0 || btb_hit1);
wire choose0 = btb_hit0 && (!btb_hit1 || !key0[0]);
wire btb_qslot = choose0 ? key0[0] : key1[0];
wire [32:0] btb_q = choose0 ? target0 : target1;

// the fetch's return stack: pushed by calls the BTB takes, popped by the
// returns it takes (their target), resynchronized from D1's on redirects
// (a LUT RAM: one write a cycle -- a call's push, or the top entry on a
// redirect -- and the top read; the entries below the top are the fetch's
// own: only predictions, EX checks every return)
(* ramstyle = "MLAB, no_rw_check" *) logic [30:0] fras [4];
logic  [1:0] fras_tp;
logic  [3:0] fras_n;
logic        atc_hit;
atce_t       atc_e;
ap68060_atc #(.SAME_SEARCH(0)) iatc (
	.clk(clk), .nreset(nreset), .p8k(tc_p), .half(tc[10]),
	.la(iatc_flush_page ? iatc_flush_la : lookup_pc),
	.fc2(iatc_flush_page ? iatc_flush_fc2 : smode),
	.hit(atc_hit), .ent(atc_e), .hv(), .wpa(),
	.la_d(32'd0), .fc2_d(1'b0), .set_d(4'd0), .hv_d(), .wpa_d(),
	.wr(iatc_wr), .wla(iatc_wla), .wfc2(iatc_wfc2), .went(iatc_went),
	.wsame(1'b0), .wsame_hv(4'd0),
	.flush_all(iatc_flush_all), .flush_page(iatc_flush_page),
	.flush_nonglobal(iatc_flush_ng)
);

//--------------------------------------------------------------------------
// cache arrays: tags and data in block RAM (read address registered in
// F0), valid bits in flip-flops
//--------------------------------------------------------------------------
// line valid, per set and way: a word of the four ways per set in LUT
// RAMs written at the edge and read without a clock -- one copy at F1's
// set, one at the fill's set or the invalidation's (they never run at
// once).  The second is read at the set every write goes to, so it forms
// the word written (the ways not written keep their bits).  Clearing every
// line (CINVA, a snooped clear, reset) runs the invalidation over the sets
(* ramstyle = "MLAB, no_rw_check" *) logic [3:0] ivf [1<<IS];
(* ramstyle = "MLAB, no_rw_check" *) logic [3:0] ivo [1<<IS];
wire   [3:0]   ivf_q, ivo_q;
logic  [IS-1:0]   ivo_ra;
logic          inv_rst;         // the invalidation is reset's clear
// synthesis translate_off
logic  [3:0]   iv [1<<IS];         // (simulation: the flip-flop model, checked)
// synthesis translate_off
initial for (int i = 0; i < (1<<IS); i++) iv[i] = 4'd0;
// synthesis translate_on
// synthesis translate_on
logic  [1:0]   rr;
logic  [IS-1:0]   c_raddr;
logic          c_we;
logic  [IS-1:0]   c_waddr;
logic  [1:0]   c_wway;
logic [19:0]   c_wtag;
logic          cw_q;              // ... a clock later: the tag read in that clock is stale
logic  [IS-1:0]   cw_set_q;
logic  [1:0]   cw_way_q;
always_ff @(posedge clk) begin
	cw_q     <= c_we;
	cw_set_q <= c_waddr;
	cw_way_q <= c_wway;
end
logic [255:0]  cd [4];
logic [23:0]   ct [4];

logic [255:0] m_line;            // the line being filled (and the line buffer)
logic  [7:0] m_got;              // ... the long words of it that arrived
genvar gw;
generate
	for (gw = 0; gw < 4; gw++) begin : g_way
		ap68060_sdp_be #(.AW(IS), .NB(32), .OREG(0)) dram (
			.clk(clk), .we(c_we && c_wway == 2'(gw)), .waddr(c_waddr),
			.wbe(32'hFFFFFFFF), .wdata(m_line), .raddr(c_raddr), .oce(1'b1), .q(cd[gw])
		);
		ap68060_sdp_be #(.AW(IS), .NB(3), .OREG(0)) tram (
			.clk(clk), .we(c_we && c_wway == 2'(gw)), .waddr(c_waddr),
			.wbe(3'b111), .wdata({4'b0000, c_wtag}), .raddr(c_raddr), .oce(1'b1), .q(ct[gw])
		);
	end
endgenerate

//--------------------------------------------------------------------------
// state
//--------------------------------------------------------------------------
typedef enum logic [2:0] {
	S_RUN,     // pipelined fetch
	S_WALK,    // waiting for the DMU's table walk
	S_FILL,    // line fill burst
	S_CI,      // cache-inhibited long word stream
	S_HALT     // a fault was queued: wait for a redirect
} st_t;
st_t st;

logic        fnew;             // the next F0 starts a redirected stream

// F1
logic        f1_v;
logic        f1_btok;           // F0 had room for a taken branch's target
wire         f1_bt    = f1_btok && btb_hit;   // the BTB hit (in F1)
wire         f1_bslot = btb_qslot;            // ... where the branch ends
wire   [1:0] f1_bkind = btb_q[32:31];
wire  [30:0] f1_btgt  = btb_q[30:0];
wire direct_target = DIRECT_TARGET && f1_v && f1_bt && f1_bkind == 2'd0;
assign lookup_pc = redir_v ? redir_pc : direct_target ? {f1_btgt, 1'b0} : fpc;
logic        f1_s, f1_dem;
assign fetch_va = f1_pc;
assign fetch_super = f1_s;
logic        f1_hit;
atce_t       f1_e;
logic        f1_wff;            // the page's last walk failed

// the last walk's result for its page (cleared by a redirect or a flush)
logic        wf_v, wf_ok, wf_fc2;
logic [31:0] wf_la;
atce_t       wf_e;

// line buffer: the last line filled (it also serves TCI lines)
logic        m_tci;            // the fill in progress was answered with TCI
logic        lb_v;             // m_line holds the line at lb_pa (the last fill):
logic [26:0] lb_pa;            // it is also the cache's write data

// miss engine
logic        b_req_r;          // request pending (not granted yet)
logic        busy;             // a bus transaction is latched
logic        stale;            // ... for a stream that was redirected away
logic [31:0] m_la;             // the fetch address
logic [31:0] m_pa;
logic  [1:0] m_upa;
logic        m_s, m_dem, m_ci, m_alloc;
logic        m_tt;             // the fetch is mapped by ITT0/ITT1 (its bus error's FSLW.TTR)
logic  [1:0] m_way;

// invalidation
logic        inv_busy, inv_hold, inv_ph;
logic  [IS:0] inv_i;
logic        inv_sn;           // the running invalidation is the snooper's
logic        inv_lbh;          // ... and the line buffer held its line
logic  [1:0] inv_scope;
logic [31:0] inv_pa;

wire        redir_any = redir_v || d_redir_v;
wire [31:0] redir_npc = redir_v ? redir_pc : d_redir_pc;

//--------------------------------------------------------------------------
// F1 evaluation
//--------------------------------------------------------------------------
logic        x_ok, x_flt, x_walk, x_cach, x_hit, x_lb;
logic [31:0] x_pa;
logic  [1:0] x_cm, x_upa, x_way;
logic [31:0] x_chunk;
logic  [3:0] x_mj;
// the ITT matches are formed in F0 (the TTRs change only by MOVEC, which
// serializes and refetches), so F1 starts from them
logic        f1_tt0, f1_tt1;
// ... and whether translation is on (TCR.E, MDIS), taken with them: F1's
// translation and its tag compare select both start from flip-flops
logic        f1_tce;
always_comb begin
	logic tt0, tt1, use_t;
	logic [19:0] tg;
	x_ok = 1'b0; x_flt = 1'b0; x_walk = 1'b0;
	x_pa = f1_pc; x_cm = 2'b00; x_upa = 2'b00;
	tt0 = f1_tt0;
	tt1 = f1_tt1;
	if (translate && !(tt0 || tt1)) begin
		x_pa = fetch_pa;
		x_flt = fetch_fault;
		x_ok = !fetch_fault;
		x_cm = 2'b10;
	end else if (tt0 || tt1) begin
		x_flt = !f1_s && (tt0 ? itt0[3] : itt1[3]);
		x_ok  = !x_flt;
		x_cm  = tt0 ? itt0[6:5] : itt1[6:5];
		// ACR bits 9:8 are reserved.
	end
	else if (!f1_tce) begin
		// the default translation: the TCR's DCI and DUI (MC68060UM 4.1.2)
		x_ok  = 1'b1;
		x_cm  = tc[4:3];
		x_upa = tc[2:1];
	end
	else if (f1_hit) begin
		x_pa  = {f1_e.pa[19:1], tc_p ? f1_pc[12] : f1_e.pa[0], f1_pc[11:0]};
		x_cm  = f1_e.cm;
		x_upa = f1_e.upa;
		x_ok  = 1'b1;
	end
	else if (f1_wff) x_flt = 1'b1;   // the page's search failed
	else x_walk = 1'b1;
	x_cach = x_ok && ic_en && !x_cm[1];
	// the tags compare with both candidate addresses, the logical one (a
	// TTR or no translation) and the ATC's, and the translation selects
	// the outcome: it stays off the front of the compare (the ATC's
	// address matters only with a hit, x_cach is clear without one)
	use_t  = !(tt0 || tt1) && f1_tce;
	tg     = {f1_e.pa[19:1], tc_p ? f1_pc[12] : f1_e.pa[0]};
	x_hit  = 1'b0;
	x_way  = 2'd0;
	// (a way whose tag the fill wrote in the clock F0 read this set: the
	// tag RAM gave the old tag while the valid bit is already the new one
	// -- an old tag of zero matches any address below $1000 --; that way is
	// no hit here: the line just filled is the line buffer's, x_lb)
	for (int i = 3; i >= 0; i--) begin
		x_mj[i] = ivf_q[i] && !(cw_q && cw_set_q == f1_pc[IS+4:5] && cw_way_q == 2'(i)) &&
		          (use_t ? (ct[i][19:0] == tg) : (ct[i][19:0] == f1_pc[31:12]));
		if (x_mj[i]) begin x_hit = 1'b1; x_way = 2'(i); end
	end
	x_hit  = x_hit && x_cach;
	x_lb   = x_cach && lb_v && (use_t ? (lb_pa == {tg, f1_pc[11:5]}) : (lb_pa == f1_pc[31:5]));
	// (the chunk by the one-hot match, AND-OR: no encoded way on the path;
	// at most one way holds a line)
	hit_line = '0;
	for (int i = 0; i < 4; i++) if (x_mj[i]) hit_line = hit_line | cd[i];
	if (x_lb) hit_line = m_line;
	x_chunk = hit_line[255 - 32 * f1_pc[4:2] -: 32];
end
wire f1_go      = f1_v && !redir_any;
assign fetch_valid = f1_go;
wire f1_deliver = f1_go && (x_hit || x_lb);
assign target_bypass = target_lookup && f1_deliver && !stop;
// Keep the existing eight-word redirect window inside a half-line.
assign target_line = (f1_pc[4] ? hit_line[127:0] : hit_line[255:128]) << {f1_pc[3:1],4'd0};
assign target_word = target_line[127:112];
wire start_target = redir_v && !redir_pc[0] && ic_en && !stop &&
                    !tc_e && !translate && st == S_RUN && !inv_busy &&
                    !sn_inv && !ic_inv && !iatc_flush_page && !iatc_flush_all;
always_ff @(posedge clk) target_lookup <= nreset && start_target;

//--------------------------------------------------------------------------
// F0 issue: room for this chunk and those in flight
//--------------------------------------------------------------------------
wire [5:0] inflight = (f1_v ? 6'd2 : 6'd0) + {4'd0, f2_n} + {4'd0, f3_n};
// the target FIFO cannot overflow: count the flagged words on their way
wire       bt_room  = ({1'b0, tq_n} + {3'd0, f1_v && f1_bt} + {3'd0, |f2_b} + {3'd0, |f3_b}) < 4'd4;
wire       room     = {1'b0, cnt} + inflight <= 6'(QN - 2);
wire fill_forward = st == S_FILL && busy && b_rvalid && !b_err && !b_rtci &&
                    !m_tci && !stale && !redir_any && !stop && room &&
                    fpc[31:5] == m_la[31:5] && fpc[4:2] == b_rbeat;
// a snooped invalidation goes first (the snooper has priority, 4.5)
wire       f0_go    = (st == S_RUN) && !odd && !stop && !redir_any &&
                      !iatc_flush_page && !inv_busy && !sn_inv && room;

assign c_raddr = inv_busy ? inv_i[IS-1:0] : lookup_pc[IS+4:5];

//--------------------------------------------------------------------------
// BIU request
//--------------------------------------------------------------------------
assign b_req = b_req_r;
always_comb begin
	b_breq = '0;
	b_breq.addr = {m_pa[31:2], 2'b00};
	b_breq.rd   = 1'b1;
	b_breq.tt   = TT_NORMAL;
	b_breq.tm   = m_s ? TM_SCODE : TM_UCODE;
	b_breq.upa  = m_upa;
	if (st == S_FILL) begin
		b_breq.siz = SIZ_LINE;
		b_breq.tln = m_way;
	end
	else begin
		b_breq.siz = SIZ_L;
		b_breq.ci  = m_ci;
	end
end

assign iw_va  = m_la;
assign iw_fc2 = m_s;

// a transaction still outstanding after this cycle
wire out_next = (b_req_r && !b_gnt) || b_gnt || (busy && !(b_done || b_err));

//--------------------------------------------------------------------------
// sequential
//--------------------------------------------------------------------------
always_ff @(posedge clk) begin
	logic        frw;              // the return stack's write (below)
	logic  [1:0] frwa;
	logic [30:0] frwd;
	logic  [IS-1:0] iw_set;           // the valid RAMs' write (below)
	logic  [3:0] iw_m;
	logic        iw_v;
	frw = 1'b0; frwa = '0; frwd = '0;
	iw_set = '0; iw_m = '0; iw_v = 1'b0;
	if (!nreset) begin
		cnt   <= '0;
		qf    <= '0; qd <= '0; qa <= '0;
		qpc_r <= '0;
		odd   <= 1'b0;
		fpc   <= '0;
		fnew  <= 1'b1;
		st    <= S_RUN;
		f1_v  <= 1'b0; f1_pc <= '0; f1_s <= 1'b0; f1_dem <= 1'b0; f1_hit <= 1'b0; f1_e <= '0;
		f1_wff <= 1'b0;
		wf_v  <= 1'b0; wf_ok <= 1'b0; wf_fc2 <= 1'b0; wf_la <= '0; wf_e <= '0;
		if_cause <= '0;
		f1_tt0 <= 1'b0; f1_tt1 <= 1'b0; f1_tce <= 1'b0;
		f1_btok <= 1'b0;
		fras_tp <= '0; fras_n <= '0;
		f2_b  <= '0; f2_t <= '0; f3_b <= '0; f3_t <= '0;
		qb    <= '0; tq_n <= '0;
		for (int i = 0; i < 4; i++) tq[i] <= '0;
		f2_n  <= '0; f2_f <= 1'b0; f2_d <= 1'b0; f2_a <= 1'b0;
		for (int i = 0; i < 2; i++) f2_w[i] <= '0;
		f3_n  <= '0; f3_f <= 1'b0; f3_d <= 1'b0; f3_a <= 1'b0;
		for (int i = 0; i < 2; i++) begin f3_w[i] <= '0; f3_p[i] <= '0; end
		lb_v  <= 1'b0; lb_pa <= '0; m_tci <= 1'b0;
		busy  <= 1'b0; stale <= 1'b0; b_req_r <= 1'b0;
		m_la  <= '0; m_pa <= '0; m_upa <= '0; m_s <= 1'b0; m_dem <= 1'b0; m_ci <= 1'b0; m_tt <= 1'b0;
		m_alloc <= 1'b0; m_way <= '0; m_line <= '0;
		iw_req <= 1'b0;
		c_we  <= 1'b0; c_waddr <= '0; c_wway <= '0; c_wtag <= '0;
		rr    <= '0;
		// (reset leaves the cache alone, 5.3: its valid bits have their
		// power-up values from their initial blocks)
		inv_busy <= 1'b0; inv_hold <= 1'b0; inv_ph <= 1'b0; inv_i <= '0;
		inv_sn <= 1'b0; inv_scope <= 2'd3; inv_pa <= '0; inv_lbh <= 1'b0;
		inv_rst <= 1'b0;
		sn_ihit <= 1'b0;
		ic_inv_done <= 1'b0;
		sn_inv_done <= 1'b0;
		for (int i = 0; i < QN; i++) qw[i] <= '0;
		qh  <= '0;
		qp0 <= '0;
	end
	else begin
		logic [4:0] keep;
		c_we        <= 1'b0;
		ic_inv_done <= 1'b0;
		sn_inv_done <= 1'b0;
		sn_ihit     <= 1'b0;
		inv_hold    <= 1'b0;

		//------------------------------------------------------------------
		// queue: shift out what D1 consumed, append F3; F2 -> F3
		//------------------------------------------------------------------
		keep = cnt - {2'b00, queue_pop};
		for (int i = 0; i < QN; i++) begin
			logic [5:0] src;
			logic [4:0] k;
			src = 6'(i) + {3'b000, queue_pop};
			k   = 5'(i) - keep;
			if (5'(i) < keep) begin
				// synthesis translate_off
				qps[i] <= qps[src[4:0]];
				// synthesis translate_on
				qw[i] <= qw[src[4:0]];
				qf[i] <= qf[src[4:0]];
				qd[i] <= qd[src[4:0]];
				qa[i] <= qa[src[4:0]];
				qb[i] <= qb[src[4:0]];
			end
			else if (k < {3'b000, f3_n}) begin
				// synthesis translate_off
				qps[i] <= f3_p[k[0]];
				// synthesis translate_on
				qw[i] <= f3_w[k[0]];
				qf[i] <= f3_f;
				qd[i] <= f3_d;
				qa[i] <= f3_a;
				qb[i] <= f3_b[k[0]];
			end
		end
		cnt   <= keep + {3'b000, f3_n};
		// the predecode ring: appended at head + count (wherever D1's
		// consume puts the head), the head moved by consume
		begin
			// (one write statement per bank, the word by the slot's parity:
			// two statements read as two write ports and keep it in logic)
			logic [3:0] w0, w1;
			logic       we_e, we_o;
			w0 = qwrap(5'(qh) + cnt);
			w1 = qwrap(5'(qh) + cnt + 5'd1);
			we_e = (f3_n != 2'd0 && !w0[0]) || (f3_n == 2'd2 && !w1[0]);
			we_o = (f3_n != 2'd0 &&  w0[0]) || (f3_n == 2'd2 &&  w1[0]);
			if (we_e) qpr_e[w0[0] ? w1[3:1] : w0[3:1]] <= w0[0] ? f3_p[1] : f3_p[0];
			if (we_o) qpr_o[w0[0] ? w0[3:1] : w1[3:1]] <= w0[0] ? f3_p[0] : f3_p[1];
			qh  <= qh_n;
			qp0 <= pd0_n;
		end
		// D1 consumed the end of a BTB-taken branch: the stream continues
		// at its target (the words after it in the queue came from there)
		begin
			logic        cfl;
			logic  [2:0] cj;
			logic [30:0] tqn [4];
			logic  [2:0] n;
			cfl = 1'b0; cj = 3'd0;
			for (int i = 6; i >= 0; i--)
				if (3'(i) < queue_pop && qb[i]) begin cfl = 1'b1; cj = 3'(i); end
			// (a decode that ran past the flag is refetched at WB: the PC
			// of what follows it does not matter)
			qpc_r <= cfl ? {tq[0], 1'b0} : qpc_r + {28'd0, consume, 1'b0};
			for (int i = 0; i < 4; i++) tqn[i] = tq[i];
			n = tq_n;
			if (cfl && n != 3'd0) begin
				for (int i = 0; i < 3; i++) tqn[i] = tqn[i + 1];
				n = n - 3'd1;
			end
			if (f3_n != 2'd0 && f3_b != 2'b00 && n != 3'd4) begin
				tqn[n[1:0]] = f3_t;
				n = n + 3'd1;
			end
			for (int i = 0; i < 4; i++) tq[i] <= tqn[i];
			tq_n <= n;
		end
		f3_n  <= f2_n;
		f3_f  <= f2_f; f3_d <= f2_d; f3_a <= f2_a;
		f3_b  <= f2_b; f3_t <= f2_t;
		for (int i = 0; i < 2; i++) begin f3_w[i] <= f2_w[i]; f3_p[i] <= f2_p[i]; end
		f2_n  <= '0;
		f2_b  <= '0;

		//------------------------------------------------------------------
		// F0 -> F1
		//------------------------------------------------------------------
		f1_v  <= 1'b0;
		f1_btok <= 1'b0;
		if (f0_go) begin
			f1_v   <= 1'b1;
			f1_btok <= bt_room;
			f1_pc  <= lookup_pc;
			f1_s   <= smode;
			f1_tt0 <= cf_acr_hit(itt0, lookup_pc, smode);
			f1_tt1 <= cf_acr_hit(itt1, lookup_pc, smode);
			f1_tce <= tc_e;
			f1_dem <= fnew;
			begin
				// the ATC, else the page's last walk (formed here, as the
				// ATC's lookup is registered, so F1 starts from flip-flops)
				logic wm;
				wm = wf_v && wf_fc2 == smode && wf_la[31:13] == lookup_pc[31:13] &&
				     (tc_p || wf_la[12] == lookup_pc[12]);
				f1_hit <= atc_hit || (wm && wf_ok);
				f1_e   <= atc_hit ? atc_e : wf_e;
				f1_wff <= !atc_hit && wm && !wf_ok;
			end
			fnew   <= 1'b0;
			fpc    <= {lookup_pc[31:2], 2'b00} + 32'd4;
		end

		//------------------------------------------------------------------
		// F1: a hit goes to F2; anything else to the miss engine, and F0
		// rolls back to the missed address
		//------------------------------------------------------------------
		if (f1_deliver) begin
			f2_n    <= f1_pc[1] ? 2'd1 : 2'd2;
			f2_w[0] <= f1_pc[1] ? x_chunk[15:0] : x_chunk[31:16];
			f2_w[1] <= x_chunk[15:0];
			f2_f <= 1'b0; f2_d <= 1'b0; f2_a <= 1'b0;
			if (target_bypass && consume != 0) begin
				f2_n <= !f1_pc[1] && consume == 1 ? 1 : 0;
				f2_w[0] <= x_chunk[15:0];
				if (consume > (f1_pc[1] ? 1 : 2)) begin
					f1_v <= 0;
					f1_btok <= 0;
					fpc <= f1_pc + {28'd0,consume,1'b0};
				end
			end
			else if (f1_bt && !(f1_bkind == 2'd2 && fras_n == 4'd0)) begin
				logic [30:0] t;
				t = (f1_bkind == 2'd2) ? fras[fras_tp] : f1_btgt;
				f2_n <= (f1_pc[1] || !f1_bslot) ? 2'd1 : 2'd2;
				f2_b <= (f1_pc[1] || !f1_bslot) ? 2'b01 : 2'b10;
				f2_t <= t;
				if (!(direct_target && f0_go)) begin
					f1_v <= 1'b0;
					f1_btok <= 1'b0;
					fpc  <= {t, 1'b0};
				end
				fnew <= 1'b0;
				if (f1_bkind == 2'd1) begin
					frw  = 1'b1;
					frwa = fras_tp + 2'd1;
					frwd = {f1_pc[31:2], f1_bslot} + 31'd1;
					fras_tp <= fras_tp + 2'd1;
					if (fras_n != 4'd4) fras_n <= fras_n + 4'd1;
				end
				else if (f1_bkind == 2'd2) begin
					fras_tp <= fras_tp - 2'd1;
					fras_n  <= fras_n - 4'd1;
				end
			end
		end
		else if (f1_go) begin
			f1_v   <= 1'b0;
			fpc    <= f1_pc;
			fnew   <= f1_dem;
			m_la   <= f1_pc;
			m_pa   <= x_pa;
			m_upa  <= x_upa;
			m_s    <= f1_s;
			m_dem  <= f1_dem;
			m_ci   <= x_cm[1];
			m_tt   <= f1_tt0 || f1_tt1;
			if (x_walk) begin
				st     <= S_WALK;
				iw_req <= 1'b1;
			end
			else if (x_flt) begin
				// ATC fault: the long word's words carry it
				f2_n <= f1_pc[1] ? 2'd1 : 2'd2;
				for (int i = 0; i < 2; i++) f2_w[i] <= 16'd0;
				f2_f <= 1'b1; f2_d <= f1_dem; f2_a <= fetch_miss && !(f1_tt0 || f1_tt1);
				st   <= S_HALT;
			end
			else if (x_cach) begin
				logic [3:0] vv;
				vv = ivf_q;
				st      <= S_FILL;
				m_got   <= 8'd0;
				lb_v    <= 1'b0;          // its beats go into m_line
				m_alloc <= !cacr[14];     // NAI: no allocation
				m_tci   <= 1'b0;
				m_way   <= !vv[0] ? 2'd0 : !vv[1] ? 2'd1 :
				           cacr[13] ? {1'b0, rr[0]} :
				           !vv[2] ? 2'd2 : !vv[3] ? 2'd3 : rr;
				b_req_r <= 1'b1;
			end
			else begin
				st      <= S_CI;
				b_req_r <= 1'b1;
			end
		end

		//------------------------------------------------------------------
		// miss engine
		//------------------------------------------------------------------
		if (b_gnt) begin
			b_req_r <= 1'b0;
			busy    <= 1'b1;
		end
		case (st)
		S_WALK:
			if (iw_done) begin
				iw_req <= 1'b0;
				st     <= S_RUN;
				wf_v   <= 1'b1;
				wf_ok  <= iw_ent.r;
				wf_e   <= iw_ent;
				wf_la  <= m_la;
				wf_fc2 <= m_s;
				if (!iw_ent.r) if_cause <= iw_cause;
			end
		S_FILL: begin
			logic [255:0] ln;
			ln = m_line;
			if (fill_forward) begin
				f2_n    <= fpc[1] ? 2'd1 : 2'd2;
				f2_w[0] <= fpc[1] ? b_rdata[15:0] : b_rdata[31:16];
				f2_w[1] <= b_rdata[15:0];
				f2_f    <= 1'b0;
				f2_d    <= 1'b0;
				f2_a    <= 1'b0;
				fpc     <= {fpc[31:2], 2'b00} + 32'd4;
				fnew    <= 1'b0;
			end
			if (b_rvalid) begin
				ln[255 - 32 * b_rbeat -: 32] = b_rdata;
				m_line <= ln;
				m_got[b_rbeat] <= 1'b1;
				if (b_rtci) begin m_alloc <= 1'b0; m_tci <= 1'b1; end
			end
			if (busy && b_done) begin
				busy  <= 1'b0;
				stale <= 1'b0;
				if (m_alloc && !(b_rvalid && b_rtci)) begin
					c_we    <= 1'b1;
					c_waddr <= m_pa[IS+4:5];
					c_wway  <= m_way;
					c_wtag  <= m_pa[31:12];
					iw_set = m_pa[IS+4:5]; iw_m[m_way] = 1'b1; iw_v = 1'b1;
					if (ivo_q == 4'hF) rr <= rr + 2'd1;     // (ivo_ra: m_pa's set)
				end
				lb_pa <= m_pa[31:5];
				st    <= S_RUN;
				if (m_tci || (b_rvalid && b_rtci)) begin
					// a TCI line is not kept (5.7.1: sequential access only
					// until the burst's last long word arrives): the long word
					// being fetched goes straight to the decoder, the next one
					// is fetched anew (unless a redirect takes the stream)
					lb_v <= 1'b0;
					if (!stale && !redir_any && fpc == m_la) begin
						logic [31:0] lw, nla;
						lw  = ln[255 - 32 * m_pa[4:2] -: 32];
						nla = {m_la[31:2], 2'b00} + 32'd4;
						if (m_la[1]) begin
							f2_n    <= 2'd1;
							f2_w[0] <= lw[15:0];
						end
						else begin
							f2_n    <= 2'd2;
							f2_w[0] <= lw[31:16];
							f2_w[1] <= lw[15:0];
						end
						f2_f  <= 1'b0; f2_d <= 1'b0; f2_a <= 1'b0;
						m_la  <= nla;
						m_pa  <= {m_pa[31:2], 2'b00} + 32'd4;
						m_dem <= 1'b0;
						fpc   <= nla;
						fnew  <= 1'b0;
					end
				end
				else lb_v <= 1'b1;
			end
			if (busy && b_err) begin
				busy  <= 1'b0;
				stale <= 1'b0;
				if (stale || fpc != m_la) st <= S_RUN;
				else if (m_got[m_pa[4:2]]) begin
					// a later beat failed, the long word being fetched had
					// arrived (the burst starts with it): it is used, the line
					// is not allocated, and no exception (MC68060UM 7.9.1,
					// 5.7.1).  The next long word is fetched anew.
					logic [31:0] lw, nla;
					lw  = ln[255 - 32 * m_pa[4:2] -: 32];
					nla = {m_la[31:2], 2'b00} + 32'd4;
					if (m_la[1]) begin
						f2_n    <= 2'd1;
						f2_w[0] <= lw[15:0];
					end
					else begin
						f2_n    <= 2'd2;
						f2_w[0] <= lw[31:16];
						f2_w[1] <= lw[15:0];
					end
					f2_f  <= 1'b0; f2_d <= 1'b0; f2_a <= 1'b0;
					m_la  <= nla;
					m_pa  <= {m_pa[31:2], 2'b00} + 32'd4;
					m_dem <= 1'b0;
					fpc   <= nla;
					fnew  <= 1'b0;
					st    <= S_RUN;
				end
				else begin
					f2_n <= m_la[1] ? 2'd1 : 2'd2;
					for (int i = 0; i < 2; i++) f2_w[i] <= 16'd0;
					f2_f <= 1'b1; f2_d <= m_dem; f2_a <= 1'b0;
					// (a bus error's cause: the fetch mapped by a TTR, 8.4.4)
					if_cause <= m_tt ? FSLW_TTR : 32'd0;
					st   <= S_HALT;
				end
			end
		end
		S_CI: begin
			if (busy && b_rvalid && !stale) begin
				if (m_la[1]) begin
					f2_n    <= 2'd1;
					f2_w[0] <= b_rdata[15:0];
				end
				else begin
					f2_n    <= 2'd2;
					f2_w[0] <= b_rdata[31:16];
					f2_w[1] <= b_rdata[15:0];
				end
				f2_f <= 1'b0; f2_d <= 1'b0; f2_a <= 1'b0;
			end
			if (busy && b_done) begin
				logic [31:0] nla;
				nla   = {m_la[31:2], 2'b00} + 32'd4;
				busy  <= 1'b0;
				stale <= 1'b0;
				if (stale) st <= S_RUN;
				else begin
					m_la  <= nla;
					m_pa  <= {m_pa[31:2], 2'b00} + 32'd4;
					m_dem <= 1'b0;
					fpc   <= nla;
					fnew  <= 1'b0;
					// the page ends (or the cache mode changed): translate again
					if (nla[11:0] == 12'd0 || (translate && nla[9:0] == 0) || (!m_ci && ic_en)) st <= S_RUN;
				end
			end
			else if (busy && b_err) begin
				busy  <= 1'b0;
				stale <= 1'b0;
				if (!stale) begin
					f2_n    <= m_la[1] ? 2'd1 : 2'd2;
					f2_w[0] <= 16'd0;
					f2_w[1] <= 16'd0;
					f2_f <= 1'b1; f2_d <= m_dem; f2_a <= 1'b0;
					if_cause <= m_tt ? FSLW_TTR : 32'd0;
					st   <= S_HALT;
				end
				else st <= S_RUN;
			end
			else if (!busy && !b_req_r && !b_gnt && !redir_any && !stop &&
			         {1'b0, cnt} + {4'd0, f2_n} + {4'd0, f3_n} <= 6'(QN - 2))
				b_req_r <= 1'b1;        // the next long word of the stream
		end
		default: ;
		endcase

		//------------------------------------------------------------------
		// redirect: empty the queue and the pipeline.  A walk runs to its
		// end (the entry is installed); a line fill completes and is
		// installed; a cache-inhibited read completes and is discarded.
		//------------------------------------------------------------------
		if (redir_any || iatc_flush_all || iatc_flush_page) wf_v <= 1'b0;
		if (redir_any) begin
			cnt   <= '0;
			f2_n  <= '0;
			f3_n  <= '0;
			f2_b  <= '0;
			f3_b  <= '0;
			tq_n  <= '0;
			f1_v  <= 1'b0;
			f1_btok <= 1'b0;
			frw  = 1'b1;
			frwa = d_ras_tp[1:0];
			frwd = d_ras;
			fras_tp <= d_ras_tp[1:0];
			fras_n  <= d_ras_n;
			fpc   <= {redir_npc[31:1], 1'b0};
			qpc_r <= redir_npc;
			odd   <= redir_npc[0];
			fnew  <= 1'b1;
			if (start_target) begin
				f1_v <= 1;
				f1_pc <= redir_pc;
				f1_s <= smode;
				f1_dem <= 1;
				f1_tt0 <= cf_acr_hit(itt0, redir_pc, smode);
				f1_tt1 <= cf_acr_hit(itt1, redir_pc, smode);
				f1_tce <= 0;
				fpc <= {redir_pc[31:2],2'b00} + 4;
				fnew <= 0;
			end
			if (st == S_FILL || st == S_CI) begin
				if (out_next) stale <= 1'b1;
				else st <= S_RUN;
			end
			if (st == S_HALT) st <= S_RUN;
		end

		//------------------------------------------------------------------
		// CINV/CPUSH of the instruction cache
		//------------------------------------------------------------------
		if ((ic_inv || sn_inv) && !inv_busy && !inv_hold && st != S_FILL && !c_we) begin
			lb_v <= 1'b0;
			inv_sn    <= !ic_inv;
			inv_scope <= ic_inv ? ic_inv_scope : 2'd1;
			inv_pa    <= ic_inv ? ic_inv_pa : sn_inv_pa;
			inv_lbh   <= !ic_inv && lb_v && lb_pa == sn_inv_pa[31:5];
			if (ic_inv ? (ic_inv_scope == 2'd3) : sn_inv_all) begin
				// every line: the sweep below (scope 3 matches every way)
				inv_scope <= 2'd3;
				sn_ihit   <= !ic_inv;
				inv_busy  <= 1'b1;
				inv_ph    <= 1'b0;
				inv_i     <= '0;
			end
			else begin
				inv_busy <= 1'b1;
				inv_ph   <= 1'b0;
				inv_i    <= (!ic_inv || ic_inv_scope == 2'd1) ?
				            {1'b0, (ic_inv ? ic_inv_pa[IS+4:5] : sn_inv_pa[IS+4:5])} : '0;
			end
		end
		if (inv_busy) begin
			// this cycle reads set inv_i; the previous set's tags compare
			if (inv_ph) begin
				logic [IS-1:0] s;
				s = (inv_scope == 2'd1) ? inv_pa[IS+4:5] : IS'(inv_i - 1'b1);
				for (int w = 0; w < 4; w++) begin
					logic m;
					if (inv_scope == 2'd3)
						m = 1'b1;
					else if (inv_scope == 2'd1)
						m = ZEBRA && !inv_sn ? w[1:0] == inv_pa[1:0] : ct[w][19:0] == inv_pa[31:12];
					else if (tc_p)
						m = ct[w][19:1] == inv_pa[31:13];
					else
						m = ct[w][19:0] == inv_pa[31:12];
					if (m) begin iw_set = s; iw_m[w] = 1'b1; iw_v = 1'b0; end
					if (m && ivo_q[w] && inv_sn) sn_ihit <= 1'b1;   // (ivo_ra: s)
				end
				if (inv_sn && inv_lbh) sn_ihit <= 1'b1;
			end
			inv_ph <= 1'b1;
			if (inv_scope == 2'd1) begin
				if (inv_ph) begin
					inv_busy    <= 1'b0;
					ic_inv_done <= !inv_sn;
					sn_inv_done <= inv_sn;
					inv_hold    <= 1'b1;
				end
			end
			else begin
				inv_i <= inv_i + 1'b1;
				if (inv_i[IS]) begin
					inv_busy    <= 1'b0;
					ic_inv_done <= !inv_sn && !inv_rst;
					sn_inv_done <= inv_sn;
					inv_hold    <= 1'b1;
					inv_rst     <= 1'b0;
				end
			end
		end
	end
	// the return stack's one write port
	if (nreset && frw) fras[frwa] <= frwd;
	// the valid RAMs' one write (both copies)
	if (nreset) begin
		if (iw_m != 4'd0) begin
			ivf[iw_set] <= (ivo_q & ~iw_m) | (iw_m & {4{iw_v}});
			ivo[iw_set] <= (ivo_q & ~iw_m) | (iw_m & {4{iw_v}});
		end
		// synthesis translate_off
		for (int j = 0; j < 4; j++) if (iw_m[j]) iv[iw_set][j] <= iw_v;
		if (iw_m != 4'd0 && iw_set != ivo_ra) begin
			$display("FAIL: fetch: a valid write at set %0d, the second copy read at %0d", iw_set, ivo_ra);
			$finish;
		end
		// synthesis translate_on
	end
end

// the valid copies' reads: F1's set; the invalidation's, else the fill's
wire [IS-1:0] inv_s = (inv_scope == 2'd1) ? inv_pa[IS+4:5] : IS'(inv_i - 1'b1);
always_comb ivo_ra = inv_busy ? inv_s : m_pa[IS+4:5];
assign ivf_q = ivf[f1_pc[IS+4:5]];
assign ivo_q = ivo[ivo_ra];
initial for (int i = 0; i < (1<<IS); i++) begin ivf[i] = 4'd0; ivo[i] = 4'd0; end
// synthesis translate_off
always_ff @(posedge clk)
	if (nreset && !inv_rst && (ivf_q != iv[f1_pc[IS+4:5]] || ivo_q != iv[ivo_ra])) begin
		$display("FAIL: fetch: valid RAM %b/%b, model %b/%b", ivf_q, ivo_q, iv[f1_pc[IS+4:5]], iv[ivo_ra]);
		$finish;
	end
// synthesis translate_on

// synthesis translate_off
always_ff @(posedge clk)
	if (nreset && cnt != 5'd0 && qp0 != qps[0]) begin
		$display("FAIL: fetch: the predecode ring's head %h, the queue's %h", qp0, qps[0]);
		$finish;
	end
// synthesis translate_on

endmodule

//--------------------------------------------------------------------------//
// ColdFrostV5e - cf5_dmu                                                  //
//                                                                          //
// ap68060_dmu.sv - data memory unit: D-ATC, data cache, table walker       //
//                                                                          //
// Mirrors the back end's DC1, DC2, EX and WB stages for memory uops.       //
//                                                                          //
// ColdFire data cache: four ways, 2**DS sets of 32-byte lines.             //
// PA[DS+4:5] selects a set; the remaining upper bits form the tag.        //
// A valid and a dirty bit per line; replacement takes the first invalid   //
// way, else a 2-bit counter (CACR.FOC, the 1/2-cache mode: ways 0 and 1). //
// Copyback and write-through cachable, precise and imprecise cache-       //
// inhibited modes.  CACR.NAD: misses do not allocate.  A write-through    //
// access that hits a dirty line pushes it first (5.5.3, 5.5.4), the line  //
// staying valid; CPUSH with CACR.DPI leaves the lines it pushes valid.    //
//                                                                          //
// DC1  D-ATC and TTR lookup, tag compare of the translated page           //
// DC2  fast path: a load (or unlocked read-modify-write) that hits a      //
//      cachable line, within one line, with no older store to the line    //
//      in flight, is answered from the data RAM's registered output.      //
//      Everything else stalls DC2 and runs in the engine.                 //
// WB   a copyback store that hit writes the data RAM in its WB cycle;     //
//      other stores go through the engine.                                 //
//                                                                          //
// The engine runs one job at a time: the DC2 slow path (table walk, line  //
// fill -- the dirty victim pushed afterwards --, cache-inhibited accesses //
// with a matching line pushed and invalidated first, operands crossing a  //
// line in two parts), WB stores, WB maintenance (CINV, CPUSH, PFLUSH,     //
// PTEST) and the instruction side's table walks.  While it uses the       //
// lookup ports it holds DC1 (dm_hold1), one cycle longer than it uses     //
// them so DC1 re-reads its own address.                                   //
//                                                                          //
// Bus snooping (MC68040UM 4.4, 4.7.2, 7.9) through the sn_* port: the    //
// snooper (ap68060_snoop.sv) asks for the cache; the DMU freezes the      //
// engine, holds DC1 and blocks the WB fast store, looks the physical      //
// line up in the tags, the push buffer and a push waiting for the bus,    //
// and applies the snooper's invalidate or sink write to what it found.    //
// An invalidated line also loses its hit in the DC2/EX/WB records and     //
// the engine's current part, so no store lands in a line that left.      //
// One cycle after the port is released re-reads the lookup address of    //
// DC1 or the engine before they run again.                                //
//                                                                          //
// Table walks (MC68060UM 4.2): root, pointer and page descriptors with    //
// indirect page descriptors, 4K/8K pages, accumulated W, U/M history per  //
// table 4-1 (a locked read-modify-write sets U of a table descriptor and  //
// of a page read; a page write's history is a plain write).  The search   //
// bypasses the data cache, reads and writes alike (4.2.5).  A search that //
// fails -- an invalid descriptor, a bus error, a write to a write-        //
// protected page, a user access to a supervisor-only page -- creates no  //
// ATC entry (4.3), and a write that meets write protection updates no     //
// history; the walk's result goes straight to the access that asked for   //
// it, which also covers the no-allocate modes (TCR NAD/NAI, 4.1.2).       //
//--------------------------------------------------------------------------//

module cf5_dmu
	import ap68060_pkg::*;
#(
	// DC1's own ATC read port and tag compare beside xlate (65 MHz timing;
	// 0: DC1's hit and way are xlate's, the port is not built)
	parameter bit DC1_ATC = 1,
	parameter bit ZEBRA = 1,
	parameter int DS = 8
)
(
	input  logic        clk,
	input  logic        nreset,

	// back end
	input  logic        adv_ag,
	input  logic        dm_req,
	input  logic [31:0] dm_va,
	input  logic  [1:0] dm_mem,
	input  logic  [1:0] dm_msz,
	input  logic  [2:0] dm_fc,
	input  logic        dm_lock,
	input  logic        dm_locke,
	input  logic        dm_super, dm_mapped,
	input  logic        dm_noalloc,
	input  logic  [1:0] dm_ack,         // acknowledge cycle: 1 IACK, 2 BKPT, 3 LPSTOP
	input  logic  [2:0] iack_lvl,
	input  logic        dm_older,       // uops older than DC2 still in EX or WB
	input  logic        adv_dc1,
	input  logic        adv_dc2,
	input  logic        adv_ex,
	input  logic        adv_wb,
	input  logic        kill_now,
	output logic        dm_hold1,       // DC1 must hold (the engine owns its ports)
	output logic        dc2_rdy,
	output logic [31:0] ldata,
	output logic [31:0] ldata_al,       // the aligned long (or word, low half)
	output logic        ldata_alv,      // ... is the load's data
	output logic        fault,
	output logic  [7:0] fvec,
	output logic [31:0] faddr,
	output logic [31:0] fslw,
	input  logic        st_v,
	input  logic [31:0] st_data,
	output logic        st_rdy,
	output logic        st_fault,
	output logic [31:0] st_fslw,
	output logic        lkend,          // a LOCKE write completed
	output logic        iack_end,       // an interrupt acknowledge cycle ended (its
	                                    // terminal response, after any retries)
	output logic [31:0] st_faddr,

	// WB maintenance: CINV/CPUSH/PFLUSH/PLPA
	input  logic        mt_v,
	input  logic  [2:0] mt_op,          // MT_*
	input  logic  [1:0] mt_scope,       // 1 line, 2 page, 3 all
	input  logic  [1:0] mt_caches,      // bit 0 DC, bit 1 IC
	input  logic [31:0] mt_addr,
	input  logic  [2:0] mt_fc,          // DFC (PTEST/PFLUSH)
	input  logic        mt_ng,          // PFLUSHN/PFLUSHAN: spare global entries
	input  logic        mt_wr,          // PLPAW
	output logic        mt_done,
	output logic [31:0] mt_pa,          // PLPA: the physical address
	output logic        mt_fault,       // ... or an access error, with
	output logic [31:0] mt_fslw,        // ... its FSLW

	// control registers
	input  logic [31:0] cacr,
	input  logic [31:0] tc,
	input  logic [31:0] urp,
	input  logic [31:0] srp,
	input  logic [31:0] dtt0,
	input  logic [31:0] dtt1,
	input  logic [31:0] itt0,
	input  logic [31:0] itt1,
	input  logic        cdis,           // CDIS: caches disabled (contents kept)
	input  logic        mdis,           // MDIS: no page translation (TTRs still apply)
	output logic        tw_busy,        // a table search is running (PST)

	// instruction side: table walks for the I-ATC, ATC/cache maintenance
	input  logic        iw_req,
	input  logic [31:0] iw_va,
	input  logic        iw_fc2,
	output logic        iw_done,
	output atce_t       iw_ent,
	output logic [31:0] iw_cause,       // FSLW cause of a failed search (iw_ent.r clear)
	output logic        ic_inv,         // invalidate instruction cache lines
	output logic  [1:0] ic_inv_scope,   // 1 line, 2 page, 3 all
	output logic [31:0] ic_inv_pa,
	input  logic        ic_inv_done,
	output logic        iatc_flush_all,
	output logic        iatc_flush_page,
	output logic        iatc_flush_ng,
	output logic [31:0] iatc_flush_la,
	output logic        iatc_flush_fc2,
	output logic        iatc_wr,        // table walk result into the I-ATC
	output logic [31:0] iatc_wla,
	output logic        iatc_wfc2,
	output atce_t       iatc_went,

	// BIU client (the store buffer ahead of the engine)
	output logic        bi_req,
	output busreq_t     bi_breq,
	output logic [255:0] bi_wdata,
	input  logic        bi_gnt,
	input  logic        bi_done,
	output logic        bi_drop,        // the push the BIU holds for a retry: dropped
	output logic        bi_more,        // another transfer waits behind the one on the bus
	input  logic        bi_err,
	input  logic        bi_rvalid,
	input  logic [31:0] b_rdata,
	input  logic  [2:0] b_rbeat,
	input  logic        b_ravec,
	input  logic        b_rtci,

	// store buffer (CACR.ESB, MC68060UM 5.9, 5.10, 8.4.6)
	output logic        sb_empty,       // no buffered write left
	output logic        sb_err,         // a buffered write or a push ended in TEA
	output logic [31:0] sb_fslw,        // ... FSLW.SBE and/or FSLW.PBE
	input  logic        sb_err_ack,     // ... the access error for it is taken

	// bus snooper
	input  logic        sn_req,         // level: the snooper wants the cache
	input  logic [31:0] sn_pa,
	output logic        sn_look,        // pulse: sn_hit/sn_dirty/sn_line valid
	output logic        sn_hit,
	output logic        sn_dirty,
	output logic [255:0] sn_line,        // with sn_look: the line found
	input  logic        sn_inv,         // pulse: invalidate what was found
	output logic        sn_act,         // the snoop port holds the cache (the engine waits)
	input  logic        sn_wr,          // pulse: write into what was found
	input  logic [31:0] sn_wbe,         // the bytes, of...
	input  logic [31:0] sn_wword,       // ...this long word on every long word
	// ... its fast invalidations: a line its copy of the tags found, by set
	// and way, invalidated in one frozen clock (sf_ack), one per clock while
	// sf_more says another follows
	input  logic        sf_req,
	input  logic  [DS-1:0] sf_set,
	input  logic  [1:0] sf_way,
	input  logic        sf_more,
	output logic        sf_ack,
	// ... and what it keeps that copy with: the tag writes (as the RAM
	// takes them), the valid writes (a clock after they land), and the
	// dirty lines waiting for a push, which only the full lookup handles
	output logic        dt_we,
	output logic  [DS-1:0] dt_set,
	output logic  [1:0] dt_way,
	output logic [26-DS:0] dt_tag,
	output logic        dv_we,
	output logic  [DS-1:0] dv_set,
	output logic  [3:0] dv_wm,
	output logic        dv_lv,
	output logic        pq0_v,
	output logic [26:0] pq0_l,
	output logic        pq1_v,
	output logic [26:0] pq1_l
);

localparam logic [2:0] MT_CINV = 3'd1, MT_CPUSH = 3'd2, MT_PFLUSH = 3'd3, MT_PLPA = 3'd4;

// MDIS, sampled once here: DC1's registered translation decision (m1_tp)
// is formed from the pin a clock ahead, so the two always agree
logic mdis_q = 1'b0;
always_ff @(posedge clk) mdis_q <= mdis;
wire tc_e   = tc[15] && !mdis_q;
wire tc_e_n = tc[15] && !mdis;      // (tc_e at the next clock)
wire tc_p  = tc[14];
wire dc_en = cacr[31] && !cdis;
wire dc_nad = cacr[30];           // no allocate
wire dc_dpi = cacr[28];           // CPUSH leaves lines valid
wire dc_foc = cacr[27];           // 1/2-cache mode

//--------------------------------------------------------------------------
// stage records
//--------------------------------------------------------------------------
typedef struct packed {
	logic        v;
	logic [31:0] a;        // logical address
	logic  [1:0] mem;
	logic  [1:0] msz;
	logic  [2:0] fc;
	logic        lock;
	logic        locke;
	logic        smode;    // FC2
	logic        mapped;   // address already translated by the ColdFire MMU
	logic        noalloc;
	logic  [1:0] ack;      // acknowledge cycle (TT=3): 1 IACK, 2 BKPT, 3 LPSTOP
} req_t;

// translation and lookup result of one access part
typedef struct packed {
	logic        ok;       // translation known
	logic        flt;      // access fault (ATC/TTR)
	logic        walk;     // needs a table search (ATC miss or M update)
	logic [31:0] pa;
	logic  [1:0] cm;
	logic  [1:0] upa;
	logic        hit;      // the line is in the cache
	logic  [1:0] way;
	logic [31:0] why;      // flt: its FSLW cause bits (TTR SP WP PF TWE)
} xres_t;

typedef struct packed {
	req_t        r;
	xres_t       x;        // part 0 (the only part unless split)
	logic        split;    // crosses a line: part 1 at the next line
	xres_t       x1;
	logic        fast;     // DC2 can answer from the RAM output
	logic        sfast;    // a load across a line whose first part hit:
	                       // DC2's copy holds it, one lookup for the rest
} mrec_t;

req_t  m1;
mrec_t m2, m3, m4;

function automatic logic [2:0] nbytes(input logic [1:0] msz);
	case (msz)
		SZ_B:    nbytes = 3'd1;
		SZ_W:    nbytes = 3'd2;
		SZ_L:    nbytes = 3'd4;
		default: nbytes = 3'd0;     // line
	endcase
endfunction

// MOVES to the instruction spaces is a data reference (MC68040UM table 3-2)
function automatic logic [1:0] fc_tt(input logic [2:0] fc);
	fc_tt = (fc == 3'd1 || fc == 3'd2 || fc == 3'd5 || fc == 3'd6) ? TT_NORMAL : TT_ALT;
endfunction
function automatic logic [2:0] fc_tm(input logic [2:0] fc);
	fc_tm = (fc == 3'd2) ? 3'd1 : (fc == 3'd6) ? 3'd5 : fc;
endfunction


// n bytes at offset o of a line, right aligned
function automatic logic [31:0] take(input logic [255:0] line, input logic [4:0] o,
                                     input logic [2:0] n);
	logic [31:0] v;
	v = '0;
	for (int i = 0; i < 4; i++)
		if (3'(i) < n) v = {v[23:0], line[255 - 8*(o + i) -: 8]};
	take = v;
endfunction

// A write of n bytes from the top of d (left aligned) at offset o of a
// line: the operand rotated onto the byte lanes, as the bus would carry
// it, is replicated over the line's eight long words, and the byte enables
// pick the bytes (byte o+i is on lane (o+i) mod 4, which holds byte i).
function automatic logic [31:0] lanes32(input logic [31:0] d, input logic [1:0] o);
	case (o)
		2'd0:    lanes32 = d;
		2'd1:    lanes32 = {d[7:0], d[31:8]};
		2'd2:    lanes32 = {d[15:0], d[31:16]};
		default: lanes32 = {d[23:0], d[31:24]};
	endcase
endfunction
function automatic logic [31:0] bmask(input logic [4:0] o, input logic [2:0] n);
	logic [3:0] m;
	m = 4'b1111 << (3'd4 - n);
	bmask = {m, 28'd0} >> o;
endfunction



// left-align an operand of msz
function automatic logic [31:0] lalign(input logic [31:0] d, input logic [1:0] msz);
	case (msz)
		SZ_B:    lalign = {d[7:0], 24'd0};
		SZ_W:    lalign = {d[15:0], 16'd0};
		default: lalign = d;
	endcase
endfunction

//--------------------------------------------------------------------------
// storage
//--------------------------------------------------------------------------
// line valid and dirty, per set and way: one word per set, {dirty[3:0],
// valid[3:0]}, in LUT RAMs written as flip-flops were (at the edge) and
// read without a clock.  A LUT RAM is 32 deep whatever its width up to 20,
// so the ways share a word: copies at DC1's set (valid and dirty), at the
// engine's or the snoop's (valid; a snoop freezes the engine), at the
// scan's (dirty), and at the write's set, which forms the word written
// (the ways not written keep their bits).  A clear of every line (CINVA,
// reset) sweeps the 64 sets (E_M_CLR)
(* ramstyle = "MLAB, no_rw_check" *) logic [7:0] lsd [1<<DS];   // DC1's set
(* ramstyle = "MLAB, no_rw_check" *) logic [7:0] lse [1<<DS];   // lv_ra
(* ramstyle = "MLAB, no_rw_check" *) logic [7:0] lsw [1<<DS];   // the write's set
logic  [DS-1:0] lv_ra;                // the engine copy's read: see below
wire   [3:0] lvd_q;                // DC1's set (m1)
wire   [3:0] lve_q;                // the engine's (or the snoop's) set
logic  [DS-1:0] clr_i;                // the clear sweep's set
logic        clr_rst;              // ... after reset (else CINVA: then E_M_IC)
// synthesis translate_off
logic [3:0]  lv  [1<<DS];             // (simulation: the flip-flop model, checked)
// synthesis translate_off
initial for (int i = 0; i < (1<<DS); i++) lv[i] = 4'd0;
// synthesis translate_on
// synthesis translate_on
// dirty [set][way] (the push writes the whole line): read at the scan's
// set, the snooped set, else the fill/push set (they never read at once: a
// snoop freezes the engine), and at DC1's (a write-through hit on a dirty
// line leaves the fast path: the line is pushed first).  No clear: every
// read is of a valid line, and whatever makes a line valid writes its
// dirty bit
logic  [DS-1:0] ld_ra;
wire   [7:0] lsm_q = lse[lv_ra];
wire   [3:0] ld_q  = lsm_q[7:4];
// the maintenance scan's set, its valid and dirty bits: a copy the write
// port keeps current (the scan's decision reads 4 bits, not 256)
logic  [DS-1:0] sc_set;
logic  [3:0] sc_lv, sc_ld;
logic [1:0]  rrc;                  // replacement counter

// lookup ports: DC1, or the engine while it holds DC1
logic        steal, steal_q;
logic [31:0] st_la;                // engine lookup address (logical, for the ATC)
logic        st_fc2;
logic  [DS-1:0] st_set;               // engine data/tag set

// snoop port phases: A presents the snooped set, B compares, H holds the
// cache for the snooper's action, R re-reads the owner's address; F
// invalidates a way the snooper's tag copy found (no RAM read: DC1's valid
// bits are read asynchronously, so nothing needs reading again)
typedef enum logic [2:0] { SN_IDLE, SN_A, SN_B, SN_H, SN_R, SN_F } snph_t;
snph_t       sn_ph;
wire         sn_frz  = (sn_ph != SN_IDLE);
assign       sn_act  = sn_frz;
assign       sf_ack  = (sn_ph == SN_F);
assign       bi_drop = bo_cancel && bo_ingnt && (e_st == E_BUS_W);
wire         sn_rset = (sn_ph == SN_A) || (sn_ph == SN_B);   // B: the line stays readable in H
logic  [1:0] sn_src;               // found in: 0 a cache way, 1 push buffer, 2 queued push
logic        sn_pvm, sn_bom;       // ... and (whatever sn_src says) the push buffer's
                                   // line, the queued push's line: both go with it
logic  [1:0] sn_way;
logic        bo_cancel;            // the queued push was invalidated by a snoop
logic        bo_ingnt;             // the engine's transfer is the BIU's (granted)
logic  [7:0] bo_got;               // a line read: the long words that arrived
logic        bo_later;             // a piece of this transfer has completed: a
                                  // bus error now is on a later access (FSLW.MA)

// The lookup set: AG's address (late: register read, address adders)
// passes one LUT; the other choices are registers, merged beforehand.
// Each way's RAMs get their own copy of that LUT (fanout 18, not 72).
wire  [DS-1:0] la_alt   = sn_rset ? sn_pa[DS+4:5] : steal ? st_set : m1.a[DS+4:5];
wire        la_ag    = adv_ag && !sn_rset && !steal;

// tags: port A for lookups (DC1 or stolen), port B for engine reads/writes
logic [26-DS:0] tq_a [4];
logic [26-DS:0] tq_b [4];
logic        tw_b;
logic  [DS-1:0] tset_b;
logic  [1:0] tway_b;
logic [26-DS:0] twd_b;

// data: write port for stores and fills, read port for DC1 / engine
logic  [63:0] dqc;                 // DC1's two long words, every clock
logic  [63:0] dq2, dqh2;           // DC2's two long words (at its address and
                                   // the next), and its own, held
logic         dq_new;              // DC2 took a new uop at the last edge: dqc
xres_t        x_dc1;               // DC1's translation and lookup
logic [255:0] dq_rn [4];           // unregistered output (engine)
logic         dw;
logic  [DS-1:0]  dw_set;
logic  [1:0]  dw_way;
logic [31:0]  dw_be;
logic  [1:0]  dw_src;              // 0 dw_word on every long word, 1 bo_line, 2 pv_line
logic [31:0]  dw_word;
logic [255:0] dw_wdata;
// the previous cycle's RAM write (it landed at the last edge)
logic         dwq;
logic  [DS-1:0]  dwq_set;
logic  [1:0]  dwq_way, dwq_src;
logic [31:0]  dwq_be;
logic [31:0]  dwq_word;
always_ff @(posedge clk) begin
	dwq <= dw; dwq_set <= dw_set; dwq_way <= dw_way; dwq_src <= dw_src;
	dwq_be <= dw_be; dwq_word <= dw_word;
end
// bytes of a long word (on every long word of a line) merged into a line
function automatic logic [255:0] mrg(input logic [255:0] l, input logic [31:0] be,
                                     input logic [31:0] w);
	for (int i = 0; i < 32; i++) if (be[i]) l[8*i +: 8] = w[8*(i % 4) +: 8];
	mrg = l;
endfunction
// the two long words of a line from long word k (the second wraps): every
// byte DC2 reads -- the operand (at most four bytes from its address) and
// AG's aligned long word -- is in them
function automatic logic [63:0] pair(input logic [255:0] l, input logic [2:0] k);
	pair = {l[255 - 32 * k -: 32], l[255 - 32 * 3'(k + 3'd1) -: 32]};
endfunction
// a write merged into such a pair (be per byte of the line as mrg's)
function automatic logic [63:0] mrg2(input logic [63:0] p, input logic [2:0] k,
                                     input logic [31:0] be, input logic [31:0] w);
	for (int b = 0; b < 8; b++) begin
		logic [4:0] lb;
		lb = 5'(4 * k + b);                       // the byte's offset in the line
		if (be[5'd31 - lb]) p[63 - 8*b -: 8] = w[31 - 8*(b % 4) -: 8];
	end
	mrg2 = p;
endfunction

// the WB fast store of this cycle (its RAM write is dw next cycle): merged
// into DC2's copy now, so a load behind it does not wait for that write
logic         wfm;
logic  [DS-1:0]  wfm_set;
logic  [1:0]  wfm_way;
logic [31:0]  wfm_be;
logic [31:0]  wfm_word;
logic         dwp;            // this cycle's dw was merged a cycle ago (wfm)

genvar gw;
generate
	for (gw = 0; gw < 4; gw++) begin : g_way
		(* keep *) wire [DS-1:0] la_set_n = la_ag ? dm_va[DS+4:5] : la_alt;
		ap68060_tdp #(.AW(DS), .DW(27-DS)) tag (
			.clk(clk),
			.addr_a(la_set_n), .we_a(1'b0), .wd_a({(27-DS){1'b0}}), .q_a(tq_a[gw]),
			.qa_raw(), .qa_bv(), .qa_bd(),
			.addr_b(tset_b), .we_b(tw_b && tway_b == 2'(gw)), .wd_b(twd_b), .q_b(tq_b[gw])
		);
		ap68060_sdp_be #(.AW(DS), .NB(32), .OREG(0)) dat (
			.clk(clk),
			.we(dw && dw_way == 2'(gw)), .waddr(dw_set), .wbe(dw_be), .wdata(dw_wdata),
			.raddr(la_set_n), .oce(1'b1), .q(dq_rn[gw])
		);
	end
endgenerate

// DC2's copy of the line its lookup hit (only that way is ever read: the
// fast load, a split load's first part, AG's aligned word): byte writes to
// it are merged in (the RAM output misses the writes landing at the last
// edge and this one), so a load after a store to its line stays on the
// fast path
// (Both are captured every clock and the registered advance picks: the
// stall chain behind adv_dc1 is too late for a 256-bit enable.)
// (the line by the one-hot match, AND-OR; the merges that apply to it are
// registered beside it -- their bytes, data, and whether they hit it -- and
// laid over it in DC2, off the hit path: without a match the line is not
// used)
logic [31:0] mc_be [3];
logic [31:0] mc_w  [3];
logic  [2:0] mc_v;
always_ff @(posedge clk) begin
	logic  [63:0] l;
	logic  [63:0] h2;
	// (each way's two long words picked by the registered address, then
	// the hit way: the late match selects 64 bits, not the line)
	l = '0;
	for (int j = 0; j < 4; j++) if (d1_mj[j]) l = l | pair(dq_rn[j], m1.a[4:2]);
	dqc <= l;
	mc_v[0] <= dwq && dwq_src == 2'd0 && dwq_set == m1.a[DS+4:5] && d1_mj[dwq_way];
	mc_v[1] <= dw && dw_src == 2'd0 && dw_set == m1.a[DS+4:5] && d1_mj[dw_way];
	mc_v[2] <= wfm && wfm_set == m1.a[DS+4:5] && d1_mj[wfm_way];
	mc_be[0] <= dwq_be; mc_w[0] <= dwq_word;
	mc_be[1] <= dw_be;  mc_w[1] <= dw_word;
	mc_be[2] <= wfm_be; mc_w[2] <= wfm_word;
	h2 = dq2;
	if (dw && dw_src == 2'd0 && dw_set == m2.r.a[DS+4:5] && dw_way == m2.x.way)
		h2 = mrg2(h2, m2.r.a[4:2], dw_be, dw_word);
	if (wfm && wfm_set == m2.r.a[DS+4:5] && wfm_way == m2.x.way)
		h2 = mrg2(h2, m2.r.a[4:2], wfm_be, wfm_word);
	dqh2 <= h2;
	dq_new <= adv_dc1;
end
// DC2: its two long words of the captured line, with the merges (in the
// order they were made)
logic [63:0] dqc_m2;
always_comb begin
	dqc_m2 = dqc;
	for (int k = 0; k < 3; k++) if (mc_v[k]) dqc_m2 = mrg2(dqc_m2, m2.r.a[4:2], mc_be[k], mc_w[k]);
end
assign dq2 = dq_new ? dqc_m2 : dqh2;

//--------------------------------------------------------------------------
// D-ATC
//--------------------------------------------------------------------------
logic        atc_hit;
atce_t       atc_e;
logic  [3:0] atc_hv, atc_hvd;
wire [19:0] atc_wpa [4], atc_wpad [4];
logic  [3:0] m1_aset;            // DC1's ATC set, registered with its address
logic        atc_wr;
logic [31:0] atc_wla;
logic        atc_wfc2;
atce_t       atc_went;
logic        atc_fall, atc_fpage, atc_fng;

logic        tw_upd;              // the search updates an entry (first write: M)
logic  [3:0] tw_hw;               // ... in this way (the ATC's hit vector then)
ap68060_atc #(.SAME_SEARCH(0)) datc (
	.clk(clk), .nreset(nreset), .p8k(tc_p), .half(tc[11]),
	.la(steal ? st_la : m1.a), .fc2(steal ? st_fc2 : m1.smode),
	.hit(atc_hit), .ent(atc_e), .hv(atc_hv), .wpa(atc_wpa),
	.la_d(m1.a), .fc2_d(m1.smode), .set_d(m1_aset), .hv_d(atc_hvd), .wpa_d(atc_wpad),
	.wr(atc_wr), .wla(atc_wla), .wfc2(atc_wfc2), .went(atc_went),
	.wsame(tw_upd), .wsame_hv(tw_hw),
	.flush_all(atc_fall), .flush_page(atc_fpage), .flush_nonglobal(atc_fng)
);

//--------------------------------------------------------------------------
// translation and cache tag compare of a lookup
//--------------------------------------------------------------------------
function automatic xres_t xlate(input logic [31:0] la, input logic s, input logic wr,
                                input logic alt, input logic mapped,
                                input logic hitv, input atce_t e,
                                input logic [26-DS:0] t0, input logic [26-DS:0] t1,
                                input logic [26-DS:0] t2, input logic [26-DS:0] t3,
                                input logic [3:0] valid);
	xres_t x;
	logic tt0, tt1;
	logic [26-DS:0] tg;
	x = '0;
	tt0 = cf_acr_hit(dtt0, la, s);
	tt1 = cf_acr_hit(dtt1, la, s);
	if (alt || mapped) begin
		// Already translated accesses bypass ACR lookup and the cache.
		// For an alternate address space (MOVES with SFC/DFC 0, 3, 4, 7) the
		// address is physical, untranslated (MC68060UM 4.2.5), and the
		// access implicitly noncachable (7.7.1), UPA 0 (table 7-2)
		x.ok  = 1'b1;
		x.pa  = la;
		x.cm  = 2'b10;
		x.upa = 2'd0;
	end
	else if (tt0 || tt1) begin
		x.ok  = 1'b1;
		x.pa  = la;
		x.cm  = tt0 ? dtt0[6:5] : dtt1[6:5];
		x.flt = (!s && (tt0 ? dtt0[3] : dtt1[3])) ||
		        (wr && (tt0 ? dtt0[2] : dtt1[2]));
		x.why = FSLW_TTR | ((!s && (tt0 ? dtt0[3] : dtt1[3])) ? FSLW_SP : FSLW_WP);
	end
	else if (!tc_e) begin
		// the default transparent translation (MC68060UM 4.1.2): cache
		// mode DCO, UPA DUO, write protection DWO of the TCR
		x.ok  = 1'b1;
		x.pa  = la;
		x.cm  = tc[9:8];
		x.upa = tc[7:6];
		x.flt = wr && tc[5];
		x.why = FSLW_WP;
	end
	else if (hitv) begin
		x.pa  = {e.pa[19:1], tc_p ? la[12] : e.pa[0], la[11:0]};
		x.cm  = e.cm;
		x.upa = e.upa;
		if (!e.r || (e.s && !s) || (wr && e.w)) begin
			x.flt = 1'b1;      // nonresident, supervisor only, write protected
			x.ok  = 1'b1;
			x.why = e.b ? (FSLW_TWE | FSLW_LK) : !e.r ? FSLW_PF :
			        (e.s && !s) ? FSLW_SP : FSLW_WP;
		end
		else if (wr && !e.m) x.walk = 1'b1;   // first write: set M (3.3)
		else x.ok = 1'b1;
	end
	else x.walk = 1'b1;
	tg = x.pa[31:DS+5];
	if (x.ok && !x.flt) begin
		if (valid[0] && t0 == tg) begin x.hit = 1'b1; x.way = 2'd0; end
		if (valid[1] && t1 == tg) begin x.hit = 1'b1; x.way = 2'd1; end
		if (valid[2] && t2 == tg) begin x.hit = 1'b1; x.way = 2'd2; end
		if (valid[3] && t3 == tg) begin x.hit = 1'b1; x.way = 2'd3; end
	end
	xlate = x;
endfunction

// DC1
wire        m1_wr  = (m1.mem == M_ST) || (m1.mem == M_RMW);
// the FSLW RW field of the DC2 access: read, write, read-modify-write
wire  [1:0] m2_rw  = (m2.r.mem == M_LD) ? 2'b10 : (m2.r.mem == M_ST) ? 2'b01 : 2'b11;
// DC1's cache tag compare in parallel with the translation (the timing
// path): each way's tag against the untranslated address and against the
// physical page of each of the ATC's four ways; the ATC's hit vector, not
// its selected entry, then picks.  Whether the access may use the hit (a
// translation that is valid and does not fault) still comes from xlate.
logic       d1_hit;
logic [1:0] d1_way;
xres_t      x_dc1r;            // xlate's own result for DC1
always_comb x_dc1r = xlate(m1.a, m1.smode, m1_wr, fc_tt(m1.fc) == TT_ALT, m1.mapped, atc_hit, atc_e,
                          tq_a[0], tq_a[1], tq_a[2], tq_a[3], lvd_q);
logic [3:0] d1_mj;            // the matching way, one-hot (for the line select)
// whether DC1's address is used untranslated (alternate space, a TTR,
// translation off, CPU space): registered with the address, and again
// every clock DC1 holds, so the compare select starts from a flip-flop
logic       m1_tp;
function automatic logic transp_of(input logic [31:0] a, input logic s, input logic [2:0] fc,
                                   input logic [1:0] ack);
	transp_of = (fc_tt(fc) == TT_ALT) || cf_acr_hit(dtt0, a, s) || cf_acr_hit(dtt1, a, s) ||
	            !tc_e_n || (ack != 2'd0);
endfunction
always_comb begin
	logic        transp;
	logic [26-DS:0] tq [4];
	logic  [3:0] mj;
	tq[0] = tq_a[0]; tq[1] = tq_a[1]; tq[2] = tq_a[2]; tq[3] = tq_a[3];
	transp = m1_tp;
	for (int j = 0; j < 4; j++) begin
		logic ma;
		ma = 1'b0;
		for (int i = 0; i < 4; i++)
			if (atc_hvd[i] && tq[j] == (27-DS)'({atc_wpad[i][19:1], tc_p ? m1.a[12] : atc_wpad[i][0], m1.a[11]} >> (DS-6)))
				ma = 1'b1;
		mj[j] = lvd_q[j] && (transp ? (tq[j] == m1.a[31:DS+5]) : ma);
	end
	if (DC1_ATC) begin
		d1_hit = |mj;
		d1_way = mj[3] ? 2'd3 : mj[2] ? 2'd2 : mj[1] ? 2'd1 : 2'd0;
		d1_mj  = mj;
	end
	else begin
		d1_hit = x_dc1r.hit;
		d1_way = x_dc1r.way;
		d1_mj  = x_dc1r.hit ? (4'd1 << x_dc1r.way) : 4'd0;
	end
end
// synthesis translate_off
// (the engine's state for the bench's profile: a parameterized module's
// enum items are not reachable through the hierarchy in Verilator)
wire sim_es_s  = (e_st == E_S_START);
wire sim_es_w  = (e_st == E_W_START);
wire sim_es_m  = (e_st == E_M_START);
wire sim_es_tw = (e_st == E_TW_START);
wire sim_es_i  = (e_st == E_IDLE);
logic sim_xchk = 1'b0;        // (the bench fails the run on it)
always_ff @(posedge clk) begin
	xres_t xo;
	xo = xlate(m1.a, m1.smode, m1_wr, fc_tt(m1.fc) == TT_ALT, m1.mapped, atc_hit, atc_e,
	           tq_a[0], tq_a[1], tq_a[2], tq_a[3], lvd_q);
	// (while the engine steals the ATC's main port, xlate sees its address,
	// not DC1's: DC1 waits then)
	if (nreset && !steal && m1.ack == 2'd0 && (xo.hit != x_dc1.hit || (xo.hit && xo.way != x_dc1.way)))
	begin
		$display("FAIL: DMU: the parallel tag compare says hit=%b way=%0d, xlate hit=%b way=%0d",
		         x_dc1.hit, x_dc1.way, xo.hit, xo.way);
		sim_xchk <= 1'b1;
	end
end
// synthesis translate_on

always_comb begin
	x_dc1 = x_dc1r;
	// (the same hit and way, from the parallel compare)
	if (DC1_ATC) begin
		x_dc1.hit = d1_hit && x_dc1.ok && !x_dc1.flt;
		x_dc1.way = d1_way;
	end
	if (m1.ack != 2'd0) begin
		// CPU space (interrupt acknowledge) is never translated nor cached
		x_dc1     = '0;
		x_dc1.ok  = 1'b1;
		x_dc1.pa  = m1.a;
		x_dc1.cm  = 2'b10;
	end
end
wire  [5:0] m1_end   = {1'b0, m1.a[4:0]} + {3'b000, nbytes(m1.msz)};
wire        m1_split = (m1.msz != SZ_Q) && (m1_end > 6'd32);
wire  [7:0] lsd_q    = lsd[m1.a[DS+4:5]];
wire  [3:0] ldd_q    = lsd_q[7:4];
// a write-through access to a dirty line goes to the engine (it is pushed)
// (the dirty bits picked by the one-hot match, not the encoded way)
wire        m1_wtd   = (x_dc1.cm == 2'b00) && |(ldd_q & d1_mj);
wire        m1_sfast = ((m1.mem == M_LD) || (m1.mem == M_ST && x_dc1.cm == 2'b01)) &&
                       m1_split && x_dc1.ok && !x_dc1.flt && x_dc1.hit && !m1_wtd &&
                       !x_dc1.cm[1] && dc_en && (m1.ack == 2'd0) && !m1.lock;
// (locked accesses -- TAS, CAS, BUSCR.L sequences -- bypass the data cache:
// MC68060UM 5.2; the slow path pushes and invalidates a hit first)
wire        m1_fast  = (m1.mem == M_LD || m1.mem == M_RMW) && !m1.lock &&
                       x_dc1.ok && !x_dc1.flt && x_dc1.hit && !m1_wtd &&
                       !x_dc1.cm[1] && dc_en && (m1.ack == 2'd0) &&
                       (m1.msz != SZ_Q) && !m1_split;

//--------------------------------------------------------------------------
// DC2
//--------------------------------------------------------------------------
// a store older than the DC2 load and not yet in the data RAM (EX, WB)
wire  [26:0] m2_line = m2.x.pa[31:5];
// (by the line within the page only, PA11-4: a store to the same offset of
// another page is taken for the line too -- the load waits for it, or takes
// the slow path; a smaller, shorter compare on DC2's hold)
function automatic logic st_line(input mrec_t m, input logic [26:0] l);
	st_line = m.r.v && (m.r.mem == M_ST || m.r.mem == M_RMW) &&
	          (m.x.pa[11:5] == l[6:0] || (m.split && m.x1.pa[11:5] == l[6:0]));
endfunction
wire hz = st_line(m3, m2_line) || st_line(m4, m2_line);
// the fast load (never split) waits only for a store whose bytes it reads:
// a plain store within one line is compared by bytes, anything else (RMW,
// split, MOVE16) by the line
wire [31:0] m2_bm = bmask(m2.r.a[4:0], nbytes(m2.r.msz));
function automatic logic st_byte(input mrec_t m, input logic [26:0] load_line, input logic [31:0] load_mask);
	st_byte = st_line(m, load_line) &&
	          (m.r.mem == M_RMW || m.split || m.r.msz == SZ_Q ||
	           (bmask(m.x.pa[4:0], nbytes(m.r.msz)) & load_mask) != 32'd0);
endfunction
// Include the load address and mask explicitly in sensitivity. In WB a
// fast copyback store can feed a younger load directly. Check the full
// physical line before merging, not just the conservative page offset.
wire forward_store;
wire hzf = st_byte(m3, m2_line, m2_bm) ||
           (st_byte(m4, m2_line, m2_bm) && !forward_store);
// any store older than the DC2 uop not yet performed: a table walk for the
// DC2 uop must see it (the program may just have written a descriptor)
wire st_older = (m3.r.v && (m3.r.mem == M_ST || m3.r.mem == M_RMW)) ||
                (m4.r.v && (m4.r.mem == M_ST || m4.r.mem == M_RMW));
// a RAM write to the load's set, or any engine activity, after its lookup
// read the RAM makes the captured line stale: the engine reads it again
logic m1_stale;

// (a store that left WB is still being written this cycle: dw)
wire fast_now = m2.r.v && m2.fast && !hzf && !(dw && !dwp && dw_set == m2.r.a[DS+4:5]);
// (the operand from DC2's two long words: its bytes start at a[1:0] of the
// first; a split load's bytes past the line are masked by its user)
wire [63:0] load_words;
wire [31:0] fast_data = take({load_words, 192'd0}, {3'd0, m2.r.a[1:0]}, nbytes(m2.r.msz));

// a store with its translation known needs nothing from DC2 unless it must
// allocate (copyback miss), is split, or is a MOVE16 destination
wire st_simple = m2.r.v && (m2.r.mem == M_ST) && m2.x.ok && !m2.x.flt && !m2.split &&
                 (m2.r.msz != SZ_Q) &&
                 !(dc_en && m2.x.cm == 2'b01 && !m2.x.hit && !m2.r.noalloc && !m2.r.lock &&
                   !dc_nad);

//--------------------------------------------------------------------------
// engine
//--------------------------------------------------------------------------
typedef enum logic [5:0] {
	E_IDLE,
	E_S_START, E_S_XL, E_S_XLW, E_S_XL2, E_S_ACT, E_S_RD, E_S_RDW, E_S_RD2, E_S_BUSD,
	E_S_NEXT, E_S_DONE, E_SP_W, E_SP_2, E_SP_3,
	E_W_START, E_W_PART, E_W_DONE, E_SB,
	E_M_START, E_M_PG, E_M_SCAN, E_M_SCANW, E_M_SCAN2, E_M_IC, E_M_DONE, E_M_CLR,
	E_M_PLW, E_M_PL2, E_M_PLD,
	E_FILL, E_FILLW, E_FILL_W, E_FILL_INS, E_PUSHV, E_PUSHVW, E_PUSHV_W, E_PUSHV_B,
	E_BUS, E_BUS_W,
	E_TW_START, E_TW_DESC, E_TW_DBUS, E_TW_EVAL, E_TW_UPD, E_TW_UPD_W, E_TW_LKW,
	E_TW_DONE,
	E_I_DONE
} est_t;

est_t        e_st, e_ret, e_sret, e_wret;
logic        e_dc2_done;          // DC2 has its answer (until it advances)
logic        e_wst_done;          // the WB store is done (until WB advances)
logic [31:0] e_ldata;
logic        e_flt;
logic [31:0] e_faddr;
logic [31:0] e_fslw;
logic        e_part;              // working on part 1 of a split access
xres_t       e_x;                 // translation of the current part
logic [31:0] e_va;                // logical address of the current part
logic  [2:0] e_n;                 // bytes in the current part
logic [31:0] e_acc;               // load: assembled operand; store: left aligned data
logic        e_fromline;          // the operand comes from bo_line (inhibited fill)
logic        e_fillhit;           // ... from the line a load's own fill just installed
logic        e_kill;              // the DC2 job's uop was discarded
logic        sp_job;              // the DC2 job is a fast split read
logic        sp_dw;               // a write to the next set while its
                                  // stolen read was in flight (E_SP_W)
// engine states that write no data, tag or valid bit: the RAM outputs a
// lookup captured stay good (a fast split read; the RAM re-reads the held
// DC1 set after its stolen read, steal_q)
wire  e_quiet = (e_st == E_IDLE) || (e_st == E_S_START) || (e_st == E_SP_W) ||
                (e_st == E_SP_2) || (e_st == E_SP_3) || (e_st == E_S_DONE && sp_job);
logic        e_job;               // the engine owns the DC2 uop until it is done

// bus operation built by a job, run by E_BUS
typedef struct packed {
	logic        line;            // a line transfer
	logic        rd;
	logic  [1:0] tt;
	logic  [2:0] tm;
	logic  [1:0] upa;
	logic        ci;
	logic        lock;
	logic        locke;
	logic  [1:0] ack;             // acknowledge cycle (see req_t)
	logic  [1:0] tln;
} bop_t;
bop_t        bo;
logic [31:0] bo_wd;               // write data (left aligned)
logic [255:0] bo_line;            // line write data / line read result
logic        bo_err;
logic [31:0] bo_rd;               // read data (right aligned)
logic        bo_avec;
logic        bo_tci;
logic  [2:0] bo_left;             // bytes still to do
logic  [2:0] bo_pn;               // bytes in the piece on the bus
logic [31:0] bo_pa;               // address of the piece on the bus

// fill/push state
logic  [DS-1:0] f_set;
// the dirty RAM's one read: the snoop's compare, the scan's set, else the
// fill/push set
// (the dirty bits share the valid copy's read: the states that read
// one and not the other are given the other's set)
always_comb ld_ra = lv_ra;
logic  [1:0] f_way;
logic [26-DS:0] f_tag;
logic        pv_v;                // push buffer holds a dirty line
logic [255:0] pv_line;
logic [26:0] pv_lpa;              // its line address
logic        pv_dirty;
logic  [1:0] pv_tln;
logic        pv_keep;             // E_PUSHV: the pushed line stays valid (clean)
logic [255:0] mv_line;            // MOVE16 line buffer

// the RAM write data: a fill or a restored victim (the buffers hold until
// the write cycle), else a word on every long word with byte enables
assign dw_wdata = (dw_src == 2'd1) ? bo_line : (dw_src == 2'd2) ? pv_line : {8{dw_word}};

// maintenance scan
logic  [DS+1:0] ms_i;                // set*4 + way

// table walk state
typedef enum logic [1:0] { TW_ROOT, TW_PTR, TW_PAGE, TW_IND } twl_t;
twl_t        tw_lvl;
logic [31:0] tw_va;
logic        tw_s, tw_wr, tw_pt, tw_i;   // FC2, write access, PLPA, I-side
logic [31:0] tw_cause;            // FSLW bits of a failed search (PTA PTB IL PF TWE LK)
logic [31:0] tw_da;               // descriptor address
logic [31:0] tw_d;                // descriptor
logic        tw_wp;               // accumulated write protect
logic        tw_fail, tw_berr;
logic [31:0] tw_pd;               // final page descriptor
logic        tw_use;              // the data access's search is done: its
atce_t       tw_e;                // ... entry (or failure) for the access,
                                  // whether or not the ATC took it

wire [6:0] tw_ri = tw_va[31:25];
wire [6:0] tw_pi = tw_va[24:18];
wire [5:0] tw_gi = tc_p ? {1'b0, tw_va[17:13]} : tw_va[17:12];

// next aligned piece of an operand
function automatic logic [4:0] piece(input logic [31:0] address, input logic [2:0] left);
	if (address[1:0] == 2'b00 && left >= 3'd4) piece = {SIZ_L, 3'd4};
	else if (address[0] == 1'b0 && left >= 3'd2) piece = {SIZ_W, 3'd2};
	else piece = {SIZ_B, 3'd1};
endfunction

logic [1:0] bo_siz;
logic [2:0] bo_np;
assign {bo_siz, bo_np} = piece(bo_pa, bo_left);

// bytes of a read piece from the lanes, right aligned
function automatic logic [31:0] grab(input logic [31:0] d, input logic [2:0] n,
                                     input logic [1:0] a10);
	case (n)
		3'd1:    grab = {24'd0, d[31 - 8*a10 -: 8]};
		3'd2:    grab = {16'd0, a10[1] ? d[15:0] : d[31:16]};
		default: grab = d;
	endcase
endfunction

// the victim way of a set: the first invalid way, else the counter
function automatic logic [1:0] victim(input logic [3:0] valid, input logic [1:0] rr,
                                      input logic half);
	logic [1:0] v;
	v = half ? {1'b0, rr[0]} : rr;
	for (int i = 3; i >= 0; i--) if (!valid[i] && !(half && i >= 2)) v = 2'(i);
	victim = v;
endfunction

// a line targeted by a store still in EX/WB is never evicted
function automatic logic store_holds(input logic [DS-1:0] set, input logic [1:0] way,
                                     input mrec_t a, input mrec_t b);
	store_holds = (a.r.v && (a.r.mem == M_ST || a.r.mem == M_RMW) && a.x.hit &&
	               a.x.pa[DS+4:5] == set && a.x.way == way) ||
	              (b.r.v && (b.r.mem == M_ST || b.r.mem == M_RMW) && b.x.hit &&
	               b.x.pa[DS+4:5] == set && b.x.way == way);
endfunction

// FSLW of an access error (MC68060UM figure 8-6; the SIZE coding is the
// SIZ pins', see the package): the cause bits, LK, RW (2'b10 read, 2'b01
// write, 2'b11 read-modify-write), the size, TT (MOVE16 01, else normal:
// the 68060 reports MOVES as a normal access of its function code) and TM,
// the function code
function automatic logic [31:0] mk_fslw(input logic [31:0] cause, input logic lk,
                                        input logic [1:0] rw, input logic [1:0] msz,
                                        input logic [2:0] fc);
	logic [1:0] sz;
	case (msz)
		SZ_B: sz = 2'b01;
		SZ_W: sz = 2'b10;
		SZ_L: sz = 2'b00;
		default: sz = 2'b11;
	endcase
	// TT and TM as the access drives them (MOVES: table 4-2)
	mk_fslw = cause | (lk ? FSLW_LK : 32'd0) |
	          {7'd0, rw, sz, (msz == SZ_Q) ? TT_MOVE16 : fc_tt(fc), fc_tm(fc), 16'd0};
endfunction

//--------------------------------------------------------------------------
// WB fast store: a copyback store that hit, within one line
//--------------------------------------------------------------------------
wire wb_st   = m4.r.v && st_v && (m4.r.mem == M_ST || m4.r.mem == M_RMW);
wire wb_fast = wb_st && !m4.split && m4.x.ok && !m4.x.flt && m4.x.hit &&
               m4.x.cm == 2'b01 && dc_en && !m4.r.lock && (m4.r.msz != SZ_Q) &&
               (e_st == E_IDLE) && !e_wst_done;
wire  [31:0] wbf_word = lanes32(lalign(st_data, m4.r.msz), m4.r.a[1:0]);
wire  [31:0] wbf_be   = bmask(m4.r.a[4:0], nbytes(m4.r.msz));
assign wfm      = wb_fast && !sn_frz;
assign wfm_set  = m4.x.pa[DS+4:5];
assign wfm_way  = m4.x.way;
assign wfm_be   = wbf_be;
assign wfm_word = wbf_word;
assign forward_store = wfm && m4.x.pa[31:5] == m2_line && m4.x.way == m2.x.way;
assign load_words = forward_store ? mrg2(dq2, m2.r.a[4:2], wfm_be, wfm_word) : dq2;
always_ff @(posedge clk) dwp <= nreset && wfm;
// a copyback store across a line, both parts hits: the first part this
// cycle, the second the next (wfs_p1), without the engine
logic        wfs_p1;
wire wb_fs = wb_st && m4.split && m4.x.ok && !m4.x.flt && m4.x.hit && m4.x.cm == 2'b01 &&
             m4.x1.ok && !m4.x1.flt && m4.x1.hit && m4.x1.cm == 2'b01 && dc_en &&
             !m4.r.lock && (m4.r.msz != SZ_Q) && (e_st == E_IDLE) && !e_wst_done && !wfs_p1;
wire   [2:0] wfs_n0  = 3'(6'd32 - {1'b0, m4.r.a[4:0]});
wire  [31:0] wfs_acc = lalign(st_data, m4.r.msz);

// a fast load behind an older store to its line waits for it (merged into
// its copy) instead of taking the engine
wire fast_wait = m2.r.v && m2.fast && (hzf || (dw && !dwp && dw_set == m2.r.a[DS+4:5]));
// (not while an older store is in EX: it reaches WB, which has the engine
// first, before DC2's job -- the bus sees a store before a younger load's
// access, whatever the timing)
wire ex_st    = m3.r.v && (m3.r.mem != M_LD);
wire dc2_slow = m2.r.v && !fast_now && !fast_wait && !(st_simple && !e_job) && !e_dc2_done && !e_job &&
                !ex_st;
wire wb_slow  = wb_st && !wb_fast && !wb_fs && !wfs_p1 && !e_wst_done;

// store ready: the fast store answers in its own WB cycle (the engine's
// stores through the registered pulse)
logic st_rdy_r, st_fault_r;
assign st_rdy   = st_rdy_r || (wb_fast && !sn_frz) || (wfs_p1 && m4.x1.hit && !sn_frz);
assign st_fault = st_rdy_r && st_fault_r;

//--------------------------------------------------------------------------
// store buffer: a four-entry FIFO of bus write cycles (one entry per cycle,
// up to four bytes) for writes to write-through and noncachable imprecise
// pages while CACR.ESB is set.  The WB store completes once its pieces
// are in; the buffer then writes them out ahead of every other bus cycle
// of the DMU, and so ahead of the fetch's too (it is the BIU's first
// client), as 5.10 requires: no other bus cycle passes a buffered write.
// A TEA on one is recorded (sb_err) and the rest still go out (8.4.6).
//--------------------------------------------------------------------------
typedef struct packed {
	logic [31:0] pa;
	logic  [2:0] n;           // bytes: 1, 2 or 4 (an aligned bus cycle)
	logic [31:0] wd;          // left aligned
	logic  [1:0] tt;
	logic  [2:0] tm;
	logic  [1:0] upa;
	logic        ci;
} sbent_t;
localparam int SBN = 2;           // store buffer entries (the 68060 has 4: 150 ALMs more)
sbent_t      sb [SBN];
wire sbent_t sb_head = sb[0];
logic  [2:0] sb_n;
logic        sel_q;               // the BIU saw the store buffer's request last cycle
logic        own_sb;              // the transaction in progress is the buffer's
logic        sb_fly;              // the head is on the bus (granted, not done)
wire         sb_room = (sb_n < 3'(SBN));
wire         sb_push = (e_st == E_SB) && sb_room;
// present the head while it is not on the bus already (the BIU may start
// again in the clock its done comes); the engine's request waits while the
// buffer holds anything, so no bus cycle of the engine passes a write
wire         sb_sel  = (sb_n != 3'd0) && !sb_fly;
// (a buffered write on the bus: more writes behind it, or the engine's)
assign       bi_more = sb_fly && (sb_n > 3'd1 || b_req);
wire         sb_pop  = own_sb && (bi_done || bi_err);
assign       sb_empty = (sb_n == 3'd0);
// a TEA on a buffered write (SBE) or on a push (PBE): recorded, reported
// as an access error once the buffers are empty (MC68060UM 8.4.6)
logic        sbe_r, pbe_r;
assign       sb_err  = sbe_r || pbe_r;
assign       sb_fslw = (sbe_r ? FSLW_SBE : 32'd0) | (pbe_r ? FSLW_PBE : 32'd0);

// the engine's view of the BIU port
logic        b_req;
busreq_t     b_breq;
logic [255:0] b_wdata;
wire         b_gnt    = bi_gnt && !sel_q;
wire         b_done   = bi_done && !own_sb;
wire         b_err    = bi_err && !own_sb;
wire         b_rvalid = bi_rvalid && !own_sb;

always_comb begin
	bi_req   = sb_sel || (b_req && sb_n == 3'd0);
	bi_breq  = b_breq;
	bi_wdata = b_wdata;
	// (the head stays presented while it is on the bus: the BIU reads its
	// data again for a retry or the extra write hold)
	if (sb_sel || sb_fly) begin
		bi_breq       = '0;
		bi_breq.addr  = sb_head.pa;
		bi_breq.siz   = (sb_head.n == 3'd4) ? SIZ_L : (sb_head.n == 3'd2) ? SIZ_W : SIZ_B;
		bi_breq.rd    = 1'b0;
		bi_breq.tt    = sb_head.tt;
		bi_breq.tm    = sb_head.tm;
		bi_breq.upa   = sb_head.upa;
		bi_breq.ci    = sb_head.ci;
		bi_wdata      = {224'd0, (sb_head.n == 3'd1) ? {4{sb_head.wd[31:24]}} :
		                        (sb_head.n == 3'd2) ? {2{sb_head.wd[31:16]}} : sb_head.wd};
	end
end

always_ff @(posedge clk) begin
	if (!nreset) begin
		sb_n <= '0; sel_q <= 1'b0; own_sb <= 1'b0; sb_fly <= 1'b0; sbe_r <= 1'b0;
		for (int i = 0; i < SBN; i++) sb[i] <= '0;
	end
	else begin
		logic [2:0] n;
		n = sb_n;
		sel_q <= sb_sel;
		if (bi_gnt) begin
			own_sb <= sel_q;
			sb_fly <= sel_q;
		end
		if (sb_pop) sb_fly <= 1'b0;
		if (sb_pop) begin
			for (int i = 0; i < SBN - 1; i++) sb[i] <= sb[i + 1];
			n = n - 3'd1;
			if (bi_err) sbe_r <= 1'b1;
		end
		if (sb_push) begin
			sbent_t e;
			e.pa  = bo_pa;
			e.n   = bo_np;
			e.wd  = bo_wd;
			e.tt  = bo.tt;
			e.tm  = bo.tm;
			e.upa = bo.upa;
			e.ci  = bo.ci;
			sb[n[$clog2(SBN)-1:0]] <= e;
			n = n + 3'd1;
		end
		sb_n <= n;
		if (sb_err_ack) sbe_r <= 1'b0;
	end
end

// a failed line fill: the long words of the line the access needs (this
// part's bytes e_va[4:0] .. +e_n-1) all arrived -- a load can complete
// from them; a store needs none from memory, only that the fill started
wire  [4:0] fill_last = e_va[4:0] + {2'd0, e_n} - 5'd1;
wire  [7:0] fill_need = (8'hff << e_va[4:2]) & (8'hff >> (3'd7 - fill_last[4:2]));
wire        fill_late_ok = (m2.r.mem == M_ST) ? (bo_got != 8'd0)
                                              : ((fill_need & ~bo_got) == 8'd0);

//--------------------------------------------------------------------------
// BIU request from the engine's bus step
//--------------------------------------------------------------------------
logic e_breq;
always_comb begin
	b_req  = e_breq;
	b_breq = '0;
	// acknowledge cycles (TT=3): IACK at $FFFFFFFF, a byte, TM = the level;
	// the breakpoint acknowledge (a byte read at 0) and the LPSTOP
	// broadcast (a word write at $FFFFFFFE) have TM = 0
	b_breq.addr  = (bo.ack == 2'd1) ? 32'hFFFF_FFFF : bo_pa;
	b_breq.siz   = (bo.ack == 2'd1) ? SIZ_B : bo.line ? SIZ_LINE : bo_siz;
	b_breq.rd    = bo.rd;
	b_breq.tt    = (bo.ack != 2'd0) ? TT_ACK : bo.tt;
	b_breq.tm    = (bo.ack == 2'd1) ? iack_lvl : (bo.ack != 2'd0) ? 3'd0 : bo.tm;
	b_breq.tln   = bo.tln;
	b_breq.upa   = bo.upa;
	b_breq.ci    = bo.ci;
	b_breq.lock  = bo.lock;
	b_breq.locke = bo.locke && !bo.rd && (bo.line || bo_left == bo_np);
	// (the LPSTOP broadcast drives D31-D16 high, the new SR on D15-D0)
	b_wdata      = bo.line ? bo_line :
	               {224'd0, (bo.ack == 2'd3) ? {16'hFFFF, bo_wd[31:16]} :
	                       (bo_np == 3'd1) ? {4{bo_wd[31:24]}} :
	                       (bo_np == 3'd2) ? {2{bo_wd[31:16]}} : bo_wd};
end

// (a stale lookup waits the clock its set is read again, rather than
// sending its uop to the engine's general path: after a miss the loads
// behind it would otherwise each take that path, every one keeping the
// engine busy for the next)
assign dm_hold1 = sn_frz || steal || steal_q || (m1.v && m1_stale) ||
                  (e_st != E_IDLE && e_st != E_W_START &&
                   e_st != E_W_PART && e_st != E_W_DONE && e_st != E_SB);

// the engine's operand bytes, one extractor for its states: E_SP_3 the
// rest of a split load from the stolen read, E_S_ACT from the line a fill
// delivered (bo_line), E_S_RD2 from the read way
wire  [2:0]  sp_n0    = 3'(6'd32 - {1'b0, m2.r.a[4:0]});
wire         etk_sp   = (e_st == E_SP_3);
wire [255:0] etk_line = (e_st == E_S_ACT) ? bo_line : dq_rn[e_x.way];
wire  [4:0]  etk_o    = etk_sp ? 5'd0 : e_va[4:0];
wire  [2:0]  etk_n    = etk_sp ? 3'(nbytes(m2.r.msz) - sp_n0) : e_n;
wire [31:0]  etk      = take(etk_line, etk_o, etk_n);

always_ff @(posedge clk) begin
	// a store's answer is kept until WB takes it: WB can be held in the
	// cycle it comes (sb_wait: an interrupt due while older stores are
	// buffered), and e_wst_done keeps the engine from doing the store again
	// -- a pulse there was lost and WB waited for it forever
	if (adv_wb || !wb_st) st_rdy_r <= 1'b0;
	mt_done   <= 1'b0;
	lkend     <= 1'b0;
	iack_end  <= 1'b0;
	iw_done   <= 1'b0;
	atc_wr    <= 1'b0;
	atc_fall  <= 1'b0;
	atc_fpage <= 1'b0;
	iatc_flush_all  <= 1'b0;
	iatc_flush_page <= 1'b0;
	iatc_wr   <= 1'b0;
	tw_b      <= 1'b0;
	dw        <= 1'b0;
	steal_q   <= steal;

	if (!nreset) begin
		m1 <= '0; m2 <= '0; m3 <= '0; m4 <= '0;
		// (reset leaves the cache alone -- tags, valid and dirty state, data,
		// 5.3: its valid and dirty bits have their power-up values from
		// their initial blocks; CINVA clears it when the software asks)
		e_st <= E_IDLE; e_ret <= E_IDLE; e_sret <= E_IDLE; e_wret <= E_IDLE;
		e_dc2_done <= 1'b0; e_wst_done <= 1'b0;
		e_ldata <= '0; e_flt <= 1'b0; e_faddr <= '0; e_fslw <= '0;
		e_part <= 1'b0; e_x <= '0; e_va <= '0; e_n <= '0; e_acc <= '0; e_fromline <= 1'b0; e_fillhit <= 1'b0;
		e_breq <= 1'b0;
		bo <= '0; bo_wd <= '0; bo_line <= '0; bo_err <= 1'b0; bo_rd <= '0;
		bo_avec <= 1'b0; bo_tci <= 1'b0; bo_left <= '0; bo_pn <= '0; bo_pa <= '0;
		steal <= 1'b0; st_la <= '0; st_fc2 <= 1'b0; st_set <= '0;
		f_set <= '0; f_way <= '0; f_tag <= '0;
		pv_v <= 1'b0; pv_line <= '0; pv_lpa <= '0; pv_dirty <= 1'b0; pv_tln <= '0; pv_keep <= 1'b0;
		mv_line <= '0;
		ms_i <= '0;
		sc_set <= '0; sc_lv <= '0; sc_ld <= '0;
		tw_lvl <= TW_ROOT; tw_va <= '0; tw_s <= 1'b0; tw_wr <= 1'b0; tw_pt <= 1'b0; tw_cause <= '0;
		tw_i <= 1'b0; tw_da <= '0; tw_d <= '0; tw_wp <= 1'b0; tw_fail <= 1'b0;
		tw_berr <= 1'b0; tw_pd <= '0; tw_upd <= 1'b0; tw_hw <= 4'd0; tw_use <= 1'b0; tw_e <= '0;
		iw_cause <= '0;
		tset_b <= '0; tway_b <= '0; twd_b <= '0;
		dw_set <= '0; dw_way <= '0; dw_be <= '0; dw_src <= '0; dw_word <= '0;
		ic_inv <= 1'b0; ic_inv_scope <= '0; ic_inv_pa <= '0;
		rrc <= 2'd0;
		st_fault_r <= 1'b0; st_fslw <= '0; st_faddr <= '0;
		mt_pa <= '0; mt_fault <= 1'b0; mt_fslw <= '0;
		lkend <= 1'b0;
		iack_end <= 1'b0;
		atc_wla <= '0; atc_wfc2 <= 1'b0; atc_went <= '0; atc_fng <= 1'b0;
		iatc_flush_ng <= 1'b0; iatc_flush_la <= '0; iatc_flush_fc2 <= 1'b0;
		iatc_wla <= '0; iatc_wfc2 <= 1'b0; iatc_went <= '0;
		iw_ent <= '0;
		e_kill <= 1'b0;
		sp_dw  <= 1'b0;
		sp_job <= 1'b0;
		wfs_p1 <= 1'b0;
		e_job <= 1'b0;
		m1_stale <= 1'b0;
		sn_ph <= SN_IDLE; sn_src <= '0; sn_way <= '0; bo_cancel <= 1'b0; bo_later <= 1'b0; pbe_r <= 1'b0;
		bo_ingnt <= 1'b0; sn_pvm <= 1'b0; sn_bom <= 1'b0;
		sn_look <= 1'b0; sn_hit <= 1'b0; sn_dirty <= 1'b0;
		clr_i   <= '0;
		clr_rst <= 1'b0;
	end
	else begin
		// the valid/dirty write port: at most one writer per cycle (the
		// WB fast store runs only with the engine idle, the snoop port
		// only with it frozen), applied at the end of this block
		logic [DS-1:0] vp_set;
		logic [3:0] vp_wm;               // ways written
		logic       vp_lwe, vp_lv;       // valid: write, value
		logic       vp_dwe, vp_dv;       // dirty: write, value
		vp_set = '0; vp_wm = '0; vp_lwe = 1'b0; vp_lv = 1'b0;
		vp_dwe = 1'b0; vp_dv = 1'b0;

		//--------------------------------------------------------------
		// stage records
		//--------------------------------------------------------------
		if (adv_ag) begin
			m1.v       <= dm_req;
			m1.a       <= dm_va;
			m1.mem     <= dm_mem;
			m1.msz     <= dm_msz;
			m1.fc      <= dm_fc;
			m1.lock    <= dm_lock;
			m1.locke   <= dm_locke;
			m1.smode   <= dm_super;
			m1.mapped  <= dm_mapped;
			m1.noalloc <= dm_noalloc;
			m1.ack     <= dm_ack;
			m1_tp      <= transp_of(dm_va, dm_super, dm_fc, dm_ack);
			m1_aset    <= tc_p ? dm_va[16:13] : dm_va[15:12];
			m1_stale   <= (dw && dw_src != 2'd0 && dw_set == dm_va[DS+4:5]) || !e_quiet;
		end
		else begin
			if (adv_dc1) m1.v <= 1'b0;
			m1_tp <= transp_of(m1.a, m1.smode, m1.fc, m1.ack);
			m1_aset <= tc_p ? m1.a[16:13] : m1.a[15:12];
			if ((dw && dw_src != 2'd0 && dw_set == m1.a[DS+4:5]) || !e_quiet) m1_stale <= 1'b1;
			// held, the RAMs and the ATC read DC1's own set again every
			// clock (la_alt): a clock with the engine quiet and no write to
			// that set makes the lookup good again from the next one
			else if (!steal && !sn_rset) m1_stale <= 1'b0;
		end

		if (adv_dc1) begin
			m2.r     <= m1;
			m2.x     <= x_dc1;
			m2.split <= m1_split;
			m2.x1    <= '0;
			m2.fast  <= m1_fast && !m1_stale && !(dw && dw_src != 2'd0 && dw_set == m1.a[DS+4:5]) &&
			            (e_st == E_IDLE);
			// (a store reads nothing: the copy's state does not matter; its
			// first part's lookup is trusted as the general path does)
			m2.sfast <= m1_sfast && (m1.mem == M_ST ||
			            (!m1_stale && !(dw && dw_src != 2'd0 && dw_set == m1.a[DS+4:5]) &&
			             (e_st == E_IDLE)));
		end
		else begin
			if (adv_dc2) m2.r.v <= 1'b0;
			if ((dw && dw_src != 2'd0 && dw_set == m2.r.a[DS+4:5]) || (e_st != E_IDLE)) m2.fast <= 1'b0;
			// its own split lookup (a read) leaves the copy as it was
			if (((dw && dw_src != 2'd0 && dw_set == m2.r.a[DS+4:5]) || !e_quiet) && m2.r.mem != M_ST)
				m2.sfast <= 1'b0;
		end

		if (adv_dc2) begin
			m3 <= m2;
			e_dc2_done <= 1'b0;
		end
		else if (adv_ex) m3.r.v <= 1'b0;

		if (adv_ex) m4 <= m3;
		else if (adv_wb) m4.r.v <= 1'b0;

		if (adv_wb) e_wst_done <= 1'b0;

		//--------------------------------------------------------------
		// the WB fast store
		//--------------------------------------------------------------
		if (wb_fast && !sn_frz) begin
			dw      <= 1'b1;
			dw_set  <= m4.x.pa[DS+4:5];
			dw_way  <= m4.x.way;
			dw_be   <= wbf_be;
			dw_src  <= 2'd0;
			dw_word <= wbf_word;
			vp_set = m4.x.pa[DS+4:5]; vp_wm[m4.x.way] = 1'b1; vp_dwe = 1'b1; vp_dv = 1'b1;
			// answered this cycle: kept only if WB does not move
			st_rdy_r   <= !adv_wb;
			st_fault_r <= 1'b0;
			e_wst_done <= !adv_wb;
		end
		if (wb_fs && !sn_frz) begin
			dw      <= 1'b1;
			dw_set  <= m4.x.pa[DS+4:5];
			dw_way  <= m4.x.way;
			dw_be   <= bmask(m4.r.a[4:0], wfs_n0);
			dw_src  <= 2'd0;
			dw_word <= lanes32(wfs_acc, m4.r.a[1:0]);
			vp_set = m4.x.pa[DS+4:5]; vp_wm[m4.x.way] = 1'b1; vp_dwe = 1'b1; vp_dv = 1'b1;
			wfs_p1  <= 1'b1;
		end
		if (wfs_p1 && !sn_frz) begin
			wfs_p1 <= 1'b0;
			if (m4.x1.hit) begin
				dw      <= 1'b1;
				dw_set  <= m4.x1.pa[DS+4:5];
				dw_way  <= m4.x1.way;
				dw_be   <= bmask(5'd0, nbytes(m4.r.msz) - wfs_n0);
				dw_src  <= 2'd0;
				dw_word <= lanes32(wfs_acc << (8 * wfs_n0), 2'd0);
				vp_set = m4.x1.pa[DS+4:5]; vp_wm[m4.x1.way] = 1'b1; vp_dwe = 1'b1; vp_dv = 1'b1;
				st_rdy_r   <= !adv_wb;
				st_fault_r <= 1'b0;
				e_wst_done <= !adv_wb;
			end
			else begin
				// a snoop took the second line in between: the engine
				// writes the second part (as its own access would)
				e_part <= 1'b1;
				e_va   <= {m4.r.a[31:5] + 27'd1, 5'd0};
				e_x    <= m4.x1;
				e_n    <= nbytes(m4.r.msz) - wfs_n0;
				e_acc  <= wfs_acc << (8 * wfs_n0);
				bo_err <= 1'b0;
				e_st   <= E_W_PART;
			end
		end

		//--------------------------------------------------------------
		// engine (frozen while the snooper has the cache)
		//--------------------------------------------------------------
		if (!sn_frz)
		case (e_st)
		E_IDLE: begin
			steal <= 1'b0;
			if (wfs_p1)
				;                       // a split WB store's second part next
			else if (mt_v && !mt_done)
				e_st <= E_M_START;
			else if (wb_slow)
				e_st <= E_W_START;
			else if ((dc2_slow || (e_job && m2.r.v && !e_dc2_done)) && !kill_now)
				e_st <= E_S_START;
			else if (iw_req && !iw_done) begin
				tw_va <= iw_va; tw_s <= iw_fc2; tw_wr <= 1'b0; tw_pt <= 1'b0; tw_i <= 1'b1;
				e_ret <= E_I_DONE;
				e_st  <= E_TW_START;
			end
		end

		//==============================================================
		// DC2 slow path
		//==============================================================
		E_S_START: begin
			e_kill <= 1'b0;
			e_job  <= 1'b1;
			e_part <= 1'b0;
			e_va   <= m2.r.a;
			e_x    <= m2.x;
			e_acc  <= '0;
			e_flt  <= 1'b0;
			e_fromline <= 1'b0;
			e_fillhit  <= 1'b0;
			e_n    <= m2.split ? 3'(6'd32 - {1'b0, m2.r.a[4:0]}) : nbytes(m2.r.msz);
			sp_dw  <= 1'b0;
			sp_job <= m2.sfast;
			if (m2.sfast) begin
				// a load across a line, its first part a hit held in DC2's
				// copy: look the next line up (translation, tags and data
				// at once through the stolen ports)
				steal  <= 1'b1;
				st_la  <= {m2.r.a[31:5] + 27'd1, 5'd0};
				st_fc2 <= m2.r.smode;
				st_set <= m2.r.a[DS+4:5] + 1'b1;
				e_st   <= E_SP_W;
			end
			else
				e_st   <= m2.x.ok ? E_S_ACT : E_S_XL;
		end
		E_SP_W: e_st <= E_SP_2;         // the RAMs register the stolen address
		E_SP_3: begin
			logic [2:0] n0;
			n0 = 3'(6'd32 - {1'b0, m2.r.a[4:0]});
			if (!e_kill && m2.sfast && m2.r.mem == M_ST && e_x.ok && !e_x.flt && !e_x.walk &&
			    e_x.hit && e_x.cm == 2'b01) begin
				// a copyback store across a line: both parts hit, nothing
				// to read; WB writes them
				m2.x1 <= e_x;
				e_st  <= E_S_DONE;
			end
			else if (!e_kill && m2.sfast && m2.r.mem == M_LD && e_x.ok && !e_x.flt && !e_x.walk &&
			    e_x.hit && !e_x.cm[1] &&
			    !hz && !st_line(m3, e_x.pa[31:5]) && !st_line(m4, e_x.pa[31:5]) &&
			    !sp_dw && !(dw && (dw_set == m2.r.a[DS+4:5] || dw_set == st_set))) begin
				// the first part from DC2's copy, the rest from the stolen read
				// (DC2's bytes are fast_data's: its low bytes, past the
				// line, give way to the stolen read's)
				e_acc <= (fast_data & ~((32'd1 << (8 * (nbytes(m2.r.msz) - n0))) - 32'd1)) |
				         etk;
				m2.x1 <= e_x;
				e_st  <= E_S_DONE;
			end
			else begin
				steal  <= 1'b0;
				sp_job <= 1'b0;
				e_x    <= m2.x;
				e_st   <= m2.x.ok ? E_S_ACT : E_S_XL;
			end
		end
		E_SP_2: begin
			xres_t x;
			x  = xlate({m2.r.a[31:5] + 27'd1, 5'd0}, m2.r.smode, (m2.r.mem != M_LD),
			           fc_tt(m2.r.fc) == TT_ALT, m2.r.mapped, atc_hit, atc_e,
			           tq_a[0], tq_a[1], tq_a[2], tq_a[3], lve_q);
			// the second part's translation and lookup, registered (the
			// decision and the data next cycle; the RAM keeps reading the
			// stolen set)
			e_x  <= x;
			e_st <= E_SP_3;
		end
		E_S_XL: begin
			// look the current part up (translation and tags) via the
			// stolen ports; one cycle for the RAM and ATC reads
			steal  <= 1'b1;
			st_la  <= e_va;
			st_fc2 <= m2.r.smode;
			st_set <= e_va[DS+4:5];
			e_st   <= E_S_XLW;
		end
		E_S_XLW: e_st <= E_S_XL2;      // the RAMs register the stolen address
		E_S_XL2: begin
			xres_t x;
			// after a search: its result, not the ATC's (a failed search
			// leaves no entry, nor does one in the no-allocate mode)
			x = xlate(e_va, m2.r.smode, (m2.r.mem != M_LD), fc_tt(m2.r.fc) == TT_ALT, m2.r.mapped,
			          atc_hit || tw_use,
			          tw_use ? tw_e : atc_e, tq_a[0], tq_a[1], tq_a[2], tq_a[3], lve_q);
			if (tw_use && tw_fail) begin
				x.ok  = 1'b1;
				x.flt = 1'b1;
				x.hit = 1'b0;
				x.why = tw_cause;
			end
			tw_use <= 1'b0;
			if (m2.r.ack != 2'd0) begin
				x    = '0;
				x.ok = 1'b1;
				x.pa = e_va;
				x.cm = 2'b10;
			end
			if (x.walk && e_kill) begin
				// the uop was discarded: no search for it
				steal  <= 1'b0;
				e_job  <= 1'b0;
				tw_use <= 1'b0;
				e_st   <= E_IDLE;
			end
			else if (x.walk && (st_older || dm_older)) begin
				// a table search only for the oldest instruction: older
				// stores first (they need the engine at WB), and nothing
				// older may discard the access after its search has set
				// history bits or met a bus error: retry
				steal <= 1'b0;
				e_st  <= E_IDLE;
			end
			else if (x.walk) begin
				tw_va <= e_va; tw_s <= m2.r.smode; tw_wr <= (m2.r.mem != M_LD);
				tw_pt <= 1'b0; tw_i <= 1'b0;
				tw_upd <= atc_hit;          // a first write: the entry's M
				tw_hw  <= atc_hv;           // (its way: the install rewrites it)
				e_ret <= E_S_XL;            // look up again after the walk
				e_st  <= E_TW_START;
			end
			else begin
				e_x  <= x;
				e_st <= E_S_ACT;
			end
		end
		E_S_ACT: if (e_kill) begin
			// the uop was discarded (no bus operation is in flight here)
			steal <= 1'b0;
			e_job <= 1'b0;
			e_st  <= E_IDLE;
		end
		else begin
			logic cach, alloc, rd, move16;
			move16 = (m2.r.msz == SZ_Q);
			cach   = dc_en && !e_x.cm[1] && !m2.r.lock && (m2.r.ack == 2'd0) && !move16;
			alloc  = cach && !m2.r.noalloc && !dc_nad;
			rd     = (m2.r.mem == M_LD) || (m2.r.mem == M_RMW);
			if (e_x.flt) begin
				e_flt   <= 1'b1;
				// FA is the operand's first byte even when a later part
				// faulted; MA marks an ATC fault on the second page
				e_faddr <= m2.r.a;
				e_fslw  <= mk_fslw(e_x.why, m2.r.lock, m2_rw, m2.r.msz, m2.r.fc) |
				           (e_part ? FSLW_MA : 32'd0);
				e_st    <= E_S_DONE;
			end
			else if (e_fillhit) begin
				// the fill installed the line (f_way) and it is in bo_line:
				// the operand from it, the part now a hit in that way
				e_acc     <= (e_acc << (8 * e_n)) | etk;
				e_fillhit <= 1'b0;
				e_x.hit   <= 1'b1;
				e_x.way   <= f_way;
				e_st      <= E_S_NEXT;
			end
			else if (e_fromline) begin
				// an inhibited fill delivered the line: the operand from it
				e_acc <= (e_acc << (8 * e_n)) | etk;
				e_fromline <= 1'b0;
				e_x.hit <= 1'b0;
				e_x.cm  <= 2'b11;
				e_st    <= E_S_NEXT;
			end
			else if (rd && !e_part && (m2.r.ack == 2'd0) && (e_x.cm[1] || m2.r.lock) && dm_older) begin
				// a serialized read (a noncachable serialized page, or a
				// locked access) waits until every earlier instruction has
				// completed: pending writes are on the bus first, and
				// nothing older can abort the instruction after the read
				// (MC68040UM 4.3.2, 7.7).  So does any cache-inhibited
				// read: the 68040 never reads a device on a path an older
				// instruction then discards (a mispredicted branch, a
				// serializing MOVEC) -- such a read cannot be taken back.
				// Retry from the start.
				steal <= 1'b0;
				e_st  <= E_IDLE;
			end
			else if (move16 && m2.r.mem == M_LD && e_x.hit && dc_en) begin
				// MOVE16 source hit: read from the cache, no allocation
				e_st <= E_S_RD;
			end
			else if (move16 && m2.r.mem == M_ST) begin
				// MOVE16 destination: a write hit invalidates the line (the
				// write replaces all of it) -- unless the data cache is
				// disabled, which leaves its contents alone (5.3)
				if (e_x.hit && dc_en) begin
					vp_set = e_va[DS+4:5]; vp_wm[e_x.way] = 1'b1;
					vp_lwe = 1'b1; vp_lv = 1'b0; vp_dwe = 1'b1; vp_dv = 1'b0;
					e_x.hit <= 1'b0;
				end
				e_st <= E_S_NEXT;
			end
			else if (m2.r.mem == M_ST) begin
				// a store: a copyback miss allocates the line for WB
				if (alloc && e_x.cm == 2'b01 && !e_x.hit) begin
					f_set  <= e_va[DS+4:5];
					f_tag  <= e_x.pa[31:DS+5];
					f_way  <= victim(lve_q, rrc, dc_foc);
					e_sret <= E_S_XL;
					e_st   <= E_FILL;
				end
				else e_st <= E_S_NEXT;
			end
			else if (cach && e_x.hit && rd) begin
				// older stores to this line must reach the RAM first: give
				// the engine back to them and retry (the line of the part
				// being read: a split's second part has its own)
				if (e_part ? (st_line(m3, e_x.pa[31:5]) || st_line(m4, e_x.pa[31:5])) : hz) begin
					steal <= 1'b0; e_st <= E_IDLE;
				end
				else if (e_x.cm == 2'b00 && ld_q[e_x.way]) begin
					// a write-through read hit on a dirty line: the line is
					// pushed and stays valid (MC68060UM 5.5.3), then read
					f_set   <= e_va[DS+4:5];
					f_way   <= e_x.way;
					pv_keep <= 1'b1;
					e_sret  <= E_S_ACT;
					e_st    <= E_PUSHV;
				end
				else e_st <= E_S_RD;
			end
			else if (alloc && rd && !e_x.hit &&
			         (e_part ? (st_line(m3, e_x.pa[31:5]) || st_line(m4, e_x.pa[31:5])) : hz)) begin
				// an older store to this line has not reached memory yet
				steal <= 1'b0;
				e_st  <= E_IDLE;
			end
			else if (alloc && rd && !e_x.hit) begin
				f_set  <= e_va[DS+4:5];
				f_tag  <= e_x.pa[31:DS+5];
				f_way  <= victim(lve_q, rrc, dc_foc);
				e_sret <= E_S_XL;
				e_st   <= E_FILL;
			end
			else if (rd) begin
				// cache inhibited, no-allocate miss, locked, MOVE16 miss,
				// IACK: a matching line is pushed (if dirty) and invalidated
				// first (5.4.2, 5.7.2); the bus access goes in program order.
				// With the data cache disabled (CACR.EDC clear, CDIS) the
				// cache's contents are left alone (5.3)
				if (e_x.hit && dc_en && (m2.r.lock || e_x.cm[1] || move16)) begin
					f_set  <= e_va[DS+4:5];
					f_way  <= e_x.way;
					pv_keep <= 1'b0;
					e_sret <= E_S_ACT;
					e_x.hit <= 1'b0;
					e_st   <= E_PUSHV;
				end
				else if ((m3.r.v && m3.r.mem != M_LD) || (m4.r.v && m4.r.mem != M_LD)) begin
					// older stores go to the bus first (program order): the
					// engine is theirs until they are done, then retry
					steal <= 1'b0;
					e_st  <= E_IDLE;
				end
				else begin
					bo.line  <= move16;
					bo.rd    <= 1'b1;
					bo.tt    <= move16 ? TT_MOVE16 : fc_tt(m2.r.fc);
					bo.tm    <= fc_tm(m2.r.fc);
					bo.upa   <= e_x.upa;
					bo.ci    <= e_x.cm[1];
					bo.lock  <= m2.r.lock;
					bo.locke <= 1'b0;
					bo.ack   <= m2.r.ack;
					bo.tln   <= 2'd0;
					bo_pa    <= move16 ? {e_x.pa[31:4], 4'd0} : e_x.pa;
					bo_left  <= move16 ? 3'd4 : e_n;
					e_ret    <= E_S_BUSD;
					e_st     <= E_BUS;
				end
			end
			else e_st <= E_S_NEXT;
		end
		E_S_RD: begin
			// read the line through the stolen data port
			steal  <= 1'b1;
			st_set <= e_va[DS+4:5];
			e_st   <= E_S_RDW;
		end
		E_S_RDW: e_st <= E_S_RD2;
		E_S_RD2: begin
			if (m2.r.msz == SZ_Q) mv_line <= dq_rn[e_x.way];
			else e_acc <= (e_acc << (8 * e_n)) | etk;
			e_st <= E_S_NEXT;
		end
		E_S_BUSD: begin
			// the bus read finished
			// (an acknowledge cycle's TEA is no access error: IACK takes the
			// spurious vector, BKPT the illegal instruction exception)
			if (bo_err && (m2.r.ack == 2'd0)) begin
				// MA: the fault on the second or later access of a
				// misaligned operand (8.4.4.3), the next line's part or a
				// later bus cycle of this one; FA stays the first byte
				e_flt   <= 1'b1;
				e_faddr <= m2.r.a;
				// (TTR: the access is mapped by a TTR, 8.4.4 -- a bus
				// error too; the translation's why carries it)
				e_fslw  <= mk_fslw(FSLW_RE, m2.r.lock, m2_rw, m2.r.msz, m2.r.fc) |
				           ((e_part || bo_later) ? FSLW_MA : 32'd0) | (e_x.why & FSLW_TTR);
				e_st    <= E_S_DONE;
			end
			else begin
				if (m2.r.ack == 2'd1)
					// IACK: [7:0] vector, [8] AVEC, [9] TEA = spurious
					e_acc <= {22'd0, bo_err, bo_avec && !bo_err, bo_rd[7:0]};
				else if (m2.r.msz == SZ_Q)
					mv_line <= bo_line;
				else
					e_acc <= (e_acc << (8 * e_n)) | bo_rd;
				e_st <= E_S_NEXT;
			end
		end
		E_S_NEXT: begin
			if (m2.split && !e_part) begin
				m2.x   <= e_x;                 // part 0, for WB
				e_part <= 1'b1;
				e_va   <= {m2.r.a[31:5] + 27'd1, 5'd0};
				e_n    <= nbytes(m2.r.msz) - e_n;
				e_st   <= E_S_XL;
			end
			else begin
				if (m2.split) m2.x1 <= e_x; else m2.x <= e_x;
				e_st <= E_S_DONE;
			end
		end
		E_S_DONE: begin
			e_job      <= 1'b0;
			e_dc2_done <= !e_kill;
			e_ldata    <= e_acc;
			steal      <= 1'b0;
			e_st       <= E_IDLE;
		end

		//==============================================================
		// WB store through the engine (write-through, cache-inhibited,
		// locked, split, MOVE16)
		//==============================================================
		E_W_START: begin
			e_part <= 1'b0;
			e_acc  <= lalign(st_data, m4.r.msz);
			e_va   <= m4.r.a;
			e_x    <= m4.x;
			e_n    <= m4.split ? 3'(6'd32 - {1'b0, m4.r.a[4:0]}) : nbytes(m4.r.msz);
			bo_err <= 1'b0;
			e_st   <= E_W_PART;
		end
		E_W_PART: begin
			logic [31:0] be; logic upd;
			be  = bmask(e_va[4:0], e_n);
			upd = e_x.hit && dc_en && !e_x.cm[1] && !m4.r.lock && (m4.r.msz != SZ_Q);
			if (e_x.hit && dc_en && (m4.r.lock || e_x.cm[1])) begin
				// a locked write bypasses the cache (5.2), a cache-inhibited
				// one too (5.4.2, 5.7.2): a line it hits is pushed if dirty
				// and invalidated before the bus write -- unless the data
				// cache is disabled, which leaves its contents alone (5.3)
				f_set   <= e_va[DS+4:5];
				f_way   <= e_x.way;
				pv_keep <= 1'b0;
				e_x.hit <= 1'b0;
				e_sret  <= E_W_PART;
				e_st    <= E_PUSHV;
			end
			else if (upd && e_x.cm == 2'b00 && ld_q[e_x.way]) begin
				// a write-through write hit on a dirty line: the line is
				// pushed first, staying valid (MC68060UM 5.5.4)
				f_set   <= e_va[DS+4:5];
				f_way   <= e_x.way;
				pv_keep <= 1'b1;
				e_sret  <= E_W_PART;
				e_st    <= E_PUSHV;
			end
			else begin
			if (upd) begin
				dw      <= 1'b1;
				dw_set  <= e_va[DS+4:5];
				dw_way  <= e_x.way;
				dw_be   <= be;
				dw_src  <= 2'd0;
				dw_word <= lanes32(e_acc, e_va[1:0]);
				if (e_x.cm == 2'b01)
					if (be != 32'd0) begin
						vp_set = e_va[DS+4:5]; vp_wm[e_x.way] = 1'b1; vp_dwe = 1'b1; vp_dv = 1'b1;
					end
			end
			if (upd && e_x.cm == 2'b01) begin
				e_st <= E_W_DONE;            // copyback: no bus write
			end
			else begin
				bo.line  <= (m4.r.msz == SZ_Q);
				bo.rd    <= 1'b0;
				bo.tt    <= (m4.r.msz == SZ_Q) ? TT_MOVE16 : fc_tt(m4.r.fc);
				bo.tm    <= fc_tm(m4.r.fc);
				bo.upa   <= e_x.upa;
				bo.ci    <= e_x.cm[1];
				bo.lock  <= m4.r.lock;
				bo.locke <= m4.r.locke && (!m4.split || e_part);
				bo.ack   <= m4.r.ack;
				bo.tln   <= 2'd0;
				bo_pa    <= (m4.r.msz == SZ_Q) ? {e_x.pa[31:4], 4'd0} : e_x.pa;
				bo_left  <= (m4.r.msz == SZ_Q) ? 3'd4 : e_n;
				bo_wd    <= e_acc;
				bo_line  <= mv_line;
				e_ret    <= E_W_DONE;
				// write-through and noncachable imprecise writes go through
				// the store buffer when it is enabled (5.9); locked ones,
				// MOVE16 and acknowledge cycles never do
				e_st     <= (cacr[29] && !m4.r.lock && (m4.r.msz != SZ_Q) && (m4.r.ack == 2'd0) &&
				             (e_x.cm == 2'b00 || e_x.cm == 2'b11)) ? E_SB : E_BUS;
			end
			end
		end
		E_SB: begin
			// one bus cycle's piece a clock into the store buffer
			if (sb_room) begin
				bo_wd   <= bo_wd << (8 * bo_np);
				bo_pa   <= bo_pa + {29'd0, bo_np};
				bo_left <= bo_left - bo_np;
				if (bo_left == bo_np) e_st <= E_W_DONE;
			end
		end
		E_W_DONE: begin
			// (the LPSTOP broadcast completes with TA or TEA alike: the
			// processor enters the low-power stop either way, 7.8.2.1)
			if (bo_err && m4.r.ack != 2'd3) begin
				st_rdy_r     <= 1'b1;
				st_fault_r   <= 1'b1;
				st_fslw    <= mk_fslw(FSLW_WE, m4.r.lock, (m4.r.mem == M_RMW) ? 2'b11 : 2'b01,
				                      m4.r.msz, m4.r.fc) |
				              (((m4.split && e_part) || bo_later) ? FSLW_MA : 32'd0) |
				              (e_x.why & FSLW_TTR);
				st_faddr   <= m4.r.a;
				e_wst_done <= 1'b1;
				e_st       <= E_IDLE;
			end
			else if (m4.split && !e_part) begin
				e_part <= 1'b1;
				e_acc  <= e_acc << (8 * e_n);
				e_va   <= {m4.r.a[31:5] + 27'd1, 5'd0};
				e_x    <= m4.x1;
				e_n    <= nbytes(m4.r.msz) - e_n;
				e_st   <= E_W_PART;
			end
			else begin
				st_rdy_r     <= 1'b1;
				st_fault_r   <= 1'b0;
				e_wst_done <= 1'b1;
				e_st       <= E_IDLE;
			end
		end

		//==============================================================
		// maintenance at WB
		//==============================================================
		E_M_START: begin
			case (mt_op)
				MT_PLPA: begin
					// PLPA: look the address up (the D-ATC, through the
					// stolen port), in the space of the DFC
					steal  <= 1'b1;
					st_la  <= mt_addr;
					st_fc2 <= mt_fc[2];
					mt_fault <= 1'b0;
					e_st   <= E_M_PLW;
				end
				MT_PFLUSH: begin
					// both ATCs; by page, or all (N: spare global entries)
					atc_fng       <= mt_ng;
					iatc_flush_ng <= mt_ng;
					if (mt_scope == 2'd3) begin
						atc_fall       <= 1'b1;
						iatc_flush_all <= 1'b1;
						e_st <= E_M_DONE;
					end
					else begin
						steal  <= 1'b1;
						st_la  <= mt_addr;
						st_fc2 <= mt_fc[2];
						iatc_flush_la  <= mt_addr;
						iatc_flush_fc2 <= mt_fc[2];
						e_st <= E_M_PG;
					end
				end
				default: begin
					// CINV / CPUSH
					if (!mt_caches[0]) e_st <= E_M_IC;
					else if (mt_op == MT_CINV && mt_scope == 2'd3) begin
						clr_i <= '0;
						e_st  <= E_M_CLR;
					end
					else begin
						// scan one set (line), or every set (page, all)
						ms_i <= (mt_scope == 2'd1) ? {mt_addr[DS+4:5], 2'b00} : 9'd0;
						e_st <= E_M_SCAN;
					end
				end
			endcase
		end
		E_M_CLR: begin
			// every line invalid, a set a cycle (CINVA; and after reset)
			vp_set = clr_i; vp_wm = 4'hF;
			vp_lwe = 1'b1; vp_lv = 1'b0;
			clr_i <= clr_i + 1'b1;
			if (&clr_i) begin
				clr_rst <= 1'b0;
				e_st    <= clr_rst ? E_IDLE : E_M_IC;
			end
		end
		E_M_PG: begin
			// the stolen ATC read of the page is valid now: flush it.  The
			// flush pulse compares the lookup port in the NEXT cycle, so the
			// port stays stolen (E_M_DONE / the walk's end release it)
			atc_fpage       <= 1'b1;
			iatc_flush_page <= 1'b1;
			e_st <= E_M_DONE;
		end
		E_M_PLW: e_st <= E_M_PL2;       // the ATC reads the stolen address
		E_M_PL2: begin
			// PLPA (MC68060UM 4.7.3): a transparent translation (a TTR of
			// the space, or no paged translation: the TCR's defaults)
			// answers the address itself; a D-ATC hit with the access's
			// rights its translation; anything else a table search, which
			// loads the ATC (program space: the I-ATC) and gives the page.
			// The faults are the access's: TTR/default write protection,
			// supervisor or write protection, invalid descriptors.
			// PLPA works on the data side whatever the DFC (4.7.3, appendix
			// D: "Data TTR hit ... Data ATC hit ... update Data ATC"); the
			// DFC gives the space's S bit.  (WinUAE uses the instruction
			// TTRs and ATC for DFC 2 and 6.)
			logic t0, t1, it0, it1, hitt, wpt, isp;
			isp = 1'b0;
			t0  = cf_acr_hit(dtt0, mt_addr, mt_fc[2]);
			t1  = cf_acr_hit(dtt1, mt_addr, mt_fc[2]);
			it0 = cf_acr_hit(itt0, mt_addr, mt_fc[2]);
			it1 = cf_acr_hit(itt1, mt_addr, mt_fc[2]);
			hitt = isp ? (it0 || it1) : (t0 || t1);
			wpt  = isp ? (it0 ? itt0[2] : itt1[2]) : (t0 ? dtt0[2] : dtt1[2]);
			mt_pa   <= mt_addr;
			mt_fslw <= mk_fslw(32'd0, 1'b0, mt_wr ? 2'b01 : 2'b10, SZ_L, mt_fc);
			if (hitt) begin
				if (mt_wr && wpt) begin
					mt_fault <= 1'b1;
					mt_fslw  <= mk_fslw(FSLW_TTR | FSLW_WP, 1'b0, 2'b01, SZ_L, mt_fc);
				end
				e_st <= E_M_DONE;
			end
			else if (!tc_e) begin
				if (mt_wr && !isp && tc[5]) begin
					mt_fault <= 1'b1;
					mt_fslw  <= mk_fslw(FSLW_WP, 1'b0, 2'b01, SZ_L, mt_fc);
				end
				e_st <= E_M_DONE;
			end
			else if (!isp && atc_hit && atc_e.r && !atc_e.b && !(mt_wr && !atc_e.m)) begin
				mt_pa <= {atc_e.pa[19:1], tc_p ? mt_addr[12] : atc_e.pa[0], mt_addr[11:0]};
				if ((atc_e.s && !mt_fc[2]) || (mt_wr && atc_e.w)) begin
					mt_fault <= 1'b1;
					mt_fslw  <= mk_fslw((atc_e.s && !mt_fc[2]) ? FSLW_SP : FSLW_WP, 1'b0,
					                    mt_wr ? 2'b01 : 2'b10, SZ_L, mt_fc);
				end
				e_st <= E_M_DONE;
			end
			else begin
				tw_va <= mt_addr; tw_s <= mt_fc[2]; tw_wr <= mt_wr;
				tw_pt <= 1'b1; tw_i <= isp; tw_upd <= !isp && atc_hit; tw_hw <= atc_hv;
				e_ret <= E_M_PLD;
				e_st  <= E_TW_START;
			end
		end
		E_M_PLD: begin
			// the search's outcome: a failed search faults with its cause,
			// else the page's protection, else the physical address
			mt_pa <= {(tc_p ? {tw_pd[31:13], mt_addr[12]} : tw_pd[31:12]), mt_addr[11:0]};
			if (tw_fail) begin
				mt_fault <= 1'b1;
				mt_fslw  <= mk_fslw(tw_cause, 1'b0, mt_wr ? 2'b01 : 2'b10, SZ_L, mt_fc);
			end
			tw_use <= 1'b0;
			e_st <= E_M_DONE;
		end
		E_M_SCAN: begin
			tset_b <= ms_i[DS+1:2];
			steal  <= 1'b1;
			st_set <= ms_i[DS+1:2];
			sc_set <= ms_i[DS+1:2];
			e_st   <= E_M_SCANW;
		end
		E_M_SCANW: begin
			// (a write this cycle reaches the copy at the write port)
			sc_lv <= lve_q;
			sc_ld <= ld_q;                 // (ld_ra: sc_set)
			e_st <= E_M_SCAN2;
		end
		E_M_SCAN2: begin
			logic [DS-1:0] s; logic [1:0] w; logic m;
			logic [26:0] scan_line;
			s = ms_i[DS+1:2]; w = ms_i[1:0];
			scan_line = {tq_b[w], s};
			m = sc_lv[w] && ((mt_scope == 2'd3) ||
			                 (mt_scope == 2'd1 && (ZEBRA && mt_op == MT_CPUSH ?
			                  w == mt_addr[1:0] : tq_b[w] == mt_addr[31:DS+5])) ||
			                 (mt_scope == 2'd2 && (tc_p ? scan_line[26:8] == mt_addr[31:13]
			                                            : scan_line[26:7] == mt_addr[31:12])));
			if (m && mt_op == MT_CPUSH && sc_ld[w]) begin
				// push (invalidated with the push, unless CACR.DPI)
				f_set   <= s;
				f_way   <= w;
				pv_keep <= dc_dpi;
				e_sret  <= E_M_SCAN;         // reread the set's tags after
				e_st    <= E_PUSHV;
			end
			else begin
				if (m && !(mt_op == MT_CPUSH && dc_dpi)) begin
					vp_set = s; vp_wm[w] = 1'b1;
					vp_lwe = 1'b1; vp_lv = 1'b0; vp_dwe = 1'b1; vp_dv = 1'b0;
				end
				if ((mt_scope == 2'd1 && w == 2'd3) || (&ms_i)) e_st <= E_M_IC;
				else begin
					ms_i <= ms_i + 1'b1;
					e_st <= (w == 2'd3) ? E_M_SCAN : E_M_SCAN2;
				end
			end
		end
		E_M_IC: begin
			// the instruction cache part of CINV/CPUSH
			steal <= 1'b0;
			if (mt_caches[1]) begin
				ic_inv       <= 1'b1;
				ic_inv_scope <= mt_scope;
				ic_inv_pa    <= mt_addr;
				if (ic_inv_done) begin
					ic_inv <= 1'b0;
					e_st   <= E_M_DONE;
				end
			end
			else e_st <= E_M_DONE;
		end
		E_M_DONE: begin
			mt_done <= 1'b1;
			steal   <= 1'b0;
			e_st    <= E_IDLE;
		end

		//==============================================================
		// sub-step: line fill of (f_set, f_way) with tag f_tag, critical
		// long word first.  The victim goes to the push buffer if dirty
		// and is pushed after the fill (4.6.2).  Returns to e_sret.
		//==============================================================
		E_FILL: begin
			if (store_holds(f_set, f_way, m3, m4))
				f_way <= dc_foc ? {1'b0, !f_way[0]} : f_way + 2'd1;   // a store's line
			else begin
				steal  <= 1'b1;
				st_set <= f_set;
				tset_b <= f_set;
				e_st   <= E_FILLW;
			end
		end
		E_FILLW: e_st <= E_FILL_W;
		E_FILL_W: begin
			if (lve_q[f_way] && ld_q[f_way]) begin     // (ld_ra, lv_ra: f_set)
				pv_v     <= 1'b1;
				pv_line  <= dq_rn[f_way];
				pv_lpa   <= {tq_b[f_way], f_set};
				pv_dirty <= 1'b1;
				pv_tln   <= f_way;
			end
			vp_set = f_set; vp_wm[f_way] = 1'b1;
			vp_lwe = 1'b1; vp_lv = 1'b0; vp_dwe = 1'b1; vp_dv = 1'b0;
			bo.line <= 1'b1; bo.rd <= 1'b1; bo.tt <= TT_NORMAL;
			bo.tm <= m2.r.smode ? TM_SDATA : TM_UDATA;
			bo.upa <= e_x.upa; bo.ci <= 1'b0; bo.lock <= 1'b0; bo.locke <= 1'b0;
			bo.ack <= 2'd0; bo.tln <= f_way;
			bo_pa   <= {f_tag, f_set, e_va[4:2], 2'b00};
			bo_left <= 3'd4;
			e_ret   <= E_FILL_INS;
			e_st    <= E_BUS;
		end
		E_FILL_INS: begin
			if (!bo_err && !bo_tci) begin
				dw      <= 1'b1;
				dw_set  <= f_set;
				dw_way  <= f_way;
				dw_be   <= 32'hFFFFFFFF;
				dw_src  <= 2'd1;
				tw_b    <= 1'b1;
				tset_b  <= f_set;
				tway_b  <= f_way;
				twd_b   <= f_tag;
				vp_set = f_set; vp_wm[f_way] = 1'b1;
				vp_lwe = 1'b1; vp_lv = 1'b1; vp_dwe = 1'b1; vp_dv = 1'b0;
				rrc <= rrc + 2'd1;
			end
			else if (pv_v) begin
				// failed or inhibited fill: the dirty victim is restored
				dw      <= 1'b1;
				dw_set  <= f_set;
				dw_way  <= f_way;
				dw_be   <= 32'hFFFFFFFF;
				dw_src  <= 2'd2;
				vp_set = f_set; vp_wm[f_way] = 1'b1;
				vp_lwe = 1'b1; vp_lv = 1'b1; vp_dwe = 1'b1; vp_dv = pv_dirty;
				pv_v <= 1'b0;
			end
			if (bo_err && fill_late_ok) begin
				// a later beat of the line failed, but what the access needs
				// arrived (MC68060UM 7.9.1, 5.7.1): no exception, the line not
				// allocated; a load takes its operand from what was read, a
				// store goes to memory (as for TCI)
				e_fromline <= (m2.r.mem != M_ST);
				e_x.cm     <= 2'b11;
				e_st       <= (m2.r.mem != M_ST) ? E_S_ACT : E_S_NEXT;
			end
			else if (bo_err) begin
				// the operand's long word did not arrive: an access fault --
				// on a later access of a misaligned operand (MA, 8.4.4.3) in
				// the next line's part, or when its first long word arrived
				// and a later one of the same line did not
				e_flt   <= 1'b1;
				e_faddr <= m2.r.a;
				e_fslw  <= mk_fslw(FSLW_RE, 1'b0, m2_rw, m2.r.msz, m2.r.fc) |
				           ((e_part || bo_got[e_va[4:2]]) ? FSLW_MA : 32'd0) | (e_x.why & FSLW_TTR);
				e_st    <= E_S_DONE;
			end
			else if (bo_tci) begin
				// not cachable after all: the operand from the line read,
				// a store of this page writes through
				e_fromline <= (m2.r.mem != M_ST);
				e_x.cm     <= 2'b11;
				e_st       <= (m2.r.mem != M_ST) ? E_S_ACT : E_S_NEXT;
			end
			else if (pv_v) e_st <= E_PUSHV_B;
			else if (m2.r.mem == M_LD && e_sret == E_S_XL) begin
				// a load's own fill: its operand from the line just read
				// (still in bo_line), not a second lookup of that line
				e_fillhit <= 1'b1;
				e_st      <= E_S_ACT;
			end
			else e_st <= e_sret;
		end

		//==============================================================
		// sub-step: push (f_set, f_way) if dirty and invalidate it
		// (E_PUSHV), or push the buffered victim (E_PUSHV_B).  Returns
		// to e_sret.
		//==============================================================
		E_PUSHV: begin
			steal  <= 1'b1;
			st_set <= f_set;
			tset_b <= f_set;
			e_st   <= E_PUSHVW;
		end
		E_PUSHVW: e_st <= E_PUSHV_W;
		E_PUSHV_W: begin
			if (lve_q[f_way] && ld_q[f_way]) begin     // (ld_ra, lv_ra: f_set)
				pv_v     <= 1'b1;
				pv_line  <= dq_rn[f_way];
				pv_lpa   <= {tq_b[f_way], f_set};
				pv_dirty <= 1'b1;
				pv_tln   <= f_way;
				e_st     <= E_PUSHV_B;
			end
			else e_st <= e_sret;
			// invalidated, or (pv_keep) left valid and clean
			vp_set = f_set; vp_wm[f_way] = 1'b1;
			vp_lwe = 1'b1; vp_lv = pv_keep && lve_q[f_way]; vp_dwe = 1'b1; vp_dv = 1'b0;
		end
		E_PUSHV_B: begin
			bo.line <= 1'b1; bo.rd <= 1'b0; bo.tt <= TT_NORMAL; bo.tm <= TM_PUSH;
			bo.upa <= 2'd0; bo.ci <= 1'b0; bo.lock <= 1'b0; bo.locke <= 1'b0;
			bo.ack <= 2'd0; bo.tln <= pv_tln;
			bo_pa   <= {pv_lpa, 5'd0};
			bo_left <= 3'd4;
			bo_line <= pv_line;
			pv_v    <= 1'b0;
			e_ret   <= e_sret;
			e_st    <= E_BUS;
		end

		//==============================================================
		// sub-step: bus operation (pieces / line / IACK); returns to e_ret
		//==============================================================
		E_BUS: begin
			bo_err <= 1'b0;
			bo_later <= 1'b0;
			bo_got <= 8'd0;
			bo_tci <= 1'b0;
			bo_avec <= 1'b0;
			bo_rd  <= '0;
			bo_ingnt <= 1'b0;
			if (bo_cancel) begin
				// a snoop invalidated the line this push carries
				bo_cancel <= 1'b0;
				e_st      <= e_ret;
			end
			else begin
				e_breq <= 1'b1;
				e_st   <= E_BUS_W;
			end
		end
		E_BUS_W: begin
			if (bo_cancel && !b_gnt && !bo_ingnt) begin
				// not on the bus yet (the snooped master has it): dropped
				bo_cancel <= 1'b0;
				e_breq    <= 1'b0;
				e_st      <= e_ret;
			end
			else if (b_gnt) begin
				e_breq <= 1'b0;
				bo_pn  <= bo_np;
				bo_ingnt <= 1'b1;
			end
			// (granted, then retried with the bus given up: the BIU drops
			// it on bi_drop and reports it done)
			if (b_err || b_done) begin
				bo_ingnt  <= 1'b0;
				bo_cancel <= 1'b0;
			end
			if (b_rvalid) begin
				if (bo.line) begin
					bo_line[255 - 32*b_rbeat -: 32] <= b_rdata;
					bo_got[b_rbeat] <= 1'b1;
					if (b_rtci) bo_tci <= 1;
				end
				else begin
					bo_rd   <= (bo_rd << (8 * bo_pn)) | grab(b_rdata, bo_pn, bo_pa[1:0]);
					bo_avec <= b_ravec;
				end
			end
			// the last write of a locked sequence (LOCKE) is out
			if ((b_err || b_done) && bo.locke && !bo.rd && (bo.line || bo_left == bo_pn))
				lkend <= 1'b1;
			if ((b_err || b_done) && bo.ack == 2'd1) iack_end <= 1'b1;
			if (b_err) begin
				// a push that ends in TEA: aborted at once, recorded for the
				// access error (FSLW.PBE, 8.4.6); the line is gone
				if (bo.line && !bo.rd && bo.tm == TM_PUSH) pbe_r <= 1'b1;
				else bo_err <= 1'b1;
				e_st   <= e_ret;
			end
			else if (b_done) begin
				if (bo.line || bo.ack != 2'd0) e_st <= e_ret;
				else begin
					if (!bo.rd) bo_wd <= bo_wd << (8 * bo_pn);
					bo_pa   <= bo_pa + {29'd0, bo_pn};
					bo_left <= bo_left - bo_pn;
					if (bo_left == bo_pn) e_st <= e_ret;
					else begin e_breq <= 1'b1; bo_later <= 1'b1; end
				end
			end
		end

		//==============================================================
		// table walk (MC68040UM 3.2); the entry goes into the ATC that
		// tw_i selects; returns to e_ret
		//==============================================================
		E_TW_START: begin
			tw_lvl  <= TW_ROOT;
			tw_wp   <= 1'b0;
			tw_fail <= 1'b0;
			tw_berr <= 1'b0;
			tw_cause <= 32'd0;
			tw_da   <= {(tw_s ? srp[31:9] : urp[31:9]), 9'd0} + {23'd0, tw_ri, 2'b00};
			e_st    <= E_TW_DESC;
		end
		E_TW_DESC: begin
			// descriptor read: from memory, the data cache bypassed (4.2.5)
			steal   <= 1'b1;
			bo.line <= 1'b0; bo.rd <= 1'b1; bo.tt <= TT_NORMAL;
			bo.tm   <= tw_i ? TM_TBL_CODE : TM_TBL_DATA;
			bo.upa  <= 2'd0; bo.ci <= 1'b0; bo.lock <= 1'b0; bo.locke <= 1'b0;
			bo.ack  <= 2'd0; bo.tln <= 2'd0;
			bo_pa   <= tw_da;
			bo_left <= 3'd4;
			e_wret  <= e_ret;
			e_ret   <= E_TW_DBUS;
			e_st    <= E_BUS;
		end
		E_TW_DBUS: begin
			e_ret <= e_wret;
			if (bo_err) begin
				tw_fail  <= 1'b1;
				tw_berr  <= 1'b1;
				tw_cause <= FSLW_TWE | FSLW_LK;
				e_st     <= E_TW_DONE;
			end
			else begin
				tw_d <= bo_rd;
				e_st <= E_TW_EVAL;
			end
		end
		E_TW_EVAL: begin
			case (tw_lvl)
				TW_ROOT, TW_PTR: begin
					if (!tw_d[1]) begin
						tw_fail  <= 1'b1;          // invalid table descriptor
						tw_cause <= (tw_lvl == TW_ROOT) ? FSLW_PTA : FSLW_PTB;
						e_st     <= E_TW_DONE;
					end
					else if (tw_wr && tw_d[2]) begin
						// a write (or read-modify-write) meets a write-
						// protected table descriptor: the search ends here,
						// WP, the descriptor's history untouched (4.2.6.3).
						// (WinUAE walks on and reports what it finds below.)
						tw_fail  <= 1'b1;
						tw_cause <= FSLW_WP;
						e_st     <= E_TW_DONE;
					end
					else begin
						tw_wp <= tw_wp | tw_d[2];
						if (!tw_d[3]) e_st <= E_TW_UPD;   // set U
						else begin
							if (tw_lvl == TW_ROOT) begin
								tw_lvl <= TW_PTR;
								tw_da  <= {tw_d[31:9], 9'd0} + {23'd0, tw_pi, 2'b00};
							end
							else begin
								tw_lvl <= TW_PAGE;
								tw_da  <= (tc_p ? {tw_d[31:7], 7'd0} : {tw_d[31:8], 8'd0}) +
								          {24'd0, tw_gi, 2'b00};
							end
							e_st <= E_TW_DESC;
						end
					end
				end
				default: begin
					// page descriptor (or the one an indirect points to)
					if (tw_d[1:0] == 2'b00 || (tw_lvl == TW_IND && tw_d[1:0] == 2'b10)) begin
						tw_fail  <= 1'b1;
						tw_cause <= (tw_d[1:0] == 2'b10) ? FSLW_IL : FSLW_PF;
						e_st     <= E_TW_DONE;
					end
					else if (tw_d[1:0] == 2'b10) begin
						tw_lvl <= TW_IND;
						tw_da  <= {tw_d[31:2], 2'b00};
						e_st   <= E_TW_DESC;
					end
					else begin
						logic wp, sv, setm;
						wp   = tw_wp | tw_d[2];
						sv   = tw_d[7] && !tw_s;
						setm = tw_wr && !wp && !sv && !tw_d[4];
						tw_pd <= tw_d;
						tw_wp <= wp;
						if (tw_wr && wp) begin
							// a write meets write protection: the search
							// ends, no entry, no history (4.2.6.3)
							tw_fail  <= 1'b1;
							tw_cause <= FSLW_WP;
							e_st     <= E_TW_DONE;
						end
						else begin
							// a user access to a supervisor-only page fails
							// too, its U set as for the access (no M: 4.2.2.3)
							if (sv) begin
								tw_fail  <= 1'b1;
								tw_cause <= FSLW_SP;
							end
							if (!tw_d[3] || setm) e_st <= E_TW_UPD;
							else e_st <= E_TW_DONE;
						end
					end
				end
			endcase
		end
		E_TW_UPD: begin
			// descriptor update, MC68060UM 4.2.5 and table 4-1: a table
			// descriptor's U and a page read's U by a locked read-modify-
			// write; a page write's U and M by a plain write.  The data
			// cache is not searched.
			logic page, sv, setm, needu, lk;
			logic [31:0] nd;
			page  = (tw_lvl == TW_PAGE || tw_lvl == TW_IND);
			sv    = page && tw_d[7] && !tw_s;
			setm  = page && tw_wr && !tw_wp && !sv && !tw_d[4];
			needu = !tw_d[3];
			lk    = needu && !(page && tw_wr);
			nd    = tw_d | 32'h8 | (setm ? 32'h10 : 32'h0);
			bo.line <= 1'b0; bo.tt <= TT_NORMAL;
			bo.tm   <= tw_i ? TM_TBL_CODE : TM_TBL_DATA;
			bo.upa  <= 2'd0; bo.ci <= 1'b0;      // CIOUT negated (table 7-2)
			bo.ack <= 2'd0; bo.tln <= 2'd0;
			bo_pa   <= tw_da;
			bo_left <= 3'd4;
			e_wret <= e_ret;
			e_st   <= E_BUS;
			if (lk) begin
				// the locked read-modify-write: the descriptor read again
				// with LOCK, U set in what it reads, written back with LOCK
				// and LOCKE (E_TW_LKW; MC68060UM 4.2.5, the 10.3 timings'
				// extra read)
				bo.rd   <= 1'b1;
				bo.lock <= 1'b1; bo.locke <= 1'b0;
				e_ret   <= E_TW_LKW;
			end
			else begin
				tw_d  <= nd;
				if (page) tw_pd <= nd;
				bo.rd   <= 1'b0;
				bo.lock <= 1'b0; bo.locke <= 1'b0;
				bo_wd   <= nd;
				e_ret   <= E_TW_UPD_W;
			end
		end
		E_TW_LKW: begin
			// the locked read is in: U into it, the locked write ends it
			logic [31:0] nd;
			nd = bo_rd | 32'h8;
			if (bo_err) begin
				e_ret    <= e_wret;
				tw_fail  <= 1'b1;
				tw_berr  <= 1'b1;
				tw_cause <= FSLW_TWE | FSLW_LK;
				e_st     <= E_TW_DONE;
			end
			else begin
				tw_d <= nd;
				if (tw_lvl == TW_PAGE || tw_lvl == TW_IND) tw_pd <= nd;
				bo.rd   <= 1'b0;
				bo.lock <= 1'b1; bo.locke <= 1'b1;
				bo_pa   <= tw_da;
				bo_left <= 3'd4;
				bo_wd   <= nd;
				e_ret   <= E_TW_UPD_W;
				e_st    <= E_BUS;
			end
		end
		E_TW_UPD_W: begin
			e_ret <= e_wret;
			if (bo_err) begin
				tw_fail  <= 1'b1;
				tw_berr  <= 1'b1;
				tw_cause <= FSLW_TWE | FSLW_LK;
				e_st     <= E_TW_DONE;
			end
			else if (tw_lvl == TW_ROOT) begin
				tw_lvl <= TW_PTR;
				tw_da  <= {tw_d[31:9], 9'd0} + {23'd0, tw_pi, 2'b00};
				e_st   <= E_TW_DESC;
			end
			else if (tw_lvl == TW_PTR) begin
				tw_lvl <= TW_PAGE;
				tw_da  <= (tc_p ? {tw_d[31:7], 7'd0} : {tw_d[31:8], 8'd0}) +
				          {24'd0, tw_gi, 2'b00};
				e_st   <= E_TW_DESC;
			end
			else e_st <= E_TW_DONE;
		end
		E_TW_DONE: begin
			atce_t e;
			e = '0;
			if (!tw_fail) begin
				e.pa  = tc_p ? {tw_pd[31:13], 1'b0} : tw_pd[31:12];
				e.g   = tw_pd[10];
				e.upa = tw_pd[9:8];
				e.s   = tw_pd[7];
				e.cm  = tw_pd[6:5];
				e.m   = tw_pd[4];
				e.w   = tw_wp;
				e.r   = 1'b1;
			end
			e.b = tw_berr;
			// install a successful search, unless the ATC is in its
			// no-allocate mode (TCR NAD, NAI) -- an entry whose M a write
			// sets is still updated (4.1.2)
			if (!tw_fail) begin
				if (tw_i) begin
					if (!tc[12]) begin
						iatc_wr   <= 1'b1;
						iatc_wla  <= tw_va;
						iatc_wfc2 <= tw_s;
						iatc_went <= e;
					end
				end
				else if (!tc[13] || tw_upd) begin
					atc_wr   <= 1'b1;
					atc_wla  <= tw_va;
					atc_wfc2 <= tw_s;
					atc_went <= e;
				end
			end
			iw_ent   <= e;
			iw_cause <= tw_cause;
			tw_e     <= e;
			tw_use   <= !tw_i;
			steal <= 1'b0;
			e_st  <= e_ret;
		end
		E_I_DONE: begin
			iw_done <= 1'b1;
			e_st    <= E_IDLE;
		end

		default: e_st <= E_IDLE;
		endcase

		if ((e_st == E_SP_W || e_st == E_SP_2) && dw && dw_set == st_set) sp_dw <= 1'b1;

		if (kill_now) begin
			// a kill comes with the WB uop leaving (or WB empty): every
			// record goes, including one EX moved into WB this cycle
			m1.v   <= 1'b0;
			m2.r.v <= 1'b0;
			m3.r.v <= 1'b0;
			m4.r.v <= 1'b0;
			e_dc2_done <= 1'b0;
			if (e_st != E_IDLE) e_kill <= 1'b1;
			if (e_st == E_IDLE) e_job <= 1'b0;
		end

		//--------------------------------------------------------------
		// snoop port
		//--------------------------------------------------------------
		if (sb_err_ack) pbe_r <= 1'b0;
		sn_look <= 1'b0;
		case (sn_ph)
		SN_IDLE: if (sn_req) sn_ph <= SN_A;
		         else if (sf_req) sn_ph <= SN_F;
		SN_F:    if (!sf_more) sn_ph <= SN_IDLE;
		// the RAMs register the snooped set; a data or tag write issued
		// just before the freeze lands in this cycle, and a read of the
		// same set would miss it: present the set once more
		SN_A:    if (!dw && !tw_b) sn_ph <= SN_B;
		SN_B: begin
			logic [DS-1:0] s;
			logic h; logic [1:0] w;
			s = sn_pa[DS+4:5];
			h = 1'b0; w = 2'd0;
			for (int i = 0; i < 4; i++)
				if (lve_q[i] && tq_a[i] == sn_pa[31:DS+5]) begin h = 1'b1; w = 2'(i); end
			sn_way <= w;
			sn_look <= 1'b1;
			// (CACR.DPI keeps a pushed line valid: a way and a push can
			// both hold it)
			sn_pvm <= pv_v && pv_lpa == sn_pa[31:5];
			sn_bom <= (e_st == E_BUS || e_st == E_BUS_W) && bo.line && !bo.rd &&
			          bo.tm == TM_PUSH && !bo_cancel && bo_pa[31:5] == sn_pa[31:5];
			if (h) begin
				sn_src   <= 2'd0;
				sn_hit   <= 1'b1;
				sn_dirty <= ld_q[w];          // (ld_ra: the snooped set)
			end
			else if (pv_v && pv_lpa == sn_pa[31:5]) begin
				// the dirty victim waiting for its push (4.7.2)
				sn_src   <= 2'd1;
				sn_hit   <= 1'b1;
				sn_dirty <= 1'b1;
			end
			else if ((e_st == E_BUS || e_st == E_BUS_W) && bo.line && !bo.rd &&
			         bo.tm == TM_PUSH && !bo_cancel && bo_pa[31:5] == sn_pa[31:5]) begin
				// a push queued for the bus
				sn_src   <= 2'd2;
				sn_hit   <= 1'b1;
				sn_dirty <= 1'b1;
			end
			else begin
				sn_hit   <= 1'b0;
				sn_dirty <= 1'b0;
			end
			sn_ph <= SN_H;
		end
		SN_H: begin
			logic [DS-1:0] s;
			s = sn_pa[DS+4:5];
			// (a line found in a way is invalidated below)
			if (sn_inv && sn_pvm) pv_v <= 1'b0;
			if (sn_inv && sn_bom) bo_cancel <= 1'b1;
			if (sn_wr) begin
				case (sn_src)
				2'd0: begin
					dw      <= 1'b1;
					dw_set  <= s;
					dw_way  <= sn_way;
					dw_be   <= sn_wbe;
					dw_src  <= 2'd0;
					dw_word <= sn_wword;
					vp_set = s; vp_wm[sn_way] = 1'b1; vp_dwe = 1'b1; vp_dv = 1'b1;
				end
				2'd1: for (int i = 0; i < 32; i++)
					if (sn_wbe[i]) pv_line[8*i +: 8] <= sn_wword[8*(i % 4) +: 8];
				default: for (int i = 0; i < 32; i++)
					if (sn_wbe[i]) bo_line[8*i +: 8] <= sn_wword[8*(i % 4) +: 8];
				endcase
			end
			if (!sn_req) sn_ph <= SN_R;
		end
		default: sn_ph <= SN_IDLE;   // SN_R: the owner's address is read again
		endcase
		// a snooped line leaves the cache: the full lookup's (H, found in a
		// way) or a fast invalidation (F)
		begin
			logic       iv;
			logic [DS-1:0] iv_s;
			logic [1:0] iv_w;
			iv   = (sn_ph == SN_H && sn_inv && sn_src == 2'd0) || sn_ph == SN_F;
			iv_s = (sn_ph == SN_F) ? sf_set : sn_pa[DS+4:5];
			iv_w = (sn_ph == SN_F) ? sf_way : sn_way;
			if (iv) begin
				vp_set = iv_s; vp_wm[iv_w] = 1'b1;
				vp_lwe = 1'b1; vp_lv = 1'b0; vp_dwe = 1'b1; vp_dv = 1'b0;
				// (the records' hits on it: at the valid/dirty write port)
			end
		end

		//--------------------------------------------------------------
		// a line leaving the cache -- whoever invalidates it: a snoop, an
		// inhibited or locked access's push, CINV/CPUSH -- leaves no record
		// with a hit on it: the stage records, those loaded this clock from
		// the stage before (DC1's lookup read the valid bits before this
		// write lands), both parts of a split, and the engine's own
		//--------------------------------------------------------------
		// (the record DC1 loads now loses its hit on any invalidation in its
		// set, whatever the way: its way and translation come late, and its
		// set is the untranslated page offset; a lost hit sends the access
		// to the engine, which looks the line up again)
		if (vp_lwe && !vp_lv && (|vp_wm) && adv_dc1 && m1.a[DS+4:5] == vp_set) m2.x.hit <= 1'b0;
		if (vp_lwe && !vp_lv) begin
			for (int j = 0; j < 4; j++) if (vp_wm[j]) begin
				if (!adv_dc1) begin
					if (m2.x.hit && m2.x.pa[DS+4:5] == vp_set && m2.x.way == 2'(j)) m2.x.hit <= 1'b0;
					if (m2.x1.hit && m2.x1.pa[DS+4:5] == vp_set && m2.x1.way == 2'(j)) m2.x1.hit <= 1'b0;
				end
				if (adv_dc2) begin
					if (m2.x.hit && m2.x.pa[DS+4:5] == vp_set && m2.x.way == 2'(j)) m3.x.hit <= 1'b0;
					if (m2.x1.hit && m2.x1.pa[DS+4:5] == vp_set && m2.x1.way == 2'(j)) m3.x1.hit <= 1'b0;
				end
				else begin
					if (m3.x.hit && m3.x.pa[DS+4:5] == vp_set && m3.x.way == 2'(j)) m3.x.hit <= 1'b0;
					if (m3.x1.hit && m3.x1.pa[DS+4:5] == vp_set && m3.x1.way == 2'(j)) m3.x1.hit <= 1'b0;
				end
				if (adv_ex) begin
					if (m3.x.hit && m3.x.pa[DS+4:5] == vp_set && m3.x.way == 2'(j)) m4.x.hit <= 1'b0;
					if (m3.x1.hit && m3.x1.pa[DS+4:5] == vp_set && m3.x1.way == 2'(j)) m4.x1.hit <= 1'b0;
				end
				else begin
					if (m4.x.hit && m4.x.pa[DS+4:5] == vp_set && m4.x.way == 2'(j)) m4.x.hit <= 1'b0;
					if (m4.x1.hit && m4.x1.pa[DS+4:5] == vp_set && m4.x1.way == 2'(j)) m4.x1.hit <= 1'b0;
				end
				if (e_x.hit && e_x.pa[DS+4:5] == vp_set && e_x.way == 2'(j)) e_x.hit <= 1'b0;
			end
		end

		//--------------------------------------------------------------
		// the valid/dirty write port
		//--------------------------------------------------------------
		begin
			if ((vp_dwe || vp_lwe) && vp_wm != 4'd0) begin
				logic [7:0] wo, wn;
				wo = lsw[vp_set];
				wn[7:4] = vp_dwe ? ((wo[7:4] & ~vp_wm) | (vp_wm & {4{vp_dv}})) : wo[7:4];
				wn[3:0] = vp_lwe ? ((wo[3:0] & ~vp_wm) | (vp_wm & {4{vp_lv}})) : wo[3:0];
				lsd[vp_set] <= wn;
				lse[vp_set] <= wn;
				lsw[vp_set] <= wn;
			end
			for (int j = 0; j < 4; j++)
				if (vp_wm[j]) begin
					// synthesis translate_off
					if (vp_lwe) lv[vp_set][j] <= vp_lv;
					// synthesis translate_on
					if (vp_lwe && vp_set == sc_set) sc_lv[j] <= vp_lv;
					if (vp_dwe && vp_set == sc_set) sc_ld[j] <= vp_dv;
				end
			// (the snooper's copy follows a clock later)
			dv_we  <= vp_lwe;
			dv_set <= vp_set;
			dv_wm  <= vp_wm;
			dv_lv  <= vp_lv;
		end
	end
end

// synthesis translate_off
always_ff @(posedge clk)
	if (nreset && e_st == E_M_SCAN2 &&
	    (sc_lv != lv[sc_set] || (!sn_frz && (sc_lv & sc_ld) != (sc_lv & ld_q)))) begin
		$display("FAIL: the scan's valid/dirty copy %b %b, the set's %b", sc_lv, sc_ld, lv[sc_set]);
		$finish;
	end
// synthesis translate_on

// snoop: the line found, valid with sn_look (the RAM still reads the
// snooped set in the first H cycle)
assign sn_line = (sn_src == 2'd0) ? dq_rn[sn_way] : (sn_src == 2'd1) ? pv_line : bo_line;

assign tw_busy = (e_st == E_TW_START) || (e_st == E_TW_DESC) || (e_st == E_TW_DBUS) ||
                 (e_st == E_TW_EVAL) || (e_st == E_TW_UPD) || (e_st == E_TW_UPD_W) ||
                 (e_st == E_TW_DONE) ||
                 (e_st == E_BUS && (e_ret == E_TW_DBUS || e_ret == E_TW_UPD_W));

// DC2 answer
// once the engine has taken the DC2 uop, only its completion releases it
assign dc2_rdy = !m2.r.v || e_dc2_done || (!e_job && (fast_now || st_simple));
assign ldata   = e_dc2_done ? e_ldata : fast_data;
// for AG's capture of a load into a base or index (a short path): the long
// word of the line the address points at -- the operand itself for an
// aligned long or an even word (in the low half), else not offered
wire [31:0] al_word = load_words[63:32];
assign ldata_al  = e_dc2_done ? e_ldata :
                   (m2.r.msz == SZ_W) ? {16'd0, m2.r.a[1] ? al_word[15:0] : al_word[31:16]} : al_word;
assign ldata_alv = e_dc2_done ||
                   (m2.r.msz == SZ_L && m2.r.a[1:0] == 2'd0) ||
                   (m2.r.msz == SZ_W && !m2.r.a[0]);
assign fault   = e_dc2_done && e_flt;
assign fvec    = 8'd2;
assign faddr   = e_faddr;
assign fslw    = e_fslw;

// the snooper's tag copy: the tag RAM's writes; the lines a snoop must
// find through the full lookup (a dirty line on its way out, 4.7.2)
assign dt_we  = tw_b;
assign dt_set = tset_b;
assign dt_way = tway_b;
assign dt_tag = twd_b;
assign pq0_v  = pv_v;
assign pq0_l  = pv_lpa;
assign pq1_v  = (e_st == E_BUS || e_st == E_BUS_W) && bo.line && !bo.rd &&
                bo.tm == TM_PUSH && !bo_cancel;
assign pq1_l  = bo_pa[31:5];

// the valid copies' reads: DC1's lookup; the engine state's set (a
// split's next line, the slow path's, the scan's, else the fill/push set), or the snooped set while the engine is frozen
assign lvd_q = lsd_q[3:0];
wire  [7:0] lse_q = lse[lv_ra];
assign lve_q = lse_q[3:0];
always_comb
	lv_ra = (sn_ph == SN_B)                            ? sn_pa[DS+4:5] :
	        (e_st == E_SP_2)                           ? m2.r.a[DS+4:5] + 1'b1 :
	        (e_st == E_S_XL2 || e_st == E_S_ACT ||
	         e_st == E_W_PART)                         ? e_va[DS+4:5] :
	        (e_st == E_M_SCANW || e_st == E_M_SCAN2)   ? sc_set : f_set;
initial for (int i = 0; i < (1<<DS); i++) begin
	lsd[i] = 8'd0; lse[i] = 8'd0; lsw[i] = 8'd0;
end
// synthesis translate_off
// the copies against the flip-flop model (after reset's sweep)
always_ff @(posedge clk)
	if (nreset && !clr_rst && (lvd_q != lv[m1.a[DS+4:5]] || lve_q != lv[lv_ra])) begin
		$display("FAIL: dmu: valid RAM %b/%b, model %b/%b (sets %0d %0d)",
		         lvd_q, lve_q, lv[m1.a[DS+4:5]], lv[lv_ra], m1.a[DS+4:5], lv_ra);
		$finish;
	end
// synthesis translate_on

endmodule

//--------------------------------------------------------------------------//
// ColdFrostV5e - cf5_snoop                                                //
//                                                                          //
// ap68060_snoop.sv - bus snooper (MC68060UM 2.6, 5.6, 7.12)                 //
//                                                                          //
// While another master owns the bus, a transfer it starts (TS) with       //
// SNOOP asserted and TT1 = 0 (a normal or MOVE16 transfer) is snooped:    //
// the line at A31-A4 is invalidated in both caches, whatever the          //
// direction, size or the line's state -- a dirty line's data is lost (the //
// 68060 needs shared pages write-through or cache-inhibited).  Nothing is //
// driven on the bus: no memory inhibit, no intervention, no termination   //
// needed for the snooped transfer.  A3:A0 do not matter.                  //
//                                                                          //
// The manual puts no limit on how fast snooped transfers may follow each  //
// other (a snoop has priority over the processor, 5.6), so the data cache //
// side keeps up with one every bus clock: a copy of the data cache's tags //
// and valid bits here, kept with the DMU's writes, checks each snooped    //
// line a clock after its TS.  A miss needs nothing more; a hit is queued  //
// by set and way and the DMU invalidates it in one frozen clock (one per  //
// clock).  A line that may be a dirty line waiting for its push (the push //
// buffer, a push queued for the bus) goes through the DMU's full lookup,  //
// which also cancels the push: at most two such lines exist.  The         //
// instruction cache's invalidations go through the fetch unit's request; //
// a full queue there turns into an invalidation of every line (more than  //
// the 68060 drops, never less: its contents are only copies).  dc_ovf     //
// records a data-cache queue overflow for the bench (it cannot happen).   //
//--------------------------------------------------------------------------//

module cf5_snoop
	import ap68060_pkg::*;
#(
	parameter int DS = 8,
	parameter int DQ = 2,           // full lookups (a push's line)
	parameter int FQ = 8            // fast invalidations
)(
	input  logic        clk,
	input  logic        nreset,
	input  logic        bclk_en,
	input  logic        own,            // BIU: we drive the bus

	// the bus, as the alternate master drives it
	input  logic [31:0] a_i,
	input  logic        ts_n_i,
	input  logic  [1:0] tt_i,
	input  logic        snoop_n,

	// data cache: the DMU's snoop port (invalidate what is found)
	output logic        dc_req,
	output logic [31:0] dc_pa,
	input  logic        dc_look,
	input  logic        dc_hit,
	output logic        dc_inv,
	output logic        dc_ovf,         // (simulation) the queue overflowed
	output logic        busy,           // invalidations still to be made
	output logic        sf_req,         // a way to invalidate (fast)
	output logic  [DS-1:0] sf_set,
	output logic  [1:0] sf_way,
	output logic        sf_more,        // ... and another one after it
	input  logic        sf_ack,
	// the data cache's state, for the copy
	input  logic        dt_we,
	input  logic  [DS-1:0] dt_set,
	input  logic  [1:0] dt_way,
	input  logic [26-DS:0] dt_tag,
	input  logic        dv_we,
	input  logic  [DS-1:0] dv_set,
	input  logic  [3:0] dv_wm,
	input  logic        dv_lv,
	input  logic        pq0_v,
	input  logic [26:0] pq0_l,
	input  logic        pq1_v,
	input  logic [26:0] pq1_l,

	// instruction cache: line invalidation in the fetch unit
	output logic        ic_req,
	output logic [31:0] ic_pa,
	output logic        ic_all,         // ... or every line (queue overflow)
	input  logic        ic_done
);

// a snooped transfer starts on this bus clock edge
wire        snoop = bclk_en && !own && !ts_n_i && !snoop_n && !tt_i[1];
wire [26:0] nl    = a_i[31:5];

//--------------------------------------------------------------------------
// the data cache's copy: tags in block RAM (written as the DMU's tag RAM
// is), valid bits in block RAM (written a clock after the DMU's), both read
// at the snooped set on the TS clock; the writes the reads cannot see yet
// are laid over the result
//--------------------------------------------------------------------------
logic [26-DS:0] ct_q [4];
logic        cv_q [4];
genvar gw;
generate
	for (gw = 0; gw < 4; gw++) begin : g_way
		(* ramstyle = "M10K, no_rw_check" *) logic [26-DS:0] ct [0:(1<<DS)-1];
		(* ramstyle = "M10K, no_rw_check" *) logic       cv [0:(1<<DS)-1];
		always_ff @(posedge clk) begin
			if (dt_we && dt_way == 2'(gw)) ct[dt_set] <= dt_tag;
			if (dv_we && dv_wm[gw]) cv[dv_set] <= dv_lv;
			ct_q[gw] <= ct[nl[DS-1:0]];
			cv_q[gw] <= cv[nl[DS-1:0]];
		end
		// synthesis translate_off
		initial for (int i = 0; i < (1<<DS); i++) begin ct[i] = '0; cv[i] = 1'b0; end
		// synthesis translate_on
	end
endgenerate

// the snooped line, a clock after its TS
logic        sp_v;
logic [26:0] sp_l;
// the writes that land with or after the reads: the tag write and the
// valid write of the TS clock, the valid write of this one
logic        ow_t, ow_v;
logic  [DS-1:0] ow_tset, ow_vset;
logic  [1:0] ow_tway;
logic [26-DS:0] ow_tag;
logic  [3:0] ow_wm;
logic        ow_lv;
always_ff @(posedge clk) begin
	sp_v    <= nreset && snoop;
	sp_l    <= nl;
	ow_t    <= dt_we;
	ow_tset <= dt_set;
	ow_tway <= dt_way;
	ow_tag  <= dt_tag;
	ow_v    <= dv_we;
	ow_vset <= dv_set;
	ow_wm   <= dv_wm;
	ow_lv   <= dv_lv;
end

logic       sp_hit, sp_slow;
logic [1:0] sp_way;
always_comb begin
	logic [26-DS:0] t [4];
	logic        v [4];
	for (int i = 0; i < 4; i++) begin
		t[i] = ct_q[i];
		v[i] = cv_q[i];
		if (ow_t && ow_tset == sp_l[DS-1:0] && ow_tway == 2'(i)) t[i] = ow_tag;
		if (ow_v && ow_vset == sp_l[DS-1:0] && ow_wm[i]) v[i] = ow_lv;
		if (dv_we && dv_set == sp_l[DS-1:0] && dv_wm[i]) v[i] = dv_lv;
	end
	sp_hit = 1'b0;
	sp_way = 2'd0;
	for (int i = 0; i < 4; i++)
		if (v[i] && t[i] == sp_l[26:DS]) begin sp_hit = 1'b1; sp_way = 2'(i); end
	sp_slow = (pq0_v && pq0_l == sp_l) || (pq1_v && pq1_l == sp_l);
end

//--------------------------------------------------------------------------
// fast invalidations: set and way
//--------------------------------------------------------------------------
// A hit is queued; with the queue empty it also asks at once, so the DMU
// freezes for it the next clock (two clocks after the TS, as soon as the
// full lookup used to), when the entry is at the head
logic [DS+1:0] fq [FQ];
logic [$clog2(FQ):0] fn;
logic        fq_ovf, dq_ovf;
logic        sp_new;            // a hit not queued yet
assign dc_ovf = fq_ovf || dq_ovf;
always_comb begin
	sp_new = sp_v && sp_hit && !sp_slow;
	for (int i = 0; i < FQ; i++)
		if (i < fn && !(sf_ack && i == 0) && fq[i] == {sp_l[DS-1:0], sp_way}) sp_new = 1'b0;
end
assign sf_req  = (fn != 0) || sp_new;
assign sf_set  = fq[0][DS+1:2];
assign sf_way  = fq[0][1:0];
assign sf_more = (fn > 1) || (fn == 1 && sp_new);

always_ff @(posedge clk) begin
	if (!nreset) begin
		fn <= '0; fq_ovf <= 1'b0;
		for (int i = 0; i < FQ; i++) fq[i] <= '0;
	end
	else begin
		logic [$clog2(FQ):0] n;
		n = fn;
		if (sf_ack) begin
			for (int i = 0; i < FQ - 1; i++) fq[i] <= fq[i + 1];
			n = n - 1'd1;
		end
		if (sp_new) begin
			if (n < FQ) begin
				fq[n] <= {sp_l[DS-1:0], sp_way};
				n = n + 1'd1;
			end
			else fq_ovf <= 1'b1;
		end
		fn <= n;
		if (sf_ack && fn == 0) fq_ovf <= 1'b1;      // (cannot happen: for the bench)
	end
end

//--------------------------------------------------------------------------
// full lookups (a line that may be waiting for its push)
//--------------------------------------------------------------------------
logic [26:0] dq [DQ];
logic [$clog2(DQ):0] dn;
logic        dbusy;             // the head is being looked up

always_ff @(posedge clk) begin
	dc_inv <= 1'b0;
	if (!nreset) begin
		dn <= '0; dbusy <= 1'b0; dc_req <= 1'b0; dc_pa <= '0; dq_ovf <= 1'b0;
		for (int i = 0; i < DQ; i++) dq[i] <= '0;
	end
	else begin
		logic [$clog2(DQ):0] n;
		logic dup, pop;
		n = dn;
		pop = dbusy && dc_look;
		// the head's lookup: invalidate on a hit, then the next entry
		if (pop) begin
			dc_inv <= dc_hit;
			dc_req <= 1'b0;
			dbusy  <= 1'b0;
			for (int i = 0; i < DQ - 1; i++) dq[i] <= dq[i + 1];
			n = n - 1'd1;
		end
		if (sp_v && sp_slow) begin
			// (a head whose lookup ends now does not cover a new snoop)
			dup = 1'b0;
			for (int i = 0; i < DQ; i++)
				if (i < dn && !(pop && i == 0) && dq[i] == sp_l) dup = 1'b1;
			if (!dup) begin
				if (n < DQ) begin
					dq[n] <= sp_l;
					n = n + 1'd1;
				end
				else dq_ovf <= 1'b1;
			end
		end
		dn <= n;
		// the head's lookup starts at once.  Not in the clock a lookup
		// ends: the DMU's port waits for the request to drop.
		if (!dbusy && n != 0) begin
			dc_req <= 1'b1;
			dc_pa  <= {(dn != 0) ? dq[0] : sp_l, 5'd0};
			dbusy  <= 1'b1;
		end
	end
end

// the data cache's invalidations hold the processor's next transfer (a
// push of a line a snoop hit must not go out); the instruction cache's do
// not, the fetch unit making them only outside a line fill
assign busy = snoop || sp_v || (fn != 0) || (dn != 0) || dc_req || dbusy;

//--------------------------------------------------------------------------
// instruction cache queue: two entries, overflow -> every line
//--------------------------------------------------------------------------
logic        iq_v1, iq_all;
logic [26:0] iq_l1;
always_ff @(posedge clk) begin
	if (!nreset) begin
		ic_req <= 1'b0; ic_pa <= '0; ic_all <= 1'b0;
		iq_v1 <= 1'b0; iq_all <= 1'b0; iq_l1 <= '0;
	end
	else begin
		logic        v0, a0, v1, ov;
		logic [26:0] l0, l1;
		v0 = ic_req; a0 = ic_all; l0 = ic_pa[31:5];
		v1 = iq_v1;  ov = iq_all; l1 = iq_l1;
		if (ic_done) begin
			// the head is done: the second entry moves up
			v0 = v1 || ov; a0 = ov; l0 = l1;
			v1 = 1'b0; ov = 1'b0;
		end
		if (snoop) begin
			if (!v0) begin v0 = 1'b1; a0 = 1'b0; l0 = nl; end
			else if (a0 || l0 == nl || ov || (v1 && l1 == nl)) ;   // covered
			else if (!v1) begin v1 = 1'b1; l1 = nl; end
			else ov = 1'b1;
		end
		ic_req <= v0; ic_all <= a0; ic_pa <= {l0, 5'd0};
		iq_v1  <= v1; iq_all <= ov; iq_l1 <= l1;
	end
end

endmodule
