// ColdFrostV5e - functional V5e development core derived from ColdFrost / AP68060.
// Build alongside the shared RTL: iverilog -g2012 -s ColdFrostV5e -f tb/core.f rtl/ColdFrostV5e.sv
// Same bus and reset interface as ColdFrost. Private decode, execution,
// EMAC and MMU stages keep the V4e design and its opcode tables intact.
// ISA_C additions follow the ColdFire Programmer's Reference Manual Rev. 3:
// BITREV, BYTEREV, FF1, STLDSR (STRLDSR) and the EMAC_B dual-accumulate
// register forms. A load uses the original single-accumulator encoding.
// V5 architecture presentation, slides 8-12: model a four-entry D1
// return stack, local and global prediction, and two in-order execution
// lanes. Only the primary issues memory, system, control and FP operations.
// ZEBRA=1 models inferences from translator/HARDWARE_COMPATIBILITY.md:
// MOVEC 802[3] inhibits FP in addition to CACR.DF, MMUOR byte commands,
// 16 MiB SZ=3 pages, indexed CPUSHL and the L2 register. ZEBRA=0 removes these
// extensions and restores 1 KiB SZ=3 pages while retaining ISA_C additions.
// Native 32-byte I/D lines use two legacy BIU bursts. L2 capacity and
// control semantics are model parameters, not identified Zebra silicon.
// No DDR controller or HP peripherals. Timing is implementation-specific.

package cf5_pkg;
    // Private operation numbers above OP_MAC in ap68060_pkg.
    localparam logic [6:0] OP_BITREV = 7'd67, OP_BYTEREV = 7'd68,
                           OP_FF1 = 7'd69, OP_STLDSR = 7'd70;

    // A plain register pair carries its second instruction in the otherwise
    // unused branch target. A zero target identifies the early move path.
    function automatic logic parallel_ex(input ap68060_pkg::uop_t u);
        parallel_ex = u.paired && u.target[31:16] != 0;
    endfunction
    function automatic logic load_extend(input ap68060_pkg::uop_t u);
        load_extend = parallel_ex(u) && u.target[31:28] == 4'h7;
    endfunction
    function automatic logic secondary_write(input ap68060_pkg::uop_t u);
        secondary_write = parallel_ex(u) && u.upd_v;
    endfunction
endpackage

//--------------------------------------------------------------------------//
// clk is the processor clock (CLK); bclk_en is CLKEN, marking the CLK      //
// edges that are bus clock (BCLK) edges.  Bidirectional pins are split     //
// into _i/_o/_oe: a_i, ts_n_i and tt_i are the bus as another master      //
// drives it (snooped with SNOOP), d_i the data bus in either direction;   //
// a_oe covers the address, the transfer attributes, TS and BS3-BS0;      //
// lock_oe LOCK and LOCKE (driven negated a bus clock past a_oe when the   //
// bus is released with either asserted, 2.3.7); sas_oe SAS (driven        //
// negated a bus clock past a_oe, 2.4.3).                                  //
// At reset (the last bus clock with RSTI asserted) IPL2-IPL0 and D15-D0   //
// select the special modes (7.14): IPL0 the ignore states (D15-D0 their   //
// counts), IPL1 the native acknowledge termination (TRA), IPL2 the extra  //
// data write hold.                                                        //
//--------------------------------------------------------------------------//

module ColdFrostV5e
	import ap68060_pkg::*;
#(
	parameter bit         ZEBRA        = 1,      // inferred HP controls and page sizes
	parameter bit         FPU_PIPE     = 1,      // overlap independent four-cycle FP commands
	parameter bit         LOOP_PRED    = 1,      // D1's loop exit predictor
	parameter bit         EARLY_RES    = 0,      // AG's early results for younger uops' base and index
	parameter bit         DC1_ATC      = 0,      // DC1's own ATC port and tag compare (65 MHz timing: +290 ALMs)
	parameter bit         SKID         = 0,      // the skid register in front of AG (65 MHz timing: +400 ALMs)
	parameter logic [7:0] PCR_REV      = 8'h06,
	parameter bit         DUAL_ISSUE   = 1,
	parameter bit         BRANCH_FOLD  = 1,
	parameter int         BHT_AW       = 7,
	parameter int         BTB_AW       = 8,
	parameter bit         HAS_FPU      = 1,
	parameter bit         HAS_MMU      = 1,
	// log2(sets), four ways of 32-byte lines, 32 KiB per L1 by default.
	parameter bit         HAS_L2 = 1,
	parameter int         L2_INDEX_BITS = 11,  // 2048 x 32 B = 64 KiB
	parameter int         ISET_BITS = 8,
	parameter int         DSET_BITS = 8,
	localparam int        BTB_TW       = 30 - BTB_AW
)(

	input  logic        clk,
	input  logic        bclk_en,
	input  logic        rsti_n,

	output logic [31:0] a_o,
	output logic        a_oe,
	input  logic [31:0] a_i,
	input  logic        ts_n_i,
	input  logic  [1:0] tt_i,
	input  logic        snoop_n,
	input  logic [31:0] d_i,
	output logic [31:0] d_o,
	output logic        d_oe,
	output logic        rw_n,
	output logic  [1:0] siz,
	output logic  [3:0] bs_n,         // BS0-BS3 (bs_n[0] = BS0, D31-D24)
	output logic  [1:0] tt,
	output logic  [2:0] tm,
	output logic  [1:0] tln,
	output logic  [1:0] upa,
	output logic        ciout_n,
	output logic        lock_n,
	output logic        locke_n,
	output logic        lock_oe,        // LOCK and LOCKE driven
	output logic        sas_oe,         // SAS driven
	output logic        ts_n,
	output logic        tip_n,
	output logic        tip_oe,
	output logic        sas_n,
	input  logic        ta_n,
	input  logic        tea_n,
	input  logic        tra_n,
	input  logic        tci_n,
	input  logic        tbi_n,
	input  logic        cla_n,
	input  logic  [2:0] ipl_n,
	input  logic        avec_n,
	output logic        br_n,
	input  logic        bg_n,
	input  logic        bgr_n,
	input  logic        bb_n_i,
	output logic        bb_n_o,
	output logic        bb_oe,
	input  logic        btt_n_i,
	output logic        btt_n_o,
	output logic        btt_oe,
	output logic        rsto_n,
	input  logic        cdis_n,       // CDIS: disable the caches (contents kept)
	input  logic        mdis_n,       // MDIS: disable page translation
	output logic        ipend_n,      // IPEND
	output logic  [4:0] pst,          // PST4-PST0 (MC68060UM table 2-7), every CLK

	// debug / test
	output logic [31:0] dbg_pc,
	output logic        dbg_retire,
	output logic        dbg_halted,
	output logic        dbg_retire_pair
);

if (ISET_BITS < 7 || ISET_BITS > 8 || DSET_BITS < 6 || DSET_BITS > 8 || L2_INDEX_BITS < 1 || L2_INDEX_BITS > 16) begin : invalid_cache_size
	initial $fatal(1, "ISET_BITS must be 7..8, DSET_BITS 6..8 and L2_INDEX_BITS 1..16");
end

// reset synchronizer: two bus clocks (RSTI is synchronized to the clock-
// enabled edges, 2.8.3, 7.13), so the reset -- and the release of the bus
// pins it begins -- always starts on a bus clock edge.
if (BHT_AW < 1 || BHT_AW > 8 || BTB_AW < 1 || BTB_AW > 8) begin : invalid_predictor_size
	initial $fatal(1, "BHT_AW and BTB_AW must be between 1 and 8");
end

logic [1:0] rst_q = 2'b00;
logic [4:0] rst_hold = 5'd16;
always_ff @(posedge clk) begin
	if (bclk_en) rst_q <= {rst_q[0], rsti_n};
	if (!rst_q[1])            rst_hold <= 5'd16;
	else if (rst_hold != 5'd0) rst_hold <= rst_hold - 5'd1;
end
wire nreset = rst_q[1] && (rst_hold == 5'd0);

// the special modes (7.14): IPL2-IPL0 and D15-D0 registered on the bus
// clock edges while RSTI is asserted; the last one stands
logic        m_ign, m_native, m_hold;
logic [15:0] m_cnt;
always_ff @(posedge clk)
	if (bclk_en && !rsti_n) begin
		m_ign    <= !ipl_n[0];
		m_native <= !ipl_n[1];
		m_hold   <= !ipl_n[2];
		m_cnt    <= d_i[15:0];
	end

// CDIS and MDIS act at the next internal boundary: two bus-clock samples
// (the multiplexed bus mode CDIS selects at reset is not provided)
logic [1:0] cdis_s, mdis_s;
always_ff @(posedge clk)
	if (bclk_en) begin
		cdis_s <= {cdis_s[0], !cdis_n};
		mdis_s <= {mdis_s[0], !mdis_n};
	end
wire cdis = cdis_s[1];
wire mdis = mdis_s[1];

// IPEND and PST change on any processor clock, whatever CLKEN says
// (MC68060UM 7.1); PST is $10 in reset (table 2-8)
logic        irq_pending;
logic  [4:0] pst5;
always_ff @(posedge clk) begin
	if (!nreset) begin
		ipend_n <= 1'b1;
		pst     <= 5'h10;
	end
	else begin
		ipend_n <= !irq_pending;
		pst     <= pst5;
	end
end

// interrupt level synchronizer: IPL2-IPL0 are synchronized to CLK, and a
// level is valid once it has been held for two consecutive CLK periods
// (7.8.1, before figure 7-25).  The three pins settle at
// different times when the level changes, so for a clock the synchronized
// value can be one no device raised (0 to 3 passing through 1); the two
// samples must agree before the core sees a new level.
logic [2:0] ipl_s1 = 3'd0, ipl_s2 = 3'd0, ipl_s3 = 3'd0, ipl_v = 3'd0;
always_ff @(posedge clk) begin
	ipl_s1 <= ~ipl_n;
	ipl_s2 <= ipl_s1;
	ipl_s3 <= ipl_s2;
	if (ipl_s2 == ipl_s3) ipl_v <= ipl_s3;
end

//--------------------------------------------------------------------------
// BIU: client 0 data (DMU), client 1 instruction fetch
//--------------------------------------------------------------------------
localparam int NC = 2;
logic [NC-1:0] b_req, b_gnt, b_done, b_err;
logic          b_own;
logic          sn_ovf, sn_busy, sn_act;
logic          sb_empty, sb_err, sb_err_ack;     // the DMU's store buffer
logic  [31:0]  sb_fslw;
busreq_t       b_breq [NC];
logic [255:0]  b_wdata [NC];
logic        kill_now, adv_ag, lk_abandon;
// instruction side <-> DMU
logic        iw_req, iw_fc2, iw_done;
atce_t       iw_ent;
logic [31:0] iw_cause, if_cause;
logic [31:0] iw_va;
logic        ic_inv, ic_inv_done;
logic  [1:0] ic_inv_scope;
logic [31:0] ic_inv_pa;
logic        iatc_flush_all, iatc_flush_page, iatc_flush_ng, iatc_flush_fc2;
logic [31:0] iatc_flush_la;
logic        iatc_wr, iatc_wfc2;
logic [31:0] iatc_wla;
atce_t       iatc_went;
logic        ras_rv;
logic  [2:0] ras_rtp;
logic  [3:0] ras_rn;
logic          b_rvalid;
logic          b_rclient;
logic [31:0]   b_rdata;
logic  [2:0]   b_rbeat;
logic          b_ravec, b_rtci;
logic  [1:0]   b_errbeat;
logic          b_idle;
logic          rsto_req, rsto_busy;
logic          be_fstop;
logic          b_drop, b_more;

logic [1:0] mem_req, mem_gnt, mem_done, mem_err, mem_rbeat;
logic mem_rvalid, mem_rclient, mem_rtci;
logic [31:0] mem_rdata;
wire [127:0] mem_wdata [2];
wire busreq_t mem_breq [2];
logic l2_enabled, l2_flush;
cf5_l2 #(.INDEX_BITS(L2_INDEX_BITS)) l2 (
	.clk(clk), .nreset(nreset), .enable(HAS_L2 && l2_enabled),
	.invalidate(l2_flush), .snooping(sn_busy || sn_act || (!a_oe && !ts_n_i && !snoop_n)),
	.drop(b_drop), .req(b_req & ~{be_fstop || rsto_busy, 1'b0}),
	.breq(b_breq), .wdata(b_wdata), .gnt(b_gnt), .done(b_done), .err(b_err),
	.rvalid(b_rvalid), .rclient(b_rclient), .rdata(b_rdata), .rbeat(b_rbeat), .rtci(b_rtci),
	.mem_req(mem_req), .mem_breq(mem_breq), .mem_wdata(mem_wdata),
	.mem_gnt(mem_gnt), .mem_done(mem_done), .mem_err(mem_err), .mem_idle(b_idle),
	.mem_rvalid(mem_rvalid), .mem_rclient(mem_rclient), .mem_rdata(mem_rdata),
	.mem_rbeat(mem_rbeat), .mem_rtci(mem_rtci)
);
ap68060_biu #(.NC(NC)) biu (
	.clk(clk), .nreset(nreset), .bclk_en(bclk_en),
	.m_ign(m_ign), .m_native(m_native), .m_hold(m_hold), .m_cnt(m_cnt),
	.req(mem_req), .breq(mem_breq), .wdata(mem_wdata),
	.gnt(mem_gnt), .done(mem_done), .err(mem_err),
	.rvalid(mem_rvalid), .rclient(mem_rclient), .rdata(mem_rdata), .rbeat(mem_rbeat),
	.ravec(b_ravec), .rtci(mem_rtci), .errbeat(b_errbeat), .idle(b_idle), .own(b_own),
	.unlock(lk_abandon), .sn_busy(sn_busy || sn_act), .halt(dbg_halted), .drop({1'b0, b_drop}), .more({1'b0, b_more}),   // (the DMU engine sees no grant while frozen)
	.rsto_req(rsto_req), .rsto_busy(rsto_busy),
	.a_o(a_o), .a_oe(a_oe), .d_i(d_i), .d_o(d_o), .d_oe(d_oe),
	.rw_n(rw_n), .siz(siz), .bs_n(bs_n), .tt(tt), .tm(tm), .tln(tln), .upa(upa),
	.ciout_n(ciout_n), .lock_n(lock_n), .locke_n(locke_n), .lk_oe(lock_oe),
	.ts_n(ts_n), .tip_n(tip_n), .tip_oe(tip_oe), .sas_n(sas_n), .sas_oe(sas_oe),
	.ta_n(ta_n), .tea_n(tea_n), .tra_n(tra_n),
	.tci_n(tci_n), .tbi_n(tbi_n), .avec_n(avec_n), .cla_n(cla_n),
	.br_n(br_n), .bg_n(bg_n), .bgr_n(bgr_n), .ts_n_i(ts_n_i),
	.bb_n_i(bb_n_i), .bb_n_o(bb_n_o), .bb_oe(bb_oe),
	.btt_n_i(btt_n_i), .btt_n_o(btt_n_o), .btt_oe(btt_oe),
	.rsto_n(rsto_n)
);

//--------------------------------------------------------------------------
// bus snooper
//--------------------------------------------------------------------------
logic        sn_req, sn_look, sn_hit, sn_dirty, sn_inv, sn_wr;
logic [31:0] sn_pa;
logic [255:0] sn_line;
logic [31:0] sn_wword;
logic [31:0] sn_wbe;
logic        sn_ic, sn_ic_all, sn_ic_done, sn_ihit;
logic        sf_req, sf_more, sf_ack, dt_we, dv_we, dv_lv, pq0_v, pq1_v;
logic  [DSET_BITS-1:0] sf_set, dt_set, dv_set;
logic  [1:0] sf_way, dt_way;
logic [26-DSET_BITS:0] dt_tag;
logic  [3:0] dv_wm;
logic [26:0] pq0_l, pq1_l;
logic [31:0] sn_ic_pa;

cf5_snoop #(.DS(DSET_BITS)) snoop (
	.clk(clk), .nreset(nreset), .bclk_en(bclk_en), .own(a_oe),
	.a_i(a_i), .ts_n_i(ts_n_i), .tt_i(tt_i), .snoop_n(snoop_n),
	.dc_req(sn_req), .dc_pa(sn_pa), .dc_look(sn_look), .dc_hit(sn_hit),
	.dc_inv(sn_inv), .dc_ovf(sn_ovf), .busy(sn_busy),
	.sf_req(sf_req), .sf_set(sf_set), .sf_way(sf_way), .sf_more(sf_more), .sf_ack(sf_ack),
	.dt_we(dt_we), .dt_set(dt_set), .dt_way(dt_way), .dt_tag(dt_tag),
	.dv_we(dv_we), .dv_set(dv_set), .dv_wm(dv_wm), .dv_lv(dv_lv),
	.pq0_v(pq0_v), .pq0_l(pq0_l), .pq1_v(pq1_v), .pq1_l(pq1_l),
	.ic_req(sn_ic), .ic_pa(sn_ic_pa), .ic_all(sn_ic_all), .ic_done(sn_ic_done)
);
assign sn_wr    = 1'b0;          // (the 68060 never takes snooped data)
assign sn_wbe   = '0;
assign sn_wword = '0;

//--------------------------------------------------------------------------
// back end and front end
//--------------------------------------------------------------------------
logic        redir_v, flush, fe_flush;
logic [31:0] redir_pc;
logic        exc_go;
logic  [3:0] exc_kind;
logic  [4:0] exc_ssp;
logic        ucond_v, ucond;
logic [15:0] sr;
logic [31:0] vbr, cacr;
logic        bc_clr, zebra_df;
logic  [2:0] sfc, dfc;
logic [31:0] dtt0, dtt1, itt0, itt1, tc;
logic        q_odd;
logic        dm_hold1, mt_v, mt_ng, mt_wr, mt_done;
logic  [2:0] mt_op, mt_fc;
logic  [1:0] mt_scope, mt_caches;
logic [31:0] mt_addr, mt_pa, mt_fslw, urp, srp, dm_st_faddr;
logic        mt_fault, dm_lkend, dm_iack_end;
logic  [2:0] iack_lvl;
logic  [1:0] dm_ack;

logic        dm_req, adv_dc1, adv_dc2, adv_ex, adv_wb;
logic [31:0] dm_va;
logic  [1:0] dm_mem, dm_msz;
logic  [2:0] dm_fc;
logic        dm_lock, dm_locke, dm_super, dm_mapped, dm_noalloc, dm_older;
logic        bht_we, tw_busy;
logic        call_train;
logic [31:0] call_pc, call_target;
logic  [7:0] bht_wa;
logic        bht_dis;
logic        lp_we, lp_tk, lp_mp;
logic [11:0] lp_wa;
logic        dm_dc2_rdy, dm_fault, dm_st_v, dm_st_rdy, dm_st_fault;
logic [31:0] dm_ldata, dm_faddr, dm_st_data, dm_ldata_al;
logic        dm_ldata_alv;
logic  [7:0] dm_fvec;
logic [31:0] dm_fslw, dm_st_fslw;

logic  [1:0] uq_n;
uop_t        uq0;
logic        uo_rdy;
uop_t issue_packet;
// D2 is shared with V4e. Give a second execute operation the two AG
// read ports normally used for the base and index of a memory access.
function automatic logic [7:0] quick_step(input logic [15:0] op);
	logic [7:0] amount;
	amount = op[11:9] == 0 ? 8'd8 : {5'd0,op[11:9]};
	quick_step = op[8] ? -amount : amount;
endfunction
function automatic uop_t route_pair(input uop_t u);
	uop_t p;
	logic [15:0] w;
	logic mac2, quick, eor2;
	p = u;
	// The shared sequencer annotates V4e timing. V5e uses unit readiness.
	p.extra_clocks = 0;
	// The shared sequencer assumes every folded branch was taken.
	// D1 also issues fall-through pairs and carries the prediction in bhc.
	if (u.folded_bcc) begin
		p.pred = u.bhc[1];
		p.bcp = u.bhc[1];
	end
	if (cf5_pkg::parallel_ex(u)) begin
		w = u.target[31:16];
		mac2 = w[15:12] == 4'ha;
		quick = w[15:12] == 4'h5;
		eor2 = w[15:12] == 4'hb;
		p.base_v = !quick;
		p.base = {2'b0, (mac2 || eor2) ? w[11:9] : w[2:0]};
		p.idx_v = 1;
		p.idx = {2'b0, (mac2 || eor2 || quick) ? w[2:0] : w[11:9]};
		p.idx_l = 1;
		p.scale = 0;
		p.disp = 0;
		p.upd_v = !mac2;
		p.upd_reg = p.idx;
		p.a_upd = 0;
		p.b_upd = 0;
		// Address-only operations use the existing AG update ports.
		// A second MOVEA reads its source before the primary commits.
		if (w[15:12] == 7) begin
			// MOVE (An),Dn + MVS/MVZ Dm,Dk. Keep the load base and
			// borrow the unused second-update read port for Dm.
			p.base = {2'b01,u.target[2:0]};
			p.idx_v = 0;
			p.upd2_reg = {2'b00,w[2:0]};
		end else if (w[15:12] == 2 || (quick && w[3])) begin
			p.move_first = 1; // preserve the primary CCR
			p.target = 0;
			p.idx_v = 0;
			p.base_v = 1;
			if (u.target[15:12] == 2 && u.target[8:3] == 6'b001001) begin
				p.base = {2'b01,u.target[2:0]};
				p.upd_reg = {2'b01,u.target[11:9]};
				p.upd2_v = 1;
				p.upd2_reg = {2'b01,w[2:0]};
				p.upd2_amt = quick_step(w);
			end else if (u.target[15:12] == 5 && u.target[3]) begin
				p.base = {2'b01,u.target[2:0]};
				p.upd_reg = p.base;
				p.disp = {{24{u.target[8]}}, quick_step(u.target[15:0])};
				p.upd2_v = 1;
				p.upd2_reg = {2'b01,w[2:0]};
				p.upd2_amt = quick_step(w);
			end else begin
				p.base = {2'b01,w[2:0]};
				p.upd_reg = quick ? p.base : {2'b01,w[11:9]};
				p.disp = quick ? {{24{w[8]}},quick_step(w)} : 0;
			end
		end
	end
	route_pair = p;
endfunction
assign issue_packet = route_pair(uq0);

logic [31:0] fetch_va, fetch_pa;
logic fetch_valid, fetch_super, fetch_fault, fetch_miss, translate;
cf5_backend #(.ZEBRA(ZEBRA), .HAS_MMU(HAS_MMU), .HAS_FPU(HAS_FPU), .FPU_PIPE(FPU_PIPE), .EARLY_RES(EARLY_RES), .SKID(SKID),
                  .PCR_REV(PCR_REV)) be (
	.l2_enabled(l2_enabled), .l2_flush(l2_flush), .zebra_df(zebra_df), .mdis(mdis), .fetch_valid(fetch_valid), .fetch_va(fetch_va), .fetch_pa(fetch_pa), .fetch_super(fetch_super),
	.fetch_fault(fetch_fault), .fetch_miss(fetch_miss), .translate(translate),
	.clk(clk), .nreset(nreset),
	.in_v(uq_n != 2'd0), .in_u(issue_packet), .in_rdy(uo_rdy),
	.redir_v(redir_v), .redir_pc(redir_pc), .flush(flush), .fe_flush(fe_flush),
	.ras_rv(ras_rv), .ras_rtp(ras_rtp), .ras_rn(ras_rn),
	.exc_go(exc_go), .exc_kind(exc_kind), .exc_ssp(exc_ssp),
	.ucond_v(ucond_v), .ucond(ucond),
	.sr(sr), .vbr(vbr), .cacr(cacr), .bc_clr(bc_clr), .sfc(sfc), .dfc(dfc),
	.dm_req(dm_req), .dm_va(dm_va), .dm_mem(dm_mem), .dm_msz(dm_msz),
	.dm_fc(dm_fc), .dm_lock(dm_lock), .dm_locke(dm_locke), .dm_super(dm_super), .dm_mapped(dm_mapped), .dm_noalloc(dm_noalloc), .dm_ack(dm_ack), .dm_older(dm_older),
	.call_train(call_train), .call_pc(call_pc), .call_target(call_target),
	.bht_we(bht_we), .bht_wa(bht_wa), .bht_dis(bht_dis),
	.lp_we(lp_we), .lp_wa(lp_wa), .lp_tk(lp_tk), .lp_mp(lp_mp), .sn_ihit(sn_ihit),
	.tw_busy(tw_busy), .pst5(pst5),
	.irq_pending(irq_pending),
	.adv_dc1(adv_dc1), .adv_dc2(adv_dc2), .adv_ex(adv_ex), .adv_wb(adv_wb),
	.dm_dc2_rdy(dm_dc2_rdy), .dm_ldata(dm_ldata), .dm_ldata_al(dm_ldata_al), .dm_ldata_alv(dm_ldata_alv), .dm_fault(dm_fault),
	.dm_fvec(dm_fvec), .dm_faddr(dm_faddr), .dm_fslw(dm_fslw), .if_cause(if_cause),
	.dm_st_v(dm_st_v), .dm_st_data(dm_st_data), .dm_st_rdy(dm_st_rdy),
	.dm_st_fault(dm_st_fault), .dm_st_fslw(dm_st_fslw), .dm_lkend(dm_lkend), .dm_iack_end(dm_iack_end),
	.sb_empty(sb_empty), .sb_err(sb_err), .sb_fslw(sb_fslw), .sb_err_ack(sb_err_ack),
	.dm_hold1(dm_hold1), .mt_v(mt_v), .mt_op(mt_op), .mt_scope(mt_scope),
	.mt_caches(mt_caches), .mt_addr(mt_addr), .mt_fc(mt_fc), .mt_ng(mt_ng),
	.mt_wr(mt_wr), .mt_done(mt_done), .mt_pa(mt_pa), .mt_fault(mt_fault), .mt_fslw(mt_fslw),
	.dm_st_faddr(dm_st_faddr),
	.urp(urp), .srp(srp),
	.ipl(ipl_v), .iack_lvl(iack_lvl), .rsto_req(rsto_req), .rsto_busy(rsto_busy),
	.kill_now(kill_now), .lk_abandon(lk_abandon), .adv_ag(adv_ag),
	.dtt0(dtt0), .dtt1(dtt1), .itt0(itt0), .itt1(itt1), .tc(tc),
	.dbg_pc(dbg_pc), .dbg_retire(dbg_retire), .dbg_retire_pair(dbg_retire_pair),
	.halted(dbg_halted), .fetch_stop(be_fstop)
);

cf5_dmu #(.ZEBRA(ZEBRA), .DS(DSET_BITS), .DC1_ATC(DC1_ATC)) dmu (
	.clk(clk), .nreset(nreset),
	.adv_ag(adv_ag), .dm_req(dm_req), .dm_va(dm_va), .dm_mem(dm_mem),
	.dm_msz(dm_msz), .dm_fc(dm_fc), .dm_lock(dm_lock), .dm_locke(dm_locke),
	.dm_super(dm_super), .dm_mapped(dm_mapped), .dm_noalloc(dm_noalloc), .dm_ack(dm_ack), .iack_lvl(iack_lvl),
	.dm_older(dm_older),
	.adv_dc1(adv_dc1), .adv_dc2(adv_dc2), .adv_ex(adv_ex), .adv_wb(adv_wb),
	.kill_now(kill_now), .dm_hold1(dm_hold1),
	.dc2_rdy(dm_dc2_rdy), .ldata(dm_ldata), .ldata_al(dm_ldata_al), .ldata_alv(dm_ldata_alv), .fault(dm_fault), .fvec(dm_fvec),
	.faddr(dm_faddr), .fslw(dm_fslw),
	.st_v(dm_st_v), .st_data(dm_st_data), .st_rdy(dm_st_rdy),
	.st_fault(dm_st_fault), .st_fslw(dm_st_fslw), .st_faddr(dm_st_faddr), .lkend(dm_lkend), .iack_end(dm_iack_end),
	.mt_v(mt_v), .mt_op(mt_op), .mt_scope(mt_scope), .mt_caches(mt_caches),
	.mt_addr(mt_addr), .mt_fc(mt_fc), .mt_ng(mt_ng), .mt_wr(mt_wr),
	.mt_done(mt_done), .mt_pa(mt_pa), .mt_fault(mt_fault), .mt_fslw(mt_fslw),
	.cacr(cacr), .tc(tc), .urp(urp), .srp(srp),
	.dtt0(dtt0), .dtt1(dtt1), .itt0(itt0), .itt1(itt1),
	.cdis(cdis), .mdis(1'b1), .tw_busy(tw_busy),
	.iw_req(iw_req), .iw_va(iw_va), .iw_fc2(iw_fc2), .iw_done(iw_done), .iw_ent(iw_ent),
	.iw_cause(iw_cause),
	.ic_inv(ic_inv), .ic_inv_scope(ic_inv_scope), .ic_inv_pa(ic_inv_pa),
	.ic_inv_done(ic_inv_done),
	.iatc_flush_all(iatc_flush_all), .iatc_flush_page(iatc_flush_page),
	.iatc_flush_ng(iatc_flush_ng), .iatc_flush_la(iatc_flush_la),
	.iatc_flush_fc2(iatc_flush_fc2), .iatc_wr(iatc_wr), .iatc_wla(iatc_wla),
	.iatc_wfc2(iatc_wfc2), .iatc_went(iatc_went),
	.bi_req(b_req[0]), .bi_breq(b_breq[0]), .bi_wdata(b_wdata[0]),
	.bi_gnt(b_gnt[0]), .bi_done(b_done[0]), .bi_err(b_err[0]), .bi_drop(b_drop), .bi_more(b_more),
	.bi_rvalid(b_rvalid && b_rclient == 1'b0), .b_rdata(b_rdata), .b_rbeat(b_rbeat),
	.sb_empty(sb_empty), .sb_err(sb_err), .sb_fslw(sb_fslw), .sb_err_ack(sb_err_ack),
	.b_ravec(b_ravec), .b_rtci(b_rtci),
	.sn_req(sn_req), .sn_pa(sn_pa), .sn_look(sn_look), .sn_hit(sn_hit),
	.sn_dirty(sn_dirty), .sn_line(sn_line), .sn_inv(sn_inv), .sn_act(sn_act), .sn_wr(sn_wr),
	.sn_wbe(sn_wbe), .sn_wword(sn_wword),
	.sf_req(sf_req), .sf_set(sf_set), .sf_way(sf_way), .sf_more(sf_more), .sf_ack(sf_ack),
	.dt_we(dt_we), .dt_set(dt_set), .dt_way(dt_way), .dt_tag(dt_tag),
	.dv_we(dv_we), .dv_set(dv_set), .dv_wm(dv_wm), .dv_lv(dv_lv),
	.pq0_v(pq0_v), .pq0_l(pq0_l), .pq1_v(pq1_v), .pq1_l(pq1_l)
);


// front end
wire [15:0] win [8];
logic  [7:0] win_flt, win_fdem, win_fatc, win_bt;
logic [31:0] bt_tgt;
logic        btb_we, btb_wv, btb_wslot;
logic [BTB_AW-1:0] btb_wi;
logic [BTB_TW-1:0] btb_wtag;
logic [30:0] btb_wtgt;
logic  [1:0] btb_wkind;
logic [30:0] d_ras;
logic  [2:0] d_ras_tp;
logic  [3:0] d_ras_n;
pd_t         pd0, pd0_n;
logic        target_bypass, target_push;
logic [9:0]  target_rt;
logic  [3:0] qcnt;
logic [31:0] qpc;
logic  [2:0] consume;
logic        d_redir_v;
logic [31:0] d_redir_pc;
logic  [1:0] rq_n;
dinst_t      rq0, rq1;
logic        rq_pop, rq_pop_e;

cf5_fetch #(.ZEBRA(ZEBRA), .IS(ISET_BITS), .BTB_AW(BTB_AW), .DIRECT_TARGET(BRANCH_FOLD && DUAL_ISSUE)) fetch (
	.fetch_valid(fetch_valid), .fetch_va(fetch_va), .fetch_pa(fetch_pa), .fetch_super(fetch_super),
	.fetch_fault(fetch_fault), .fetch_miss(fetch_miss), .translate(translate),
	.clk(clk), .nreset(nreset),
	.redir_v(redir_v), .redir_pc(redir_pc),
	.d_redir_v(d_redir_v), .d_redir_pc(d_redir_pc),
	// no fetches while stopped or halted, nor while RSTO is asserted
	// (MC68060UM 7.8.2.1: no bus activity after the LPSTOP broadcast; 2.8.4:
	// all bus cycles are suspended before RSTO is asserted)
	.stop(be_fstop || rsto_busy), .smode(sr[13]),
	.cacr(cacr), .tc(tc), .itt0(itt0), .itt1(itt1), .cdis(cdis), .mdis(1'b1),
	.win(win), .win_flt(win_flt), .win_fdem(win_fdem), .win_fatc(win_fatc),
	.win_bt(win_bt), .bt_tgt(bt_tgt),
	.target_bypass(target_bypass), .pd0(pd0), .pd0_n(pd0_n), .qcnt(qcnt), .qpc(qpc), .consume(consume),
	.q_odd(q_odd),
	.bc_clr(bc_clr),
	.btb_we(btb_we), .btb_wi(btb_wi), .btb_wv(btb_wv), .btb_wtag(btb_wtag),
	.btb_wslot(btb_wslot), .btb_wkind(btb_wkind), .btb_wtgt(btb_wtgt),
	.d_ras(d_ras), .d_ras_tp(d_ras_tp), .d_ras_n(d_ras_n),
	.iw_req(iw_req), .iw_va(iw_va), .iw_fc2(iw_fc2), .iw_done(iw_done),
	.iw_ent(iw_ent), .iw_cause(iw_cause), .if_cause(if_cause),
	.iatc_wr(iatc_wr), .iatc_wla(iatc_wla), .iatc_wfc2(iatc_wfc2), .iatc_went(iatc_went),
	.iatc_flush_all(iatc_flush_all), .iatc_flush_page(iatc_flush_page),
	.iatc_flush_ng(iatc_flush_ng), .iatc_flush_la(iatc_flush_la),
	.iatc_flush_fc2(iatc_flush_fc2),
	.ic_inv(ic_inv), .ic_inv_scope(ic_inv_scope), .ic_inv_pa(ic_inv_pa),
	.ic_inv_done(ic_inv_done),
	.sn_inv(sn_ic), .sn_inv_pa(sn_ic_pa), .sn_inv_all(sn_ic_all), .sn_inv_done(sn_ic_done),
	.sn_ihit(sn_ihit),
	.b_req(b_req[1]), .b_breq(b_breq[1]),
	.b_gnt(b_gnt[1]), .b_done(b_done[1]), .b_err(b_err[1]),
	.b_rvalid(b_rvalid && b_rclient == 1'b1), .b_rdata(b_rdata), .b_rbeat(b_rbeat),
	.b_rtci(b_rtci)
);
assign b_wdata[1] = '0;

cf5_decode #(.ZEBRA(ZEBRA), .HAS_FPU(HAS_FPU), .HAS_MMU(HAS_MMU), .LOOP_PRED(LOOP_PRED), .BRANCH_FOLD(BRANCH_FOLD),
                 .BHT_AW(BHT_AW), .BTB_AW(BTB_AW)) dec (
	.call_train(call_train), .call_pc(call_pc), .call_target(call_target),
	.call_enable(cacr[23]), .clear_calls(bc_clr || ic_inv),
	.fpu_disabled(cacr[4] || zebra_df), .allow_pair(DUAL_ISSUE && !sr[15]),
	.clk(clk), .nreset(nreset), .flush(fe_flush),
	.ras_rv(ras_rv), .ras_rtp(ras_rtp), .ras_rn(ras_rn),
	.win(win), .win_flt(win_flt), .win_fdem(win_fdem), .win_fatc(win_fatc),
	.win_bt(win_bt), .bt_tgt(bt_tgt),
	.target_bypass(target_bypass), .pd0(pd0), .pd0_n(pd0_n), .qcnt(qcnt), .qpc(qpc), .q_odd(q_odd),
	.smode(sr[13]),
	.consume(consume), .d_redir_v(d_redir_v), .d_redir_pc(d_redir_pc),
	.target_push(target_push), .target_rt(target_rt),
	.rq_n(rq_n), .rq0(rq0), .rq1(rq1), .rq_pop(rq_pop), .rq_pop_e(rq_pop_e),
	.bht_we(bht_we), .bht_wa(bht_wa), .bht_dis(bht_dis),
	.lp_we(lp_we), .lp_wa(lp_wa), .lp_tk(lp_tk), .lp_mp(lp_mp),
	.btb_we(btb_we), .btb_wi(btb_wi), .btb_wv(btb_wv), .btb_wtag(btb_wtag),
	.btb_wslot(btb_wslot), .btb_wkind(btb_wkind), .btb_wtgt(btb_wtgt),
	.ras_o(d_ras), .ras_tp_o(d_ras_tp), .ras_n_o(d_ras_n)
);

ap68060_useq useq (
	.clk(clk), .nreset(nreset), .flush(fe_flush),
	.target_push(target_push), .target_rt(target_rt),
	.rq_n(rq_n), .rq0(rq0), .rq1(rq1), .rq_pop(rq_pop), .rq_pop_e(rq_pop_e),
		.smode(sr[13]),
	.exc_go(exc_go), .exc_kind(exc_kind), .exc_ssp(exc_ssp),
	.uq_n(uq_n), .uq0(uq0), .uq_pop(uo_rdy && uq_n != 2'd0)
);

endmodule

//--------------------------------------------------------------------------//
// cf5_decode - D1 instruction parse, derived from ap68060_decode.sv        //
//                                                                          //
//   operation word | fixed extension words | immediate | EA0 ext | EA1 ext //
//                                                                          //
//                                                                          //
// Records go to D2 through a two-entry FIFO, so neither side depends on   //
// the other combinationally.  PC-relative displacements, branch targets   //
// and the next PC are added here.  Branches are predicted here (Bcc by    //
// the static rule and a history table, JSR/JMP absolute and PC-relative,  //
// RTS by a return stack) and redirect fetch, unless the fetch BTB already //
// took the same branch; D1 checks every word the BTB flagged.  Illegal,  //
// line A/F, privilege, TRAP #n, odd PC and fetch faults become records    //
// carrying their exception vector.                                        //
//--------------------------------------------------------------------------//

module cf5_decode
	import ap68060_pkg::*, ap68060_upkg::*;
	import cf5_pkg::*;
#(
	parameter bit ZEBRA = 1,
	parameter bit HAS_FPU = 1,
	parameter bit HAS_MMU = 1,
	parameter bit LOOP_PRED = 1,
	parameter bit BRANCH_FOLD = 1,
	parameter int BHT_AW = 7,
	parameter int BTB_AW = 8,
	localparam int BTB_TW = 30 - BTB_AW
)
(
	input  logic        clk,
	input  logic        nreset,
	input  logic        flush,          // back end redirect: drop everything
	input  logic        ras_rv,         // ... with the return stack to restore
	input  logic  [2:0] ras_rtp,
	input  logic  [3:0] ras_rn,

	input  logic [15:0] win [8],
	input  logic  [7:0] win_flt,
	input  logic  [7:0] win_fdem,     // the faulted fetch was a demand fetch
	input  logic  [7:0] win_fatc,     // ... an ATC (MMU) fault
	input  logic  [7:0] win_bt,       // the word ends a branch the fetch BTB took
	input  logic [31:0] bt_tgt,       // its target (the first flagged word's)
	input  pd_t         pd0,
	input  logic        target_bypass,
	input  pd_t         pd0_n,         // pd0 next cycle (the attribute ROM's address)
	input  logic  [3:0] qcnt,
	input  logic [31:0] qpc,
	input  logic        q_odd,
	input  logic        allow_pair,
	input  logic        smode,
	input  logic        fpu_disabled,

	output logic  [2:0] consume,
	output logic        d_redir_v,
	output logic [31:0] d_redir_pc,

	// record FIFO towards D2: rq0 is the head
	output logic        target_push,
	output logic  [9:0] target_rt,
	output logic  [1:0] rq_n,
	output dinst_t      rq0,
	output dinst_t      rq1,
	input  logic        rq_pop,
	input  logic        rq_pop_e,       // implies rq_pop, early (room)

	// Bcc history training (from EX)
	input  logic        call_train, call_enable, clear_calls,
	input  logic [31:0] call_pc, call_target,
	input  logic        bht_we,
	input  logic  [7:0] bht_wa,
	input  logic        bht_dis,        // ... the branch went against the static rule
	// loop exit training (from EX): a backward Bcc/DBcc, taken or not
	input  logic        lp_we,
	input  logic [11:0] lp_wa,
	input  logic        lp_tk,
	input  logic        lp_mp,          // ... and it was mispredicted

	// BTB maintenance (the fetch unit's table)
	output logic        btb_we,
	output logic [BTB_AW-1:0] btb_wi,
	output logic        btb_wv,
	output logic [BTB_TW-1:0] btb_wtag,
	output logic        btb_wslot,
	output logic  [1:0] btb_wkind,
	output logic [30:0] btb_wtgt,
	output logic [30:0] ras_o,        // the return stack's top, for the fetch's
	output logic  [2:0] ras_tp_o,
	output logic  [3:0] ras_n_o
);

`include "gen/ap68060_dec_pla.svh"

//--------------------------------------------------------------------------
// helpers
//--------------------------------------------------------------------------
function automatic logic [2:0] ea_len(input logic [3:0] idx, input logic [15:0] w,
                                      input logic [2:0] immlen);
	logic [2:0] n;
	case (idx)
		EM_AD16, EM_ABSW, EM_PC16: n = 3'd1;
		EM_ABSL: n = 3'd2;
		EM_IMM:  n = immlen;
		EM_AX, EM_PCX: begin
			n = 3'd1;
			if (w[8]) begin
				case (w[5:4])
					2'd2: n = n + 3'd1;
					2'd3: n = n + 3'd2;
					default: ;
				endcase
				case (w[1:0])
					2'd2: n = n + 3'd1;
					2'd3: n = n + 3'd2;
					default: ;
				endcase
			end
		end
		default: n = 3'd0;
	endcase
	ea_len = n;
endfunction

function automatic logic [31:0] sx16(input logic [15:0] v);
	sx16 = {{16{v[15]}}, v};
endfunction

// EA record from its extension words w0.. at instruction word offset p;
// pcb = pc + 2*p (the extension word's address, the PC-relative base),
// already added into bd for PC-relative modes
function automatic ea_t mk_ea(input logic [3:0] idx, input logic [2:0] r,
                              input logic [3:0] p, input logic [2:0] immlen,
                              input logic [31:0] pcb,
                              input logic [15:0] w0, input logic [15:0] w1,
                              input logic [15:0] w2, input logic [15:0] w3,
                              input logic [15:0] w4);
	ea_t e;
	logic [31:0] bdx, pcs;
	// the full-format base displacement (AX/PCX), formed for every mode, so
	// PC16 and PCX (exclusive) add the PC with one adder
	case (w0[5:4])
		2'd2:    bdx = sx16(w1);
		2'd3:    bdx = {w1, w2};
		default: bdx = 32'd0;
	endcase
	if (!w0[8]) bdx = {{24{w0[7]}}, w0[7:0]};
	pcs = pcb + ((idx == EM_PC16) ? sx16(w0) : bdx);
	e = '0;
	e.m    = idx;
	e.r    = r;
	e.xoff = p[2:0];
	case (idx)
		EM_AD16, EM_ABSW: e.bd = sx16(w0);
		EM_PC16: e.bd = pcs;
		EM_ABSL: e.bd = {w0, w1};
		EM_IMM:  e.bd = (immlen == 3'd1) ? {16'd0, w0} : {w0, w1};
		EM_AX, EM_PCX: begin
			e.xa = w0[15];
			e.xr = w0[14:12];
			e.xl = w0[11];
			e.sc = w0[10:9];
			if (w0[8]) begin
				logic [15:0] o0, o1;
				e.bs = w0[7];
				e.is = w0[6];
				case (w0[5:4])
					2'd2: begin o0 = w2; o1 = w3; end
					2'd3: begin o0 = w3; o1 = w4; end
					default: begin o0 = w1; o1 = w2; end
				endcase
				if (w0[1:0] != 2'd0)
					e.mi = (w0[2] && !w0[6]) ? 2'd2 : 2'd1;
				case (w0[1:0])
					2'd2: e.od = sx16(o0);
					2'd3: e.od = {o0, o1};
					default: e.od = 32'd0;
				endcase
			end
			// PC-relative with the base not suppressed: the PC is added here
			e.bd = (idx == EM_PCX && !e.bs) ? pcs : bdx;
		end
		default: ;
	endcase
	mk_ea = e;
endfunction

// effective first micro-instruction given the routine's leading jump
function automatic logic jcond(input logic [4:0] jc, input logic [3:0] e0,
                               input logic [3:0] e1, input logic [15:0] ext1,
                               input logic [1:0] s, input logic [2:0] ry);
	logic m0, m1;
	m0 = (e0 >= EM_AI) && (e0 != EM_IMM) && (e0 != EM_NONE);
	m1 = (e1 >= EM_AI) && (e1 != EM_IMM) && (e1 != EM_NONE);
	case (jc)
		JC_ALWAYS:   jcond = 1'b1;
		JC_EA0_MEM:  jcond = m0;
		JC_EA1_MEM:  jcond = m1;
		JC_EA0_REG:  jcond = (e0 == EM_DN) || (e0 == EM_AN);
		JC_EA0_DN:   jcond = (e0 == EM_DN);
		JC_EA0_AN:   jcond = (e0 == EM_AN);
		JC_EA0_IMM:  jcond = (e0 == EM_IMM);
		JC_NOT_EA0_MEM: jcond = !m0;
		JC_EXT11:    jcond = ext1[11];
		JC_EXT10:    jcond = ext1[10];
		JC_SZ_L:     jcond = (s == SZ_L);
		JC_SZ_B:     jcond = (s == SZ_B);
		JC_AY7:      jcond = (ry == 3'd7);
		JC_BOTH_MEM: jcond = m0 && m1;
		JC_MASK0:    jcond = (ext1 == 16'd0);
		JC_X1A:      jcond = ext1[15];
		JC_CREG_RF:  jcond = (ext1[11:0] == 12'h800);    // USP
		JC_FP_OC0:   jcond = (ext1[15:13] == 3'b000);
		default:     jcond = 1'b0;
	endcase
endfunction

function automatic logic cf_index_ok(input logic [15:0] extension);
	cf_index_ok = extension[11] && extension[10:9] != 2'b11 && !extension[8];
endfunction

function automatic logic cf_fp_ok(input logic [15:0] opcode, extension);
	logic arithmetic, format_ok, writable;
	case (extension[6:0])
		7'h00, 7'h01, 7'h03, 7'h04, 7'h18, 7'h1a, 7'h20, 7'h22, 7'h23,
		7'h28, 7'h38, 7'h40, 7'h41, 7'h44, 7'h45, 7'h58, 7'h5a, 7'h5c,
		7'h5e, 7'h60, 7'h62, 7'h63, 7'h64, 7'h66, 7'h67, 7'h68, 7'h6c: arithmetic = 1;
		7'h3a: arithmetic = extension[9:7] == 0;
		default: arithmetic = 0;
	endcase
	format_ok = extension[12:10] != 2 && extension[12:10] != 3 && extension[12:10] != 7 &&
	            (extension[12:10] != 5 || opcode[5:3] != 0);
	writable = opcode[5:0] != 6'h3a;
	case (extension[15:13])
		0: cf_fp_ok = opcode[5:0] == 0 && arithmetic;
		2: cf_fp_ok = format_ok && arithmetic;
		3: cf_fp_ok = format_ok && writable && extension[6:0] == 0;
		4, 5: cf_fp_ok = (!extension[13] || writable) && extension[9:0] == 0 &&
		                  (extension[12:10] == 1 || extension[12:10] == 2 || extension[12:10] == 4);
		6, 7: cf_fp_ok = extension[12:8] == 5'b10000 && extension[7:0] != 0 &&
		                  (opcode[5:3] == 2 || opcode[5:3] == 5 || (!extension[13] && !writable));
		default: cf_fp_ok = 0;
	endcase
endfunction

function automatic logic cf_extensions_ok(
	input logic [15:0] opcode, extension,
	input logic source_indexed, input logic [15:0] source_word,
	input logic dest_indexed, input logic [15:0] dest_word);
	cf_extensions_ok = (!source_indexed || cf_index_ok(source_word)) &&
	                   (!dest_indexed || cf_index_ok(dest_word));
	casez (opcode)
		16'b1010???0??00????: cf_extensions_ok = extension[10:9] != 2'b10 &&
		    ((extension & 16'hf02f) == 0 || (extension & 16'hf021) == 1);
		16'b1010???0????????: cf_extensions_ok = extension[10:9] != 2'b10;
		16'h4e7b: cf_extensions_ok = (ZEBRA && extension[11:0] == 12'h802) ||
		                             extension[11:0] == 12'h002 || extension[11:0] == 12'h801 || extension[11:0] == 12'h800 ||
		                             (extension[11:0] >= 12'h004 && extension[11:0] <= 12'h007) ||
                                     (HAS_MMU && (extension[11:0] == 12'h003 || extension[11:0] == 12'h008));
		16'b0100110000??????: cf_extensions_ok = (extension & 16'h87ff) == 0;
		16'b0100110001??????: cf_extensions_ok = (extension & 16'h87f8) == 0;
		default: ;
	endcase
endfunction


function automatic logic has_ext(input logic [3:0] i);
	has_ext = (i != EM_NONE) && (i >= EM_AD16);
endfunction

//--------------------------------------------------------------------------
// the instruction at the head: attributes of its decoder entry
//--------------------------------------------------------------------------
// the head's attributes: a ROM (block RAM) read with the head's entry a
// cycle ahead, so it lines up with pd0 -- not a 276-entry table in logic
pla_t a0;
(* romstyle = "M10K" *) logic [$bits(pla_t)-1:0] attr_rom [0:511];
initial begin
`include "gen/ap68060_attr_rom.svh"
end
logic [$bits(pla_t)-1:0] attr_q;
always_ff @(posedge clk) attr_q <= attr_rom[pd0_n.ent];
always_comb a0 = target_bypass ? ent_attr(pd0.ent,pd0.legal) :
                 pd0.legal ? attr_q : '0;
// synthesis translate_off
always_ff @(posedge clk)
	if (nreset && a0 != ent_attr(pd0.ent, pd0.legal)) begin
		$display("FAIL: decode: the attribute ROM's %h, the table's %h (entry %0d)",
		         a0, ent_attr(pd0.ent, pd0.legal), pd0.ent);
		$finish;
	end
// synthesis translate_on
wire [15:0] opw = win[0];

//--------------------------------------------------------------------------
// state
//--------------------------------------------------------------------------
typedef enum logic [1:0] { PH_IDLE, PH_EA0, PH_EA1 } ph_t;
ph_t         ph;
dinst_t      part;          // record under construction (slow path)
pd_t         part_pd;
logic  [3:0] part_len;      // words consumed so far
logic  [2:0] part_imml;     // EA0 immediate length (slow path)
logic        hold_redir;    // a predicted branch is redirecting fetch

//--------------------------------------------------------------------------
// fast path
//--------------------------------------------------------------------------
wire  [2:0] fb    = pd0.b;
wire  [2:0] fp1   = pd0.p1;
wire        fast  = pd0.legal && !pd0.slow && (pd0.tot <= 4'd7);

//--------------------------------------------------------------------------
// record assembly
//--------------------------------------------------------------------------
dinst_t      nrec;
wire  [31:0] nrec_npc = nrec.pc + {27'd0, nrec.ilen, 1'b0};   // the next instruction
logic        go;            // a record is produced
logic        go_part;       // a slow-path phase completes (no record yet)
logic  [3:0] use_n;
logic        flt;

// A fetch fault is raised for the lowest faulted word of the window (the
// words before it are good, so it is the first faulted word an instruction
// uses).  Codes: EXC_IFB a bus error, EXC_IFA an ATC fault, on a demand
// fetch; EXC_IFS/EXC_IFSA the same on a speculative prefetch, which the
// back end refetches on demand first.  The record's target carries the
// faulting word's address (the format $7 fault address).
logic  [7:0] f_code;
logic [31:0] f_addr;
// A faulted word in the queue is the last one fetch delivers until a
// redirect (it waits in S_HALT), so an instruction that needs more words
// than the queue holds is decoded with what is there: its words reach the
// faulted one, and it takes the fault.  Waiting for the rest would wait
// forever -- an opword fault at an address with A1 set queues ONE word,
// shorter than the two-word instruction its zero word decodes as.
wire   [8:0] q_mask = (9'd1 << qcnt) - 9'd1;
wire         q_flt  = |(win_flt & q_mask[7:0]);
always_comb begin
	logic [2:0] fi;
	fi = 3'd0;
	for (int i = 7; i >= 0; i--) if (win_flt[i]) fi = 3'(i);
	f_addr = qpc + {28'd0, fi, 1'b0};
	f_code = win_fdem[fi] ? (win_fatc[fi] ? EXC_IFA : EXC_IFB)
	                      : (win_fatc[fi] ? EXC_IFSA : EXC_IFS);
end
logic [31:0] ntarget;
// ntarget == bt_tgt without the target adder: a PC-relative target
// qpc + 2 + disp equals bt_tgt exactly when disp == bt_tgt - qpc - 2,
// which is formed from registers alongside the decode (the BTB check
// ends in btb_we and d_redir_v)
logic        teq;
logic        jsr_k;       // a JSR to a known target (see nrec_q)
// a call (BSR, JSR) or a return (RTS), for the return stacks: from the
// decoder's entry (the record's routine is past a first jump D1 resolved,
// which is a longer path), kept from the first part of a multi-part decode
logic        part_call, part_ret;
wire         rcall = (ph == PH_IDLE) ? (a0.rt == UA_BSR || a0.rt == UA_JSR) : part_call;
wire         rret  = (ph == PH_IDLE) ? (a0.rt == UA_RTS) : part_ret;
wire  [31:0] bt_d2 = bt_tgt - qpc - 32'd2;
// synthesis translate_off
always @(posedge clk)
	if (nreset && push && ph == PH_IDLE && bt_end && nrec.pred && teq != (ntarget == bt_tgt))
		$display("DECODE: teq %b disagrees with the target compare at %h", teq, qpc);
// synthesis translate_on
ph_t         nph;

// Branch prediction at D1 (the back end verifies every prediction in EX):
//  * Bcc: the static rule (backward taken), overruled by a configurable
//    history table of 2-bit counters indexed by PC[BHT_AW:1]. A counter counts
//    how often the branch disagreed with the static rule, so the power-up
//    zeros mean "static"; at 2 or more the prediction is inverted.
//  * JSR/JMP to an absolute or PC-relative address: the target.
//  * RTS: a 4-entry return stack, pushed by BSR/JSR records, popped by
//    RTS records (not repaired after a redirect: a wrong entry only costs
//    the redirect EX would have made anyway).
// Last target of a register-indirect JSR. D1 can confirm the BTB
// prediction before the source address register reaches AG. Train
// only at retirement and always compare the real destination in AG.
function automatic logic [4:0] call_index(input logic [31:0] pc);
	call_index = pc[5:1] ^ pc[10:6];
endfunction
logic [31:0] call_valid;
logic [30:0] call_tags [0:31], call_targets [0:31];
wire [4:0] call_read = call_index(qpc);
wire [4:0] call_write = call_index(call_pc);
wire call_hit = call_enable && call_valid[call_read] && call_tags[call_read] == qpc[31:1];
always_ff @(posedge clk) begin
	if (!nreset || clear_calls) call_valid <= 0;
	else if (call_train && call_enable) begin
		call_valid[call_write] <= 1;
		call_tags[call_write] <= call_pc[31:1];
		call_targets[call_write] <= call_target[31:1];
	end
end
logic  [1:0] local_q;
logic [6:0] history;
logic [1:0] global_pht [0:127];
logic [127:0] trained;
// Per-PC alternation confidence supplements gshare when a branch's
// outcomes toggle even though its surrounding history varies.
logic [255:0] alt_valid, last_dis;
logic [3:0] alt_tag [0:255];
logic [1:0] alt_count [0:255];
wire [7:0] alt_w = bht_wa;
wire [6:0] train_index = bht_wa[6:0] ^ history;
wire [1:0] prior_count = trained[train_index] ? global_pht[train_index] : 2'b01;
// Non-speculative gshare. The XOR uses the last seven resolved branches.
// Train on the same static-rule disagreement as the local table. Let a
// strong global prediction break a tie when the PC counter is weak.
always_ff @(posedge clk) begin
	if (!nreset) begin
		history <= 0;
		trained <= '0;
		alt_valid <= 0;
		last_dis <= 0;
	end else if (bht_we) begin
		history <= {history[5:0],lp_tk};
		trained[train_index] <= 1;
		alt_valid[alt_w] <= 1;
		last_dis[alt_w] <= bht_dis;
		alt_tag[alt_w] <= lp_wa[11:8];
		if (!alt_valid[alt_w] || alt_tag[alt_w] != lp_wa[11:8] || last_dis[alt_w] == bht_dis) alt_count[alt_w] <= 0;
		else if (alt_count[alt_w] != 3) alt_count[alt_w] <= alt_count[alt_w] + 1'b1;
		global_pht[train_index] <= bht_dis ?
			(prior_count == 3 ? 2'd3 : prior_count + 2'd1) :
			(prior_count == 0 ? 2'd0 : prior_count - 2'd1);
	end
end
logic        bw_we;
logic [BHT_AW-1:0] bw_wa;
logic  [1:0] bw_wd;
wire quick_dn = opw[15:12] == 4'h5 && opw[7:3] == 5'b10000;
// These single-uop CCR writers may pass their flags straight to
// a following byte-displacement Bcc. No memory-to-memory MOVE here.
wire reg_compare = opw[15:12] == 4'hb && opw[8:3] == 6'b010000;
wire byte_load = opw[15:12] == 1 && opw[8:6] == 0 && opw[5:4] == 2'b01;
wire byte_store = opw[15:12] == 1 && opw[8:7] == 2'b01 && opw[5:3] == 0;
wire sub_postinc = (opw & 16'hf1f8) == 16'h9098; // SUB.L (An)+,Dn
wire extb_dn = (opw & 16'hfff8) == 16'h49c0;
wire tst_long_dn = (opw & 16'hfff8) == 16'h4a80;
wire flag_producer = quick_dn || reg_compare || byte_load || byte_store ||
                     sub_postinc || extb_dn || tst_long_dn;
wire [11:0] branch_index = qpc[12:1] + 12'(BRANCH_FOLD && flag_producer);
wire [6:0] lookup_index = branch_index[6:0] ^ history;
wire [1:0] global_q = global_pht[lookup_index];
wire [7:0] alt_r = branch_index[7:0];
wire alternate = alt_valid[alt_r] && alt_tag[alt_r] == branch_index[11:8] && alt_count[alt_r] == 3;
wire [1:0] bht_q = alternate ? {2{!last_dis[alt_r]}} :
                   trained[lookup_index] && (^local_q) && !(^global_q) ? global_q : local_q;
ap68060_lutram #(.AW(BHT_AW), .DW(2)) bht (
	.clk(clk), .we(bw_we), .waddr(bw_wa), .wdata(bw_wd), .raddr(branch_index[BHT_AW-1:0]), .q(local_q)
);
// training counts from the table's current value (a copy read at the
// training address), not from the value D1 read when it decoded the
// branch: two passes of a short loop are often decoded before the first
// one is trained.  The copy is a block RAM: the training request is
// registered with its read address, and the clock after it the counter is
// read, updated and written to both copies.  A write in the clock the RAM
// registered the read (the request just before, to the same counter) is
// not in what it returns: that write's value is taken instead.
logic  [1:0] bht_t, bht_c, bht_nd;
logic        tr_v, tr_dis;           // the training request, a clock on
logic [BHT_AW-1:0] tr_a;
logic        wq_v;                   // the write of the clock before
logic [BHT_AW-1:0] wq_a;
logic  [1:0] wq_d;
ap68060_sdpr #(.AW(BHT_AW), .DW(2)) bht_tr (
	.clk(clk), .we(bw_we), .waddr(bw_wa), .wdata(bw_wd), .raddr(bht_wa[BHT_AW-1:0]), .q(bht_t)
);
assign bht_c  = (wq_v && wq_a == tr_a) ? wq_d : bht_t;
assign bht_nd = tr_dis ? ((bht_c == 2'd3) ? 2'd3 : bht_c + 2'd1)
                       : ((bht_c == 2'd0) ? 2'd0 : bht_c - 2'd1);
assign bw_we  = tr_v;
assign bw_wa  = tr_a;
assign bw_wd  = bht_nd;
always_ff @(posedge clk) begin
	tr_v   <= nreset && bht_we;
	tr_a   <= bht_wa[BHT_AW-1:0];
	tr_dis <= bht_dis;
	wq_v   <= bw_we;
	wq_a   <= bw_wa;
	wq_d   <= bw_wd;
end
// (a LUT RAM: one push, one read at the top and one at the pointer the
// fetch resynchronizes to; never cleared -- an entry is read only below
// the count of entries pushed)
// (one read, at the pointer the fetch resynchronizes to: the prediction's
// read at ras_tp is the same unless a redirect restored the pointer, and
// the redirect flushes D1 -- two read addresses kept the stack in logic)
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] ras [4];
wire [31:0] ras_top = ras[ras_tp_o[1:0]];
logic  [1:0] ras_tp;           // zero-extend into the shared snapshot format
logic  [3:0] ras_n;            // entries held (0..4)

// Loop exits: a backward Bcc/DBcc that has been taken the same number of
// times (the trip) before falling through, twice running, is predicted to
// fall through when its count comes round again.  EX trains the count of
// each entry (lp_cnt: taken since the last exit); D1 counts the same
// branch as it predicts it (lp_sp), ahead of EX by the instances in
// flight, and goes back to EX's count after every flush (lp_sync: until
// the first record after it).  lp_x is registered: confident and lp_sp
// at the trip.  8 entries, tagged with pc[12:1]; a mispredicted exit of a
// branch without an entry takes one (round robin).
localparam int LPN = 8;
logic [11:0] lp_tag  [LPN];
logic        lp_v    [LPN];
logic        lp_cf   [LPN];
logic  [7:0] lp_trip [LPN];
logic  [7:0] lp_cnt  [LPN];
logic  [7:0] lp_sp   [LPN];
logic        lp_x    [LPN];
logic [$clog2(LPN)-1:0] lp_rr;
logic        lp_sync;
logic [LPN-1:0] lp_hit;
logic        lp_exit, lp_br, lp_ovr;
always_comb begin
	for (int i = 0; i < LPN; i++)
		lp_hit[i] = lp_v[i] && (lp_tag[i] == branch_index);
	lp_exit = 1'b0;
	for (int i = 0; i < LPN; i++)
		if (LOOP_PRED && lp_hit[i] && lp_x[i]) lp_exit = 1'b1;
end

always_comb begin
	logic [31:0] disp;
	logic        nredir;
	nrec    = '0;
	go      = 1'b0;
	go_part = 1'b0;
	use_n   = 4'd0;
	flt     = 1'b0;
	nredir  = 1'b0;
	ntarget = '0;
	teq     = 1'b0;
	lp_br   = 1'b0;
	lp_ovr  = 1'b0;
	jsr_k   = 1'b0;
	disp    = '0;
	nph     = ph;

	if (ph != PH_IDLE) begin
		// slow path: the EA extension at the head
		logic [3:0] i;
		logic [2:0] l, il;
		i  = (ph == PH_EA0) ? part_pd.i0 : part_pd.i1;
		il = (ph == PH_EA0) ? part_imml : 3'd0;
		l  = ea_len(i, win[0], il);
		nrec = part;
		if ({1'b0, l} <= qcnt || q_flt) begin
			use_n = ({1'b0, l} <= qcnt) ? {1'b0, l} : qcnt;   // (q_flt: what is queued)
			flt   = |(win_flt & ((8'd1 << l) - 8'd1));
			begin
				// (one instance for both phases: the same words and base)
				ea_t e;
				e = mk_ea(i, (ph == PH_EA0) ? part.opw[2:0] : part.opw[11:9], part_len, il,
				          part.pc + {27'd0, part_len, 1'b0},
				          win[0], win[1], win[2], win[3], win[4]);
				if (ph == PH_EA0) nrec.ea0 = e; else nrec.ea1 = e;
			end
			// an FPU immediate is read from the instruction stream by the
			// microcode: its address follows the extension word (the
			// operation word says FPU: the record's routine is past the
			// first word D1 resolves)
			if (ph == PH_EA0 && nrec.ea0.m == EM_IMM && part.opw[15:6] == 10'b1111_0010_00)
				nrec.ea0.bd = part.pc + 32'd4;
			if (ph == PH_EA0 && has_ext(part_pd.i1) && !flt) begin
				go_part = 1'b1;
				nph     = PH_EA1;
			end
			else begin
				go  = 1'b1;
				nph = PH_IDLE;
			end
			nrec.ilen = 4'(part_len + {1'b0, l});
			if (flt) begin
				nrec.exc    = f_code;
				nrec.target = f_addr;
				nrec.rt     = UA_DEC_EXC;
			end
		end
	end
	else if (q_odd && qcnt == 4'd0) begin
		// the stream starts at an odd address: address error
		go       = 1'b1;
		nrec.pc  = qpc;
		nrec.ilen = 4'd0;
		nrec.exc = 8'd3;
		nrec.rt  = UA_DEC_EXC;
	end
	// ISA_C forms outside the shared ISA_B opcode table. UA_CLR_W is
	// the generic EOP -> EA0 store sequence, with no destination read.
	else if (qcnt != 0 && (opw[15:3] == 13'h018 || opw[15:3] == 13'h058 ||
	                       opw[15:3] == 13'h098 || opw == 16'h40e7)) begin
		logic stack_sr, bad_prefix;
		stack_sr = opw == 16'h40e7;
		bad_prefix = stack_sr && qcnt >= 2 && win[1] != 16'h46fc;
		use_n = stack_sr ? (bad_prefix ? 4'd2 : 4'd3) : 4'd1;
		go = qcnt >= use_n || q_flt;
		if (qcnt < use_n) use_n = qcnt;
		flt = |(win_flt & ((9'd1 << use_n) - 9'd1));
		nrec.pc = qpc;
		nrec.opw = opw;
		nrec.ilen = use_n;
		nrec.sz = SZ_L;
		nrec.ea0.m = stack_sr ? EM_APD : EM_DN;
		nrec.ea0.r = opw[2:0];
		nrec.ea1.m = EM_NONE;
		nrec.rt = UA_CLR_W;
		case (opw[15:8])
			8'h00: nrec.eop = OP_BITREV;
			8'h02: nrec.eop = OP_BYTEREV;
			8'h04: begin nrec.eop = OP_FF1; nrec.ccr = 5'h0f; end
			default: begin
				nrec.eop = OP_STLDSR;
				nrec.target = {16'd0, win[2]};
				nrec.ccr = 5'h1f;
			end
		endcase
		if (flt) begin nrec.exc = f_code; nrec.target = f_addr; end
		else if (bad_prefix) nrec.exc = 8'd4;
		else if (stack_sr && (!smode || !win[2][13])) nrec.exc = 8'd8;
		if (nrec.exc != 0) nrec.rt = UA_DEC_EXC;
	end
	else if (qcnt != 4'd0) begin
		logic [2:0] pi, nimm;
		nrec.pc    = qpc;
		nrec.opw   = opw;
		nrec.ext1  = win[1];
		nrec.ext2  = win[2];
		nrec.sz    = pd0.sz;
		nrec.eop   = a0.eop;
		nrec.econd = a0.econd;
		nrec.ccr   = a0.ccr;
		nrec.bcp   = 1'b0;
		pi   = 3'd1 + {1'b0, a0.nfix};
		nimm = pd0.b - pi;
		case (nimm)
			3'd1:    nrec.imm = (a0.immk == 3'd2 || (a0.immk == 3'd1 && pd0.sz == SZ_B)) ?
			                    {24'd0, win[pi][7:0]} : sx16(win[pi]);
			3'd2:    nrec.imm = {win[pi], win[3'(pi + 1)]};
			default: nrec.imm = 32'd0;
		endcase
		nrec.ea0 = '0; nrec.ea0.m = EM_NONE;
		nrec.ea1 = '0; nrec.ea1.m = EM_NONE;

		if (!pd0.legal) begin
			// illegal / unimplemented operation word
			use_n    = 4'd1;
			go       = 1'b1;
			flt      = win_flt[0];
			nrec.exc = (opw[15:12] == 4'hA) ? 8'd10 :
			           (opw[15:12] == 4'hF) ? 8'd11 : 8'd4;
		end
		else if (fast) begin
			if (pd0.tot <= qcnt || q_flt) begin
				go    = 1'b1;
				use_n = (pd0.tot <= qcnt) ? pd0.tot : qcnt;
				flt   = |(win_flt & ((9'd1 << pd0.tot) - 9'd1));
				nrec.ea0 = mk_ea(pd0.i0, opw[2:0], {1'b0, fb},
				                 (pd0.sz == SZ_L) ? 3'd2 : 3'd1,
				                 qpc + {28'd0, fb, 1'b0},
				                 win[fb], win[3'(fb + 1)], 16'd0, 16'd0, 16'd0);
				nrec.ea1 = mk_ea(pd0.i1, opw[11:9], {1'b0, fp1}, 3'd0,
				                 qpc + {28'd0, fp1, 1'b0},
				                 win[fp1], win[3'(fp1 + 1)], 16'd0, 16'd0, 16'd0);
			end
		end
		else if ({1'b0, pd0.b} <= qcnt || q_flt) begin
			// slow path, first phase: operation word, fixed words, immediate;
			// the EAs without extension words are complete already
			nrec.ea0 = mk_ea(pd0.i0, opw[2:0], 4'd0, 3'd0, 32'd0,
			                 16'd0, 16'd0, 16'd0, 16'd0, 16'd0);
			nrec.ea1 = mk_ea(pd0.i1, opw[11:9], 4'd0, 3'd0, 32'd0,
			                 16'd0, 16'd0, 16'd0, 16'd0, 16'd0);
			use_n = ({1'b0, pd0.b} <= qcnt) ? {1'b0, pd0.b} : qcnt;
			flt   = |(win_flt & ((8'd1 << pd0.b) - 8'd1));
			if (flt) begin
				go = 1'b1;                   // stop at the faulted part
			end
			else begin
				go_part = 1'b1;
				if (has_ext(pd0.i0)) nph = PH_EA0;
				else nph = PH_EA1;
			end
		end

		nrec.ilen = use_n;
		nrec.rt  = (jcond(a0.jc0, pd0.i0, pd0.i1, win[1], pd0.sz, opw[2:0])) ? a0.jt0 :
		           (a0.jc0 != JC_NEVER) ? a0.rt + 10'd1 : a0.rt;
		if (pd0.legal) begin
			// Only FPU classes are affected by CACR.DF. CPUSHL also uses line F.
			if ((opw[15:8] == 8'hf2 || opw[15:8] == 8'hf3) &&
			    (!HAS_FPU || fpu_disabled || (a0.rt == UA_FPU_GEN && !cf_fp_ok(opw, win[1]))))
				nrec.exc = 8'd11;
			else if ((pd0.x0 && (!win[fb][11] || win[fb][8])) || (pd0.x1 && (!win[fp1][11] || win[fp1][8])))
				nrec.exc = 8'd3;
			else if (!cf_extensions_ok(opw, win[1], pd0.x0, win[fb], pd0.x1, win[fp1]))
				nrec.exc = 8'd4;
			else if (a0.priv && !smode)
				nrec.exc = 8'd8;
			else if (opw == 16'h4E72 && !nrec.imm[13])
				nrec.exc = 8'd8;
			else if (a0.rt == UA_TRAP)
				nrec.exc = 8'd32 + {4'd0, opw[3:0]};
			else if (a0.rt == UA_ILLEGAL)
				nrec.exc = 8'd4;
		end
		if (flt) nrec.exc = f_code;
		if (nrec.exc != 8'd0) begin
			nrec.rt = UA_DEC_EXC;
			if (go_part) begin
				// an exception needs no further parsing
				go_part = 1'b0;
				go      = 1'b1;
				nph     = PH_IDLE;
			end
		end

		// PC-relative branches: target and prediction
		if (a0.rt == UA_FBCC) begin
			ntarget = qpc + 32'd2 + (opw[6] ? {win[1], win[2]} : sx16(win[1]));
		end else if (a0.rt == UA_BCC || a0.rt == UA_BSR) begin
			disp = (opw[7:0] == 8'h00) ? sx16(win[1]) :
			       (opw[7:0] == 8'hFF) ? {win[1], win[2]} :
			       {{24{opw[7]}}, opw[7:0]};
			ntarget = qpc + 32'd2 + disp;
			teq     = (disp == bt_d2);
			nrec.bst = disp[31];
			nrec.bhc = bht_q;
			nredir  = (a0.rt == UA_BSR) || (opw[11:8] == 4'h0) || (disp[31] ^ bht_q[1]);
			lp_br   = (a0.rt == UA_BCC) && (opw[11:9] != 3'd0) && disp[31];
			lp_ovr  = lp_br && lp_exit;
			if (lp_ovr) nredir = 1'b0;
		end
		else if ((a0.rt == UA_JSR || a0.rt == UA_JMP) && go && !go_part &&
		         (nrec.ea0.m == EM_ABSW || nrec.ea0.m == EM_ABSL || nrec.ea0.m == EM_PC16)) begin
			ntarget = nrec.ea0.bd;
			teq     = (nrec.ea0.m == EM_ABSL) ? ({win[1], win[2]} == bt_tgt) :
			          (nrec.ea0.m == EM_ABSW) ? (sx16(win[1]) == bt_tgt) :
			                                    (sx16(win[1]) == bt_d2);
			nredir  = 1'b1;
			// the target is known: JSR is a single push (as BSR); the
			// routine is changed as the record enters the FIFO, so the
			// return stack logic sees UA_JSR
			jsr_k = (a0.rt == UA_JSR);
		end
		else if (a0.rt == UA_JSR && opw[15:3] == 13'h9d2 && call_hit) begin
			ntarget = {call_targets[call_read],1'b0};
			teq = ntarget == bt_tgt;
			nredir = 1;
		end
		else if (a0.rt == UA_RTS && ras_n != 4'd0) begin
			ntarget = ras_top;
			teq     = (ras_top == bt_tgt);
			nredir  = 1'b1;
		end
		nrec.target = flt ? f_addr : ntarget;
		nrec.pred   = nredir && (nrec.exc == 8'd0) && pd0.legal;
	end
end

// the FIFO has room when it holds at most one record (registered)
// Words the fetch BTB flagged (the end of a branch it took).  A flag on
// the last word of a complete decode is checked against D1's own
// prediction; a flag anywhere else (a stale or aliased entry: the words
// after it came from its target) drops the entry and marks the record
// (or, for a multi-part decode, the instruction's final record) to be
// refetched at WB (EXC_SNR): this check stays off the consume path.
logic [7:0] bt_lm, bt_lb;
logic       bt_any, bt_end, bt_restart, part_bt;
logic [2:0] bt_j;
always_comb begin
	// the consumed words, and the last of them (tables, no arithmetic)
	case (use_n)
		4'd0: begin bt_lm = 8'h00; bt_lb = 8'h00; end
		4'd1: begin bt_lm = 8'h01; bt_lb = 8'h01; end
		4'd2: begin bt_lm = 8'h03; bt_lb = 8'h02; end
		4'd3: begin bt_lm = 8'h07; bt_lb = 8'h04; end
		4'd4: begin bt_lm = 8'h0F; bt_lb = 8'h08; end
		4'd5: begin bt_lm = 8'h1F; bt_lb = 8'h10; end
		4'd6: begin bt_lm = 8'h3F; bt_lb = 8'h20; end
		4'd7: begin bt_lm = 8'h7F; bt_lb = 8'h40; end
		default: begin bt_lm = 8'hFF; bt_lb = 8'h80; end
	endcase
	bt_any  = |(win_bt & bt_lm);
	bt_end  = go && !go_part && (ph == PH_IDLE) && ((win_bt & bt_lm) == bt_lb);
	bt_restart = (go || go_part) && bt_any && !bt_end;
	bt_j = 3'd0;
	for (int i = 7; i >= 0; i--) if (win_bt[i] && bt_lm[i]) bt_j = 3'(i);
end
// the record as it enters the FIFO: refetched at WB if a flag was inside
// the instruction (now, or in an earlier part)
function automatic logic lane_move(input logic [15:0] word);
	lane_move = (word[15:12] == 4'h2 && word[8:3] == 6'd0) ||
	            (word[15:12] == 4'h7 && !word[8]) ||
	            (word[15:12] == 4'ha && word[8:3] == 6'b101000);
endfunction

function automatic logic [2:0] move_dst(input logic [15:0] word);
	move_dst = word[15:12] == 4'ha ? word[2:0] : word[11:9];
endfunction

function automatic logic can_fold(input logic [15:0] older, younger);
	logic [2:0] first_dst;
	logic first_valid;
	first_valid = 1'b1;
	first_dst = older[11:9];
	casez (older)
		16'b0111???0????????, 16'b0010???000000???,
		16'b1000???010000???, 16'b1001???010000???,
		16'b1100???010000???, 16'b1101???010000???,
		16'b0111???1??000???: first_dst = older[11:9];
		16'b0101????10000???, 16'b1011???110000???,
		16'b1010???101000???, 16'b0100110010000???: first_dst = older[2:0];
		default: first_valid = 1'b0;
	endcase
	can_fold = first_valid && lane_move(younger) && first_dst != move_dst(younger) &&
	           (younger[15:12] != 4'h2 || first_dst != younger[2:0]);
endfunction

wire [15:0] second_word = win[1];
wire move_first = lane_move(opw) && move_dst(opw) != second_word[11:9] &&
                  second_word[8:3] == 6'b010000 &&
                  (second_word[15:12] == 4'h8 || second_word[15:12] == 4'h9 ||
                   second_word[15:12] == 4'hc || second_word[15:12] == 4'hd);
wire fold_move = allow_pair && ph == PH_IDLE && go && use_n == 4'd1 &&
                 qcnt >= 4'd2 && !q_odd && !(|win_flt[1:0]) && !(|win_bt[1:0]) &&
                 pd0.legal && nrec.exc == 0 && (move_first || can_fold(opw, second_word));

// Only register forms with no exception, address update or control
// transfer may execute in lane two. Read-before-write (WAR) is safe:
// both lanes capture operands before either writes. RAW/WAW serialize.
function automatic logic simple_alu(input logic [15:0] w);
	casez (w)
		16'b1000???010000???, 16'b1001???010000???,
		16'b1100???010000???, 16'b1101???010000???,
		16'b1011???110000???, 16'b0101????10000???: simple_alu = 1;
		default: simple_alu = 0;
	endcase
endfunction
function automatic logic reg_mac(input logic [15:0] w, ext);
	// SEC uses Dn operands only. Leave EMAC_B and address-register
	// forms on the primary path.
	reg_mac = (w & 16'hf178) == 16'ha000 && (ext & 16'hf02f) == 0 &&
	          ext[10:9] != 2'b10;
endfunction
wire first_mac = reg_mac(opw,win[1]) && use_n == 2;
wire [15:0] next_op = first_mac ? win[2] : win[1];
wire [15:0] next_ext = first_mac ? win[3] : win[2];
wire next_mac = reg_mac(next_op,next_ext);
wire [2:0] primary_dst = (opw[15:12] == 4'h5 || opw[15:12] == 4'hb ||
                          opw[15:12] == 4'ha) ? opw[2:0] : opw[11:9];
wire [3:0] packet_words = use_n + (next_mac ? 4'd2 : 4'd1);
wire packet_clear = !(|( (win_flt | win_bt) & ((8'd1 << packet_words)-8'd1) ));
wire pair_ready = allow_pair && ph == PH_IDLE && go && !q_odd &&
                  pd0.legal && nrec.exc == 0 && !fold_move &&
                  (first_mac || (use_n == 1 && (simple_alu(opw) || lane_move(opw))));
wire independent = first_mac ?
                   (!next_mac || {win[1][4], opw[7]} != {next_ext[4], next_op[7]}) :
                   (primary_dst != next_op[2:0] &&
                    (next_op[15:12] == 5 || primary_dst != next_op[11:9]));
wire issue_two = pair_ready && (simple_alu(next_op) || next_mac) &&
                 qcnt >= packet_words && packet_clear && independent;

// Pair two different pointer updates, or give a register ALU/MVS
// instruction an independent pointer copy/update. Leave banked A7
// to the ordinary sequencer.
function automatic logic quick_an(input logic [15:0] w);
	quick_an = (w & 16'hf0f8) == 16'h5088 && w[2:0] != 7;
endfunction
wire copy_an = (second_word & 16'hf1f8) == 16'h2048 &&
               second_word[11:9] != 7 && second_word[2:0] != 7;
wire register_only = simple_alu(opw) ||
                     (opw[15:12] == 7 && (!opw[8] || opw[5:3] == 0));
wire two_clear = allow_pair && go && ph == PH_IDLE && use_n == 1 &&
                 qcnt >= 2 && !q_odd && !(|win_flt[1:0]) && !(|win_bt[1:0]) &&
                 pd0.legal && nrec.exc == 0;
wire first_copy_an = (opw & 16'hf1f8) == 16'h2048 && opw[11:9] != 7 && opw[2:0] != 7;
wire issue_address = two_clear &&
                     ((quick_an(opw) && quick_an(second_word) && opw[2:0] != second_word[2:0]) ||
                      (first_copy_an && quick_an(second_word) && opw[11:9] != second_word[2:0]) ||
                      (register_only && (quick_an(second_word) || copy_an)));
wire extend_dn = (second_word & 16'hf138) == 16'h7100;
wire issue_load_ext = two_clear && extend_dn && opw[15:12] >= 1 && opw[15:12] <= 3 &&
                      opw[8:3] == 6'b000010 && opw[2:0] != 7 &&
                      opw[11:9] != second_word[2:0] && opw[11:9] != second_word[11:9];
wire issue_step_ext = two_clear && quick_an(opw) && extend_dn;
wire [31:0] short_target = qpc + 32'd4 + {{24{second_word[7]}}, second_word[7:0]};
wire predict_short = (second_word[7] ^ bht_q[1]) && !(second_word[7] && lp_exit);
wire fold_branch = BRANCH_FOLD && allow_pair && flag_producer && ph == PH_IDLE && go &&
                   use_n == 1 && qcnt >= 2 && !q_odd && !(|win_flt[1:0]) &&
                   pd0.legal && nrec.exc == 0 && !win_bt[0] &&
                   second_word[15:12] == 4'h6 && second_word[11:9] != 0 &&
                   !second_word[0] && second_word[7:0] != 0 &&
                   (predict_short ? (win_bt[1] && short_target == bt_tgt) : !win_bt[1]);
dinst_t nrec_q;
always_comb begin
	nrec_q = nrec;
	if (issue_step_ext) begin
		// The pointer step and the extension access disjoint files.
		// The extension owns the integer ALU and the condition codes.
		nrec_q.paired = 1;
		nrec_q.ilen = 2;
		nrec_q.target = {opw, second_word};
		nrec_q.opw = second_word;
		nrec_q.rt = second_word[7] ? UA_MVZ : UA_MVS;
		nrec_q.sz = second_word[6] ? SZ_W : SZ_B;
		nrec_q.ea0.m = EM_DN;
		nrec_q.ea0.r = second_word[2:0];
		nrec_q.ccr = 5'h0f;
	end
	if (issue_address || issue_load_ext) begin
		nrec_q.paired = 1;
		nrec_q.ilen = 2;
		nrec_q.target = {second_word,opw};
	end
	if (issue_two) begin
		nrec_q.paired = 1;
		nrec_q.ilen = packet_words;
		nrec_q.target = {next_op, next_mac ? next_ext : 16'd0};
	end
	if (fold_move) begin
		nrec_q.target = 0;
		nrec_q.paired = 1'b1;
		nrec_q.ilen = 4'd2;
		if (move_first) begin
			nrec_q.move_first = 1'b1;
			nrec_q.opw = second_word;
			nrec_q.ext1 = opw;
			nrec_q.rt = UA_OP_EA_DN;
			nrec_q.ea0.m = EM_DN;
			nrec_q.ea0.r = second_word[2:0];
			nrec_q.ccr = second_word[12] ? 5'b11111 : 5'b01111;
			case (second_word[15:12])
				4'h8: nrec_q.eop = OP_OR;
				4'h9: nrec_q.eop = OP_SUB;
				4'hc: nrec_q.eop = OP_AND;
				default: nrec_q.eop = OP_ADD;
			endcase
		end
	end
	if (jsr_k && nrec.exc == 8'd0) nrec_q.rt = UA_JSR_K;
	nrec_q.ras.v  = 1'b1;
	nrec_q.ras.tp = {1'b0, ras_tp};
	nrec_q.ras.n  = ras_n;
	nrec_q.ras.k  = (nrec.exc != 8'd0) ? 2'd0 :
	                rcall ? 2'd1 :
	                (rret && ras_n != 4'd0) ? 2'd2 : 2'd0;
	// a branch the fetch already took, as D1 decodes it (the branch cache's
	// prediction, confirmed)
	nrec_q.bcp = (ph == PH_IDLE) && bt_end && nrec.pred && teq;
	if (fold_branch) begin
		nrec_q.folded_bcc = 1'b1;
		nrec_q.ilen = 4'd2;
		nrec_q.ext1 = second_word;
		nrec_q.target = short_target;
		nrec_q.bst = second_word[7];
		nrec_q.bhc = {predict_short, bht_q[0]};
		nrec_q.bcp = predict_short;
	end
	if (go && (bt_restart || part_bt)) begin
		nrec_q.bcp  = 1'b0;
		nrec_q.exc  = EXC_SNR;
		nrec_q.rt   = UA_DEC_EXC;
		nrec_q.pred = 1'b0;
		nrec_q.ras.k = 2'd0;
	end
end
wire [31:0] lastpc = qpc + {27'd0, use_n - 4'd1, 1'b0};    // the decode's last word
wire        btb_ok = (ntarget[0] == 1'b0) && (nrec.exc == 8'd0);
// the entry's kind: a call pushes the fetch's return stack, a return pops it
wire  [1:0] btb_kind = rcall ? 2'd1 : rret ? 2'd2 : 2'd0;
always_comb begin
	// a back-end redirect resynchronizes the fetch's stack from the
	// restored pointer (its pointer and the top entry)
	ras_tp_o = ras_rv ? ras_rtp : {1'b0, ras_tp};
	ras_n_o  = ras_rv ? ras_rn  : ras_n;
	ras_o    = ras_top[31:1];
end

// (two records; a full FIFO has room in the clock the sequencer pops one,
// or D1 would wait a clock behind every pop: 28% on Dhrystone)
wire room  = (rq_n != 2'd2) || rq_pop_e;
wire stall = flush || hold_redir || d_redir_v || !room;
wire fire  = (go || go_part) && !stall;
wire push  = fire && go;
// Read the target's microcode concurrently with the empty D1 FIFO write.
assign target_push = target_bypass && push && rq_n == 0;
assign target_rt = nrec_q.rt;
wire pop   = rq_pop && (rq_n != 2'd0);

// loop exit table updates
wire lp_push = push && (ph == PH_IDLE) && (lp_br || (fold_branch && second_word[7])) && (nrec.exc == 8'd0);
logic lp_whit;
always_comb begin
	lp_whit = 1'b0;
	for (int i = 0; i < LPN; i++)
		if (lp_v[i] && lp_tag[i] == lp_wa) lp_whit = 1'b1;
end
always_ff @(posedge clk) begin
	if (!nreset) begin
		lp_rr   <= '0;
		lp_sync <= 1'b0;
		for (int i = 0; i < LPN; i++) begin
			lp_tag[i]  <= '0;
			lp_v[i]    <= 1'b0;
			lp_cf[i]   <= 1'b0;
			lp_trip[i] <= '0;
			lp_cnt[i]  <= '0;
			lp_sp[i]   <= '0;
			lp_x[i]    <= 1'b0;
		end
	end
	else begin
		if (flush) lp_sync <= 1'b1;
		else if (push) lp_sync <= 1'b0;
		if (lp_we && !lp_tk && lp_mp && !lp_whit) lp_rr <= lp_rr + 1'b1;
		for (int i = 0; i < LPN; i++) begin
			logic        v_n, cf_n;
			logic  [7:0] trip_n, cnt_n, base, inc;
			logic [11:0] tag_n;
			v_n    = lp_v[i];
			cf_n   = lp_cf[i];
			trip_n = lp_trip[i];
			cnt_n  = lp_cnt[i];
			tag_n  = lp_tag[i];
			if (lp_we && lp_v[i] && lp_tag[i] == lp_wa) begin
				if (lp_tk)
					cnt_n = (lp_cnt[i] == 8'hFF) ? 8'hFF : lp_cnt[i] + 8'd1;
				else begin
					cf_n   = (lp_cnt[i] == lp_trip[i]) && (lp_cnt[i] != 8'hFF);
					trip_n = lp_cnt[i];
					cnt_n  = 8'd0;
				end
			end
			else if (lp_we && !lp_tk && lp_mp && !lp_whit && lp_rr == $clog2(LPN)'(i)) begin
				v_n    = 1'b1;
				tag_n  = lp_wa;
				cf_n   = 1'b0;
				trip_n = 8'hFF;
				cnt_n  = 8'd0;
			end
			base = (flush || lp_sync) ? cnt_n : lp_sp[i];
			inc  = (base == 8'hFF) ? 8'hFF : base + 8'd1;
			lp_v[i]    <= v_n;
			lp_tag[i]  <= tag_n;
			lp_cf[i]   <= cf_n;
			lp_trip[i] <= trip_n;
			lp_cnt[i]  <= cnt_n;
			if (lp_push && lp_hit[i]) begin
				lp_sp[i] <= ((fold_branch && predict_short) || nrec.pred) ? inc : 8'd0;
				lp_x[i]  <= v_n && cf_n && (((fold_branch && predict_short) || nrec.pred) ? (inc == trip_n) : (trip_n == 8'd0));
			end
			else begin
				lp_sp[i] <= base;
				lp_x[i]  <= v_n && cf_n && (base == trip_n);
			end
		end
	end
end

assign consume = fire ? (issue_two ? packet_words[2:0] : (issue_address || issue_step_ext || issue_load_ext || fold_move || fold_branch) ? 3'd2 : use_n[2:0]) : 3'd0;

always_ff @(posedge clk) begin
	if (!nreset) begin
		rq_n       <= 2'd0;
		rq0        <= '0;
		rq1        <= '0;
		ph         <= PH_IDLE;
		part       <= '0;
		part_pd    <= '0;
		part_len   <= '0;
		part_imml  <= '0;
		d_redir_v  <= 1'b0;
		d_redir_pc <= '0;
		hold_redir <= 1'b0;
		btb_we     <= 1'b0;
		btb_wi     <= '0;
		btb_wv     <= 1'b0;
		btb_wtag   <= '0;
		btb_wslot  <= 1'b0;
		btb_wkind  <= '0;
		btb_wtgt   <= '0;
		part_bt    <= 1'b0;
		part_call  <= 1'b0;
		part_ret   <= 1'b0;
		ras_tp     <= '0;
		ras_n      <= '0;
	end
	else begin
		d_redir_v  <= 1'b0;
		hold_redir <= d_redir_v;
		btb_we     <= 1'b0;

		if (bt_restart && fire) begin
			// a flagged word inside an instruction: drop the entry (the
			// record is refetched at WB)
			logic [31:0] fa;
			fa = qpc + {28'd0, bt_j, 1'b0};
			btb_we     <= 1'b1;
			btb_wv     <= 1'b0;
			btb_wi     <= fa[BTB_AW+1:2];
			btb_wtag   <= fa[31:BTB_AW+2];
			btb_wslot  <= fa[1];
		end
		// the flag of an earlier part stays with the instruction
		if (fire) part_bt <= go_part && (part_bt || bt_restart);
		if (flush) part_bt <= 1'b0;

		// the return stack follows the records in program order.  A call
		// writes the slot above the top while it waits in D1, push or not
		// (the write stays off D1's go, a timing path): only the push
		// moves the top.  A call that never pushes (flushed, faulted) can
		// cost the entry it overwrote -- the oldest, or one a recovery
		// would restore -- which only costs a prediction: EX checks every
		// return
		if (rcall) ras[ras_tp + 2'd1] <= nrec_npc;
		if (push && nrec_q.exc == 8'd0) begin
			if (rcall) begin
				ras_tp <= ras_tp + 2'd1;
				if (ras_n != 4'd4) ras_n <= ras_n + 4'd1;
			end
			else if (rret && ras_n != 4'd0) begin
				ras_tp <= ras_tp - 2'd1;
				ras_n  <= ras_n - 4'd1;
			end
		end

		// two records
		case ({push, pop})
			2'b01: begin rq0 <= rq1; rq_n <= rq_n - 2'd1; end
			2'b10: begin
				if (rq_n == 2'd0) rq0 <= nrec_q;
				else              rq1 <= nrec_q;
				rq_n <= rq_n + 2'd1;
			end
			2'b11: begin
				if (rq_n == 2'd1) rq0 <= nrec_q;
				else begin rq0 <= rq1; rq1 <= nrec_q; end
			end
			default: ;
		endcase

		if (fire) begin
			ph <= nph;
			if (go_part) begin
				part <= nrec;
				if (ph == PH_IDLE) begin
					part_call <= rcall;
					part_ret  <= rret;
					part_pd   <= pd0;
					part_len  <= use_n;
					part_imml <= (pd0.sz == SZ_L) ? 3'd2 : 3'd1;
				end
				else
					part_len <= part_len + use_n;
			end
			if (push && ph == PH_IDLE && bt_end) begin
				// the fetch already took this branch: fine if D1 agrees
				if (!(nrec.pred && teq)) begin
					d_redir_v  <= 1'b1;
					d_redir_pc <= nrec.pred ? ntarget : nrec_npc;
					// (a loop exit keeps the entry: the next pass takes it)
					btb_we     <= !lp_ovr;
					btb_wv     <= nrec.pred && btb_ok;
					btb_wi     <= lastpc[BTB_AW+1:2];
					btb_wtag   <= lastpc[31:BTB_AW+2];
					btb_wslot  <= lastpc[1];
					btb_wkind  <= btb_kind;
					btb_wtgt   <= ntarget[31:1];
				end
			end
			else if (push && nrec_q.pred && ph == PH_IDLE) begin
				d_redir_v  <= 1'b1;
				d_redir_pc <= ntarget;
				// next time the fetch takes it
				btb_we     <= btb_ok;
				btb_wv     <= 1'b1;
				btb_wi     <= lastpc[BTB_AW+1:2];
				btb_wtag   <= lastpc[31:BTB_AW+2];
				btb_wslot  <= lastpc[1];
				btb_wkind  <= btb_kind;
				btb_wtgt   <= ntarget[31:1];
			end
		end
		if (flush) begin
			rq_n       <= 2'd0;
			if (ras_rv) begin
				ras_tp <= ras_rtp[1:0];
				ras_n  <= ras_rn;
			end
			ph         <= PH_IDLE;
			d_redir_v  <= 1'b0;
			hold_redir <= 1'b0;
		end
	end
end

endmodule

//--------------------------------------------------------------------------//
// cf5_backend - AG through WB stages, derived from ap68060_backend.sv     //
//                                                                          //
//   AG   read the front register file, effective address, (An)+/-(An)     //
//        and LEA-class register updates (written to the front file)       //
//   DC1  data ATC / cache lookup (ap68060_dmu)                             //
//   DC2  way select and operand alignment (ap68060_dmu)                    //
//   EX   ALU, shifter, multiply/divide, branch resolution, front-file      //
//        result write                                                      //
//   WB   back (architectural) register file, CCR/SR, stores, exceptions,  //
//        interrupts, trace, serialization                                  //
//                                                                          //
// Operand values are read at AG.  A result produced by an older uop in EX  //
// is broadcast and captured by every younger uop in AG/DC1/DC2 whose       //
// operand names that register, so EX never forwards; address operands     //
// (base, index, register updates) instead interlock at AG on any older    //
// uop that will write the register in EX.                                  //
//                                                                          //
// Every redirect (branch mispredict, exception, serialization) happens in  //
// WB, from state registered at the end of EX.                              //
//--------------------------------------------------------------------------//

module cf5_backend
	import ap68060_pkg::*;
	import cf5_pkg::*;
#(
	parameter bit         ZEBRA = 1,
	parameter bit         HAS_FPU = 1,
	parameter bit         HAS_MMU = 1,
	parameter bit         FPU_PIPE  = 1,
	parameter bit         EARLY_RES = 1,
	parameter bit         SKID      = 1,      // the skid register in front of AG
	parameter logic [7:0] PCR_REV   = 8'h06       // PCR revision number (bits 15-8)
)(
	input  logic        clk,
	input  logic        nreset,
	output logic        zebra_df, l2_enabled, l2_flush,
	input  logic        mdis, fetch_valid, fetch_super,
	input  logic [31:0] fetch_va,
	output logic [31:0] fetch_pa,
	output logic        fetch_fault, fetch_miss, translate,

	// uops from the sequencer
	input  logic        in_v,
	input  uop_t        in_u,
	output logic        in_rdy,

	// redirect of the front end (registered)
	output logic        redir_v,
	output logic [31:0] redir_pc,
	output logic        flush,          // kill everything younger than WB
	output logic        fe_flush,       // the front end's flush (D1, D2)
	output logic        ras_rv,         // D1's return stack to restore with it
	output logic  [2:0] ras_rtp,
	output logic  [3:0] ras_rn,

	// exception entry for the sequencer
	output logic        exc_go,         // pulse: run the exception routine
	output logic  [3:0] exc_kind,       // routine selector (see EK_*)
	output logic  [4:0] exc_ssp,        // supervisor stack register to use

	// micro-branch result back to the sequencer
	output logic        ucond_v,
	output logic        ucond,

	// architectural state the front end needs
	output logic [15:0] sr,
	output logic [31:0] vbr,
	output logic [31:0] cacr,
	output logic        bc_clr,         // MOVEC to CACR with CABC or CUBC: clear the branch cache
	output logic  [2:0] sfc,
	output logic  [2:0] dfc,

	// data memory unit (DC1/DC2 lookups; WB stores)
	output logic        dm_req,         // AG -> DC1: a memory uop advances
	output logic [31:0] dm_va,
	output logic  [1:0] dm_mem,
	output logic  [1:0] dm_msz,
	output logic  [2:0] dm_fc,
	output logic        dm_lock,
	output logic        dm_locke,
	output logic        dm_super, dm_mapped,
	output logic        dm_older,       // uops older than DC2 are in EX or WB
	input  logic        sn_ihit,        // a snoop dropped valid instruction-cache data
	input  logic        tw_busy,        // the DMU runs a table search
	output logic  [4:0] pst5,           // PST4-PST0 this clock (MC68060UM table 2-7)
	output logic        irq_pending,    // IPEND: a request beats the mask
	output logic        call_train,
	output logic [31:0] call_pc, call_target,
	output logic        bht_we,         // Bcc history training (decode's table)
	output logic  [7:0] bht_wa,
	output logic        bht_dis,        // ... the branch went against the static rule
	output logic        lp_we,          // loop exit training (decode's table)
	output logic [11:0] lp_wa,
	output logic        lp_tk,
	output logic        lp_mp,
	output logic        dm_noalloc,     // exception stacking / vector fetch
	output logic  [1:0] dm_ack,         // acknowledge cycle: 1 IACK, 2 BKPT, 3 LPSTOP
	input  logic        dm_hold1,       // the DMU holds DC1
	// WB maintenance (CINV/CPUSH/PFLUSH/PTEST) in the DMU
	output logic        mt_v,
	output logic  [2:0] mt_op,
	output logic  [1:0] mt_scope,
	output logic  [1:0] mt_caches,
	output logic [31:0] mt_addr,
	output logic  [2:0] mt_fc,
	output logic        mt_ng,
	output logic        mt_wr,
	input  logic        mt_done,
	input  logic [31:0] mt_pa,          // PLPA: the physical address
	input  logic        mt_fault,       // ... or its access error
	input  logic [31:0] mt_fslw,
	input  logic        dm_lkend,       // a LOCKE write completed (BUSCR sequences)
	input  logic        dm_iack_end,    // the interrupt acknowledge cycle ended
	input  logic        sb_empty,       // the DMU's store buffer is empty
	input  logic        sb_err,         // ... and one of its writes, or a push, ended in TEA
	input  logic [31:0] sb_fslw,        // ... FSLW.SBE / FSLW.PBE
	output logic        sb_err_ack,     // the access error for it is being taken
	output logic        adv_dc1,        // DC1 -> DC2
	output logic        adv_dc2,        // DC2 -> EX
	output logic        adv_ex,         // EX -> WB
	output logic        adv_wb,         // WB completes
	input  logic        dm_dc2_rdy,     // DC2 memory op has its result
	input  logic [31:0] dm_ldata,       // load data, right aligned
	input  logic [31:0] dm_ldata_al,    // the aligned operand (AG's capture)
	input  logic        dm_ldata_alv,   // ... is the load's data
	input  logic        dm_fault,       // DC2 access fault (with info below)
	input  logic  [7:0] dm_fvec,        // 2 access error, 3 address error
	input  logic [31:0] dm_faddr,
	input  logic [31:0] dm_fslw,        // ... its fault status long word
	input  logic [31:0] if_cause,       // the fetch's translation fault cause (FSLW)
	output logic        dm_st_v,        // WB store data valid this cycle
	output logic [31:0] dm_st_data,
	input  logic        dm_st_rdy,      // store accepted (WB may complete)
	input  logic        dm_st_fault,
	input  logic [31:0] dm_st_fslw,
	input  logic [31:0] dm_st_faddr,

	// interrupts (synchronized level, 0-7)
	input  logic  [2:0] ipl,
	output logic  [2:0] iack_lvl,
	output logic        rsto_req,
	input  logic        rsto_busy,

	output logic        kill_now,       // this cycle: younger uops are discarded
	output logic        lk_abandon,     // an open locked sequence is abandoned
	output logic        adv_ag,         // AG -> DC1
	output logic [31:0] dtt0,
	output logic [31:0] dtt1,
	output logic [31:0] itt0,
	output logic [31:0] itt1,
	output logic [31:0] tc,
	output logic [31:0] urp,
	output logic [31:0] srp,

	// debug
	output logic [31:0] dbg_pc,
	output logic        dbg_retire,
	output logic        dbg_retire_pair,
	output logic        halted,
	output logic        fetch_stop      // no new instruction fetches: stopped
                                        // (STOP/LPSTOP) or halted
);

localparam logic [15:0] SR_MASK = 16'hB71F;

//--------------------------------------------------------------------------
// exception routine kinds (sequencer entry points)
//--------------------------------------------------------------------------
localparam logic [3:0] EK_FRAME = 4'd0;
localparam logic [3:0] EK_IRQ   = 4'd3;
localparam logic [3:0] EK_RESET = 4'd4;   // reset: SSP/PC from 0/4

//--------------------------------------------------------------------------
// pipeline registers
//--------------------------------------------------------------------------
logic        ag_v, dc1_v, dc2_v, ex_v, wb_v;
uop_t        ag_u, dc1_u, dc2_u, ex_u, wb_u;
logic [31:0] ex_npc, wb_npc;  // EX's and WB's next instruction (pc + 2 ilen)

// operand values carried with the uop
logic [31:0] dc1_a, dc1_b, dc1_ea;
// early results: a simple register operation computes its result in AG
// as well (ag_er), carried beside the uop (ee: valid) for the base and
// index of younger uops; EX still produces and writes it as always
logic        dc1_ee, dc2_ee, ex_ee;
logic [31:0] dc1_er, dc2_er, ex_er;
logic        erb, erx;         // agb_q / agx_q hold the youngest writer's early result
logic [31:0] dc2_a, dc2_b, dc2_ea;
logic [31:0] ex_a,  ex_b,  ex_ea,  ex_ld;
logic        ex_fault;
logic  [7:0] ex_fvec;

// results carried into WB
logic [31:0] wb_res;
logic  [4:0] wb_ccr;          // CCR after this uop
logic        wb_dwe;          // result register write (after EX kills)
logic [31:0] wb_upd_val, wb_upd2_val;
logic        wb_redir;        // the uop redirects the front end
logic [31:0] wb_redir_pc;
logic  [7:0] wb_exc;          // exception vector, 0 none
logic mmu_miss;
logic        wb_st;           // store at WB
logic [31:0] wb_st_data;
logic [15:0] wb_sr_new;       // SR write
logic        wb_sr_we;

// AG register updates travel with the uop for the back file
logic [31:0] dc1_upd, dc1_upd2, dc2_upd, dc2_upd2, ex_upd, ex_upd2;

//--------------------------------------------------------------------------
// register files
//--------------------------------------------------------------------------
// Register files (ap68060_rf, MLAB): the front file holds the newest
// values (AG address updates, EX results), the back file the architectural
// ones (WB).  fv[r] says the front copy of r is current; a redirect or an
// exception clears fv, so every register reads the back file again -- no
// copy.  Five read ports at AG: base, index, upd2 register, A, B.
logic [31:0] fv;
logic wb_ok; // WB's uop has no exception
// FPU interface outputs (ap68060_fpif)
logic        fp_hold, fp_dkill, fp_taken;
logic        wb_fp_store_fault;
logic [31:0] fp_res;
logic  [7:0] fp_xvec;
// latch for CAS / bit fields
logic [31:0] ex_latch;
logic  [2:0] fwe, bwe;
logic  [1:0] fwe_ag;           // fwe[0..1] without the advance (AG holds an update)
logic  [4:0] fwa [3], bwa [3];
logic [31:0] fwd [3], bwd [3];
logic  [4:0] rra [5];
wire  [31:0] frd [5], brd [5];
logic [31:0] rrd [5];
logic  [4:0] ccr_f, ccr_b;

// special registers (architectural, written at WB)
logic [15:0] sr_r;            // T1 T0 S M 0 I2 I1 I0 (CCR lives in ccr_b)
logic [31:0] vbr_r, cacr_r;
logic  [2:0] sfc_r, dfc_r;
logic [31:0] tc_r, itt0_r, itt1_r, dtt0_r, dtt1_r, urp_r, srp_r;
// 68060: PCR (EDEBUG, DFP, ESS; the identification and revision are
// constants) and BUSCR (L, SL, LE, SLE)
logic        pcr_edebug, pcr_dfp, pcr_ess;
logic        bus_l, bus_sl, bus_le, bus_sle;

// exception information for the exception microroutine
logic [31:0] xi_pc, xi_stack, xi_header, xi_vaddr;
logic  [1:0] xw_ph;

assign sr   = {sr_r[15:5], ccr_b};
assign dtt0 = dtt0_r;
assign dtt1 = dtt1_r;
assign itt0 = itt0_r;
assign itt1 = itt1_r;
assign tc   = tc_r;
assign urp  = urp_r;
assign srp  = srp_r;
assign vbr  = vbr_r;
assign cacr = cacr_r;
assign sfc  = sfc_r;
assign dfc  = dfc_r;

//--------------------------------------------------------------------------
// stall / advance (bubbles collapse: a stage moves into an empty one)
//--------------------------------------------------------------------------
logic wb_hold, ex_hold, dc2_hold, ag_hold;
logic stall_wb, stall_ex, stall_dc2, stall_dc1, stall_ag;

// EX holds for a multicycle unit; DC2 for memory; WB for stores/serial ops
logic md_busy;                // multiply/divide running (register)
logic ex_md_start;
// DC2 holds until the data memory unit has its result
assign dc2_hold  = dc2_v && (dc2_u.mem != M_NONE) && (dc2_u.exc == 8'd0) && !dm_dc2_rdy;
assign stall_wb  = wb_v  && wb_hold;
assign stall_ex  = ex_v  && (ex_hold  || stall_wb);
assign stall_dc2 = dc2_v && (dc2_hold || stall_ex);
assign stall_dc1 = dc1_v && (stall_dc2 || dm_hold1);
logic mmu_busy, mmu_dc2, mmu_ex, mmu_wb, mmu_error, mmu_local, mmu_fault;
logic [31:0] mmu_pa, mmu_read, mmu_address;
// MOVEC redirects at commit. Do not let a younger operand reach the
// bus under the previous permissions, cache mode or FPU enable state.
// HALT must also keep younger operations out of the memory pipeline
// and leave the halted PC in WB, even when it completes in one clock.
function automatic logic serial_control(input uop_t u);
	serial_control = u.op == OP_SPW || (u.op == OP_MISC && u.cond == 4'd10);
endfunction
wire control_pending = halted || (dc1_v && serial_control(dc1_u)) ||
                       (dc2_v && serial_control(dc2_u)) ||
                       (ex_v  && serial_control(ex_u)) ||
                       (wb_v  && serial_control(wb_u));
assign stall_ag  = ag_v  && (ag_hold || stall_dc1 || mmu_busy || control_pending);

assign adv_wb  = wb_v  && !stall_wb;
assign adv_ex  = ex_v  && !stall_ex;
assign adv_dc2 = dc2_v && !stall_dc2;
assign adv_dc1 = dc1_v && !stall_dc1;
assign adv_ag  = ag_v  && !stall_ag;

// AG's input: a skid register in front of it, so the sequencer's pop does
// not wait for the stall chain.  The sequencer may pop whenever the skid is
// empty; a uop it pops that AG cannot take waits in the skid, and AG takes
// the skid's first.  The register file is read, and the forwarding formed,
// for the uop entering AG (ain_u), wherever it comes from.
logic        sk_v;
// (a copy of sk_v for the register file's read addresses alone: sk_v
// selects the whole uop, and its fan-out would delay the reads)
(* preserve *) logic sk_vr;
uop_t        sk_u;
wire         ain_v = sk_v || in_v;
uop_t        ain_u;
assign ain_u   = sk_v ? sk_u : in_u;
// Only ordinary EX register operands can wait for forwarding. Address and
// secondary operands must be ready in AG, as must early ALU operands.
function automatic logic sec_conflict(input uop_t older, younger, input logic bypass);
	logic [4:0] r;
	r = older.upd_reg;
	sec_conflict = secondary_write(older) &&
		((!bypass && ((younger.a_src == OS_REG && younger.a_reg == r) ||
		              (younger.b_src == OS_REG && younger.b_reg == r))) ||
		 (younger.base_v && younger.base == r) || (younger.idx_v && younger.idx == r) ||
		 (!bypass && younger.d_v && younger.d_reg == r) || (younger.upd_v && younger.upd_reg == r) ||
		 ((younger.upd2_v || younger.restore_base || load_extend(younger)) && younger.upd2_reg == r));
endfunction
wire sec_wait = (ag_v && sec_conflict(ag_u,ain_u,!EARLY_RES)) ||
                (dc1_v && sec_conflict(dc1_u,ain_u,!EARLY_RES)) ||
                (dc2_v && sec_conflict(dc2_u,ain_u,!EARLY_RES)) ||
                (ex_v && sec_conflict(ex_u,ain_u,!EARLY_RES));
// (without the skid the sequencer's pop waits for AG: the stall chain)
assign in_rdy  = (SKID ? !sk_v : (!stall_ag && !sec_wait)) && !flush && !stopped && !eredir_pend;
wire         ag_take = !stall_ag && !sec_wait && !stopped && !halted;   // AG loads ain_u

//--------------------------------------------------------------------------
// AG
//--------------------------------------------------------------------------
// interlock: base, index and update registers must not have an older
// writer in DC1/DC2/EX (their value only exists after EX)
function automatic logic pend_w(input logic [4:0] r);
	pend_w = (dc1_v && dc1_u.d_v && dc1_u.d_reg == r) ||
	         (dc2_v && dc2_u.d_v && dc2_u.d_reg == r) ||
	         (ex_v  && ex_u.d_v  && ex_u.d_reg  == r);
endfunction

// a plain load leaving DC2 hands its data to a base or index waiting in
// AG (cap_b/cap_x: the EX-stage writer is then no longer waited for)
logic cap_b, cap_x;
function automatic logic pend_dc(input logic [4:0] r);
	pend_dc = (dc1_v && dc1_u.d_v && dc1_u.d_reg == r) ||
	          (dc2_v && dc2_u.d_v && dc2_u.d_reg == r);
endfunction
wire ex_wr_b = ex_v && ex_u.d_v && ex_u.d_reg == ag_u.base;
wire ex_wr_x = ex_v && ex_u.d_v && ex_u.d_reg == ag_u.idx;
// the youngest older writer of a register, and whether it is early:
// {found, early, stage (1 DC1, 2 DC2, 3 EX)}
function automatic logic [3:0] yw(input logic [4:0] r);
	if (dc1_v && dc1_u.d_v && dc1_u.d_reg == r)      yw = {1'b1, dc1_ee, 2'd1};
	else if (dc2_v && dc2_u.d_v && dc2_u.d_reg == r) yw = {1'b1, dc2_ee, 2'd2};
	else if (ex_v && ex_u.d_v && ex_u.d_reg == r)    yw = {1'b1, ex_ee,  2'd3};
	else                                             yw = 4'd0;
endfunction
function automatic logic [31:0] ywv(input logic [1:0] st);
	ywv = (st == 2'd1) ? dc1_er : (st == 2'd2) ? dc2_er : ex_er;
endfunction
logic [3:0] yw_b, yw_x;
always_comb begin
	yw_b = yw(ag_u.base);
	yw_x = yw(ag_u.idx);
end
// an early youngest writer: AG waits only until its result is loaded
// EX's result reaches AG's base/index a cycle after it is written, from a
// register (exq_*): stale_b/x mark a base/index loaded before that write
// (it entered AG as EX wrote it, or its writer left EX while AG waited);
// Bypass the registered EX result immediately and retain it on AG stalls.
logic        stale_b, stale_x;
logic [31:0] exq_val;
logic ag_interlock;
always_comb ag_interlock = ag_v && (
	(ag_u.base_v && (yw_b[2] ? !erb : (pend_dc(ag_u.base) || (ex_wr_b && !cap_b)))) ||
	(ag_u.idx_v  && (yw_x[2] ? !erx : (pend_dc(ag_u.idx)  || (ex_wr_x && !cap_x)))) ||
	// a register AG writes waits for every older writer (else the EX write
	// of the captured load could land after this one)
	(ag_u.upd_v  && pend_w(ag_u.upd_reg)) ||
	((ag_u.upd2_v || ag_u.restore_base) && pend_w(ag_u.upd2_reg)));

// the load whose data can be handed over: its result is the data itself
// (a long MOVE, MOVEA.W sign-extended, a memory-indirect pointer)
// dc2_capd selects the data; it is marked captured only as the load moves
// to EX (adv_dc2): AG is interlocked while such a load is in DC2 (pend_dc),
// so a value taken before the load advances -- not final yet, perhaps -- is
// replaced when it does; the advance, the end of the stall chain, stays off
// the data multiplexers
wire        dc2_capd = dc2_u.d_v && dc2_u.op == OP_MOV && dc2_u.cond == 4'd0 &&
                       dc2_u.mem == M_LD && dc2_u.a_src == OS_MEM && dc2_u.sz == SZ_L &&
                       dc2_u.exc == 8'd0 && dc2_v && !mmu_dc2;
// The gathered load is valid on adv_dc2 even for unaligned pointers.
wire [31:0] cap_data = dm_ldata_alv ? dm_ldata_al : dm_ldata;
wire [31:0] dc2_capv = dc2_u.a_sxw ? {{16{cap_data[15]}}, cap_data[15:0]} : cap_data;



ap68060_rf #(.NR(5)) rff (.clk(clk), .we(fwe), .wa(fwa), .wd(fwd), .ra(rra), .rd(frd));
logic [31:0] supervisor_sp;
logic finish_instruction;
cf_retire_file rfb (.clk(clk), .nreset(nreset), .finish_instruction(finish_instruction),
                    .discard(kill_now), .supervisor_sp(supervisor_sp),
                    .we(bwe), .wa(bwa), .wd(bwd), .ra(rra), .rd(brd));
// AG's base and index are read as the uop enters AG (ports 0/1 address
// the incoming uop) and kept in registers, so AG's address adders, and the
// data cache's set index after them, start from flip-flops
assign rra[0] = sk_vr ? sk_u.base : in_u.base;   // (= ain_u's)
assign rra[1] = sk_vr ? sk_u.idx  : in_u.idx;
// synthesis translate_off
always_ff @(posedge clk)
	if (nreset && wb_commit && wb_dwe && wb_u.upd2_v) begin
		$display("FAIL: a uop with both a register result and upd2 (pc %h): the back file has two write ports", wb_u.pc);
		$finish;
	end
always_ff @(posedge clk)
	if (nreset && sk_vr != sk_v) begin
		$display("FAIL: the skid's copy sk_vr %b differs from sk_v %b", sk_vr, sk_v);
		$finish;
	end
// synthesis translate_on
assign rra[2] = ag_u.upd2_reg;
assign rra[3] = ag_u.a_reg;
assign rra[4] = ag_u.b_reg;
always_comb for (int i = 0; i < 5; i++) rrd[i] = fv[rra[i]] ? frd[i] : brd[i];

logic [31:0] agb_q, agx_q;     // the base, and the index sign-extended and scaled
function automatic logic [31:0] ixf(input logic [31:0] v, input uop_t u);
	ixf = u.idx_v ? ((u.idx_l ? v : {{16{v[15]}}, v[15:0]}) << u.scale) : 32'd0;
endfunction
// A younger DC2 capture takes priority over the previous EX broadcast.
wire [31:0] ag_base = stale_b && !cap_b && !yw_b[2] ? exq_val : agb_q;
wire [31:0] ag_ix = stale_x && !cap_x && !yw_x[2] ? ixf(exq_val,ag_u) : agx_q;
wire [31:0] ag_ea   = ag_base + ag_ix + ag_u.disp;
wire [31:0] ag_pinc = ag_base + {{24{ag_u.upd_amt[7]}}, ag_u.upd_amt};
wire [31:0] mac_mask, mac_result;
wire [4:0] mac_flags;
wire mac_hold;
wire mac_masked = ag_u.op == OP_MAC && ag_u.mem == M_LD && ag_u.imm_b[5];
// MAC arithmetic receives the committed mode by forwarding. Only
// masked address generation must wait for an older MASK write.
function automatic logic writes_mask(input uop_t u);
	writes_mask = u.op == OP_MAC && u.cond == 3;
endfunction
wire mask_wait = mac_masked && ((dc1_v && writes_mask(dc1_u)) ||
                (dc2_v && writes_mask(dc2_u)) || (ex_v && writes_mask(ex_u)) ||
                (wb_v && writes_mask(wb_u)));
// A reader can enter AG behind a stalled DC2 producer. Wait until
// that producer reaches EX even when DC1 is empty. The second AG
// update also shares the second ALU's front write port.
assign ag_hold = (ag_v && dc2_v && sec_conflict(dc2_u,ag_u,!EARLY_RES)) ||
                 (ag_v && ex_v && secondary_write(ex_u) && (ag_u.upd2_v || (stall_ex && sec_conflict(ex_u,ag_u,!EARLY_RES)))) ||
                 ag_interlock || mask_wait;
wire [31:0] ag_updv = ag_u.restore_base ? rrd[2] : (ag_u.pinc ? ag_pinc : ag_ea) & (mac_masked ? mac_mask : 32'hffffffff);
wire [31:0] ag_u2v  = rrd[2] + {{24{ag_u.upd2_amt[7]}}, ag_u.upd2_amt};
// bit field memory transfers sized by the field (see ucode.py _bf_mem_load)
wire        ag_bfh    = (ag_u.mem != M_NONE) && (ag_u.op == OP_MOV) && !ag_u.folded_bcc && (ag_u.cond == 4'hE);
wire        ag_bft    = (ag_u.mem != M_NONE) && (ag_u.op == OP_MOV) && !ag_u.folded_bcc && (ag_u.cond == 4'hD);
wire        ag_cancel = (ag_bft && !(bf_nb == 3'd3 || bf_nb == 3'd5));
wire  [1:0] ag_msz    = ag_bfh ? ((bf_nb == 3'd1) ? SZ_B : (bf_nb <= 3'd3) ? SZ_W : SZ_L)
                               : ag_u.msz;
// the memory address: the cases are folded into the adder's operands
// (their selects are registers), so nothing follows the sum on its way
// to the data cache's set index
wire [31:0] ag_mdisp  = (ag_bft && bf_nb == 3'd3) ? ag_u.disp - 32'd2 : ag_u.disp;
wire [31:0] ag_maddr = ag_u.push_ea ? ag_u2v : (ag_base + ag_ix + ag_mdisp) &
                       (mac_masked && !ag_u.pinc ? mac_mask : 32'hffffffff);

// operand read with the EX broadcast of this cycle (see the snoop below)
logic        exw_v;           // EX writes the front file this cycle
logic  [4:0] exw_reg;
logic [31:0] exw_val;

function automatic logic [31:0] opnd(input logic [1:0] src, input logic [4:0] r,
                                     input logic [31:0] rv,
                                     input logic [31:0] imm, input logic write_valid,
                                     input logic [4:0] write_reg, input logic [31:0] write_val);
	logic [31:0] v;
	case (src)
		OS_REG:  v = (write_valid && write_reg == r) ? write_val : rv;
		OS_IMM:  v = imm;
		default: v = 32'd0;
	endcase
	opnd = v;
endfunction

// Snoop the same secondary write in AG and both downstream operand stages.
wire [31:0] sec_result;
wire sec_forward = adv_ex && secondary_write(ex_u) && !ex_fault && ex_u.exc == 0;
wire [31:0] read_a = sec_forward && ex_u.upd_reg == ag_u.a_reg ? sec_result : rrd[3];
wire [31:0] read_b = sec_forward && ex_u.upd_reg == ag_u.b_reg ? sec_result : rrd[4];
wire [31:0] ag_a = ag_u.a_upd ? ag_updv : opnd(ag_u.a_src, ag_u.a_reg, read_a, ag_u.imm, exw_v, exw_reg, exw_val);
wire [31:0] ag_b = ag_u.b_upd ? ag_updv : opnd(ag_u.b_src, ag_u.b_reg, read_b, ag_u.imm_b, exw_v, exw_reg, exw_val);

// AG's early result: MOVE, ADD, SUB, AND, OR, EOR and LSL/ASL by an
// immediate count, from register or immediate operands whose values are
// known here (no older writer still to produce one, or an early one).
// The same function as EX (ap68060_alu, ap68060_alu_slow): checked in
// simulation against what EX writes.
function automatic logic e_op(input uop_t u);
	e_op = u.d_v && (u.mem == M_NONE) && (u.br == BR_NONE) && (u.exc == 8'd0) &&
	       (u.cond == 4'd0) && !u.a_sxw && !u.a_upd && !u.b_upd && !u.upd_v &&
	       !u.upd2_v && (u.dyn == 3'd0) && !u.ser &&
	       (u.a_src != OS_MEM) && (u.b_src != OS_MEM) &&
	       ((u.op == OP_MOV) || (u.op == OP_ADD) || (u.op == OP_SUB) ||
	        (u.op == OP_AND) || (u.op == OP_OR) || (u.op == OP_EOR) ||
	        (((u.op == OP_LSL) || (u.op == OP_ASL)) && (u.a_src == OS_IMM) &&
	         (u.imm[31:4] == 28'd0) && (u.imm[3:0] <= 4'd8)));
endfunction
logic        ea_ok, eb_ok, ag_ee;
logic [31:0] ea_v, eb_v, ag_er;
always_comb begin
	logic [3:0]  w;
	logic [31:0] m, r;
	// (the register file read, not EX's broadcast of this cycle: a
	// writer still in EX that is not early leaves the operand unknown)
	ea_v  = (ag_u.a_src == OS_REG) ? rrd[3] : (ag_u.a_src == OS_IMM) ? ag_u.imm : 32'd0;
	ea_ok = 1'b1;
	if (ag_u.a_src == OS_REG) begin
		w = yw(ag_u.a_reg);
		if (w[3]) begin
			if (w[2]) ea_v = ywv(w[1:0]);
			else ea_ok = 1'b0;
		end
	end
	eb_v  = (ag_u.b_src == OS_REG) ? rrd[4] : (ag_u.b_src == OS_IMM) ? ag_u.imm_b : 32'd0;
	eb_ok = 1'b1;
	if (ag_u.b_src == OS_REG) begin
		w = yw(ag_u.b_reg);
		if (w[3]) begin
			if (w[2]) eb_v = ywv(w[1:0]);
			else eb_ok = 1'b0;
		end
	end
	ag_ee = EARLY_RES && ag_v && e_op(ag_u) && ea_ok && eb_ok;
	m  = (ag_u.sz == SZ_B) ? 32'h0000_00FF : (ag_u.sz == SZ_W) ? 32'h0000_FFFF : 32'hFFFF_FFFF;
	// (the size mask applies to the result only: the low bits of each of
	// these depend on the operands' low bits alone)
	case (ag_u.op)
		OP_MOV:  r = ea_v;
		OP_ADD:  r = eb_v + ea_v;
		OP_SUB:  r = eb_v - ea_v;
		OP_AND:  r = eb_v & ea_v;
		OP_OR:   r = eb_v | ea_v;
		OP_EOR:  r = eb_v ^ ea_v;
		default: r = eb_v << ea_v[3:0];               // LSL, ASL
	endcase
	ag_er = (r & m) | (eb_v & ~m);
end

// A snoop dropped instruction-cache data the front end may already have
// run ahead into (it predicts calls and returns, beyond the 68040's
// prefetch): the next instruction to reach AG is refetched, with it
// everything younger.  Instructions already past AG are in execution.
// An exception routine's uops are not instructions (their pc is 0): the
// refetch waits for the handler's first instruction, which the routine's
// final jump fetches afresh anyway.
logic snp_pend;
wire  ag_snref = snp_pend && ag_v && ag_u.first && !ag_u.exr;
always_ff @(posedge clk) begin
	if (!nreset || flush) snp_pend <= 1'b0;
	else if (sn_ihit) snp_pend <= 1'b1;
	else if (adv_ag && ag_snref) snp_pend <= 1'b0;
end

// memory request to the DMU, issued as the uop leaves AG
logic s_bit;
assign s_bit      = sr_r[13];
// CAS with a misaligned operand (a word at an odd address, a long not at a
// multiple of four) is the 68060's unimplemented integer instruction
// exception (vector 61, WinUAE gencpu): no access is made
wire        ag_casmis = (ag_u.op == OP_CAS) && (ag_u.mem != M_NONE) &&
                        ((ag_u.msz == SZ_W && ag_maddr[0]) ||
                         (ag_u.msz == SZ_L && ag_maddr[1:0] != 2'd0));
wire memory_access = adv_ag && (ag_u.mem != M_NONE) && (ag_u.exc == 8'd0) && !ag_cancel && !ag_snref &&
                    !ag_casmis;
wire special_access = dm_fc == 7;
// MMUBAR wins over ACRs. A matched region bypasses the TLB even
// when its protection check will fail in the DMU.
wire data_acr = !mmu_local && (cf_acr_hit(dtt0_r, ag_maddr, dm_super) ||
                              cf_acr_hit(dtt1_r, ag_maddr, dm_super));
wire fetch_acr = cf_acr_hit(itt0_r, fetch_va, fetch_super) ||
                 cf_acr_hit(itt1_r, fetch_va, fetch_super);
assign dm_req = memory_access && (special_access || data_acr || !(mmu_local || mmu_fault));
assign dm_va = (special_access || data_acr) ? ag_maddr : mmu_pa;
assign dm_mapped = translate && !data_acr && !special_access;
assign dm_mem     = ag_u.mem;
assign dm_msz     = ag_msz;
// BUSCR: L locks every operand access from the next one on, LE marks the
// next operand write as the end of the sequence; once that write is out
// LOCK/LOCKE stay negated until BUSCR is written again (MC68060UM 7.4)
logic        bus_lkdone;
wire         ag_wr      = (ag_u.mem == M_ST) || (ag_u.mem == M_RMW);
assign dm_lock    = ag_u.mlock || (bus_l && !bus_lkdone);
assign dm_locke   = ag_u.mlocke || (bus_le && !bus_lkdone && ag_wr);
// FC2 of the access selects the root and the supervisor checks: MOVES
// translates its SFC/DFC space (WinUAE: super = (sfc & 4) != 0)
assign dm_super   = dm_fc[2];
assign dm_older   = ex_v || wb_v;



// Bcc history: the counter counts disagreement with the static rule
// (saturating 0..3); trained as the branch leaves EX, written a cycle
// later unless that cycle flushes (the branch was on a wrong path: an
// older uop at WB redirected or trapped as it left EX)
wire [11:0] branch_index = ex_u.pc[12:1] + 12'(ex_u.folded_bcc);
wire        conditional_branch = ex_u.folded_bcc || (ex_u.op == OP_BCC && ex_u.br == BR_COND);
wire        bht_agree = (ex_taken == ex_u.bst);
logic       bht_we_q;
always_ff @(posedge clk) begin
	bht_we_q <= nreset && adv_ex && conditional_branch;
	bht_wa   <= branch_index[7:0];
	bht_dis  <= !bht_agree;
end
assign bht_we = bht_we_q && !flush;
// loop exits: every backward Bcc/DBcc, the same way
logic       lp_we_q;
always_ff @(posedge clk) begin
	lp_we_q <= nreset && adv_ex && ex_u.bst &&
	           (conditional_branch || ex_u.op == OP_DBCC);
	lp_wa   <= branch_index;
	lp_tk   <= ex_taken;
	lp_mp   <= ex_mispred;
end
assign lp_we = lp_we_q && !flush;
assign dm_noalloc = (ag_u.mfc == MFC_SUP);
// acknowledge cycles (TT=3): 1 interrupt, 2 breakpoint, 3 LPSTOP broadcast
assign dm_ack     = (ag_u.mfc == MFC_IACK) ? 2'd1 : (ag_u.mfc == MFC_BKPT) ? 2'd2 :
                    (ag_u.mfc == MFC_LPS) ? 2'd3 : 2'd0;
always_comb begin
	case (ag_u.mfc)
		MFC_SFC: dm_fc = sfc_r;
		MFC_DFC: dm_fc = dfc_r;
		MFC_SUP: dm_fc = 3'd5;
		MFC_IACK: dm_fc = 3'd7;
		default: dm_fc = ag_u.mprog ? {s_bit, 2'b10} : {s_bit, 2'b01};
	endcase
end

//--------------------------------------------------------------------------
// EX
//--------------------------------------------------------------------------
// operand values entering EX: A or B may be the load data
wire [31:0] ex_av0 = (ex_u.a_src == OS_MEM) ? ex_ld : ex_a;
wire [31:0] ex_av  = ex_u.a_sxw ? {{16{ex_av0[15]}}, ex_av0[15:0]} : ex_av0;
wire [31:0] ex_bv  = (ex_u.b_src == OS_MEM) ? ex_ld : ex_b;

logic [31:0] alu_res;
logic  [4:0] alu_flags;
logic        alu_cc, alu_trap;

ap68060_alu alu (
	.op(ex_u.op), .sz(ex_u.sz), .cond(ex_u.cond),
	.a(ex_av), .b(ex_bv), .ea(ex_ea),
	.flags_in(ccr_f),
	.res(alu_res), .flags_out(alu_flags),
	.cc_true(alu_cc), .trap(alu_trap)
);

// The second lane shares the pipeline advance/kill signals, but has
// independent source latches through DC1/DC2/EX, ALU and write port.
wire [15:0] sec_word = ex_u.target[31:16];
wire sec_mac = parallel_ex(ex_u) && sec_word[15:12] == 4'ha;
wire sec_alu = secondary_write(ex_u);
logic [6:0] sec_op;
always_comb case (sec_word[15:12])
	4'h7: sec_op = sec_word[7] ? OP_MVZ : OP_MVS;
	4'h5: sec_op = sec_word[8] ? OP_SUB : OP_ADD;
	4'h8: sec_op = OP_OR;
	4'h9: sec_op = OP_SUB;
	4'hb: sec_op = OP_EOR;
	4'hc: sec_op = OP_AND;
	default: sec_op = OP_ADD;
endcase
wire [31:0] sec_a = sec_word[15:12] == 5 ?
                   (sec_word[11:9] == 0 ? 32'd8 : {29'd0, sec_word[11:9]}) : ex_upd;
wire [1:0] sec_size = load_extend(ex_u) ? (sec_word[6] ? SZ_W : SZ_B) : SZ_L;
wire [4:0] sec_flags;
ap68060_alu alu_secondary (
	.op(sec_op), .sz(sec_size), .cond(4'd0), .a(sec_a), .b(ex_upd2),
	.ea(32'd0), .flags_in(ccr_f), .res(sec_result), .flags_out(sec_flags),
	.cc_true(), .trap()
);

// multiply / divide
logic        md_done, md_ovf;
logic [31:0] md_hi, md_lo;
logic [31:0] md_rem;          // remainder / product high, for OP_MDRES
logic [31:0] md_lol;          // quotient / product low, for OP_MDRES
logic        md_ovfl;         // the last divide overflowed
logic        md_go;           // this EX uop has started the unit
logic        md_fin;          // ... and the unit has finished (done is a pulse: EX may
                              // be stalled by WB in that cycle)
logic        md_z;            // ... is a divide by zero (from its second cycle)
wire         ex_is_md   = (ex_u.op == OP_MUL) || (ex_u.op == OP_DIV);
wire         ex_div0    = (ex_u.op == OP_DIV) &&
                          ((ex_u.sz == SZ_W) ? (ex_av[15:0] == 16'd0) : (ex_av == 32'd0));
assign ex_md_start = ex_v && ex_is_md && !md_go && !ex_div0 && !md_busy && !ex_fault;

// word forms: DIVU.W/DIVS.W divide the 32-bit Dn by a 16-bit source;
// MULU.W/MULS.W multiply the low words
wire        md_sign = ex_u.cond[0];
wire [31:0] md_a    = (ex_u.sz == SZ_W) ?
                      (md_sign ? {{16{ex_av[15]}}, ex_av[15:0]} : {16'd0, ex_av[15:0]}) : ex_av;
wire [31:0] md_blo  = (ex_u.op == OP_MUL && ex_u.sz == SZ_W) ?
                      (md_sign ? {{16{ex_bv[15]}}, ex_bv[15:0]} : {16'd0, ex_bv[15:0]}) : ex_bv;

cf5_muldiv md (
	.clk(clk), .nreset(nreset), .kill(kill_now),
	.start(ex_md_start), .is_div(ex_u.op == ap68060_pkg::OP_DIV), .sign_op(md_sign),
	.op_a(md_a), .op_lo(md_blo),
	.busy(md_busy), .done(md_done), .res_hi(md_hi), .res_lo(md_lo), .ovf(md_ovf)
);

// Issue only when prior WB cannot fault or redirect. The adapter
// also gates every architectural effect with kill_now.
wire         ex_is_fp = (ex_u.op == OP_FPU);
if (HAS_FPU) begin : floating_point
ap68060_fpif #(.FPU_PIPE(FPU_PIPE), .CYCLE_ACCURATE(1'b0)) fpif (
	.clk(clk), .nreset(nreset),
	.ex_v(ex_v && ex_is_fp && !ex_fault && ex_u.exc == 8'd0), .sub(ex_u.cond),
	.fuse(ex_u.sz == ap68060_pkg::SZ_W),
	.beat(ex_u.dynk[3:0]), .last(ex_u.last),
	.av(ex_av), .aw(ex_u.imm[15:0]), .bw(ex_u.imm_b[15:0]),
	.pc(ex_u.pc),
	.safe(!wb_v || (wb_ok && adv_wb)), .adv(adv_ex), .kill(kill_now),
	.hold(fp_hold), .res(fp_res), .dkill(fp_dkill), .taken(fp_taken),
	.xvec(fp_xvec), .dfp(pcr_dfp)
);
end else begin : no_floating_point
	assign {fp_hold, fp_dkill, fp_taken, fp_res, fp_xvec} = '0;
end

// EX holds while the unit runs, until the cycle its result is presented
// (a divide by zero holds its first cycle too: the zero test of the
// operand stays off the stall path, and the exception goes a cycle later)
assign ex_hold = mac_hold || (ex_v && ex_is_md && !md_z && !ex_fault && !md_done && !md_fin) ||
                 (ex_v && ex_pre && !ex_pb) ||
                 (ex_v && ex_is_fp && !ex_fault && ex_u.exc == 8'd0 && fp_hold);

// multiply/divide result and flags
logic [31:0] md_res;
logic  [4:0] md_flags;
logic        md_dkill;
always_comb begin
	md_res   = ex_bv;
	md_flags = ccr_f;
	md_dkill = 1'b0;
	if (ex_u.op == OP_MUL) begin
		if (ex_u.sz == SZ_W || !ex_u.cond[1]) begin
			// 32-bit product (MULx.W is 16x16 -> 32)
			md_res   = md_lo;
			md_flags = {ccr_f[4], md_lo[31], md_lo == 32'd0,
			            (ex_u.sz == SZ_L) &&
			            (md_sign ? (md_hi != {32{md_lo[31]}}) : (md_hi != 32'd0)),
			            1'b0};
		end
		else begin
			// 64-bit: this uop writes Dl; OP_MDRES writes Dh
			md_res   = md_lo;
			md_flags = {ccr_f[4], md_hi[31], {md_hi, md_lo} == 64'd0, 1'b0, 1'b0};
		end
	end
	else begin
		// divide
		if (ex_u.sz == SZ_W) begin
			// quotient must fit 16 bits
			logic ovf16;
			ovf16 = md_ovf ||
			        (md_sign ? (md_lo[31:15] != {17{md_lo[15]}}) : (md_lo[31:16] != 16'd0));
			if (ovf16) begin
				md_dkill = 1'b1;
				md_flags = {ccr_f[4], ccr_f[3], ccr_f[2], 1'b1, 1'b0};
			end
			else begin
				md_res   = {md_hi[15:0], md_lo[15:0]};
				md_flags = {ccr_f[4], md_lo[15], md_lo[15:0] == 16'd0, 1'b0, 1'b0};
			end
		end
		else begin
			if (md_ovf) begin
				md_dkill = 1'b1;
				md_flags = {ccr_f[4], 4'b0010};
			end
			else begin
				md_res   = ex_u.cond[2] ? md_hi : md_lo;
				md_flags = {ccr_f[4], md_lo[31], md_lo == 32'd0, 1'b0, 1'b0};
			end
		end
	end
end


//--------------------------------------------------------------------------
// bit field unit.  BFSET latched the offset (bf_off) and width (bf_w,
// 1..32).  Register form (cond[3] = 0): the field is in B, numbered from
// bit 31, wrapping.  Memory form: B is the long word at EA + offset/8 and
// ex_latch[7:0] the byte after it; the field starts offset & 7 bits in.
// A is the BFINS source.  Flags come from the field, for BFINS from the
// inserted value.
//--------------------------------------------------------------------------
logic [31:0] bf_off;
logic  [5:0] bf_w;
// derived from the width when BFSET latches it (off the EX paths): 32 - width,
// the field mask at the top, BFEXTS's sign mask
logic  [5:0] bf_wn;
logic [31:0] bf_top, bf_sx;
logic  [2:0] bf_nb;             // memory form: bytes holding the field (1..5)

// leading zero count of a nonzero 32-bit value, as a balanced tree
function automatic logic [4:0] clz32(input logic [31:0] v);
	logic [4:0] n;
	logic [31:0] x;
	x = v;
	n[4] = (x[31:16] == 16'd0); if (n[4]) x = {x[15:0], 16'd0};
	n[3] = (x[31:24] == 8'd0);  if (n[3]) x = {x[23:0], 8'd0};
	n[2] = (x[31:28] == 4'd0);  if (n[2]) x = {x[27:0], 4'd0};
	n[1] = (x[31:30] == 2'd0);  if (n[1]) x = {x[29:0], 2'd0};
	n[0] = !x[31];
	clz32 = n;
endfunction
logic  [7:0] bf_lonew;          // memory form: the new byte after the long
logic [31:0] bf_res;
logic  [7:0] bf_lo_out;
// BFINS takes a cycle more: its source left-aligned to the field width
// (ins_top) is registered first (bf_ins_q, in ex_pb's cycle), so the field
// merge starts from flip-flops -- three variable shifts in a row do not
// close at 60 MHz without register retiming
// Every bit field operation takes that cycle: the rotated operand is
// registered (bf_rot_q), and the extraction, flags and merge start from it
// (a rotate and a second variable shift in one cycle do not close at 65 MHz)
logic        ex_pb;
logic [31:0] bf_ins_q, bf_rot, bf_rot_q;
logic  [5:0] rox_nx, rox_nx_q;  // ROXL/ROXR: their count mod (size + 1), the same way
wire         ex_pre = (ex_u.op == OP_BF) || (ex_u.op == OP_ROXL) || (ex_u.op == OP_ROXR);
wire         ex_bfins = (ex_u.op == OP_BF) && (ex_u.cond[2:0] == 3'd7);
logic  [4:0] bf_flags;
always_comb begin
	logic [4:0]  o;
	logic [31:0] top, rot, fld, ins_top, nrot, nreg, zf;
	logic [39:0] win, mask40, ins40, nwin;
	logic [5:0]  lz;
	logic        nflag, zflag;
	logic [2:0]  t;
	t   = ex_u.cond[2:0];
	top = bf_top;
	ins_top = bf_ins_q;
	if (!ex_u.cond[3]) begin
		o   = bf_off[4:0];
		// rotate left by o: a funnel of B with itself
		rot = 32'(({ex_bv, ex_bv} << o) >> 32);
		win = '0; mask40 = '0; ins40 = '0;
	end
	else begin
		o   = {2'b00, bf_off[2:0]};
		// the bytes read, left justified: B holds the head transfer (byte,
		// word or long), the latch the tail byte
		case (bf_nb)
			3'd1:    win = {ex_bv[7:0], 32'd0};
			3'd2:    win = {ex_bv[15:0], 24'd0};
			3'd3:    win = {ex_bv[15:0], ex_latch[7:0], 16'd0};
			3'd4:    win = {ex_bv, 8'd0};
			default: win = {ex_bv, ex_latch[7:0]};
		endcase
		rot = 32'((win << o) >> 8);
		mask40 = {top, 8'h00} >> o;
		ins40  = {ins_top, 8'h00} >> o;
	end
	bf_rot = rot;
	rot    = bf_rot_q;
	fld = rot >> bf_wn;
	case (t)
		3'd2: nrot = rot ^ top;                     // BFCHG
		3'd4: nrot = rot & ~top;                    // BFCLR
		3'd6: nrot = rot | top;                     // BFSET
		default: nrot = (rot & ~top) | (ins_top & top);   // BFINS
	endcase
	nreg = 32'({nrot, nrot} >> o);
	case (t)
		3'd2: nwin = win ^ mask40;
		3'd4: nwin = win & ~mask40;
		3'd6: nwin = win | mask40;
		default: nwin = (win & ~mask40) | (ins40 & mask40);
	endcase
	// leading zeros of the field (FFO): a log-depth count over the top-
	// aligned field; a zero field gives the width
	zf = rot & top;
	lz = (zf == 32'd0) ? bf_w : {1'b0, clz32(zf)};
	if (t == 3'd7) begin
		nflag = ins_top[31];
		zflag = (ins_top & top) == 32'd0;
	end
	else begin
		nflag = rot[31];
		zflag = zf == 32'd0;
	end
	bf_flags = {ccr_f[4], nflag, zflag, 1'b0, 1'b0};
	// the bytes written back: the head right justified, the tail byte
	bf_lo_out = (bf_nb == 3'd3) ? nwin[23:16] : nwin[7:0];
	case (t)
		3'd1: bf_res = fld;                                            // BFEXTU
		3'd3: bf_res = fld | (rot[31] ? bf_sx : 32'd0);                  // BFEXTS
		3'd5: bf_res = bf_off + {26'd0, lz};                           // BFFFO
		3'd0: bf_res = ex_bv;                                          // BFTST
		default: bf_res = !ex_u.cond[3] ? nreg :
		                  (bf_nb == 3'd1) ? {24'd0, nwin[39:32]} :
		                  (bf_nb == 3'd2 || bf_nb == 3'd3) ? {16'd0, nwin[39:24]} :
		                  nwin[39:8];
	endcase
end


//--------------------------------------------------------------------------
// EX result selection
//--------------------------------------------------------------------------
logic [31:0] ex_res;
logic  [4:0] ex_flags;
logic        ex_dkill;        // suppress the register write
logic  [3:0] ex_kc;           // EX's uop is FPU, DIV, MDRES, DBcc (the ones that can)
logic        ex_dkill_chk;    // (simulation: the case form)
// synthesis translate_off
always_ff @(posedge clk)
	if (nreset && ex_v && ex_u.d_v && ex_dkill != ex_dkill_chk) begin
		$display("FAIL: ex_dkill %b, the case form %b (op %0d, pc %h)", ex_dkill, ex_dkill_chk, ex_u.op, ex_u.pc);
		$finish;
	end
// synthesis translate_on
logic        ex_taken;        // control transfer taken
logic [31:0] ex_target;
logic  [7:0] ex_xvec;         // exception raised in EX
logic [31:0] ex_st;           // store data
logic        ex_sr_we;
logic [15:0] ex_sr_new;

// special register read: the MOVEC numbers as {ext[11], ext[3:0]}
// ($000-$008 -> $00-$08, $800-$808 -> $10-$18), then SR and CCR
function automatic logic [31:0] spr_read(input logic [7:0] n);
	case (n)
		8'h00: spr_read = {29'd0, sfc_r};
		8'h01: spr_read = {29'd0, dfc_r};
		8'h02: spr_read = cacr_r;
		8'h03: spr_read = tc_r;
		8'h04: spr_read = dtt0_r;
		8'h05: spr_read = dtt1_r;
		8'h06: spr_read = itt0_r;
		8'h07: spr_read = itt1_r;
		8'h08: spr_read = {bus_l, bus_sl, bus_le, bus_sle, 28'd0};            // BUSCR
		8'h11: spr_read = vbr_r;
		8'h16: spr_read = urp_r;
		8'h17: spr_read = srp_r;
		8'h18: spr_read = {16'h0430, PCR_REV, pcr_edebug, 5'd0, pcr_dfp, pcr_ess}; // PCR
		8'h20: spr_read = {16'd0, sr_r[15:5], ccr_f};     // SR
		8'h21: spr_read = {27'd0, ccr_f};                   // CCR
		default: spr_read = 32'd0;
	endcase
endfunction

// Select the secondary result mux. Only bitfields and rotate-through-X
// require a registered preparation step before this result is ready.
function automatic logic is_slow(input logic [6:0] op);
	case (op)
		OP_ASL, OP_ASR, OP_LSL, OP_LSR, OP_ROL, OP_ROR, OP_ROXL, OP_ROXR,
		OP_ABCD, OP_SBCD, OP_NBCD, OP_PACK, OP_UNPK, OP_BF,
		OP_SPR, OP_SRLOG, OP_RTE, OP_RTEF, OP_IACKV, OP_MISC: is_slow = 1'b1;
		default: is_slow = 1'b0;
	endcase
endfunction

typedef struct packed {
	logic [31:0] res;
	logic  [4:0] flags;
	logic        dkill;
	logic        taken;
	logic [31:0] target;
	logic  [7:0] xvec;
	logic        sr_we;
	logic [15:0] sr_new;
} exo_t;

wire  ex_slow = is_slow(ex_u.op);
wire  ex_shift = (ex_u.op == OP_ASL) || (ex_u.op == OP_ASR) || (ex_u.op == OP_LSL) ||
                 (ex_u.op == OP_LSR) || (ex_u.op == OP_ROL) || (ex_u.op == OP_ROR) ||
                 (ex_u.op == OP_ROXL) || (ex_u.op == OP_ROXR);
exo_t xf, xs;

logic [31:0] sl_res;
logic  [4:0] sl_flags;
ap68060_alu_slow alu_s (
	.op(ex_u.op), .sz(ex_u.sz), .a(ex_av), .b(ex_bv), .cnt(ex_a[5:0]), .flags_in(ccr_f),
	.nx_q(rox_nx_q), .nx(rox_nx),
	.res(sl_res), .flags_out(sl_flags)
);
// (the shift count is never a memory operand: a count register or a
// constant, so it comes straight from the operand register)
// synthesis translate_off
always_ff @(posedge clk)
	if (ex_v && ex_u.a_src == OS_MEM &&
	    (ex_u.op == OP_ASL || ex_u.op == OP_ASR || ex_u.op == OP_LSL || ex_u.op == OP_LSR ||
	     ex_u.op == OP_ROL || ex_u.op == OP_ROR || ex_u.op == OP_ROXL || ex_u.op == OP_ROXR)) begin
		$display("FAIL: a shift with its count from memory (pc %h)", ex_u.pc);
		$finish;
	end
// synthesis translate_on

function automatic logic [31:0] reverse_bits(input logic [31:0] operand);
	for (int i = 0; i < 32; i++) reverse_bits[31-i] = operand[i];
endfunction

// fast operations
always_comb begin
	xf.res    = alu_res;
	xf.flags  = alu_flags;
	xf.dkill  = 1'b0;
	xf.taken  = ex_u.folded_bcc && condition_met(ex_u.cond, alu_flags);
	xf.target = ex_u.target;
	xf.xvec   = 8'd0;
	xf.sr_we  = 1'b0;
	xf.sr_new = {sr_r[15:5], alu_flags};
	case (ex_u.op)
		OP_FPU: begin
			xf.res   = fp_res;
			xf.flags = ccr_f;
			xf.dkill = fp_dkill;
			xf.taken = fp_taken;
			xf.xvec  = fp_xvec;
		end
		OP_MUL, OP_DIV: begin
			xf.res   = md_res;
			xf.flags = md_flags;
			xf.dkill = md_dkill;
			if (ex_div0) begin
				xf.xvec  = 8'd5;
				xf.flags = {ccr_f[4:1], 1'b0};
			end
		end
		OP_MDRES: begin
			xf.res   = ex_u.cond[0] ? md_lol : md_rem;
			xf.dkill = md_ovfl;
		end
		OP_BCC:    xf.taken = alu_cc;
		OP_DBCC: begin
			// (the counter before the decrement: Dn.W - 1 == -1 exactly when
			// Dn.W is 0 -- the adder stays off the branch decision)
			xf.taken = !alu_cc && (ex_bv[15:0] != 16'd0);
			xf.dkill = alu_cc;
		end
		OP_TRAPCC: if (alu_trap) xf.xvec = 8'd7;
		OP_CHK:    if (alu_trap) xf.xvec = 8'd6;
		OP_CCRLOG: xf.res = ex_bv;
		OP_BITREV: xf.res = reverse_bits(ex_bv);
		OP_BYTEREV: xf.res = {ex_bv[7:0], ex_bv[15:8], ex_bv[23:16], ex_bv[31:24]};
		OP_FF1: begin
			xf.res = 32'd32;
			for (int i = 0; i < 32; i++) if (ex_bv[i]) xf.res = 31-i;
			// FF1 tests the original operand, including the all-zero case.
			xf.flags = {ccr_f[4], ex_bv[31], ex_bv == 0, 2'b00};
		end
		OP_STLDSR: begin
			// A single retiring store commits both the predecrement and new SR.
			xf.res = {16'd0, sr_r[15:5], ccr_f};
			xf.sr_we = 1;
			xf.sr_new = ex_u.target[15:0] & SR_MASK;
			xf.flags = ex_u.target[4:0];
		end
		OP_MAC: begin xf.res = mac_result; xf.flags = mac_flags; end
		OP_SPW:    xf.res = ex_av;
		OP_LATCH:  xf.res = ex_av;
		OP_BFSET:  xf.res = ex_u.cond[0] ? {24'd0, bf_lonew} : {{3{ex_av[31]}}, ex_av[31:3]};
		OP_CAS: begin
			xf.flags = alu_flags;
			xf.res   = ex_bv;
		end
		default: ;
	endcase
	// control transfers
	case (ex_u.br)
		BR_IMM:  begin xf.taken = 1'b1; xf.target = ex_u.target; end
		BR_EA:   begin xf.taken = 1'b1; xf.target = ex_ea; end
		BR_A:    begin xf.taken = 1'b1; xf.target = ex_av; end
		BR_B:    begin xf.taken = 1'b1; xf.target = ex_bv; end
		default: ;
	endcase
end

// slow operations (first EX cycle)
always_comb begin
	xs.res    = sl_res;
	xs.flags  = ex_shift ? {sl_flags[4], 2'b00, sl_flags[1:0]} : sl_flags;
	xs.dkill  = 1'b0;
	xs.taken  = 1'b0;
	xs.target = ex_u.target;
	xs.xvec   = 8'd0;
	xs.sr_we  = 1'b0;
	xs.sr_new = {sr_r[15:5], ccr_f};
	case (ex_u.op)
		OP_SRLOG: begin
			logic [15:0] cur, n;
			cur = {sr_r[15:5], ccr_f};
			case (ex_u.cond[1:0])
				2'd0:    n = cur & ex_av[15:0];
				2'd1:    n = cur | ex_av[15:0];
				2'd2:    n = cur ^ ex_av[15:0];
				default: n = ex_av[15:0];
			endcase
			xs.sr_new = n & SR_MASK;
			xs.sr_we  = 1'b1;
			xs.flags  = xs.sr_new[4:0];
		end
		OP_SPR: begin
			logic [31:0] v, m;
			v = spr_read(ex_u.imm[7:0]);
			m = (ex_u.sz == SZ_B) ? 32'h0000_00FF : (ex_u.sz == SZ_W) ? 32'h0000_FFFF : 32'hFFFF_FFFF;
			xs.res = (v & m) | (ex_bv & ~m);
			xs.flags = ccr_f;
		end
		OP_MISC: begin
			xs.flags = ccr_f;
			xs.res   = ex_av;              // maintenance: the address
			if (ex_u.cond == 4'd2 || ex_u.cond == 4'd8) begin
				// STOP / LPSTOP #imm: SR = imm, then wait for an interrupt
				xs.sr_new = ex_av[15:0] & SR_MASK;
				xs.sr_we  = 1'b1;
				xs.flags  = xs.sr_new[4:0];
			end
			// BKPT: after its acknowledge cycle, the illegal instruction
			// exception (format $0, the BKPT's PC)
			if (ex_u.cond == 4'd9) xs.xvec = 8'd4;
		end
		OP_IACKV: begin
			logic [9:0] response;
			logic [7:0] vector_number;
			response = ex_u.cond[0] ? ex_latch[9:0] : ex_av[9:0];
			vector_number = response[9] ? 8'd24 : response[8] ? 8'd24 + {5'd0, irq_lvl_r} :
			                response[7:0] == 0 ? 8'd15 : response[7:0];
			xs.flags = ccr_f;
			xs.res = ex_u.cond[0] ? vbr_r + {22'd0, vector_number, 2'b00} :
			         {xi_header[31:26], vector_number, xi_header[17:0]};
		end
		OP_RTEF: begin
			xs.flags = ccr_f;
			xs.res = 32'd8 + {30'd0, ex_av[29:28]};
			if (ex_av[31:30] != 2'b01) xs.xvec = 8'd14;
		end
		OP_RTE: begin
			xs.sr_new = ex_av[15:0] & SR_MASK;
			xs.sr_we  = 1'b1;
			xs.flags  = xs.sr_new[4:0];
			xs.taken  = 1'b1;
			xs.target = ex_bv;
		end
		OP_BF: begin
			xs.res   = bf_res;
			xs.flags = bf_flags;
		end
		default: ;
	endcase
end

// Forward the selected result directly to the next stage.
always_comb begin
	exo_t x;
	x = ex_slow ? xs : xf;
	if (ex_slow && ex_shift) begin
		x.flags[3] = (ex_u.sz == SZ_B) ? x.res[7] : (ex_u.sz == SZ_W) ? x.res[15] : x.res[31];
		x.flags[2] = (ex_u.sz == SZ_B) ? (x.res[7:0] == 8'd0) :
		             (ex_u.sz == SZ_W) ? (x.res[15:0] == 16'd0) : (x.res == 32'd0);
	end
	ex_res    = x.res;
	ex_flags  = x.flags;
	// (the uops that can suppress their write, by flags registered as they
	// enter EX, so the kill is an AND-OR of its sources: no op decode on
	// the way to the forwarding enable; the others never kill, slow ones
	// included)
	ex_dkill  = (ex_kc[0] && fp_dkill) || (ex_kc[1] && md_dkill) ||
	            (ex_kc[2] && md_ovfl) || (ex_kc[3] && alu_cc);
	// synthesis translate_off
	ex_dkill_chk = x.dkill;
	// synthesis translate_on
	ex_taken  = x.taken;
	ex_target = x.target;
	ex_xvec   = x.xvec;
	ex_sr_we  = x.sr_we;
	ex_sr_new = x.sr_new;
end

// CAS: flags of (memory - Dc) and the equal decision
wire [31:0] cas_dc_m = ex_latch;
logic [31:0] cas_res;
logic  [4:0] cas_flags;
logic        cas_cc, cas_tr;
ap68060_alu cas_alu (
	.op(ap68060_pkg::OP_CMP), .sz(ex_u.sz), .cond(4'd0),
	.a(cas_dc_m), .b(ex_bv), .ea(32'd0), .flags_in(ccr_f),
	.res(cas_res), .flags_out(cas_flags), .cc_true(cas_cc), .trap(cas_tr)
);
wire cas_eq = cas_flags[2];

wire  [31:0] ex_szm = (ex_u.sz == SZ_B) ? 32'h0000_00FF :
                      (ex_u.sz == SZ_W) ? 32'h0000_FFFF : 32'hFFFF_FFFF;

// store data, and stores the EX op cancels
logic ex_stkill;
always_comb begin
	ex_stkill = 1'b0;
	case (ex_u.op)
		OP_CAS:  ex_st = cas_eq ? ex_av : ex_bv;
		default: ex_st = ex_res;
	endcase
end

// a store into the instruction stream just ahead (see EX -> WB).  Code
// the front end fetched elsewhere (a predicted target) is the program's
// to keep coherent: the 68040 prefetches both paths of a branch and
// requires CPUSHA before self-modified code runs (MC68040UM 4.5, 7.7).
wire ex_smc = (ex_u.mem == M_ST || ex_u.mem == M_RMW) &&
              (mmu_ex || (ex_ea[31:6] == ex_npc[31:6]) ||
               (ex_ea[31:6] == ex_npc[31:6] + 26'd1));
logic smc_pend;
// mispredict: the actual path differs from the one the front end took
wire        ex_br      = (ex_u.br != BR_NONE) || (ex_u.op == OP_RTE);
wire [31:0] ex_next    = ex_taken ? ex_target : ex_npc;
wire        ex_mispred = ex_br && ((ex_taken != ex_u.pred) ||
                                   (ex_taken && ex_u.pred && ex_target != ex_u.target));
// a mispredicted branch that WB will redirect for no other reason turns
// the front end round as it leaves EX, a cycle early; the stages behind it
// still go at WB (the front end is not flushed again), and AG takes
// nothing in between
logic       eredir_pend, wb_eredir;
wire        ex_early = ex_mispred && !ex_u.ser && !ex_sr_we &&
                       !(ex_u.last && (smc_pend || ex_smc)) && (ex_u.exc == 8'd0) &&
                       !ex_fault && (ex_xvec == 8'd0) && !ex_next[0] && !kill_now && !flush;

// Once the address operands are ready an indirect branch has a
// definite target. An older redirect or exception always wins.
wire ag_redirect = adv_ag && ag_u.indirect && (!ag_u.pred || ag_u.target != ag_ea) &&
                   !ag_snref && !ag_ea[0] &&
                   !kill_now && !flush && !eredir_pend && !(adv_ex && ex_early);

wire ex_jsr_push = ex_u.mem == M_ST && (ex_u.br == BR_B ||
                   (ex_u.br == BR_IMM && ex_u.imm_b[15:6] == 10'b0100111010));
wire ex_odd = ex_br && ex_taken && ex_target[0] && !ex_jsr_push;

// front-file write by EX, and its broadcast to younger operands
// (CAS writes Dc either way: on a match the value written -- the
// operand read, over Dc's bits above the size -- is Dc itself, so the
// compare stays off the write enable)
wire ex_d_eff = ex_u.d_v && !ex_dkill;
wire ex_odd_w = ex_br && (ex_u.op == OP_FPU) && fp_taken && ex_target[0];
assign exw_v   = adv_ex && ex_d_eff && !ex_fault && (ex_xvec == 8'd0) && !ex_odd_w &&
                 (ex_u.exc == 8'd0);
// the same for AG's base/index loads: without EX's exception decision (a
// late signal) -- a uop that takes an exception flushes AG with the rest
wire        exw_ag  = adv_ex && ex_d_eff;
// ... and for the operands of the uops in DC1 and DC2: a uop that takes an
// exception flushes them too, and the flush clears the front file (fv), so
// the forwarding needs only whether EX writes the register (the timing path)
wire        exw_fw  = exw_ag;
function automatic logic [31:0] snoop_operand(input logic is_reg, input logic [4:0] r,
                                               input logic [31:0] old_val, input logic primary_valid);
	if (is_reg && primary_valid && r == exw_reg) snoop_operand = exw_val;
	else if (is_reg && sec_forward && r == ex_u.upd_reg) snoop_operand = sec_result;
	else snoop_operand = old_val;
endfunction
// Forward a primary writer to a secondary extension operand, including
// a preceding load still in flight when the packet entered AG.
function automatic logic [31:0] ext_source(input uop_t u, input logic [31:0] val);
	ext_source = load_extend(u) && exw_fw && u.upd2_reg == exw_reg ? exw_val : val;
endfunction
assign exw_reg = ex_u.d_reg;
assign exw_val = (ex_u.op == OP_CAS) ? ((ex_bv & ex_szm) | (ex_latch & ~ex_szm)) : ex_res;
// synthesis translate_off
always @(posedge clk)
	if (nreset && exw_v && ex_ee && exw_val != ex_er) begin
		$display("FAIL: early result %h, EX wrote %h (pc %h op %0d)", ex_er, exw_val, ex_u.pc, ex_u.op);
		$finish;
	end
// synthesis translate_on

//--------------------------------------------------------------------------
// WB
//--------------------------------------------------------------------------
// interrupt recognition at instruction boundaries: a level above the mask,
// or a new level 7 (edge triggered, not masked)
logic  [2:0] ipl_q;
logic        nmi_edge;
logic  [2:0] irq_lvl_r;       // level being acknowledged
wire  [2:0]  irq_mask = (wb_v && wb_sr_we && wb_ok) ? wb_sr_new[10:8] : sr_r[10:8];
wire irq_pend = nmi_edge || (ipl_q != 3'd7 && ipl_q > irq_mask);
wire  [2:0]  irq_lvl  = nmi_edge ? 3'd7 : ipl_q;

logic        stopped;         // STOP / LPSTOP: waiting for an interrupt
logic        lpstopped;       // ... LPSTOP (PST $16)
logic [31:0] stop_pc;         // the instruction after STOP
logic        rst_issued;      // RESET instruction: RSTO requested
logic        wb_stv;          // WB: a store, and no exception
logic        xstk;            // an exception routine runs (entry to its last uop)
logic        x_first;         // the routine is done, its handler's first
                              // instruction has not completed yet
logic        wb_cof;          // the uop's control transfer was taken

wire wb_is_exc   = wb_v && !wb_ok;
wire wb_commit   = adv_wb && !wb_is_exc;
if (HAS_MMU) begin : virtual_memory
	cf5_mmu #(.ZEBRA(ZEBRA)) mmu (
		.clk(clk), .nreset(nreset), .mdis(mdis),
		.control_write(wb_commit && wb_u.op == ap68060_pkg::OP_SPW),
		.control_number(wb_u.imm_b[7:0]), .control_data(wb_res),
		.fetch_valid(fetch_valid && !fetch_acr), .fetch_va(fetch_va), .fetch_super(fetch_super), .fetch_pa(fetch_pa),
		.fetch_fault(fetch_fault), .fetch_miss(fetch_miss), .translate(translate),
		.data_va(ag_maddr), .data_super(dm_super), .data_byte(dm_msz == ap68060_pkg::SZ_B), .data_long(dm_msz == ap68060_pkg::SZ_L),
		.data_write(ag_wr), .data_read(dm_mem != ap68060_pkg::M_ST), .data_pa(mmu_pa),
		.internal_access(mmu_local), .data_fault(mmu_fault), .read_value(mmu_read),
		.accept(memory_access && !special_access && !data_acr), .adv_dc1(adv_dc1), .adv_dc2(adv_dc2),
		.adv_ex(adv_ex), .adv_wb(adv_wb), .kill(kill_now), .store_value(wb_st_data),
		.busy(mmu_busy), .local_dc2(mmu_dc2), .local_ex(mmu_ex), .local_wb(mmu_wb),
		.l2_enabled(l2_enabled), .l2_flush(l2_flush), .fault_pending(mmu_error), .fault_miss(mmu_miss), .fault_address(mmu_address)
	);
end else begin : physical_memory
	assign l2_enabled = 1;
	assign l2_flush = 0;
	assign fetch_pa = fetch_va;
	assign mmu_pa = ag_maddr;
	assign {fetch_fault, fetch_miss, mmu_miss, translate, mmu_local, mmu_fault, mmu_read, mmu_busy, mmu_dc2,
	        mmu_ex, mmu_wb, mmu_error, mmu_address} = '0;
end
wire primary_mac = ex_u.op == ap68060_pkg::OP_MAC;
wire wb_mac = wb_u.op == ap68060_pkg::OP_MAC || (parallel_ex(wb_u) && !wb_u.upd_v);
cf5_mac mac (
	.clk(clk), .nreset(nreset), .valid(ex_v && (primary_mac || sec_mac) && !ex_fault),
	.advance(adv_ex), .commit(wb_commit && wb_mac), .kill(kill_now),
	.primary_valid(primary_mac), .secondary_valid(sec_mac),
	.secondary_control({ex_u.target[4],sec_word[7],2'b0,ex_u.target[11:0]}),
	.secondary_rx(ex_upd), .secondary_ry(ex_upd2),
	.command(primary_mac ? ex_u.cond : 4'd0), .control(ex_u.imm_b[15:0]), .with_load(ex_u.mem == ap68060_pkg::M_LD), .rx(ex_av), .ry(ex_bv),
	.load_data(ex_ld), .hold(mac_hold), .result(mac_result), .address_mask(mac_mask), .flags(mac_flags)
);
wire odd_jsr = wb_commit && wb_st && wb_cof && wb_redir_pc[0];
wire wb_bound = wb_commit && wb_u.last && !odd_jsr;
wire [31:0] wb_next = wb_redir_pc;

assign finish_instruction = wb_commit && wb_u.last;
assign call_train = finish_instruction && wb_u.indirect && wb_u.br == BR_IMM &&
                    wb_u.ilen == 1 && !wb_u.target[0];
assign call_pc = wb_u.pc;
assign call_target = wb_u.target;
wire tr_now      = sr_r[15];
wire wb_is_stop  = (wb_u.op == OP_MISC) && (wb_u.cond == 4'd2 || wb_u.cond == 4'd8);
wire stop_traced = wb_is_stop && (tr_now || wb_sr_new[15]);
wire trace_due   = wb_bound && !xstk && (tr_now || stop_traced);
wire wb_refetch;
wire take_sbe    = sb_err && sb_empty &&
                   ((adv_wb && wb_is_exc && !wb_refetch) || wb_bound || (stopped && !wb_v));
wire take_irq    = irq_pend && !trace_due && !take_sbe && ((wb_bound && !xstk) || (stopped && !wb_v));
wire take_trace  = trace_due && !take_sbe;
assign sb_err_ack = take_sbe;
// a speculative fetch fault (code 1) is no exception: WB refetches the
// instruction once on demand, and only a second fault there is an access
// error (rt_armed/rt_pc)
wire wb_post_trap = (wb_exc >= 8'd32 && wb_exc < 8'd48) ||
                    (wb_fp_store_fault && wb_exc >= 49 && wb_exc <= 55);
assign wb_refetch = adv_wb && wb_v && (wb_exc == EXC_IFS || wb_exc == EXC_IFSA);
logic        rt_armed;
logic [31:0] rt_pc;
wire wb_fetch_error = wb_u.exc == EXC_IFB || wb_u.exc == EXC_IFS || wb_u.exc == EXC_IFA || wb_u.exc == EXC_IFSA;
wire dbl_fault = !halted && ((adv_wb && wb_is_exc && !wb_refetch &&
                 ((xstk && (wb_exc == 8'd2 || wb_exc == 8'd3)) ||
                  (x_first && wb_exc == 8'd2 && wb_fetch_error && wb_u.target == wb_u.pc))) ||
                 (take_sbe && xstk));
wire x_go        = ((adv_wb && wb_is_exc && !wb_refetch) || odd_jsr || take_trace || take_irq || take_sbe) &&
                   !dbl_fault && !halted;
assign lk_abandon = x_go || dbl_fault;

always_comb begin
	fwe[0] = adv_ag && ag_u.upd_v && !secondary_write(ag_u);  fwa[0] = ag_u.upd_reg;  fwd[0] = ag_updv;
	fwe[1] = adv_ag && ag_u.upd2_v; fwa[1] = ag_u.upd2_reg; fwd[1] = ag_u2v;
	fwe_ag[0] = ag_v && ag_u.upd_v && !secondary_write(ag_u);
	fwe_ag[1] = ag_v && ag_u.upd2_v;
	if (sec_forward) begin
		fwe[1] = 1; fwa[1] = ex_u.upd_reg; fwd[1] = sec_result;
	end
	fwe[2] = exw_v;                 fwa[2] = exw_reg;       fwd[2] = exw_val;
	// the back file: two write ports, the later winning on the same
	// register.  Port 0 the address update; port 1 the result, else the
	// second (deferred) update -- a uop with upd2 writes no register result
	// (its destination is memory), and its upd2 yields to its upd on the
	// same register.  So a result beats an update, and upd beats upd2.
	bwe[0] = wb_commit && wb_u.upd_v;  bwa[0] = wb_u.upd_reg;  bwd[0] = wb_upd_val;
	if (wb_commit && wb_dwe) begin
		bwe[1] = 1'b1; bwa[1] = wb_u.d_reg; bwd[1] = wb_res;
	end
	else begin
		bwe[1] = wb_commit && wb_u.upd2_v && !(wb_u.upd_v && wb_u.upd_reg == wb_u.upd2_reg);
		bwa[1] = wb_u.upd2_reg; bwd[1] = wb_upd2_val;
	end
	bwe[2] = 1'b0; bwa[2] = '0; bwd[2] = '0;
	case (xw_ph)
		2'd1: begin
			bwe = 3'b011;
			bwa[0] = R_T0 + 5'd8;  bwd[0] = xi_vaddr;
			bwa[1] = R_T0 + 5'd9;  bwd[1] = xi_pc;
		end
		2'd2: begin
			bwe = 3'b011;
			bwa[0] = R_T0 + 5'd11; bwd[0] = xi_stack;
			bwa[1] = R_T0 + 5'd12; bwd[1] = xi_header;
		end
		default: ;
	endcase
end


// WB holds: store not accepted yet; RESET until RSTO is done
wire wb_reset    = (wb_u.op == OP_MISC) && (wb_u.cond == 4'd1);
wire wb_mt       = (wb_u.op == OP_MISC) && (wb_u.cond >= 4'd3) && (wb_u.cond <= 4'd5);
logic mt_seen;                // the DMU finished this WB uop's maintenance
// the store buffer empties before exception processing and before a
// synchronizing instruction (MC68060UM 5.10, 8.4.6): WB waits with an
// exception, a serializing uop, or an instruction's last uop when a trace
// or an interrupt is due at its boundary
// (the last uop of an access error's, address error's or reset's routine
// waits for its frame's buffered writes: a bus error on one is a double
// bus fault, decided while the routine still runs)
wire sb_wait = !sb_empty && (wb_is_exc || wb_u.ser || (wb_u.last && (irq_pend || tr_now)) ||
                             (wb_u.last && xstk));
assign wb_hold = wb_v && (halted || (!wb_is_exc &&
                 ((wb_st && !mmu_wb && (!dm_st_rdy || dm_st_fault)) ||
                  (wb_reset && (!rst_issued || rsto_busy)) ||
                  (wb_mt && !mt_seen))) || sb_wait);

assign mt_v      = wb_v && wb_mt && !wb_is_exc && !mt_seen;
assign mt_op     = (wb_u.cond == 4'd3) ? (wb_u.imm_b[5] ? 3'd2 : 3'd1) :
                   (wb_u.cond == 4'd4) ? 3'd3 : 3'd4;
assign mt_scope  = (wb_u.cond == 4'd3) ? wb_u.imm_b[4:3] :
                   (wb_u.cond == 4'd4) ? (wb_u.imm_b[4] ? 2'd3 : 2'd2) : 2'd2;
assign mt_caches = wb_u.imm_b[7:6];
assign mt_addr   = wb_res;
assign mt_fc     = dfc_r;
assign mt_ng     = (wb_u.cond == 4'd4) && !wb_u.imm_b[3];
assign mt_wr     = (wb_u.cond == 4'd5) && !wb_u.imm_b[6];   // PLPAW $F588, PLPAR $F5C8

logic        rst_seq;         // reset exception pending (first cycles)

// same-cycle kill of every younger uop: WB takes an exception or redirects
assign kill_now = (adv_wb && (wb_is_exc || wb_redir)) || x_go || dbl_fault;

// exception entry values
logic  [7:0] x_vec;
logic  [3:0] x_fs, x_kind;
logic [31:0] x_pc;
logic [15:0] x_osr, x_nsr;
assign x_osr = wb_commit ? (wb_sr_we ? (wb_sr_new & SR_MASK) : {sr_r[15:5], wb_ccr}) :
                            {sr_r[15:5], ccr_b};
always_comb begin
	x_kind = EK_FRAME;
	x_fs = 0;
	x_pc = stopped && !wb_v ? stop_pc : wb_next;
	x_vec = 8'd9;
	x_nsr = (x_osr & 16'h371f) | 16'h2000;
	if (take_sbe) begin
		x_vec = 8'd2;
		x_fs = 4'd8;
		if (wb_is_exc) x_pc = wb_u.pc;
	end else if (adv_wb && wb_is_exc) begin
		x_vec = wb_exc;
		x_pc = wb_post_trap ? wb_npc : wb_u.pc;
		if (wb_exc == 8'd3) x_fs = 4'd4;
		if (wb_exc == 8'd2) begin
			if (wb_u.exc == EXC_IFA || wb_u.exc == EXC_IFSA)
				x_fs = wb_u.target == wb_u.pc ? 4'd5 : 4'd6;
			else if (wb_fetch_error) x_fs = 4'd4;
			else if (mmu_wb && mmu_error)
				x_fs = wb_u.mem == M_ST ? (mmu_miss ? 4'd10 : 4'd9) : (mmu_miss ? 4'd14 : 4'd13);
			else x_fs = wb_u.mem == M_ST ? 4'd8 : 4'd12;
		end
	end else if (odd_jsr) begin
		x_vec = 8'd3;
		x_fs = 4'd4;
		x_pc = wb_u.pc;
	end else if (take_irq) begin
		x_kind = EK_IRQ;
		x_vec = 8'd24 + {5'd0, irq_lvl};
		x_nsr[12] = 0;
		x_nsr[10:8] = irq_lvl;
	end
end

// the return stack after the instruction at WB
function automatic logic [6:0] ras_after(input ras_snap_t r);
	case (r.k)
		2'd1:    ras_after = {1'b0, r.tp[1:0] + 2'd1, (r.n == 4'd4) ? 4'd4 : r.n + 4'd1};
		2'd2:    ras_after = {1'b0, r.tp[1:0] - 2'd1, r.n - 4'd1};
		default: ras_after = {r.tp, r.n};
	endcase
endfunction

always_ff @(posedge clk) begin
	redir_v <= 1'b0;
	ras_rv  <= 1'b0;
	exc_go  <= 1'b0;
	flush   <= 1'b0;
	fe_flush <= 1'b0;
	ucond_v <= 1'b0;
	dbg_retire <= 1'b0;
	dbg_retire_pair <= 1'b0;

	if (!nreset) begin
		ag_v  <= 1'b0; dc1_v <= 1'b0; dc2_v <= 1'b0; ex_v <= 1'b0; wb_v <= 1'b0;
		sk_v  <= 1'b0;
		sk_vr <= 1'b0;
		eredir_pend <= 1'b0;
		wb_eredir   <= 1'b0;
		fv <= 32'd0;
		xw_ph <= 2'd0;
		ccr_f   <= 5'd0;
		ccr_b   <= 5'd0;
		sr_r    <= 16'h2700;
		vbr_r   <= 32'd0;
		cacr_r  <= 32'd0;
		zebra_df <= 1'b0;
		bc_clr  <= 1'b0;
		sfc_r   <= 3'd0;
		dfc_r   <= 3'd0;
		tc_r    <= 32'd0;
		itt0_r  <= 32'd0; itt1_r <= 32'd0; dtt0_r <= 32'd0; dtt1_r <= 32'd0;
		urp_r  <= 32'd0; srp_r  <= 32'd0;
		pcr_edebug <= 1'b0; pcr_dfp <= 1'b0; pcr_ess <= 1'b0;
		bus_l <= 1'b0; bus_sl <= 1'b0; bus_le <= 1'b0; bus_sle <= 1'b0; bus_lkdone <= 1'b0;
		xi_pc <= 0; xi_stack <= 0; xi_header <= 0; xi_vaddr <= 0;
		md_go   <= 1'b0;
		md_fin  <= 1'b0;
		md_z    <= 1'b0;
		ex_pb   <= 1'b0;
		md_rem  <= 32'd0;
		md_lol  <= 32'd0;
		md_ovfl <= 1'b0;
		ex_latch <= 32'd0;
		bf_off   <= 32'd0;
		bf_w     <= 6'd32;
		bf_wn    <= 6'd0;
		bf_top   <= 32'hFFFF_FFFF;
		bf_sx    <= 32'd0;
		bf_lonew <= 8'd0;
		ipl_q   <= 3'd0;
		nmi_edge <= 1'b0;
		irq_lvl_r <= 3'd0;
		rt_armed <= 1'b0;
		rt_pc    <= 32'd0;
		smc_pend <= 1'b0;
		stopped <= 1'b0;
		lpstopped <= 1'b0;
		stop_pc <= 32'd0;
		rst_issued <= 1'b0;
		mt_seen <= 1'b0;
		wb_cof  <= 1'b0;
		halted  <= 1'b0;
		rst_seq <= 1'b1;
		exc_kind <= EK_RESET;
		exc_ssp <= R_ISP;
		redir_pc <= 32'd0;
		ras_rtp <= '0;
		ras_rn <= '0;
	end
	else begin
		//------------------------------------------------------------------
		// reset exception: the routine loads ISP and PC from 0 and 4
		//------------------------------------------------------------------
		if (rst_seq) begin
			rst_seq  <= 1'b0;
			exc_go   <= 1'b1;
			exc_kind <= EK_RESET;
			exc_ssp  <= R_ISP;
		end

		ipl_q <= ipl;
		if (ipl == 3'd7 && ipl_q != 3'd7) nmi_edge <= 1'b1;

		//------------------------------------------------------------------
		// AG -> DC1
		//------------------------------------------------------------------
		if (adv_ag) begin
			dc1_u   <= ag_u;
			dc1_u.msz <= ag_msz;
			if (ag_u.indirect) begin
				dc1_u.target <= ag_ea;
				dc1_u.pred <= ag_redirect || (ag_u.pred && ag_u.target == ag_ea);
			end
			if (ag_redirect) begin
				fe_flush <= 1;
				redir_v <= 1;
				redir_pc <= ag_ea;
				ras_rv <= ag_u.ras.v;
				{ras_rtp, ras_rn} <= ras_after(ag_u.ras);
			end
			if (ag_snref) begin
				// refetched from here (see snp_pend): no access, no effect
				dc1_u.exc <= EXC_SNR;
				dc1_u.mem <= M_NONE;
			end
			else if (ag_casmis && ag_u.exc == 8'd0) begin
				dc1_u.exc <= 8'd61;
				dc1_u.mem <= M_NONE;
			end
			if (ag_cancel) begin
				// A cancelled tail access has no memory effect.
				dc1_u.mem   <= M_NONE;
				dc1_u.a_src <= OS_ZERO;
			end
			dc1_a   <= ag_u.push_ea && !ag_u.indirect ? ag_ea : ag_a;
			dc1_b   <= ag_b;
			dc1_ee  <= ag_ee && !ag_snref && !ag_cancel;
			dc1_er  <= ag_er;
			dc1_ea  <= ag_u.ag ? ag_maddr : 32'd0;
			dc1_upd <= load_extend(ag_u) ? ext_source(ag_u,rrd[2]) :
			           parallel_ex(ag_u) ? ag_base : ag_updv;
			dc1_upd2 <= parallel_ex(ag_u) ? ag_ix : ag_u2v;
		end
		if (!stall_dc1) dc1_v <= adv_ag;
		else begin
			if (load_extend(dc1_u)) dc1_upd <= ext_source(dc1_u,dc1_upd);
			dc1_a <= snoop_operand(dc1_u.a_src == OS_REG, dc1_u.a_reg, dc1_a, exw_fw);
			dc1_b <= snoop_operand(dc1_u.b_src == OS_REG, dc1_u.b_reg, dc1_b, exw_fw);
		end
		// snoop into the uop entering DC1
		if (adv_ag && exw_fw) begin
			if (ag_u.a_src == OS_REG && ag_u.a_reg == exw_reg) dc1_a <= exw_val;
			if (ag_u.b_src == OS_REG && ag_u.b_reg == exw_reg) dc1_b <= exw_val;
		end

		//------------------------------------------------------------------
		// DC1 -> DC2
		//------------------------------------------------------------------
		if (adv_dc1) begin
			dc2_u    <= dc1_u;
			dc2_ee   <= dc1_ee;
			dc2_er   <= dc1_er;
			dc2_a    <= snoop_operand(dc1_u.a_src == OS_REG, dc1_u.a_reg, dc1_a, exw_fw);
			dc2_b    <= snoop_operand(dc1_u.b_src == OS_REG, dc1_u.b_reg, dc1_b, exw_fw);
			dc2_ea   <= dc1_ea;
			dc2_upd  <= ext_source(dc1_u,dc1_upd);
			dc2_upd2 <= dc1_upd2;
		end
		else if (dc2_v) begin
			if (load_extend(dc2_u)) dc2_upd <= ext_source(dc2_u,dc2_upd);
			dc2_a <= snoop_operand(dc2_u.a_src == OS_REG, dc2_u.a_reg, dc2_a, exw_fw);
			dc2_b <= snoop_operand(dc2_u.b_src == OS_REG, dc2_u.b_reg, dc2_b, exw_fw);
		end
		if (!stall_dc2) dc2_v <= adv_dc1;

		//------------------------------------------------------------------
		// DC2 -> EX
		//------------------------------------------------------------------
		if (adv_dc2) begin
			ex_u     <= dc2_u;
			ex_npc   <= dc2_u.pc + {27'd0, dc2_u.ilen, 1'b0};
			ex_kc    <= {dc2_u.op == OP_DBCC, dc2_u.op == OP_MDRES, dc2_u.op == OP_DIV,
			             dc2_u.op == OP_FPU};
			ex_ee    <= dc2_ee;
			ex_er    <= dc2_er;
			ex_a     <= snoop_operand(dc2_u.a_src == OS_REG, dc2_u.a_reg, dc2_a, exw_v);
			ex_b     <= snoop_operand(dc2_u.b_src == OS_REG, dc2_u.b_reg, dc2_b, exw_v);
			ex_ea    <= dc2_ea;
			ex_ld    <= mmu_dc2 ? mmu_read : dm_ldata;
			ex_upd   <= ext_source(dc2_u,dc2_upd);
			ex_upd2  <= dc2_upd2;
			ex_fault <= mmu_dc2 ? mmu_error : (dc2_u.mem != M_NONE) && dm_fault;
			ex_fvec  <= mmu_dc2 ? 8'd2 : dm_fvec;
			md_go    <= 1'b0;
			md_fin   <= 1'b0;
			md_z     <= 1'b0;
		end
		if (!stall_ex) ex_v <= adv_dc2;
		if (ex_md_start) md_go <= 1'b1;
		if (ex_v && ex_div0) md_z <= 1'b1;
		if (ex_v && ex_pre && !ex_pb) begin
			ex_pb    <= 1'b1;
			bf_ins_q <= ex_av << bf_wn;
			bf_rot_q <= bf_rot;
			rox_nx_q <= rox_nx;
		end
		if (adv_ex || kill_now) ex_pb <= 1'b0;

		//------------------------------------------------------------------
		// EX -> WB
		//------------------------------------------------------------------
		if (adv_ex) begin
			wb_u        <= ex_u;
			wb_npc      <= ex_npc;
			wb_res      <= exw_val;
			wb_dwe      <= ex_d_eff;
			wb_upd_val  <= sec_alu ? sec_result : ex_upd;
			wb_upd2_val <= ex_upd2;
			wb_st       <= (ex_u.mem == M_ST || ex_u.mem == M_RMW) && !ex_stkill;
			// (the same, and no exception: the DMU's store valid from a
			// flip-flop -- wb_exc's compare sat on the stall chain)
			wb_stv      <= (ex_u.mem == M_ST || ex_u.mem == M_RMW) && !ex_stkill &&
			               ex_u.exc == 8'd0 && !ex_fault && ex_xvec == 8'd0 && !ex_odd;
			wb_ok       <= ex_u.exc == 8'd0 && !ex_fault && ex_xvec == 8'd0 && !ex_odd;
			wb_st_data  <= ex_st;
			// A conversion exception is post-instruction. A pending
			// arithmetic trap seen before conversion restarts at this PC.
			wb_fp_store_fault <= ex_is_fp && fp_dkill && |fp_xvec;
			// a store into the instruction stream just ahead (the fetch
			// queue and the instructions in flight) refetches after itself:
			// the 68040 does not promise this, the previous core's AmigaOS
			// boot depended on it (t_integer 192)
			// (a store from a uop before the last one -- MOVEM, a bit
			// field, CAS2 -- defers the refetch to the instruction's end:
			// redirecting there would drop the instruction's remaining uops)
			wb_redir    <= ex_mispred || ex_u.ser || ex_sr_we ||
			               (ex_u.last && (smc_pend || ex_smc));
			wb_eredir   <= ex_early;
			if (ex_early) begin
				fe_flush    <= 1'b1;
				redir_v     <= 1'b1;
				redir_pc    <= ex_next;
				ras_rv      <= ex_u.ras.v;
				{ras_rtp, ras_rn} <= ras_after(ex_u.ras);
				eredir_pend <= 1'b1;
			end
			if (ex_u.last) smc_pend <= 1'b0;
			else if (ex_smc) smc_pend <= 1'b1;
			// where execution continues, predicted correctly or not
			wb_redir_pc <= ex_br ? ex_next : ex_npc;
			wb_sr_we    <= ex_sr_we;
			wb_cof      <= ex_br && ex_taken;
			wb_sr_new   <= ex_sr_new;
			if (ex_u.exc == EXC_SNR) wb_exc <= EXC_IFS;
			else if (ex_u.exc == EXC_IFS || ex_u.exc == EXC_IFSA)
				wb_exc <= (rt_armed && rt_pc == ex_u.pc) ? 8'd2 : ex_u.exc;
			else if (ex_u.exc == EXC_IFA) wb_exc <= 8'd2;
			else if (ex_u.exc != 0) wb_exc <= ex_u.exc;
			else if (ex_fault) wb_exc <= ex_fvec;
			else if (ex_xvec == 0 && ex_odd) wb_exc <= 8'd3;
			else wb_exc <= ex_xvec;
			if (ex_u.exc == 8'd0 && !ex_fault) begin
				logic [4:0] nf;
				nf = (ex_u.op == OP_CAS) ? cas_flags : ex_flags;
				nf = (nf & ex_u.ccr_we) | (ccr_f & ~ex_u.ccr_we);
				if (sec_alu) begin
					nf[3:0] = sec_flags[3:0];
					if (sec_op == OP_ADD || sec_op == OP_SUB) nf[4] = sec_flags[4];
				end
				else if (ex_u.paired && !parallel_ex(ex_u) && !ex_u.move_first) nf[3:0] = {ex_upd[31], ex_upd == 32'd0, 2'b00};
				ccr_f  <= nf;
				wb_ccr <= nf;
			end
			else wb_ccr <= ccr_f;
			if (ex_u.op == OP_LATCH || (ex_u.op == OP_IACKV && !ex_u.cond[0])) ex_latch <= ex_av;
			if (ex_u.op == OP_BFSET && !ex_u.cond[0]) begin
				logic [5:0] w;
				logic [6:0] e;
				w = (ex_bv[4:0] == 5'd0) ? 6'd32 : {1'b0, ex_bv[4:0]};
				e = {4'd0, ex_av[2:0]} + {1'b0, w} + 7'd7;
				bf_off <= ex_av;
				bf_w   <= w;
				bf_wn  <= 6'd32 - w;
				bf_top <= ~(32'hFFFF_FFFF >> w);      // (a shift by 32 gives 0)
				bf_sx  <= 32'hFFFF_FFFF << w;
				bf_nb  <= e[5:3];
			end
			if (ex_u.op == OP_BF) bf_lonew <= bf_lo_out;
		end
		// (not when the next uop enters EX this cycle: the reset above is
		// for it, and the done belongs to the one leaving)
		if (md_done && md_go && !adv_dc2) md_fin <= 1'b1;
		if (md_done) begin
			md_rem  <= md_hi;
			md_lol  <= md_lo;
		end
		// overflow of the uop leaving EX (word forms check 16 bits)
		if (adv_ex && (ex_u.op == OP_DIV || ex_u.op == OP_MUL)) md_ovfl <= (ex_u.op == OP_DIV) && md_dkill;
		if (!stall_wb) wb_v <= adv_ex;

		//------------------------------------------------------------------
		// WB commit
		//------------------------------------------------------------------
		bc_clr <= 1'b0;
		if (wb_commit) begin
			dbg_retire <= wb_bound;
			dbg_retire_pair <= wb_u.last && (wb_u.paired || wb_u.folded_bcc);
			// architectural commit: the back file's write ports (bwe)
			if (wb_u.last) ccr_b <= wb_ccr;
			if (wb_u.op == OP_SPW) begin
				// MOVEC serializes decode. ACR0/1 use the data ports, ACR2/3 the instruction ports.
				case (wb_u.imm_b[7:0])
					8'h00: sfc_r  <= wb_res[2:0];
					8'h01: dfc_r  <= wb_res[2:0];
					8'h02: begin
						cacr_r <= wb_res & 32'hF880_E010;
						bc_clr <= wb_res[22] || wb_res[21];
					end
					8'h04: dtt0_r <= wb_res & 32'hFFFF_E46C;
					8'h05: dtt1_r <= wb_res & 32'hFFFF_E46C;
					8'h06: itt0_r <= wb_res & 32'hFFFF_E468;
					8'h07: itt1_r <= wb_res & 32'hFFFF_E468;
					8'h11: vbr_r <= wb_res & 32'hfff0_0000;
					// MOVEC 802: bit 3 follows the Zebra FPU on/off helpers.
					8'h12: if (ZEBRA) zebra_df <= wb_res[3];
					8'h16: urp_r  <= wb_res & 32'hFFFF_FE00;
					8'h17: srp_r  <= wb_res & 32'hFFFF_FE00;
					8'h18: begin
						pcr_edebug <= wb_res[7];
						pcr_dfp    <= wb_res[1];
						pcr_ess    <= wb_res[0];
					end
					default: ;
				endcase
			end
			if (wb_sr_we) begin
				sr_r  <= {wb_sr_new[15:5], 5'd0};
				ccr_b <= wb_sr_new[4:0];
			end
			if (wb_is_stop && !stop_traced) begin
				stopped   <= 1'b1;
				lpstopped <= (wb_u.cond == 4'd8);
				stop_pc   <= wb_npc;
			end
			// HALT: the halted state until reset (no debug port to restart)
			if (wb_u.op == OP_MISC && wb_u.cond == 4'd10) halted <= 1'b1;
			if (wb_redir) begin
				flush    <= 1'b1;
				if (!wb_eredir) begin
					fe_flush <= 1'b1;
					redir_v  <= 1'b1;
					redir_pc <= wb_redir_pc;
					ras_rv   <= wb_u.ras.v;
					{ras_rtp, ras_rn} <= ras_after(wb_u.ras);
				end
				// the front file restarts from the back one (fv cleared below)
				ccr_f <= wb_sr_we ? wb_sr_new[4:0] : wb_ccr;
			end
			if (wb_bound) rt_armed <= 1'b0;
		end
		if (wb_refetch) begin
			flush    <= 1'b1;
			fe_flush <= 1'b1;
			redir_v  <= 1'b1;
			redir_pc <= wb_u.pc;
			ras_rv   <= wb_u.ras.v;
			{ras_rtp, ras_rn} <= {wb_u.ras.tp, wb_u.ras.n};
			ccr_f    <= ccr_b;
			rt_armed <= 1'b1;
			rt_pc    <= wb_u.pc;
		end

		if (x_go) begin
			rt_armed <= 1'b0;
			smc_pend <= 1'b0;
			bus_sl  <= bus_l;
			bus_sle <= bus_le;
			bus_l    <= 1'b0;
			bus_le   <= 1'b0;
			flush    <= 1'b1;
			fe_flush <= 1'b1;
			redir_v  <= 1'b0;
			ras_rv   <= 1'b0;
			xw_ph    <= 2'd1;
			exc_kind <= x_kind;
			exc_ssp  <= R_ISP;
			xi_stack <= {supervisor_sp[31:2], 2'b00};
			xi_header <= {2'b01, supervisor_sp[1:0], x_fs[3:2], x_vec, x_fs[1:0], x_osr};
			xi_pc    <= x_pc;
			sr_r     <= {x_nsr[15:5], 5'd0};
			ccr_b    <= x_osr[4:0];
			ccr_f    <= x_osr[4:0];
			stopped  <= 1'b0;
			lpstopped <= 1'b0;
			if (take_irq && !(adv_wb && wb_is_exc)) begin
				irq_lvl_r <= irq_lvl;
				if (irq_lvl == 3'd7) nmi_edge <= 1'b0;
			end
			xi_vaddr <= vbr_r + {22'd0, x_vec, 2'b00};
		end

		if (xw_ph != 2'd0) begin
			xw_ph <= xw_ph + 2'd1;
			if (xw_ph == 2'd2) begin
				xw_ph  <= 2'd0;
				exc_go <= 1'b1;
			end
		end

		// front-valid bits: a front write makes the register's front copy
		// current; a redirect, a refetch or an exception drops them all
		for (int i = 0; i < 3; i++) if (fwe[i]) fv[fwa[i]] <= 1'b1;
		if ((wb_commit && wb_redir) || wb_refetch || x_go) fv <= 32'd0;

		// a store that took a bus error at WB becomes an access fault of
		// its instruction (WB holds one cycle, then takes it)
		if (wb_v && wb_st && dm_st_rdy && dm_st_fault && wb_exc == 8'd0) begin
			wb_stv      <= 1'b0;
			wb_ok       <= 1'b0;
			wb_exc      <= 8'd2;
		end
		// maintenance done: WB completes next cycle.  PLPA: the physical
		// address is its result, or its translation faulted (an access
		// error of the PLPA, format $4)
		if (wb_v && wb_mt && mt_done) begin
			mt_seen <= 1'b1;
			if (wb_u.cond == 4'd5) begin
				wb_res <= mt_pa;
				if (mt_fault && wb_exc == 8'd0) begin
					wb_stv      <= 1'b0;
					wb_ok       <= 1'b0;
					wb_exc      <= 8'd2;
				end
			end
		end
		// the locked sequence BUSCR opened ends with its LOCKE write
		if (dm_lkend) bus_lkdone <= 1'b1;
		if (adv_wb) mt_seen <= 1'b0;

		// RESET instruction: RSTO for 512 bus clocks, WB waits
		// (RSTO only once every bus cycle is done: the store buffer empty)
		if (wb_v && wb_reset && !rst_issued && !wb_is_exc && sb_empty) rst_issued <= 1'b1;
		if (dbl_fault) halted <= 1'b1;
		if (adv_wb) rst_issued <= 1'b0;

		//------------------------------------------------------------------
		// flush: kill every stage (the redirecting/excepting uop has left)
		//------------------------------------------------------------------
		if (flush) begin
			ag_v <= 1'b0; dc1_v <= 1'b0; dc2_v <= 1'b0; ex_v <= 1'b0; wb_v <= 1'b0;
			eredir_pend <= 1'b0;
		end
		else begin
			// D2 (or the skid) -> AG
			if (!stall_ag) ag_v <= ain_v && !sec_wait && !stopped && !halted;
			if (ag_take && ain_v) begin
				ag_u      <= ain_u;
				ag_u.disp <= ain_u.dmv ? ain_u.disp + {{24{ain_u.dma[7]}}, ain_u.dma} : ain_u.disp;
			end
			// the skid: emptied when AG takes it; filled by a popped uop AG
			// did not take
			if (sk_v) begin
				if (ag_take) begin sk_v <= 1'b0; sk_vr <= 1'b0; end
			end
			else if (SKID && in_v && in_rdy && !ag_take) begin
				sk_v  <= 1'b1;
				sk_vr <= 1'b1;
				sk_u  <= in_u;
			end
		end
		if (ag_redirect || fe_flush) ag_v <= 0;
		if (ag_redirect || fe_flush || flush || kill_now) begin sk_v <= 1'b0; sk_vr <= 1'b0; end
		if (kill_now) begin
			ag_v <= 1'b0; dc1_v <= 1'b0; dc2_v <= 1'b0; ex_v <= 1'b0; wb_v <= 1'b0;
		end
	end
end

assign dm_st_v    = wb_v && wb_stv && !mmu_wb;
// synthesis translate_off
always_ff @(posedge clk)
	if (nreset && wb_v && (wb_stv != (wb_st && wb_exc == 8'd0) || wb_ok != (wb_exc == 8'd0))) begin
		$display("FAIL: wb_stv %b, the store %b with exception %0d (pc %h)", wb_stv, wb_st, wb_exc, wb_u.pc);
		$finish;
	end
// synthesis translate_on
assign iack_lvl   = irq_lvl_r;
assign rsto_req   = wb_v && wb_reset && !rst_issued && !wb_is_exc && sb_empty;
assign dm_st_data = wb_st_data;
assign dbg_pc     = wb_u.pc;
assign ucond      = 1'b0;

// processor status PST4-PST0 (MC68060UM table 2-7), a processor clock at
// a time: PST4 supervisor, PST3 branch, PST2 taken, PST1-0 instructions
// completed.  An instruction's completion shows for the clock it leaves
// WB; halted ($1C), low-power stopped ($16) and stopped ($17) persist;
// exception processing ($18) runs from the entry to the routine's handler
// fetch, which is the branch to the vector ($1B).  PULSE: $04/$14.
always_ff @(posedge clk) begin
	if (!nreset) xstk <= 1'b1;               // reset processing
	else if (x_go) xstk <= 1'b1;
	else if (adv_wb && wb_u.last) xstk <= 1'b0;
end
// the handler's first instruction: from the routine's end to that
// instruction's completion (a refetch of it is no completion)
always_ff @(posedge clk) begin
	if (!nreset || x_go || halted) x_first <= 1'b0;
	else if (adv_wb && wb_u.last && xstk) x_first <= 1'b1;
	else if (wb_bound || (adv_wb && wb_is_exc && !wb_refetch)) x_first <= 1'b0;
end
// IPEND: a request beats the mask, and an accepted interrupt keeps it
// asserted until the terminal response of its acknowledge cycle (7.8.1),
// retries included.  (iack_hold is status only: whether to take another
// interrupt is decided by irq_pend alone.)
logic iack_hold;
always_ff @(posedge clk)
	if (!nreset || halted) iack_hold <= 1'b0;
	else if (x_go) iack_hold <= take_irq && !(adv_wb && wb_is_exc);
	else if (dm_iack_end) iack_hold <= 1'b0;
assign irq_pending = irq_pend || iack_hold;
// (and from the moment STOP, LPSTOP or RESET is at WB: no fetch cycle may
// follow the LPSTOP broadcast or run with RSTO asserted; the broadcast is
// issued from AG, so its access holds the fetch from there until LPSTOP
// reaches WB and the stop takes over)
// The interrupt that ends LPSTOP brings the bus back with its acknowledge
// cycle: the fetch stays held until that exception's sequence is done
logic lps_out, lps_wake;
always_ff @(posedge clk)
	if (!nreset || flush || stopped) lps_out <= 1'b0;
	else if (ag_v && ag_u.mfc == MFC_LPS) lps_out <= 1'b1;
always_ff @(posedge clk)
	if (!nreset) lps_wake <= 1'b0;
	else if (x_go) lps_wake <= stopped && lpstopped;
	else if (!xstk) lps_wake <= 1'b0;
assign fetch_stop  = stopped || halted || lps_out || lps_wake || (ag_v && ag_u.mfc == MFC_LPS) ||
                     (wb_v && (wb_is_stop || wb_reset));
always_comb begin
	logic s, br, tk;
	s  = sr_r[13];
	br = (wb_u.op == OP_BCC || wb_u.op == OP_DBCC) || wb_cof || (wb_u.br != BR_NONE);
	tk = wb_cof || (wb_redir && wb_u.br != BR_NONE);
	if (halted)                    pst5 = 5'h1C;
	else if (stopped && lpstopped) pst5 = 5'h16;
	else if (stopped)              pst5 = 5'h17;
	else if (adv_wb && wb_u.last && xstk)
		pst5 = 5'h1B;
	else if (xstk)                 pst5 = 5'h18;
	else if (adv_wb && wb_u.last && !wb_is_exc) begin
		if (wb_u.op == OP_RTE)                              pst5 = 5'h15;
		else if (wb_u.op == OP_MISC && wb_u.cond == 4'd11)  pst5 = {s, 4'h4};
		else                                                pst5 = {s, br, br && tk, 2'b01};
	end
	else                           pst5 = {s, 4'h0};
end

// AG's base and index registers: loaded with the incoming uop (with the
// front-file writes of that cycle bypassed in), then following EX's
// writes while AG holds (an interlocked base or index is written there)
always_ff @(posedge clk) begin
	// a captured EX writer stays captured while it is in EX
	if (adv_ex) begin cap_b <= 1'b0; cap_x <= 1'b0; end
	if (!flush && !stall_ag && ain_v && !stopped) begin
		logic [31:0] b, x;
		logic        cb, cx, eb, ex;
		logic  [3:0] wb, wx;
		b = rrd[0];
		x = rrd[1];
		cb = 1'b0;
		cx = 1'b0;
		eb = 1'b0;
		ex = 1'b0;
		// (AG's own updates: here AG advances, so fwe[0..1] is just whether
		// it holds one -- adv_ag, the end of the stall chain, stays off the
		// data select)
		for (int i = 0; i < 2; i++) begin
			if (fwe_ag[i] && fwa[i] == ain_u.base) b = fwd[i];
			if (fwe_ag[i] && fwa[i] == ain_u.idx)  x = fwd[i];
		end
		// the load entering EX, unless a younger writer is in AG or DC1
		// (it will be waited for in any case)
		if (dc2_capd && dc2_u.d_reg == ain_u.base) begin b = dc2_capv; cb = adv_dc2; end
		if (dc2_capd && dc2_u.d_reg == ain_u.idx)  begin x = dc2_capv; cx = adv_dc2; end
		// the youngest writer's early result (not the uop leaving AG:
		// its result is loaded next cycle)
		wb = yw(ain_u.base);
		wx = yw(ain_u.idx);
		if (!(ag_v && ag_u.d_v && ag_u.d_reg == ain_u.base) && wb[2]) begin
			b = ywv(wb[1:0]); eb = 1'b1; cb = 1'b0;
		end
		if (!(ag_v && ag_u.d_v && ag_u.d_reg == ain_u.idx) && wx[2]) begin
			ex = 1'b1; cx = 1'b0;
		end
		agb_q <= ain_u.base_v ? b : 32'd0;
		// EX writing it this cycle: the register file read is a cycle
		// early (unless a younger load or early result supplied it)
		stale_b <= exw_ag && ain_u.base_v && exw_reg == ain_u.base && !cb && !eb;
		stale_x <= exw_ag && ain_u.idx_v  && exw_reg == ain_u.idx  && !cx && !ex;
		// (the early results are scaled beside the writer search)
		agx_q <= !ex ? ixf(x, ain_u) :
		         (wx[1:0] == 2'd1) ? ixf(dc1_er, ain_u) :
		         (wx[1:0] == 2'd2) ? ixf(dc2_er, ain_u) : ixf(ex_er, ain_u);
		cap_b <= cb;
		cap_x <= cx;
		erb   <= eb;
		erx   <= ex;
	end
	else if (ag_v) begin
		if (yw_b[2]) begin
			if (ag_u.base_v) agb_q <= ywv(yw_b[1:0]);
			erb <= 1'b1;
			stale_b <= 1'b0;
		end
		else begin
			// (an older writer's value is overwritten in time by the
			// youngest's: AG keeps waiting for it)
			if (stale_b && !cap_b && ag_u.base_v) agb_q <= exq_val;
			stale_b <= exw_ag && ag_u.base_v && exw_reg == ag_u.base && !cap_b;
			if (dc2_capd && ag_u.base_v && dc2_u.d_reg == ag_u.base) begin
				agb_q <= dc2_capv;
				if (adv_dc2) cap_b <= 1'b1;
			end
		end
		if (yw_x[2]) begin
			stale_x <= 1'b0;
			agx_q <= (yw_x[1:0] == 2'd1) ? ixf(dc1_er, ag_u) :
			         (yw_x[1:0] == 2'd2) ? ixf(dc2_er, ag_u) : ixf(ex_er, ag_u);
			erx <= 1'b1;
		end
		else begin
			if (stale_x && !cap_x) agx_q <= ixf(exq_val, ag_u);
			stale_x <= exw_ag && ag_u.idx_v && exw_reg == ag_u.idx && !cap_x;
			if (dc2_capd && dc2_u.d_reg == ag_u.idx) begin
				agx_q <= ixf(dc2_capv, ag_u);
				if (adv_dc2) cap_x <= 1'b1;
			end
		end
	end
	exq_val <= exw_val;
	if (flush || !nreset) begin
		cap_b <= 1'b0; cap_x <= 1'b0; erb <= 1'b0; erx <= 1'b0;
		stale_b <= 1'b0; stale_x <= 1'b0;
	end
end

endmodule

// One independent multiplier, scale and rounding path per issue lane.
module cf5_mac_product (
    input logic [31:0] rx, ry,
    input logic [11:0] control,
    input logic unsigned_mode, fractional, rounding,
    output logic signed [48:0] scaled,
    output wire product_overflow, product_negative
);
    wire long_op = control[11];
    function automatic logic signed [32:0] operand(input logic [31:0] value,
            input logic upper, wide, is_unsigned);
        logic [15:0] halfword;
        halfword = upper ? value[31:16] : value[15:0];
        operand = wide ? {value[31] && !is_unsigned, value} :
                         {{17{halfword[15] && !is_unsigned}}, halfword};
    endfunction

    wire signed [32:0] left = operand(rx, control[7], long_op, unsigned_mode);
    wire signed [32:0] right = operand(ry, control[6], long_op, unsigned_mode);
    wire signed [63:0] product = left * right;
    assign product_overflow = !fractional && product[63:40] != {24{!unsigned_mode && product[39]}};
    wire increment = rounding && product[22] && (product[23] || |product[21:0]);
    wire signed [48:0] integer_product = {{9{!unsigned_mode && product[39]}}, product[39:0]};
    assign product_negative = product[63];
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
endmodule

module cf5_mac (
    input logic clk, nreset, valid, advance, commit, kill,
    input logic [3:0] command,
    input logic [15:0] control,
    input logic with_load, primary_valid, secondary_valid,
    input logic [15:0] secondary_control,
    input logic [31:0] secondary_rx, secondary_ry,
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
    wire subtract = control[8];
    wire [47:0] raw = bank[48*dest +: 48];
    wire [47:0] copy_raw = bank[48*source +: 48];
    wire [47:0] acc = fractional ? {raw[47:40], raw[31:0], raw[39:32]} : raw;
    wire [47:0] copy_value = fractional ? {copy_raw[47:40], copy_raw[31:0], copy_raw[39:32]} : copy_raw;

    function automatic logic extension_overflow(input logic [47:0] value, input logic frac, uns);
        if (frac) extension_overflow = value[47:40] != {8{value[39]}};
        else extension_overflow = value[47:32] != {16{!uns && value[31]}};
    endfunction

    wire signed [48:0] scaled, lane_scaled;
    wire product_overflow, product_negative, lane_overflow, lane_negative;
    cf5_mac_product primary (
        .rx(rx), .ry(ry), .control(control[11:0]), .unsigned_mode(unsigned_mode),
        .fractional(fractional), .rounding(rounding), .scaled(scaled),
        .product_overflow(product_overflow), .product_negative(product_negative));
    cf5_mac_product secondary (
        .rx(secondary_rx), .ry(secondary_ry), .control(secondary_control[11:0]),
        .unsigned_mode(unsigned_mode), .fractional(fractional), .rounding(rounding),
        .scaled(lane_scaled), .product_overflow(lane_overflow), .product_negative(lane_negative));
    // EMAC_B register pairs share a product, with independent saturation
    // and sticky overflow. Load forms use the low bits for other purposes.
    wire dual = primary_valid && command == MAC && !with_load && control[0];
    wire [1:0] second_dest = secondary_valid ? secondary_control[15:14] : control[3:2];
    wire [47:0] second_raw = bank[48*second_dest +: 48];
    wire [47:0] second_acc = fractional ?
        {second_raw[47:40], second_raw[31:0], second_raw[39:32]} : second_raw;

    function automatic logic [48:0] accumulate(input logic [47:0] prior,
            input logic old_pav, sub, sat, uns, frac, prod_overflow, prod_sign,
            input logic signed [48:0] term);
        logic signed [48:0] accumulator, total;
        logic overflow, negative_limit;
        logic [47:0] limit, sum;
        accumulator = {!uns && prior[47], prior};
        total = sub ? accumulator - term : accumulator + term;
        overflow = prod_overflow || (uns ? total[48] : total[48] != total[47]);
        negative_limit = prod_overflow ? (sub ^ (!uns && prod_sign)) : (uns ? sub : total[48]);
        limit = uns ? (negative_limit ? 48'd0 : 48'h0000ffffffff) :
                frac ? (negative_limit ? 48'hff8000000000 : 48'h007fffffff00) :
                       (negative_limit ? 48'hffff80000000 : 48'h00007fffffff);
        sum = sat && old_pav ? prior : sat && overflow ? limit : total[47:0];
        accumulate = {old_pav || overflow, sum};
    endfunction

    wire [48:0] primary_sum = accumulate(acc, pav[dest], subtract, saturate, unsigned_mode,
                                        fractional, product_overflow, product_negative, scaled);
    wire [48:0] second_sum = accumulate(second_acc, pav[second_dest],
        secondary_valid ? secondary_control[8] : control[1], saturate, unsigned_mode, fractional,
        secondary_valid ? lane_overflow : product_overflow,
        secondary_valid ? lane_negative : product_negative, secondary_valid ? lane_scaled : scaled);
    wire [47:0] value = command == COPY_ACC ? copy_value : primary_sum[47:0];
    wire new_pav = command == COPY_ACC ? pav[source] : primary_sum[48];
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
    logic [3:0] next_pav;
    // WB backpressure already stalls EX. A committing MAC forwards
    // its accumulator and flags through current on that same edge.
    assign hold = 1'b0;
    always @* begin
        updated = current;
        next_bank = bank;
        next_pav = pav;
        result = load_data;
        case (command)
            MAC, COPY_ACC: begin
                if (primary_valid) begin
                    next_bank[48*dest +: 48] = fractional ? {value[47:40], value[7:0], value[39:8]} : value;
                    next_pav[dest] = new_pav;
                    updated.status[3:0] = {value[47], value == 0, new_pav, ev};
                end
                if (dual || secondary_valid) begin
                    // The second operation supplies MACSR flags. Give it
                    // priority as well for coinciding destinations.
                    next_bank[48*second_dest +: 48] = fractional ?
                        {second_sum[47:40], second_sum[7:0], second_sum[39:8]} : second_sum[47:0];
                    next_pav[second_dest] = second_sum[48];
                    updated.status[3:0] = {second_sum[47], second_sum[47:0] == 0, second_sum[48],
                        extension_overflow(second_sum[47:0], fractional, unsigned_mode)};
                end
            end
            TO_ACC: begin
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
                result = readback;
                if (command == CLEAR_ACC) begin
                    next_bank[48*dest +: 48] = 0;
                    next_pav[dest] = 0;
                end
            end
            FROM_STATUS, TO_CCR: begin
                result = {20'd0, current.status};
            end
            FROM_MASK: result = {16'hffff, current.mask};
            TO_EXT: begin
                next_bank[96*dest[1]+32 +: 16] = rx[15:0];
                next_bank[96*dest[1]+80 +: 16] = rx[31:16];
            end
            FROM_EXT: begin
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
        end else begin
            if (commit) saved <= pending;
            if (advance && valid && !kill) pending <= updated;
        end
    end
endmodule

module cf5_mmu #(parameter bit ZEBRA = 1) (
	input logic clk, nreset, mdis,
	input logic control_write,
	input logic [7:0] control_number,
	input logic [31:0] control_data,
	input logic [31:0] fetch_va, data_va,
	input logic fetch_valid, fetch_super, data_super, data_write, data_read, data_long, data_byte,
	output logic translate, fetch_fault, fetch_miss, internal_access, data_fault, fault_miss,
	output logic [31:0] fetch_pa, data_pa, read_value,
	input logic accept, adv_dc1, adv_dc2, adv_ex, adv_wb, kill,
	input logic [31:0] store_value,
	output logic busy, local_dc2, local_ex, local_wb, fault_pending,
	output logic l2_enabled, l2_flush,
	output logic [31:0] fault_address
);
	logic [31:0] base, address, tag, descriptor;
	logic [7:0] asid;
	logic [1:0] mode;
	logic [5:0] allocation, status, pending_status, pending_index;
	logic [15:0] offset;
	logic [30:0] l2_control;
	logic l2_busy;
	// Default enabled. The model interprets control bit 0 as enable.
	// Any configuration write also clears all secondary valid bits.
	assign l2_enabled = l2_control[0];
	assign l2_flush = l2_busy;
	logic pending_write, local_dc1;
	logic [31:0] tags [0:63], entries [0:63];
	logic [30:0] recent [0:1];
	logic [4:0] fetch_index;
	assign translate = mode[0] && !mdis;
	assign internal_access = base[0] && data_va[31:16] == base[31:16];
	assign busy = local_dc1 || local_dc2 || local_ex || local_wb;
	assign fault_miss = !pending_status[1];

	function automatic logic [31:0] page_mask(input logic [1:0] size);
		case (size)
			0: page_mask = 32'hfff00000;
			1: page_mask = 32'hfffff000;
			2: page_mask = 32'hffffe000;
			3: page_mask = ZEBRA ? 32'hff000000 : 32'hfffffc00;
		endcase
	endfunction

	function automatic logic matches_page(input logic [31:0] key, mask, va,
	                                      input logic supervisor, separate, input logic [7:0] current_id);
		matches_page = key[0] && ((key ^ va) & mask) == 0 &&
		               ((supervisor && separate) ? key[9:2] == 0 : (key[1] || key[9:2] == current_id));
	endfunction

	function automatic logic [30:0] touch(input logic [30:0] tree, input logic [4:0] index);
		integer node;
		touch = tree;
		node = 0;
		for (int level = 4; level >= 0; level--) begin
			touch[node] = index[level];
			node = 2*node + 1 + index[level];
		end
	endfunction

	function automatic logic [4:0] oldest(input logic [30:0] tree, input logic [31:0] locked);
		logic [62:0] blocked;
		integer node;
		blocked[62:31] = locked;
		for (int parent = 30; parent >= 0; parent--)
			blocked[parent] = blocked[2*parent+1] && blocked[2*parent+2];
		node = 0;
		for (int level = 4; level >= 0; level--) begin
			oldest[level] = blocked[2*node+1] || (!blocked[2*node+2] && !tree[node]);
			node = 2*node + 1 + oldest[level];
		end
	endfunction

	logic [5:0] data_index, probe_index, data_status;
	logic [5:0] replace_index [0:1];
	logic probe_hit, probe_bank;
	// The low byte of MMUOR is at +7 on this big-endian core. A byte
	// store must not issue a search via bit 8 of the source register.
	wire [31:0] command_word = offset == 7 ? {24'd0, store_value[7:0]} : store_value;
	wire byte_op = ZEBRA && data_byte && data_va[15:0] == 16'h0007;
	wire l2_op = ZEBRA && data_va[15:0] == 16'h8000;
	wire long_op = data_long && data_va[1:0] == 0 && (data_va[15:5] == 0 || l2_op);
	assign probe_bank = !command_word[4];
	assign data_fault = internal_access ? (!data_super || !(long_op || byte_op)) :
	                    translate && data_status != 6'h02;
	always @* begin
		for (int bank = 0; bank < 2; bank++) begin
			logic [31:0] locked;
			for (int slot = 0; slot < 32; slot++) locked[slot] = entries[bank*32+slot][1];
			replace_index[bank] = {bank[0], oldest(recent[bank], locked)};
			for (int slot = 31; slot >= 0; slot--)
				if (!tags[bank*32+slot][0]) replace_index[bank] = {bank[0], slot[4:0]};
		end
	end
	always @* begin
		fetch_pa = fetch_va;
		fetch_index = 0;
		fetch_fault = translate;
		fetch_miss = translate;
		data_pa = data_va;
		data_index = replace_index[1];
		data_status = 0;
		probe_hit = 0;
		probe_index = replace_index[probe_bank];
		for (int slot = 0; slot < 64; slot++) begin
			if (translate && slot < 32 && matches_page(tags[slot], page_mask(entries[slot][9:8]), fetch_va, fetch_super, mode[1], asid)) begin
				fetch_index = slot[4:0];
				fetch_miss = 0;
				fetch_pa = (entries[slot] & page_mask(entries[slot][9:8])) | (fetch_va & ~page_mask(entries[slot][9:8]));
				fetch_fault = !entries[slot][2] || (entries[slot][5] && !fetch_super);
			end
			if (translate && slot >= 32 && matches_page(tags[slot], page_mask(entries[slot][9:8]), data_va, data_super, mode[1], asid)) begin
				data_pa = (entries[slot] & page_mask(entries[slot][9:8])) | (data_va & ~page_mask(entries[slot][9:8]));
				data_index = slot[5:0];
				data_status = {entries[slot][5] && !data_super, data_read && !entries[slot][4],
				               data_write && !entries[slot][3], 3'b010};
			end
			if (slot[5] == probe_bank && matches_page(tags[slot], page_mask(entries[slot][9:8]), address, address[0], mode[1], asid)) begin
				probe_index = slot[5:0];
				probe_hit = 1;
			end
		end
	end

	always @* begin
		case (offset)
			0: read_value = {30'd0, mode};
			4: read_value = {10'd0, allocation, 16'd0};
			7: read_value = 0; // self-clearing command bits
			8: read_value = {26'd0, status};
			16'h8000: read_value = {l2_busy, l2_control};
			16: read_value = address;
			20: read_value = tag;
			24: read_value = descriptor;
			default: read_value = 0;
		endcase
	end
	wire [5:0] selected = command_word[3] ? address[5:0] : command_word[0] ? replace_index[probe_bank] : allocation;
	always_ff @(posedge clk) begin
		if (!nreset || kill) begin
			local_dc1 <= 0; local_dc2 <= 0; local_ex <= 0; local_wb <= 0;
		end else begin
			if (adv_wb) local_wb <= 0;
			if (adv_ex) begin local_wb <= local_ex; local_ex <= 0; end
			if (adv_dc2) begin local_ex <= local_dc2; local_dc2 <= 0; end
			if (adv_dc1) begin local_dc2 <= local_dc1; local_dc1 <= 0; end
			if (accept && (internal_access || data_fault)) begin
				local_dc1 <= 1;
				offset <= data_va[15:0];
				pending_write <= data_write;
				fault_address <= data_va;
				fault_pending <= data_fault;
				pending_status <= internal_access ? 6'h22 : data_status;
				pending_index <= data_index;
			end
		end
		if (!nreset) begin
			l2_control <= 31'd1; l2_busy <= 0;
			base <= 0; asid <= 0; mode <= 0; status <= 0; allocation <= 0;
			address <= 0; tag <= 0; descriptor <= 0;
			recent[0] <= 0; recent[1] <= 0;
			for (int slot = 0; slot < 64; slot++) begin tags[slot] <= 0; entries[slot] <= 0; end
		end else begin
			l2_busy <= 0;
			if (translate && fetch_valid && !fetch_fault && !entries[fetch_index][1])
				recent[0] <= touch(recent[0], fetch_index);
			if (translate && accept && !internal_access && !data_fault && !entries[data_index][1])
				recent[1] <= touch(recent[1], data_index[4:0]);
			if (control_write && control_number == 8'h03) asid <= control_data[7:0];
			if (control_write && control_number == 8'h08) base <= control_data & 32'hffff0001;
			if (local_wb && adv_wb && fault_pending) begin
				address <= fault_address; status <= pending_status; allocation <= pending_index;
			end else if (local_wb && adv_wb && pending_write) begin
				case (offset)
					0: mode <= command_word[1:0];
					// MMUBAR-relative L2 maintenance and polling.
					16'h8000: begin l2_control <= store_value[30:0]; l2_busy <= 1; end
					4, 7: begin
						if (command_word[7]) begin recent[0] <= 0; recent[1] <= 0; end
						for (int slot = 0; slot < 64; slot++)
							if (command_word[7] || (!entries[slot][1] && (command_word[6] ||
							    (command_word[5] && tags[slot][9:2] == asid)))) tags[slot][0] <= 0;
						if (command_word[8]) begin allocation <= probe_index; status[1] <= probe_hit; end
						else if (command_word[0]) allocation <= replace_index[probe_bank];
						if (command_word[1]) begin
							if (command_word[2]) begin tag <= tags[selected]; descriptor <= entries[selected]; end
							else begin
								tags[selected] <= tag;
								entries[selected] <= descriptor & (selected[5] ? 32'hfffffffa : 32'hffffffa6);
								recent[selected[5]] <= touch(recent[selected[5]], selected[4:0]);
							end
						end
					end
					16: address <= store_value;
					20: tag <= store_value;
					24: descriptor <= store_value & 32'hfffffffe;
					default: ;
				endcase
			end
		end
	end
endmodule

// V5e variant of ap68060_muldiv. Both operand sizes use the two-step
// restoring divider. Width conversion and divide-by-zero stay in EX.
module cf5_muldiv
(
	input             clk,
	input             nreset,
	input             kill,

	input             start,
	input             is_div,
	input             sign_op,
	input      [31:0] op_a,        // multiplier / divisor
	input      [31:0] op_lo,       // multiplicand / dividend

	output            busy,
	output reg        done,        // one cycle pulse
	output reg [31:0] res_hi,      // product high / remainder
	output reg [31:0] res_lo,      // product low / quotient
	output reg        ovf
);

reg        running;
reg        neg_q, signed_div;
reg        neg_r;                 // negate remainder
reg  [6:0] count;
reg [31:0] den;
// One extra sign bit selects signed or unsigned DSP multiplication.
// Both forms fit exactly in the low 64 bits.
wire signed [32:0] mul_a = {sign_op && op_a[31],op_a};
wire signed [32:0] mul_b = {sign_op && op_lo[31],op_lo};
wire signed [65:0] product = mul_a * mul_b;
reg [64:0] acc;                   // divide: remainder [64:32], dividend/quotient [31:0]

// absolute values for signed operations
wire [31:0] abs_a  = (sign_op && op_a[31]) ? (32'd0 - op_a) : op_a;
wire [31:0] abs_m  = (sign_op && op_lo[31]) ? (32'd0 - op_lo) : op_lo;   // also |dividend|

function [64:0] div_step;
	input [64:0] a;
	input [31:0] d;
	reg   [64:0] sh;
	reg   [33:0] t;
	begin
		sh = {a[63:0], 1'b0};
		t  = {1'b0, sh[64:32]} - {2'b00, d};
		if (!t[33]) div_step = {t[32:0], sh[31:1], 1'b1};
		else        div_step = sh;
	end
endfunction

wire [64:0] step1 = div_step(acc, den);
wire [64:0] step2 = div_step(step1, den);

wire [31:0] q_raw = acc[31:0];
wire [31:0] r_raw = acc[63:32];

always @(posedge clk) begin
	if (!nreset) begin
		running <= 0;
		done    <= 0;
		signed_div <= 0;
		neg_q   <= 0;
		neg_r   <= 0;
		count   <= 0;
		den     <= 0;
		acc     <= 0;
		res_hi  <= 0;
		res_lo  <= 0;
		ovf     <= 0;
	end
	else if (kill) begin
		running <= 1'b0;
		done    <= 1'b0;
	end
	else begin
		done <= 0;

		if (start) begin
			signed_div <= sign_op;
			running <= 1;
			ovf     <= 0;
			if (is_div) begin
				den   <= abs_a;
				// Starting with zero remainder, each leading 00 pair
				// shifts in zero and produces two zero quotient bits.
				// Skip in byte groups to keep the setup mux small.
				if (abs_m[31:8] == 0) begin
					acc <= {33'd0, abs_m[7:0], 24'd0};
					count <= 4;
				end else if (abs_m[31:16] == 0) begin
					acc <= {33'd0, abs_m[15:0], 16'd0};
					count <= 8;
				end else if (abs_m[31:24] == 0) begin
					acc <= {33'd0, abs_m[23:0], 8'd0};
					count <= 12;
				end else begin
					acc <= {33'd0, abs_m};
					count <= 16;
				end
				neg_q <= sign_op && (op_lo[31] ^ op_a[31]);
				neg_r <= sign_op && op_lo[31];
			end
			else begin
				{res_hi,res_lo} <= product[63:0];
				done <= 1;
				running <= 0;
			end
		end
		else if (running) begin
			if (count != 0) begin
				count <= count - 7'd1;
				acc <= step2;
			end
			else begin
				running <= 0;
				done <= 1;
				res_lo <= neg_q ? (32'd0 - q_raw) : q_raw;
				res_hi <= neg_r ? (32'd0 - r_raw) : r_raw;
				ovf <= signed_div & !neg_q & q_raw[31];
			end
		end
	end
end

assign busy = running;

endmodule

`include "cf5_cache.svh"
