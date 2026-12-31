//--------------------------------------------------------------------------//
// AP68060 - pipelined MC68040                                            //
//                                                                          //
// ap68060_backend.sv - AG, DC1, DC2, EX and WB stages                       //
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

module ap68060_backend
	import ap68060_pkg::*;
#(
	parameter bit         HAS_FPU = 1,
	parameter bit         HAS_MMU = 1,
	parameter bit         FPU_PIPE  = 1,
	parameter bit         EARLY_RES = 1,
	parameter bit         SKID      = 1,      // the skid register in front of AG
	parameter logic [7:0] PCR_REV   = 8'h06,      // PCR revision number (bits 15-8)
	parameter bit         CYCLE_ACCURATE = 1
)(
	input  logic        clk,
	input  logic        nreset,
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
// (without the skid the sequencer's pop waits for AG: the stall chain)
assign in_rdy  = (SKID ? !sk_v : !stall_ag) && !flush && !stopped && !eredir_pend;
wire         ag_take = !stall_ag && !stopped && !halted;   // AG loads ain_u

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
// AG waits that cycle and reloads it from exq_val
logic        stale_b, stale_x;
logic [31:0] exq_val;
logic ag_interlock;
always_comb ag_interlock = ag_v && (
	(ag_u.base_v && (yw_b[2] ? !erb : (pend_dc(ag_u.base) || (ex_wr_b && !cap_b) || stale_b))) ||
	(ag_u.idx_v  && (yw_x[2] ? !erx : (pend_dc(ag_u.idx)  || (ex_wr_x && !cap_x) || stale_x))) ||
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
                       dc2_u.exc == 8'd0 && dm_ldata_alv && dc2_v && !mmu_dc2;
// (from the DMU's aligned word, not its general byte gather: a short path;
// a misaligned load reaches AG a cycle later, through EX's write)
wire [31:0] dc2_capv = dc2_u.a_sxw ? {{16{dm_ldata_al[15]}}, dm_ldata_al[15:0]} : dm_ldata_al;

logic jump_indexed;
always_ff @(posedge clk) begin
	if (!nreset || adv_ag || kill_now || flush) jump_indexed <= 0;
	else if (ag_v && ag_u.indirect && ag_u.idx_v && !ag_interlock) jump_indexed <= 1;
end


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
wire  [31:0] ag_base = agb_q;
wire  [31:0] ag_ix   = agx_q;
function automatic logic [31:0] ixf(input logic [31:0] v, input uop_t u);
	ixf = u.idx_v ? ((u.idx_l ? v : {{16{v[15]}}, v[15:0]}) << u.scale) : 32'd0;
endfunction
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
assign ag_hold = ag_interlock || mask_wait ||
                 (CYCLE_ACCURATE && ag_u.indirect && ag_u.idx_v && !jump_indexed);
wire [31:0] ag_updv = ag_u.restore_base ? rrd[2] : (ag_u.pinc ? ag_pinc : ag_ea) & (mac_masked ? mac_mask : 32'hffffffff);
wire [31:0] ag_u2v  = rrd[2] + {{24{ag_u.upd2_amt[7]}}, ag_u.upd2_amt};
// bit field memory transfers sized by the field (see ucode.py _bf_mem_load)
wire        ag_bfh    = (ag_u.mem != M_NONE) && (ag_u.op == OP_MOV) && (ag_u.cond == 4'hE);
wire        ag_bft    = (ag_u.mem != M_NONE) && (ag_u.op == OP_MOV) && (ag_u.cond == 4'hD);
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

wire [31:0] ag_a = ag_u.a_upd ? ag_updv : opnd(ag_u.a_src, ag_u.a_reg, rrd[3], ag_u.imm, exw_v, exw_reg, exw_val);
wire [31:0] ag_b = ag_u.b_upd ? ag_updv : opnd(ag_u.b_src, ag_u.b_reg, rrd[4], ag_u.imm_b, exw_v, exw_reg, exw_val);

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
// Hold the same uop through its last execution edge. Do not charge
// cycles belonging to an older stalled write or carry time across a flush.
logic [4:0] ex_elapsed;
wire ex_delay = CYCLE_ACCURATE && ex_v && ex_elapsed < ex_u.extra_clocks;
always_ff @(posedge clk) begin
	if (!nreset || adv_ex || kill_now) ex_elapsed <= 0;
	else if (ex_delay && !stall_wb) ex_elapsed <= ex_elapsed + 1'b1;
end

assign ex_md_start = ex_v && !ex_delay && ex_is_md && !md_go && !ex_div0 && !md_busy && !ex_fault;

// word forms: DIVU.W/DIVS.W divide the 32-bit Dn by a 16-bit source;
// MULU.W/MULS.W multiply the low words
wire        md_sign = ex_u.cond[0];
wire [31:0] md_a    = (ex_u.sz == SZ_W) ?
                      (md_sign ? {{16{ex_av[15]}}, ex_av[15:0]} : {16'd0, ex_av[15:0]}) : ex_av;
wire [31:0] md_blo  = (ex_u.op == OP_MUL && ex_u.sz == SZ_W) ?
                      (md_sign ? {{16{ex_bv[15]}}, ex_bv[15:0]} : {16'd0, ex_bv[15:0]}) : ex_bv;

ap68060_muldiv md (
	.clk(clk), .nreset(nreset), .kill(kill_now),
	.start(ex_md_start), .is_div(ex_u.op == ap68060_pkg::OP_DIV), .sign_op(md_sign),
	.word_op(ex_u.sz == ap68060_pkg::SZ_W),
	.op_a(md_a), .op_lo(md_blo),
	.busy(md_busy), .done(md_done), .res_hi(md_hi), .res_lo(md_lo), .ovf(md_ovf)
);

// Issue only when prior WB cannot fault or redirect. The adapter
// also gates every architectural effect with kill_now.
wire         ex_is_fp = (ex_u.op == OP_FPU);
if (HAS_FPU) begin : floating_point
ap68060_fpif #(.FPU_PIPE(FPU_PIPE), .CYCLE_ACCURATE(CYCLE_ACCURATE)) fpif (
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
assign ex_hold = ex_delay || mac_hold || (ex_v && ex_is_md && !md_z && !ex_fault && !md_done && !md_fin) ||
                 (ex_v && ex_slow && !ex_direct && !ex_ph) ||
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

// slow (two-cycle) operations: computed in EX's first cycle, registered,
// used in the second, so their logic never reaches the result path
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
// Fast mode also forwards other slow-ALU results as soon as the
// required bitfield/rotate preparation (if any) has completed.
wire  ex_direct = (!CYCLE_ACCURATE && ex_slow && (!ex_pre || ex_pb)) ||
                  ex_u.op == OP_ASL || ex_u.op == OP_ASR ||
                  ex_u.op == OP_LSL || ex_u.op == OP_LSR || ex_u.op == OP_SPR ||
                  (ex_u.op == OP_MISC && ex_u.cond == 11);
wire  ex_shift = (ex_u.op == OP_ASL) || (ex_u.op == OP_ASR) || (ex_u.op == OP_LSL) ||
                 (ex_u.op == OP_LSR) || (ex_u.op == OP_ROL) || (ex_u.op == OP_ROR) ||
                 (ex_u.op == OP_ROXL) || (ex_u.op == OP_ROXR);
logic ex_ph;                    // second cycle of a slow op
exo_t xf, xs, xs_q;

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

// Single-cycle operations forward directly. Multi-cycle operations use xs_q.
always_comb begin
	exo_t x;
	x = ex_direct ? xs : ex_slow ? xs_q : xf;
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
wire ag_redirect = adv_ag && ag_u.indirect && !ag_snref && !ag_ea[0] &&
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
	cf_mmu mmu (
		.clk(clk), .nreset(nreset), .mdis(mdis),
		.control_write(wb_commit && wb_u.op == ap68060_pkg::OP_SPW),
		.control_number(wb_u.imm_b[7:0]), .control_data(wb_res),
		.fetch_valid(fetch_valid && !fetch_acr), .fetch_va(fetch_va), .fetch_super(fetch_super), .fetch_pa(fetch_pa),
		.fetch_fault(fetch_fault), .fetch_miss(fetch_miss), .translate(translate),
		.data_va(ag_maddr), .data_super(dm_super), .data_long(dm_msz == ap68060_pkg::SZ_L),
		.data_write(ag_wr), .data_read(dm_mem != ap68060_pkg::M_ST), .data_pa(mmu_pa),
		.internal_access(mmu_local), .data_fault(mmu_fault), .read_value(mmu_read),
		.accept(memory_access && !special_access && !data_acr), .adv_dc1(adv_dc1), .adv_dc2(adv_dc2),
		.adv_ex(adv_ex), .adv_wb(adv_wb), .kill(kill_now), .store_value(wb_st_data),
		.busy(mmu_busy), .local_dc2(mmu_dc2), .local_ex(mmu_ex), .local_wb(mmu_wb),
		.fault_pending(mmu_error), .fault_miss(mmu_miss), .fault_address(mmu_address)
	);
end else begin : physical_memory
	assign fetch_pa = fetch_va;
	assign mmu_pa = ag_maddr;
	assign {fetch_fault, fetch_miss, mmu_miss, translate, mmu_local, mmu_fault, mmu_read, mmu_busy, mmu_dc2,
	        mmu_ex, mmu_wb, mmu_error, mmu_address} = '0;
end
cf_mac #(.CYCLE_ACCURATE(CYCLE_ACCURATE)) mac (
	.clk(clk), .nreset(nreset), .valid(ex_v && ex_u.op == ap68060_pkg::OP_MAC && !ex_fault),
	.advance(adv_ex), .commit(wb_commit && wb_u.op == ap68060_pkg::OP_MAC), .kill(kill_now),
	.command(ex_u.cond), .control(ex_u.imm_b[15:5]), .rx(ex_av), .ry(ex_bv),
	.load_data(ex_ld), .hold(mac_hold), .result(mac_result), .address_mask(mac_mask), .flags(mac_flags)
);
wire odd_jsr = wb_commit && wb_st && wb_cof && wb_redir_pc[0];
wire wb_bound = wb_commit && wb_u.last && !odd_jsr;
wire [31:0] wb_next = wb_redir_pc;

assign finish_instruction = wb_commit && wb_u.last;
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
	fwe[0] = adv_ag && ag_u.upd_v;  fwa[0] = ag_u.upd_reg;  fwd[0] = ag_updv;
	fwe[1] = adv_ag && ag_u.upd2_v; fwa[1] = ag_u.upd2_reg; fwd[1] = ag_u2v;
	fwe_ag[0] = ag_v && ag_u.upd_v;
	fwe_ag[1] = ag_v && ag_u.upd2_v;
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
		2'd1:    ras_after = {r.tp + 3'd1, (r.n == 4'd8) ? 4'd8 : r.n + 4'd1};
		2'd2:    ras_after = {r.tp - 3'd1, r.n - 4'd1};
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
		ex_ph   <= 1'b0;
		ex_pb   <= 1'b0;
		xs_q    <= '0;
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
				dc1_u.pred <= ag_redirect;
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
			dc1_upd <= ag_updv;
			dc1_upd2 <= ag_u2v;
		end
		if (!stall_dc1) dc1_v <= adv_ag;
		else begin
			if (exw_fw && dc1_u.a_src == OS_REG && dc1_u.a_reg == exw_reg) dc1_a <= exw_val;
			if (exw_fw && dc1_u.b_src == OS_REG && dc1_u.b_reg == exw_reg) dc1_b <= exw_val;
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
			dc2_a    <= (exw_fw && dc1_u.a_src == OS_REG && dc1_u.a_reg == exw_reg) ? exw_val : dc1_a;
			dc2_b    <= (exw_fw && dc1_u.b_src == OS_REG && dc1_u.b_reg == exw_reg) ? exw_val : dc1_b;
			dc2_ea   <= dc1_ea;
			dc2_upd  <= dc1_upd;
			dc2_upd2 <= dc1_upd2;
		end
		else if (dc2_v && exw_fw) begin
			if (dc2_u.a_src == OS_REG && dc2_u.a_reg == exw_reg) dc2_a <= exw_val;
			if (dc2_u.b_src == OS_REG && dc2_u.b_reg == exw_reg) dc2_b <= exw_val;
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
			ex_a     <= (exw_v && dc2_u.a_src == OS_REG && dc2_u.a_reg == exw_reg) ? exw_val : dc2_a;
			ex_b     <= (exw_v && dc2_u.b_src == OS_REG && dc2_u.b_reg == exw_reg) ? exw_val : dc2_b;
			ex_ea    <= dc2_ea;
			ex_ld    <= mmu_dc2 ? mmu_read : dm_ldata;
			ex_upd   <= dc2_upd;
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
		else if (ex_v && ex_slow && !ex_ph) begin
			ex_ph <= 1'b1;
			xs_q  <= xs;
		end
		if (adv_ex || kill_now) begin ex_ph <= 1'b0; ex_pb <= 1'b0; end

		//------------------------------------------------------------------
		// EX -> WB
		//------------------------------------------------------------------
		if (adv_ex) begin
			wb_u        <= ex_u;
			wb_npc      <= ex_npc;
			wb_res      <= exw_val;
			wb_dwe      <= ex_d_eff;
			wb_upd_val  <= ex_upd;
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
				if (ex_u.paired && !ex_u.move_first) nf[3:0] = {ex_upd[31], ex_upd == 32'd0, 2'b00};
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
			if (!stall_ag) ag_v <= ain_v && !stopped && !halted;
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
			if (stale_b && ag_u.base_v) agb_q <= exq_val;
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
			if (stale_x) agx_q <= ixf(exq_val, ag_u);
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
