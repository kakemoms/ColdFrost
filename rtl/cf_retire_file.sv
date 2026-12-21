module cf_retire_file (
	input logic clk, nreset, finish_instruction, discard,
	input logic [2:0] we,
	input logic [4:0] wa [3],
	input logic [4:0] ra [5],
	input logic [31:0] wd [3],
	output logic [31:0] rd [5],
	output logic [31:0] supervisor_sp
);
	import ap68060_pkg::*;
	logic [31:0] committed [0:31], pending [0:16];
	logic [16:0] dirty;
	initial for (int regnum = 0; regnum < 32; regnum++) committed[regnum] = 0;
	always_comb begin
		for (int port = 0; port < 5; port++) rd[port] = committed[ra[port]];
		supervisor_sp = committed[R_ISP];
		if (finish_instruction) begin
			if (dirty[R_ISP]) supervisor_sp = pending[R_ISP];
			for (int port = 0; port < 2; port++)
				if (we[port] && wa[port] == R_ISP) supervisor_sp = wd[port];
		end
	end
	always_ff @(posedge clk) begin
		if (!nreset) dirty <= 0;
		else begin
			if (finish_instruction || discard) dirty <= 0;
			if (finish_instruction)
				for (int regnum = 0; regnum <= 16; regnum++)
					if (dirty[regnum]) committed[regnum] <= pending[regnum];
			for (int port = 0; port < 2; port++) begin
				if (we[port]) begin
					if (wa[port] > R_ISP || finish_instruction) committed[wa[port]] <= wd[port];
					else if (!discard) begin
						dirty[wa[port]] <= 1;
						pending[wa[port]] <= wd[port];
					end
				end
			end
		end
	end
endmodule
