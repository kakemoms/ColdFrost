module cf_mmu (
	input logic clk, nreset, mdis,
	input logic control_write,
	input logic [7:0] control_number,
	input logic [31:0] control_data,
	input logic [31:0] fetch_va, data_va,
	input logic fetch_valid, fetch_super, data_super, data_write, data_read, data_long,
	output logic translate, fetch_fault, fetch_miss, internal_access, data_fault, fault_miss,
	output logic [31:0] fetch_pa, data_pa, read_value,
	input logic accept, adv_dc1, adv_dc2, adv_ex, adv_wb, kill,
	input logic [31:0] store_value,
	output logic busy, local_dc2, local_ex, local_wb, fault_pending,
	output logic [31:0] fault_address
);
	logic [31:0] base, address, tag, descriptor;
	logic [7:0] asid;
	logic [1:0] mode;
	logic [5:0] allocation, status, pending_status, pending_index;
	logic [4:0] offset;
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
			3: page_mask = 32'hfffffc00;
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
	assign probe_bank = !store_value[4];
	assign data_fault = internal_access ? (!data_super || !data_long || data_va[1:0] != 0 || data_va[15:5] != 0) :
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
			8: read_value = {26'd0, status};
			16: read_value = address;
			20: read_value = tag;
			24: read_value = descriptor;
			default: read_value = 0;
		endcase
	end
	wire [5:0] selected = store_value[3] ? address[5:0] : store_value[0] ? replace_index[probe_bank] : allocation;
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
				offset <= data_va[4:0];
				pending_write <= data_write;
				fault_address <= data_va;
				fault_pending <= data_fault;
				pending_status <= internal_access ? 6'h22 : data_status;
				pending_index <= data_index;
			end
		end
		if (!nreset) begin
			base <= 0; asid <= 0; mode <= 0; status <= 0; allocation <= 0;
			address <= 0; tag <= 0; descriptor <= 0;
			recent[0] <= 0; recent[1] <= 0;
			for (int slot = 0; slot < 64; slot++) begin tags[slot] <= 0; entries[slot] <= 0; end
		end else begin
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
					0: mode <= store_value[1:0];
					4: begin
						if (store_value[7]) begin recent[0] <= 0; recent[1] <= 0; end
						for (int slot = 0; slot < 64; slot++)
							if (store_value[7] || (!entries[slot][1] && (store_value[6] ||
							    (store_value[5] && tags[slot][9:2] == asid)))) tags[slot][0] <= 0;
						if (store_value[8]) begin allocation <= probe_index; status[1] <= probe_hit; end
						else if (store_value[0]) allocation <= replace_index[probe_bank];
						if (store_value[1]) begin
							if (store_value[2]) begin tag <= tags[selected]; descriptor <= entries[selected]; end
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
