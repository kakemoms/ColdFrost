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
		16'b1010???0??00????: cf_extensions_ok = extension[10:9] != 2'b10 && (extension & 16'hf02f) == 0;
		16'b1010???0????????: cf_extensions_ok = extension[10:9] != 2'b10;
		16'h4e7b: cf_extensions_ok = extension[11:0] == 12'h002 || extension[11:0] == 12'h801 || extension[11:0] == 12'h800 ||
		                             (extension[11:0] >= 12'h004 && extension[11:0] <= 12'h007) ||
                                     (HAS_MMU && (extension[11:0] == 12'h003 || extension[11:0] == 12'h008));
		16'b0100110000??????: cf_extensions_ok = (extension & 16'h87ff) == 0;
		16'b0100110001??????: cf_extensions_ok = (extension & 16'h87f8) == 0;
		default: ;
	endcase
endfunction
