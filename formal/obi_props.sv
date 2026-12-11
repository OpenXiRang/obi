module obi_props (
  input logic        clk,
  input logic        rst_n,
  input logic        req,
  input logic        we,
  input logic [3:0]  be,
  input logic [7:0]  addr,
  input logic [31:0] wdata
);
  logic        obi_gnt, obi_rvalid, obi_err;
  logic [31:0] obi_rdata;
  logic [2:0]  cyc;
  logic [31:0] shadow_word, exp_dat;
  logic        exp_rv, exp_err;

  mkObiFormalTop dut (
    .CLK(clk),
    .RST_N(rst_n),
    .obiReq_req(req),
    .obiReq_we(we),
    .obiReq_be(be),
    .obiReq_addr(addr),
    .obiReq_wdata(wdata),
    .obiGnt(obi_gnt),
    .obiRvalid(obi_rvalid),
    .obiRdata(obi_rdata),
    .obiErr(obi_err)
  );

  function automatic logic [31:0] apply_strb(logic [31:0] o, logic [31:0] n, logic [3:0] s);
    apply_strb[7:0]   = s[0] ? n[7:0]   : o[7:0];
    apply_strb[15:8]  = s[1] ? n[15:8]  : o[15:8];
    apply_strb[23:16] = s[2] ? n[23:16] : o[23:16];
    apply_strb[31:24] = s[3] ? n[31:24] : o[31:24];
  endfunction

  initial cyc = 3'd0;
  always @(*) assume (rst_n == (cyc != 3'd0));

  always @(posedge clk) begin
    cyc <= (cyc == 3'd7) ? 3'd7 : (cyc + 3'd1);
    if (!rst_n) begin
      shadow_word <= 32'd0;
      exp_dat     <= 32'd0;
      exp_rv      <= 1'b0;
      exp_err     <= 1'b0;
    end else begin
      exp_rv <= req;
      if (req) begin
        if (addr != 8'h00) begin
          exp_err <= 1'b1;
          exp_dat <= 32'd0;
        end else begin
          exp_err <= 1'b0;
          exp_dat <= shadow_word;
          if (we) begin
            shadow_word <= apply_strb(shadow_word, wdata, be);
          end
        end
      end
    end
  end

  always @(posedge clk) if (rst_n) begin
    p_obi_gnt:    assert (obi_gnt == 1'b1);
    p_obi_rvalid: assert (obi_rvalid == exp_rv);
    if (obi_rvalid) begin
      p_err_match:      assert (obi_err == exp_err);
      p_err_zero_rdata: assert (!obi_err || obi_rdata == 32'd0);
      if (!obi_err) p_data_match: assert (obi_rdata == exp_dat);
    end
  end
endmodule
