package ObiTb;

import ObiCfg::*;
import StmtFSM::*;
import ConfigReg::*;
import RegIf::*;
import Bus::*;
import ObiProto::*;
import Obi::*;

module mkObiPeriph(RegIf#(AW, DW));
  Reg#(Bit#(DW)) v <- mkReg(0);
  method ActionValue#(RegRsp#(DW)) access(RegReq#(AW, DW) r);
    Bool er = r.addr == 'h0C;
    if (r.write && !er && r.addr == 'h04)
      v <= applyStrb(v, r.wdata, r.wstrb);
    return RegRsp { rdata: er ? 0 : v, err: er };
  endmethod
endmodule

module mkObiSlow#(Integer waitCycles)(RegTarget#(AW, DW));
  Reg#(Bit#(8))         cnt[2]  <- mkCReg(2, 0);
  Reg#(Bool)            busy[2] <- mkCReg(2, False);
  Reg#(Bool)            ansV[2] <- mkCReg(2, False);
  Reg#(RegReq#(AW, DW)) q[2]    <- mkCReg(2, unpack(0));
  Reg#(RegRsp#(DW))     ans[2]  <- mkCReg(2, unpack(0));
  Reg#(Bit#(DW))        v       <- mkReg(0);

  rule tick;
    if (busy[0] && cnt[0] == 0) begin
      let r = q[0];
      Bool er = r.addr == 'h0C;
      busy[0] <= False;
      ansV[0] <= True;
      ans[0]  <= regbusRspPack(v, er);
      if (r.write && !er && r.addr == 'h04)
        v <= applyStrb(v, r.wdata, r.wstrb);
    end else begin
      if (busy[0]) cnt[0] <= cnt[0] - 1;
      ansV[0] <= False;
    end
  endrule

  method Action req(Bool valid, RegReq#(AW, DW) r);
    if (valid && !busy[1] && !ansV[1]) begin
      busy[1] <= True;
      cnt[1]  <= fromInteger(waitCycles);
      q[1]    <= r;
    end
  endmethod
  method Bool        ready    = !busy[1] && !ansV[1];
  method Bool        rspValid = ansV[1];
  method RegRsp#(DW) rsp      = ans[1];
endmodule

(* synthesize *)
module mkObiTb(Empty);
  RegIf#(AW, DW)        fastDev <- mkObiPeriph;
  RegTarget#(AW, DW)    slowDev <- mkObiSlow(2);
  ObiSlavePins#(AW, DW) sa      <- mkObiBind(fastDev);
  ObiSlavePins#(AW, DW) sbRaw   <- mkObiBindT(slowDev);
  RegTarget#(AW, DW)    sbAdopt <- mkObiAdopt(sbRaw);
  ObiSlavePins#(AW, DW) sb      <- mkObiBindT(sbAdopt);

  // Check BH parity/alignment helpers
  Bit#(8) b0 = 8'hA5;
  Bit#(1) p0 = obiOddParity(b0);

  Reg#(Bool) useB <- mkConfigReg(False);
  Reg#(Bool) done <- mkConfigReg(False);
  Reg#(Bit#(DW)) gotD <- mkConfigReg(0);
  Reg#(Bool)     gotE <- mkConfigReg(False);

  Reg#(Bool) go <- mkConfigReg(False);
  Reg#(Bool) reqW <- mkConfigReg(False);
  Reg#(Bit#(AW)) reqA <- mkConfigReg(0);
  Reg#(Bit#(DW)) reqD <- mkConfigReg(0);
  Reg#(Bit#(TDiv#(DW, 8))) reqBe <- mkConfigReg(0);
  Reg#(Bit#(2)) fsm <- mkConfigReg(0);

  rule drive;
    sa.req_in(fsm == 1 && !useB, reqW, reqBe, reqA, reqD);
    sb.req_in(fsm == 1 && useB, reqW, reqBe, reqA, reqD);
    let gn = useB ? sb.gnt    : sa.gnt;
    let rv = useB ? sb.rvalid : sa.rvalid;
    let rd = useB ? sb.rdata  : sa.rdata;
    let er = useB ? sb.err    : sa.err;
    if (fsm == 1 && gn) fsm <= 2;
    else if (fsm == 2 && rv) begin
      fsm  <= 0;
      done <= True;
      gotD <= rd;
      gotE <= er;
    end
  endrule

  function Stmt xfer(Bool b, Bool w, Bit#(AW) a, Bit#(DW) d, Bit#(TDiv#(DW, 8)) be);
    return seq
      action
        useB  <= b;
        reqW  <= w;
        reqA  <= a;
        reqD  <= d;
        reqBe <= be;
        done  <= False;
        fsm   <= 1;
      endaction
      await(done);
    endseq;
  endfunction

  Reg#(Bit#(16)) wdCyc <- mkConfigReg(0);

  rule watchdog;
    wdCyc <= wdCyc + 1;
    if (wdCyc > 500) begin
      $display("FAIL TIMEOUT");
      $finish(1);
    end
  endrule

  mkAutoFSM(seq
    if (!obiAddrCheck(b0, p0) || obiDataCheck(b0, ~p0) || obiWordAlign(8'h17, 8'h03) != 8'h14) action
      $display("FAIL OBI proto helpers");
      $finish(1);
    endaction
    // Fast bind write/read/err
    xfer(False, True, 'h04, 'h11223344, '1);
    if (gotE) action $display("FAIL fast wr err"); $finish(1); endaction
    xfer(False, True, 'h04, 'h00AA0000, 'h04);
    xfer(False, False, 'h04, 0, '1);
    if (gotD[31:0] != 32'h11AA3344 || gotE) action $display("FAIL fast rd=%h", gotD); $finish(1); endaction
    xfer(False, False, 'h0C, 0, '1);
    if (!gotE) action $display("FAIL fast expected err"); $finish(1); endaction
    // Slow round-trip bindT -> adopt -> bindT
    xfer(True, True, 'h04, 'hCAFEBABE, '1);
    xfer(True, False, 'h04, 0, '1);
    if (gotD[31:0] != 32'hCAFEBABE || gotE) action $display("FAIL slow rd=%h", gotD); $finish(1); endaction
    xfer(True, False, 'h0C, 0, '1);
    if (!gotE) action $display("FAIL slow expected err"); $finish(1); endaction
    $display("PASS ObiTb");
  endseq);
endmodule

endpackage
