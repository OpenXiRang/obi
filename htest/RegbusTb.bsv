package RegbusTb;

import ObiCfg::*;
import StmtFSM::*;
import ConfigReg::*;
import RegIf::*;
import ObiProto::*;
import Obi::*;
import Regbus::*;

module mkRbPeriph(RegIf#(AW, DW));
  Reg#(Bit#(DW)) v <- mkReg(0);
  method ActionValue#(RegRsp#(DW)) access(RegReq#(AW, DW) r);
    Bool er = r.addr == 'h0C;
    if (r.write && !er && r.addr == 'h04)
      v <= applyStrb(v, r.wdata, r.wstrb);
    return regbusRspPack(v, er);
  endmethod
endmodule

(* synthesize *)
module mkRegbusTb(Empty);
  RegIf#(AW, DW)           dev  <- mkRbPeriph;
  RegIf#(AW, DW)           dev2 <- mkRbPeriph;
  RegbusSlavePins#(AW, DW) sl   <- mkRegbusBind(dev);
  RegbusManager#(AW, DW)   rm   <- mkRegbusManager;

  Reg#(Bool)     rbGo  <- mkConfigReg(False);
  Reg#(Bool)     rbW   <- mkConfigReg(False);
  Reg#(Bit#(AW)) rbA   <- mkConfigReg(0);
  Reg#(Bit#(DW)) rbD   <- mkConfigReg(0);
  Reg#(Bool)     rbFin <- mkConfigReg(False);
  Reg#(Bit#(DW)) rdD   <- mkConfigReg(0);
  Reg#(Bool)     rdE   <- mkConfigReg(False);

  Reg#(Bit#(DW)) mgrRd  <- mkConfigReg(0);
  Reg#(Bool)     mgrGo  <- mkConfigReg(False);
  Reg#(Bool)     mgrW   <- mkConfigReg(False);
  Reg#(Bit#(AW)) mgrA   <- mkConfigReg(0);
  Reg#(Bit#(DW)) mgrD   <- mkConfigReg(0);
  Reg#(Bool)     mgrFin <- mkConfigReg(False);

  rule driveDevReq;
    sl.req(rbGo, rbW, rbA, rbD, '1);
  endrule

  rule driveDevRsp (rbGo && sl.ready);
    rdD   <= sl.rdata;
    rdE   <= sl.error;
    rbGo  <= False;
    rbFin <= True;
  endrule

  rule pipeMgr;
    rm.mgr.ready(True);
    if (rm.mgr.valid) begin
      let x <- dev2.access(rm.mgr.req);
      rm.mgr.resp(True, x);
    end else begin
      rm.mgr.resp(False, unpack(0));
    end
  endrule

  // Instantiate flat 32-bit BVI adapters so bsc checks every signature
  ObiMgrPins omStub = interface ObiMgrPins;
    method Bit#(1)  req   = 0;
    method Bit#(1)  we    = 0;
    method Bit#(4)  be    = 0;
    method Bit#(32) addr  = 0;
    method Bit#(32) wdata = 0;
    method Action gnt(Bit#(1) v); noAction; endmethod
    method Action rvalid(Bit#(1) v); noAction; endmethod
    method Action rdata(Bit#(32) v); noAction; endmethod
    method Action err(Bit#(1) v); noAction; endmethod
  endinterface;
  RegManager#(32, 32) _omgr <- mkObiMgr(omStub);

  ObiTgtPins otStub = interface ObiTgtPins;
    method Action req(Bit#(1) v); noAction; endmethod
    method Action we(Bit#(1) v); noAction; endmethod
    method Action be(Bit#(4) v); noAction; endmethod
    method Action addr(Bit#(32) v); noAction; endmethod
    method Action wdata(Bit#(32) v); noAction; endmethod
    method Bit#(1) gnt = 0;
    method Bit#(1) rvalid = 0;
    method Bit#(32) rdata = 0;
    method Bit#(1) err = 0;
  endinterface;
  RegTarget#(32, 32) _otgt <- mkObiTgtAdopt(otStub);

  RegbusTgtPins rtStub = interface RegbusTgtPins;
    method Action valid(Bit#(1) v); noAction; endmethod
    method Action write(Bit#(1) v); noAction; endmethod
    method Action addr(Bit#(32) v); noAction; endmethod
    method Action wdata(Bit#(32) v); noAction; endmethod
    method Action wstrb(Bit#(4) v); noAction; endmethod
    method Bit#(1)  ready = 0;
    method Bit#(32) rdata = 0;
    method Bit#(1)  error = 0;
  endinterface;
  RegTarget#(32, 32) _rtgt <- mkRegbusTgtAdopt(rtStub);

  rule driveMgrReq;
    rm.pins.req(mgrGo, mgrW, mgrA, mgrD, '1);
  endrule

  rule driveMgrRsp (rm.pins.ready);
    mgrFin <= True;
    mgrRd  <= rm.pins.rdata;
  endrule

  Reg#(Bit#(16)) wdCyc <- mkConfigReg(0);

  rule watchdog;
    wdCyc <= wdCyc + 1;
    if (wdCyc > 500) begin
      $display("FAIL TIMEOUT");
      $finish(1);
    end
  endrule

  mkAutoFSM(seq
    action
      rbW <= True; rbA <= 'h04; rbD <= 'h12345678; rbFin <= False; rbGo <= True;
    endaction
    await(rbFin);
    if (rdE) action $display("FAIL rb wr err"); $finish(1); endaction
    action
      rbW <= False; rbA <= 'h04; rbD <= 0; rbFin <= False; rbGo <= True;
    endaction
    await(rbFin);
    if (rdD[31:0] != 32'h12345678 || rdE) action $display("FAIL rb rd=%h", rdD); $finish(1); endaction
    action
      mgrGo <= True; mgrW <= True; mgrA <= 'h04; mgrD <= 'hAABBCCDD; mgrFin <= False;
    endaction
    await(mgrFin);
    action
      mgrGo <= False;
    endaction
    action
      mgrGo <= True; mgrW <= False; mgrA <= 'h04; mgrD <= 0; mgrFin <= False;
    endaction
    await(mgrFin);
    action
      mgrGo <= False;
    endaction
    if (mgrRd[31:0] != 32'hAABBCCDD) action $display("FAIL rb mgr rd=%h", mgrRd); $finish(1); endaction
    $display("PASS RegbusTb");
  endseq);
endmodule

endpackage
