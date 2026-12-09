package Obi;

import RegIf::*;
import Bus::*;
import ObiProto::*;

// PULP Open Bus Interface (OBI v1.5): separate A (req/gnt) and R (rvalid/rdata/err) channels.
// Response asserts at least one cycle after A-phase grant and carries no combinational loop.

interface ObiSlavePins#(numeric type aw, numeric type dw);
  (* always_ready, always_enabled, prefix = "" *)
  method Action req_in((* port = "req_i" *)   Bool               req,
                       (* port = "we_i" *)    Bool               we,
                       (* port = "be_i" *)    Bit#(TDiv#(dw, 8)) be,
                       (* port = "addr_i" *)  Bit#(aw)           addr,
                       (* port = "wdata_i" *) Bit#(dw)           wdata);
  (* always_ready, result = "gnt_o" *)    method Bool     gnt;
  (* always_ready, result = "rvalid_o" *) method Bool     rvalid;
  (* always_ready, result = "rdata_o" *)  method Bit#(dw) rdata;
  (* always_ready, result = "err_o" *)    method Bool     err;
endinterface

module mkObiBind#(RegIf#(aw, dw) rf)(ObiSlavePins#(aw, dw));
  Wire#(Maybe#(RegReq#(aw, dw))) inW <- mkDWire(tagged Invalid);
  Reg#(Bool)                     rvR <- mkReg(False);
  Reg#(RegRsp#(dw))              rxR <- mkReg(unpack(0));

  rule step;
    if (inW matches tagged Valid .q) begin
      let rsp <- rf.access(q);
      rvR <= True;
      rxR <= regbusRspPack(rsp.rdata, rsp.err);
    end else begin
      rvR <= False;
    end
  endrule

  method Action req_in(Bool req, Bool we, Bit#(TDiv#(dw, 8)) be, Bit#(aw) addr, Bit#(dw) wdata);
    inW <= req ? tagged Valid RegReq { addr: addr, write: we, wdata: wdata, wstrb: be }
               : tagged Invalid;
  endmethod
  method Bool     gnt    = True;
  method Bool     rvalid = rvR;
  method Bit#(dw) rdata  = rxR.rdata;
  method Bool     err    = rxR.err;
endmodule

module mkObiBindT#(RegTarget#(aw, dw) t)(ObiSlavePins#(aw, dw));
  Wire#(Maybe#(RegReq#(aw, dw))) inW  <- mkDWire(tagged Invalid);
  Reg#(Maybe#(RegReq#(aw, dw)))  held <- mkReg(tagged Invalid);
  Reg#(Bool)                     rvR  <- mkReg(False);
  Reg#(RegRsp#(dw))              rxR  <- mkReg(unpack(0));

  Bool gntV = !isValid(held);

  rule send;
    t.req(isValid(held), fromMaybe(unpack(0), held));
  endrule

  rule step;
    Maybe#(RegReq#(aw, dw)) nh  = held;
    Bool                    nrv = False;
    RegRsp#(dw)             nrx = rxR;
    if (held matches tagged Valid ._) begin
      if (t.rspValid) begin
        nh  = tagged Invalid;
        nrv = True;
        nrx = regbusRspPack(t.rsp.rdata, t.rsp.err);
      end
    end else if (inW matches tagged Valid .q) begin
      nh = tagged Valid q;
    end
    held <= nh;
    rvR  <= nrv;
    rxR  <= nrx;
  endrule

  method Action req_in(Bool req, Bool we, Bit#(TDiv#(dw, 8)) be, Bit#(aw) addr, Bit#(dw) wdata);
    inW <= (req && gntV) ? tagged Valid RegReq { addr: addr, write: we, wdata: wdata, wstrb: be }
                         : tagged Invalid;
  endmethod
  method Bool     gnt    = gntV;
  method Bool     rvalid = rvR;
  method Bit#(dw) rdata  = rxR.rdata;
  method Bool     err    = rxR.err;
endmodule

module mkObiAdopt#(ObiSlavePins#(aw, dw) sl)(RegTarget#(aw, dw));
  Reg#(Bit#(2))          st    <- mkReg(0);  // 0=IDLE, 1=A_REQ, 2=WAIT_R
  Reg#(RegReq#(aw, dw))  held  <- mkReg(unpack(0));
  Reg#(Bool)             ansV  <- mkReg(False);
  Reg#(RegRsp#(dw))      ansX  <- mkReg(unpack(0));
  Wire#(Bool)            takeV <- mkDWire(False);
  Wire#(RegReq#(aw, dw)) takeR <- mkDWire(unpack(0));

  rule send;
    sl.req_in(st == 1, held.write, held.write ? held.wstrb : '1, held.addr,
              held.write ? held.wdata : 0);
  endrule

  rule take;
    Bit#(2)         nst = st;
    Bool            nan = False;
    RegRsp#(dw)     nax = ansX;
    RegReq#(aw, dw) nhd = held;
    if (st == 0) begin
      if (takeV) begin nhd = takeR; nst = 1; end
    end else if (st == 1) begin
      if (sl.gnt) nst = 2;
    end else if (sl.rvalid) begin
      nst = 0;
      nan = True;
      nax = regbusRspPack(sl.rdata, sl.err);
    end
    st <= nst; held <= nhd; ansV <= nan; ansX <= nax;
  endrule

  method Action req(Bool valid, RegReq#(aw, dw) r);
    if (valid && st == 0 && !ansV) begin
      takeV <= True; takeR <= r;
    end
  endmethod
  method Bool        ready    = st == 0 && !ansV;
  method Bool        rspValid = ansV;
  method RegRsp#(dw) rsp      = ansX;
endmodule

interface ObiMasterPins#(numeric type aw, numeric type dw);
  (* always_ready, result = "req_o" *)   method Bool               req;
  (* always_ready, result = "we_o" *)    method Bool               we;
  (* always_ready, result = "be_o" *)    method Bit#(TDiv#(dw, 8)) be;
  (* always_ready, result = "addr_o" *)  method Bit#(aw)           addr;
  (* always_ready, result = "wdata_o" *) method Bit#(dw)           wdata;
  (* always_ready, always_enabled, prefix = "" *)
  method Action rsp((* port = "gnt_i" *)    Bool     gnt,
                    (* port = "rvalid_i" *) Bool     rvalid,
                    (* port = "rdata_i" *)  Bit#(dw) rdata,
                    (* port = "err_i" *)    Bool     err);
endinterface

interface ObiWire#(numeric type aw, numeric type dw);
  interface ObiSlavePins#(aw, dw)  slave;
  interface ObiMasterPins#(aw, dw) master;
endinterface

module mkObiWire(ObiWire#(aw, dw));
  Wire#(Tuple5#(Bool, Bool, Bit#(TDiv#(dw, 8)), Bit#(aw), Bit#(dw))) aW <- mkDWire(tuple5(False, False, 0, 0, 0));
  Wire#(Tuple4#(Bool, Bool, Bit#(dw), Bool)) rW <- mkDWire(tuple4(False, False, 0, False));

  interface ObiSlavePins slave;
    method Action req_in(Bool rq, Bool we, Bit#(TDiv#(dw, 8)) be, Bit#(aw) adr, Bit#(dw) wd);
      aW <= tuple5(rq, we, be, adr, wd);
    endmethod
    method Bool     gnt    = tpl_1(rW);
    method Bool     rvalid = tpl_2(rW);
    method Bit#(dw) rdata  = tpl_3(rW);
    method Bool     err    = tpl_4(rW);
  endinterface

  interface ObiMasterPins master;
    method Bool               req   = tpl_1(aW);
    method Bool               we    = tpl_2(aW);
    method Bit#(TDiv#(dw, 8)) be    = tpl_3(aW);
    method Bit#(aw)           addr  = tpl_4(aW);
    method Bit#(dw)           wdata = tpl_5(aW);
    method Action rsp(Bool gn, Bool rv, Bit#(dw) rd, Bool er);
      rW <= tuple4(gn, rv, rd, er);
    endmethod
  endinterface
endmodule

interface ObiManager#(numeric type aw, numeric type dw);
  interface ObiSlavePins#(aw, dw) pins;
  interface RegManager#(aw, dw)   mgr;
endinterface

module mkObiManager(ObiManager#(aw, dw));
  Reg#(Bool)                     busy  <- mkReg(False);
  Reg#(Bool)                     fin   <- mkReg(False);
  Reg#(RegReq#(aw, dw))          held  <- mkReg(unpack(0));
  Reg#(RegRsp#(dw))              rspR  <- mkReg(unpack(0));
  Wire#(Bool)                    rspV  <- mkDWire(False);
  Wire#(RegRsp#(dw))             rspX  <- mkDWire(unpack(0));
  Wire#(Maybe#(RegReq#(aw, dw))) inW   <- mkDWire(tagged Invalid);

  rule step;
    Bool nbusy = busy;
    Bool nfin  = False;
    RegReq#(aw, dw) nh = held;
    RegRsp#(dw) nrx = rspR;
    if (busy) begin
      if (rspV) begin
        nbusy = False;
        nfin  = True;
        nrx   = regbusRspPack(rspX.rdata, rspX.err);
      end
    end else if (inW matches tagged Valid .q) begin
      nbusy = True;
      nh    = q;
    end
    busy <= nbusy;
    fin  <= nfin;
    held <= nh;
    rspR <= nrx;
  endrule

  interface ObiSlavePins pins;
    method Action req_in(Bool rq, Bool we, Bit#(TDiv#(dw, 8)) be, Bit#(aw) adr, Bit#(dw) wd);
      if (rq && !busy)
        inW <= tagged Valid RegReq { addr: adr, write: we, wdata: wd, wstrb: be };
    endmethod
    method Bool     gnt    = !busy;
    method Bool     rvalid = fin;
    method Bit#(dw) rdata  = rspR.rdata;
    method Bool     err    = rspR.err;
  endinterface

  interface RegManager mgr;
    method Bool            valid = busy;
    method RegReq#(aw, dw) req   = held;
    method Action ready(Bool r); noAction; endmethod
    method Action resp(Bool v, RegRsp#(dw) x);
      rspV <= v;
      rspX <= x;
    endmethod
  endinterface
endmodule

instance Bus#(ObiSlavePins#(aw, dw), aw, dw);
  function Module#(ObiSlavePins#(aw, dw)) bindT(RegTarget#(aw, dw) t) = mkObiBindT(t);
  function Module#(RegTarget#(aw, dw)) adopt(ObiSlavePins#(aw, dw) p) = mkObiAdopt(p);
endinstance

// Flat 32-bit BVI blackbox manager/target adapters.
interface ObiMgrPins;
  (* always_ready *) method Bit#(1)  req;
  (* always_ready *) method Bit#(1)  we;
  (* always_ready *) method Bit#(4)  be;
  (* always_ready *) method Bit#(32) addr;
  (* always_ready *) method Bit#(32) wdata;
  (* always_ready, always_enabled *) method Action gnt(Bit#(1) v);
  (* always_ready, always_enabled *) method Action rvalid(Bit#(1) v);
  (* always_ready, always_enabled *) method Action rdata(Bit#(32) v);
  (* always_ready, always_enabled *) method Action err(Bit#(1) v);
endinterface

module mkObiMgr#(ObiMgrPins p)(RegManager#(32, 32));
  Reg#(Bool)           busy <- mkReg(False);
  Reg#(Bool)           fin  <- mkReg(False);
  Reg#(RegReq#(32, 32)) held <- mkReg(unpack(0));
  Reg#(RegRsp#(32))    rspR <- mkReg(unpack(0));
  Wire#(Bool)          rspV <- mkDWire(False);
  Wire#(RegRsp#(32))   rspX <- mkDWire(unpack(0));

  rule step;
    Bool nbusy = busy;
    Bool nfin  = False;
    RegReq#(32, 32) nh = held;
    RegRsp#(32) nrx = rspR;
    if (busy) begin
      if (rspV) begin
        nbusy = False;
        nfin  = True;
        nrx   = regbusRspPack(rspX.rdata, rspX.err);
      end
    end else if (p.req == 1) begin
      nbusy = True;
      nh    = RegReq { addr: p.addr, write: p.we == 1, wdata: p.wdata, wstrb: p.be };
    end
    p.gnt(pack(!busy));
    p.rvalid(pack(fin));
    p.rdata(rspR.rdata);
    p.err(pack(rspR.err));
    busy <= nbusy;
    fin  <= nfin;
    held <= nh;
    rspR <= nrx;
  endrule

  method Bool            valid = busy;
  method RegReq#(32, 32) req   = held;
  method Action ready(Bool r); noAction; endmethod
  method Action resp(Bool v, RegRsp#(32) x);
    rspV <= v;
    rspX <= x;
  endmethod
endmodule

interface ObiTgtPins;
  (* always_ready, always_enabled *) method Action req(Bit#(1) v);
  (* always_ready, always_enabled *) method Action we(Bit#(1) v);
  (* always_ready, always_enabled *) method Action be(Bit#(4) v);
  (* always_ready, always_enabled *) method Action addr(Bit#(32) v);
  (* always_ready, always_enabled *) method Action wdata(Bit#(32) v);
  (* always_ready *) method Bit#(1)  gnt;
  (* always_ready *) method Bit#(1)  rvalid;
  (* always_ready *) method Bit#(32) rdata;
  (* always_ready *) method Bit#(1)  err;
endinterface

module mkObiTgtAdopt#(ObiTgtPins p)(RegTarget#(32, 32));
  Reg#(Bit#(2))          st    <- mkReg(0);
  Reg#(RegReq#(32, 32))  held  <- mkReg(unpack(0));
  Reg#(Bool)             ansV  <- mkReg(False);
  Reg#(RegRsp#(32))      ansX  <- mkReg(unpack(0));
  Wire#(Bool)            takeV <- mkDWire(False);
  Wire#(RegReq#(32, 32)) takeR <- mkDWire(unpack(0));

  rule send;
    p.req(pack(st == 1));
    p.we(pack(held.write));
    p.be(held.write ? held.wstrb : 4'hF);
    p.addr(held.addr);
    p.wdata(held.write ? held.wdata : 0);
  endrule

  rule take;
    Bit#(2)         nst = st;
    Bool            nan = False;
    RegRsp#(32)     nax = ansX;
    RegReq#(32, 32) nhd = held;
    if (st == 0) begin
      if (takeV) begin nhd = takeR; nst = 1; end
    end else if (st == 1) begin
      if (p.gnt == 1) nst = 2;
    end else if (p.rvalid == 1) begin
      nst = 0;
      nan = True;
      nax = regbusRspPack(p.rdata, p.err == 1);
    end
    st <= nst; held <= nhd; ansV <= nan; ansX <= nax;
  endrule

  method Action req(Bool valid, RegReq#(32, 32) r);
    if (valid && st == 0 && !ansV) begin
      takeV <= True; takeR <= r;
    end
  endmethod
  method Bool        ready    = st == 0 && !ansV;
  method Bool        rspValid = ansV;
  method RegRsp#(32) rsp      = ansX;
endmodule

endpackage
