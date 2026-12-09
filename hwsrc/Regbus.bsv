package Regbus;

import RegIf::*;
import Bus::*;
import ObiProto::*;

// PULP register_interface (RegBus): valid/ready request-response handshake.

interface RegbusSlavePins#(numeric type aw, numeric type dw);
  (* always_ready, always_enabled, prefix = "" *)
  method Action req((* port = "valid" *) Bool               valid,
                    (* port = "write" *) Bool               write,
                    (* port = "addr" *)  Bit#(aw)           addr,
                    (* port = "wdata" *) Bit#(dw)           wdata,
                    (* port = "wstrb" *) Bit#(TDiv#(dw, 8)) wstrb);
  (* always_ready, result = "ready" *) method Bool     ready;
  (* always_ready, result = "rdata" *) method Bit#(dw) rdata;
  (* always_ready, result = "error" *) method Bool     error;
endinterface

module mkRegbusBind#(RegIf#(aw, dw) rf)(RegbusSlavePins#(aw, dw));
  Wire#(Bit#(dw)) rdW  <- mkDWire(0);
  Wire#(Bool)     errW <- mkDWire(False);

  method Action req(Bool valid, Bool write, Bit#(aw) addr, Bit#(dw) wdata, Bit#(TDiv#(dw, 8)) wstrb);
    if (valid) begin
      let rsp <- rf.access(RegReq { addr: addr, write: write, wdata: wdata, wstrb: wstrb });
      let p = regbusRspPack(rsp.rdata, rsp.err);
      rdW  <= p.rdata;
      errW <= p.err;
    end
  endmethod
  method Bool     ready = True;
  method Bit#(dw) rdata = rdW;
  method Bool     error = errW;
endmodule

module mkRegbusBindT#(RegTarget#(aw, dw) t)(RegbusSlavePins#(aw, dw));
  method Action req(Bool valid, Bool write, Bit#(aw) addr, Bit#(dw) wdata, Bit#(TDiv#(dw, 8)) wstrb);
    t.req(valid, RegReq { addr: addr, write: write, wdata: wdata, wstrb: wstrb });
  endmethod
  method Bool     ready = t.rspValid;
  method Bit#(dw) rdata = t.rsp.rdata;
  method Bool     error = t.rsp.err;
endmodule

module mkRegbusAdopt#(RegbusSlavePins#(aw, dw) sl)(RegTarget#(aw, dw));
  Reg#(Bit#(1))          st    <- mkReg(0);
  Reg#(RegReq#(aw, dw))  held  <- mkReg(unpack(0));
  Reg#(Bool)             ansV  <- mkReg(False);
  Reg#(RegRsp#(dw))      ansX  <- mkReg(unpack(0));
  Wire#(Bool)            takeV <- mkDWire(False);
  Wire#(RegReq#(aw, dw)) takeR <- mkDWire(unpack(0));

  rule send;
    sl.req(st == 1, held.write, held.addr, held.wdata, held.write ? held.wstrb : 0);
  endrule

  rule take;
    Bit#(1) nst = st;
    Bool    nan = False;
    RegRsp#(dw) nax = ansX;
    RegReq#(aw, dw) nhd = held;
    if (st == 0) begin
      if (takeV) begin nhd = takeR; nst = 1; end
    end else if (sl.ready) begin
      nst = 0;
      nan = True;
      nax = regbusRspPack(sl.rdata, sl.error);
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

interface RegbusMasterPins#(numeric type aw, numeric type dw);
  (* always_ready, result = "valid" *) method Bool               valid;
  (* always_ready, result = "write" *) method Bool               write;
  (* always_ready, result = "addr" *)  method Bit#(aw)           addr;
  (* always_ready, result = "wdata" *) method Bit#(dw)           wdata;
  (* always_ready, result = "wstrb" *) method Bit#(TDiv#(dw, 8)) wstrb;
  (* always_ready, always_enabled, prefix = "" *)
  method Action rsp((* port = "ready" *) Bool     ready,
                    (* port = "rdata" *) Bit#(dw) rdata,
                    (* port = "error" *) Bool     error);
endinterface

interface RegbusWire#(numeric type aw, numeric type dw);
  interface RegbusSlavePins#(aw, dw)  slave;
  interface RegbusMasterPins#(aw, dw) master;
endinterface

module mkRegbusWire(RegbusWire#(aw, dw));
  Wire#(Tuple5#(Bool, Bool, Bit#(aw), Bit#(dw), Bit#(TDiv#(dw, 8)))) reqW <- mkDWire(tuple5(False, False, 0, 0, 0));
  Wire#(Tuple3#(Bool, Bit#(dw), Bool)) rspW <- mkDWire(tuple3(False, 0, False));

  interface RegbusSlavePins slave;
    method Action req(Bool v, Bool w, Bit#(aw) a, Bit#(dw) d, Bit#(TDiv#(dw, 8)) s);
      reqW <= tuple5(v, w, a, d, s);
    endmethod
    method Bool     ready = tpl_1(rspW);
    method Bit#(dw) rdata = tpl_2(rspW);
    method Bool     error = tpl_3(rspW);
  endinterface

  interface RegbusMasterPins master;
    method Bool               valid = tpl_1(reqW);
    method Bool               write = tpl_2(reqW);
    method Bit#(aw)           addr  = tpl_3(reqW);
    method Bit#(dw)           wdata = tpl_4(reqW);
    method Bit#(TDiv#(dw, 8)) wstrb = tpl_5(reqW);
    method Action rsp(Bool rdy, Bit#(dw) rd, Bool er);
      rspW <= tuple3(rdy, rd, er);
    endmethod
  endinterface
endmodule

interface RegbusManager#(numeric type aw, numeric type dw);
  interface RegbusSlavePins#(aw, dw) pins;
  interface RegManager#(aw, dw)      mgr;
endinterface

module mkRegbusManager(RegbusManager#(aw, dw));
  Reg#(Bool)            busy   <- mkReg(False);
  Reg#(Bool)            fin    <- mkReg(False);
  Reg#(RegReq#(aw, dw)) held   <- mkReg(unpack(0));
  Reg#(RegRsp#(dw))     rspR   <- mkReg(unpack(0));
  Wire#(Bool)           rspV   <- mkDWire(False);
  Wire#(RegRsp#(dw))    rspX   <- mkDWire(unpack(0));
  PulseWire             start  <- mkPulseWire;
  Wire#(RegReq#(aw, dw)) sreq  <- mkDWire(unpack(0));

  rule launch (start && !busy && !fin);
    held <= sreq;
    busy <= True;
  endrule

  rule collect (busy && rspV);
    rspR <= regbusRspPack(rspX.rdata, rspX.err);
    busy <= False;
    fin  <= True;
  endrule

  rule retire (fin && !start);
    fin <= False;
  endrule

  interface RegbusSlavePins pins;
    method Action req(Bool valid, Bool write, Bit#(aw) addr, Bit#(dw) wdata, Bit#(TDiv#(dw, 8)) wstrb);
      if (valid && !busy && !fin) begin
        start.send();
        sreq <= RegReq { addr: addr, write: write, wdata: wdata, wstrb: wstrb };
      end
    endmethod
    method Bool     ready = fin;
    method Bit#(dw) rdata = rspR.rdata;
    method Bool     error = rspR.err;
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

instance Bus#(RegbusSlavePins#(aw, dw), aw, dw);
  function Module#(RegbusSlavePins#(aw, dw)) bindT(RegTarget#(aw, dw) t) = mkRegbusBindT(t);
  function Module#(RegTarget#(aw, dw)) adopt(RegbusSlavePins#(aw, dw) p) = mkRegbusAdopt(p);
endinstance

interface RegbusTgtPins;
  (* always_ready, always_enabled *) method Action valid(Bit#(1) v);
  (* always_ready, always_enabled *) method Action write(Bit#(1) v);
  (* always_ready, always_enabled *) method Action addr(Bit#(32) v);
  (* always_ready, always_enabled *) method Action wdata(Bit#(32) v);
  (* always_ready, always_enabled *) method Action wstrb(Bit#(4) v);
  (* always_ready *) method Bit#(1)  ready;
  (* always_ready *) method Bit#(32) rdata;
  (* always_ready *) method Bit#(1)  error;
endinterface

module mkRegbusTgtAdopt#(RegbusTgtPins p)(RegTarget#(32, 32));
  Reg#(Bit#(1))          st    <- mkReg(0);
  Reg#(RegReq#(32, 32))  held  <- mkReg(unpack(0));
  Reg#(Bool)             ansV  <- mkReg(False);
  Reg#(RegRsp#(32))      ansX  <- mkReg(unpack(0));
  Wire#(Bool)            takeV <- mkDWire(False);
  Wire#(RegReq#(32, 32)) takeR <- mkDWire(unpack(0));

  rule send;
    p.valid(pack(st == 1));
    p.write(pack(held.write));
    p.addr(held.addr);
    p.wdata(held.write ? held.wdata : 0);
    p.wstrb(held.write ? held.wstrb : 0);
  endrule

  rule take;
    Bit#(1) nst = st;
    Bool    nan = False;
    RegRsp#(32)     nax = ansX;
    RegReq#(32, 32) nhd = held;
    if (st == 0) begin
      if (takeV) begin nhd = takeR; nst = 1; end
    end else if (p.ready == 1) begin
      nst = 0;
      nan = True;
      nax = regbusRspPack(p.rdata, p.error == 1);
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
