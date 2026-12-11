package ObiFormalTop;

import RegIf::*;
import Obi::*;

interface ObiFormalIfc;
  (* always_ready, always_enabled *)
  method Action obiReq(Bool req, Bool we, Bit#(4) be, Bit#(8) addr, Bit#(32) wdata);
  (* always_ready *) method Bool     obiGnt;
  (* always_ready *) method Bool     obiRvalid;
  (* always_ready *) method Bit#(32) obiRdata;
  (* always_ready *) method Bool     obiErr;
endinterface

(* synthesize *)
module mkObiFormalTop(ObiFormalIfc);
  Reg#(Bit#(32)) word <- mkReg(32'h0);

  RegIf#(8, 32) rf = interface RegIf;
      method ActionValue#(RegRsp#(32)) access(RegReq#(8, 32) r);
        if (r.addr != 0)
          return RegRsp { rdata: 32'hDEAD_BEEF, err: True };
        else begin
          if (r.write)
            word <= applyStrb(word, r.wdata, r.wstrb);
          return regOk(word);
        end
      endmethod
    endinterface;

  ObiSlavePins#(8, 32) sl <- mkObiBind(rf);

  method Action obiReq(Bool req, Bool we, Bit#(4) be, Bit#(8) addr, Bit#(32) wdata) =
    sl.req_in(req, we, be, addr, wdata);
  method Bool     obiGnt    = sl.gnt;
  method Bool     obiRvalid = sl.rvalid;
  method Bit#(32) obiRdata  = sl.rdata;
  method Bool     obiErr    = sl.err;
endmodule

endpackage
