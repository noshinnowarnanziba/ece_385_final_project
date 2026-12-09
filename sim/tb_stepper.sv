`timescale 1ns / 1ps
module tb_stepper;
    logic clk = 0, go = 0, spin = 0, rev = 0; logic a, b, busy, fwd;
    always #5 clk = ~clk;
    stepper_pusher #(.T_START(20), .T_MIN(8), .T_DEC(2), .T_SLOW(100)) dut (.clk(clk), .go(go), .spin(spin),
        .spin_rev(rev), .slow(1'b0), .n_steps(12'd30), .a(a), .b(b), .busy(busy), .fwd(fwd));
    logic [1:0] last; int sf = 0, sb = 0, bad = 0; int t_last = 0, first_gap = 0, last_gap = 0, cyc = 0;
    function automatic int idx(logic [1:0] v); case (v) 2'b11: return 0; 2'b01: return 1; 2'b00: return 2; default: return 3; endcase endfunction
    always @(posedge clk) begin
        cyc++; last <= {a,b};
        if ({a,b} != last) begin
            if (idx({a,b}) == (idx(last)+1)%4) sf++; else if (idx({a,b}) == (idx(last)+3)%4) sb++; else bad++;
            if (sf == 2) first_gap = cyc - t_last;
            last_gap = cyc - t_last; t_last = cyc;
        end
    end
    initial begin
        repeat (5) @(posedge clk); last = {a,b};
        repeat (2) begin
            @(posedge clk) go <= 1; @(posedge clk) go <= 0;
            wait (busy); wait (!busy); repeat (30) @(posedge clk);
            $display("push: fwd=%0d back=%0d bad=%0d  first step gap=%0d clk, last gap=%0d clk", sf, sb, bad, first_gap, last_gap);
        end
        $display("expect after 2 pushes: fwd=60 back=0 bad=0, gap 20 -> 8");
        $finish;
    end
endmodule
