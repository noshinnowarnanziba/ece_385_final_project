`timescale 1ns / 1ps
module tb_tracker_lock;
    logic clk = 0, reset = 1, frame_start = 0, pix_valid = 0, hit = 0, acq_any = 0;
    logic [8:0] pix_x = 0; logic [7:0] pix_y = 0;
    logic found, rt; logic [8:0] bx0, bx1, cx; logic [7:0] by0, by1, cy; logic [16:0] cnt;
    always #5 clk = ~clk;

    target_tracker dut (.clk(clk), .reset(reset), .frame_start(frame_start), .pix_valid(pix_valid),
        .pix_x(pix_x), .pix_y(pix_y), .hit(hit), .acq_any(acq_any), .found(found),
        .box_x0(bx0), .box_x1(bx1), .box_y0(by0), .box_y1(by1), .cx(cx), .cy(cy),
        .count(cnt), .result_toggle(rt));

    int bxp, byp; bit b_on;          // moving blob B
    int f;
    int errors = 0;

    function automatic bit in_sq(int x, int y, int x0, int y0, int s);
        return (x >= x0 && x < x0 + s && y >= y0 && y < y0 + s);
    endfunction

    task automatic do_frame();
        @(posedge clk) frame_start <= 1; @(posedge clk) frame_start <= 0;
        repeat (100) @(posedge clk);
        for (int y = 0; y < 240; y++)
            for (int x = 0; x < 320; x++) begin
                @(posedge clk);
                pix_x <= x; pix_y <= y; pix_valid <= 1;
                hit <= in_sq(x, y, 40, 40, 30) || (b_on && in_sq(x, y, bxp, byp, 30));
                @(posedge clk) pix_valid <= 0;
                @(posedge clk);
            end
    endtask

    // print result after each frame's dividers finish
    always @(rt) if (!reset) $display("frame %0d: found=%0d cx=%0d cy=%0d  (B %s at x=%0d)",
                                      f, found, cx, cy, b_on ? "on" : "off", bxp + 15);

    initial begin
        b_on = 0; bxp = 250; byp = 150;
        repeat (10) @(posedge clk); reset = 0;
        for (f = 0; f < 30; f++) begin
            if (f == 4) b_on = 1;                        // B appears
            if (f > 4 && f <= 14) bxp = bxp - 8;         // B moves left 8 px/frame
            if (f == 22) b_on = 0;                       // B disappears (frames 15-21 still)
            do_frame();
        end
        @(posedge clk) frame_start <= 1; @(posedge clk) frame_start <= 0;
        repeat (200) @(posedge clk);
        $finish;
    end
endmodule
