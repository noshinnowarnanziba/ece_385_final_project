`timescale 1ns / 1ps
//------------------------------------------------------------------------------
// target_tracker.sv  -  ECE 385 Final Project (Vision Tracking Turret)
//
// Streaming detection: watches the 320x240 pixel stream from ov7670_capture
// (one pix_valid pulse per pixel, raster order) together with a per-pixel
// `hit` from color_classify. No frame buffer reads, no second pass.
//
// Noise filter: a hit only counts once it is part of a horizontal run of at
// least RUN hit pixels on the same line (single speckles are ignored).
//
// TWO TARGETS, NO MIXING
//   Besides the tracking window, two "slots" (A, B) each collect ONE blob:
//   a slot is started (seeded) by the first target pixel of the frame that is
//   not already claimed, and then only takes pixels within +/-R columns and
//   0..2R rows below that seed. So two red objects end up in two slots
//   instead of being averaged into a point between them.
//
//   SEARCHING (no target yet):
//     the bigger qualifying slot becomes the target, the other one is the
//     SECOND target (found2 / box2). Qualifying = MIN_PIXELS pixels
//     (acq_any = 1), or MIN_MOTION pixels that were not target-colored last
//     frame (acq_any = 0: only something that MOVES is picked up).
//   TRACKING (target acquired):
//     only pixels inside a window around where the target is PREDICTED to be
//     count for it. The window is sized to the target (half box + MARGIN,
//     clamped GMIN..GMAX), so a second red object next to it stays out and
//     can't drag the aim back and forth. Slots A/B then look for the second
//     target outside the window.
//     Target missing from the window for LOST_N frames in a row -> SEARCHING.
//   switch_tgt (pulse): at the next result, make the SECOND target the one
//     being tracked (used after shooting the first one).
//
// At the next frame_start (VSYNC) the chosen sums are latched, two serial
// dividers compute the centroid, and the accumulators are cleared. When the
// dividers finish, all results update together and `result_toggle` flips
// (used by the HDMI side and the turret to pick up a consistent result set).
//------------------------------------------------------------------------------
module target_tracker #(
    parameter int RUN        = 3,
    parameter int MIN_PIXELS = 25,      // pixels needed for a target
    parameter int MIN_MOTION = 40,      // searching, acq_any = 0: moving pixels needed
    parameter int R          = 64,      // slot size: +/-R columns, 2R rows from the seed
    parameter int MARGIN     = 24,      // tracking window = half box + MARGIN ...
    parameter int GMIN       = 20,      // ... but at least GMIN
    parameter int GMAX       = 60,      // ... and at most GMAX (half-size, pixels)
    parameter int LOST_N     = 8        // frames missing before giving up (~0.5 s)
) (
    input  logic        clk,
    input  logic        reset,
    input  logic        frame_start,
    input  logic        pix_valid,
    input  logic [8:0]  pix_x,        // 0..319
    input  logic [7:0]  pix_y,        // 0..239
    input  logic        hit,
    input  logic        acq_any,      // 1 = acquire any target-colored blob (no motion needed)
    input  logic        switch_tgt,   // pulse: track the second target next

    output logic        found,
    output logic [8:0]  box_x0, box_x1,   // left, right
    output logic [7:0]  box_y0, box_y1,   // top, bottom
    output logic [8:0]  cx,               // centroid
    output logic [7:0]  cy,
    output logic [16:0] count,            // accepted pixels last frame
    output logic        tracking,         // result came from the tracking window
    output logic        found2,           // second target
    output logic [8:0]  box2_x0, box2_x1,
    output logic [7:0]  box2_y0, box2_y1,
    output logic        result_toggle,

    // per-pixel stream of the tracked target (for the outline drawing)
    output logic        px_valid,
    output logic        px_acc,           // pixel belongs to the tracked target
    output logic [8:0]  px_x,
    output logic [7:0]  px_y
);
    // ---------------- run-length noise filter ----------------
    logic [2:0] run, run_next;          // RUN must be <= 7

    always_comb begin
        if (!hit)                run_next = 3'd0;
        else if (pix_x == 9'd0)  run_next = 3'd1;
        else if (run >= RUN)     run_next = 3'(RUN);
        else                     run_next = run + 3'd1;
    end

    logic acc_ok;
    assign acc_ok = pix_valid && (run_next >= RUN);

    // ---------------- last-frame memory (1 bit per pixel) ----------------
    // read-first: q = value from LAST frame, then overwritten with this frame
    (* ram_style = "block" *) logic prev_mem [0:76799];
    logic [16:0] addr;
    logic        prev_q;
    assign addr = {pix_y, 8'b0} + {2'b0, pix_y, 6'b0} + {8'b0, pix_x};   // y*320 + x

    always_ff @(posedge clk) begin
        if (pix_valid) begin
            prev_q <= prev_mem[addr];
            prev_mem[addr] <= acc_ok;
        end
    end

    // ---------------- stage 1: one clock later, memory output is ready ----------------
    logic       v1, a1;
    logic [8:0] x1;
    logic [7:0] y1;
    always_ff @(posedge clk) begin
        v1 <= pix_valid && !reset;
        a1 <= acc_ok;
        x1 <= pix_x;
        y1 <= pix_y;
    end

    // tracking window around the predicted position
    logic       gate_en;
    logic [8:0] gate_cx, dx, gate_hx;
    logic [7:0] gate_cy, dy, gate_hy;
    logic       in_gate;
    assign dx      = (x1 > gate_cx) ? x1 - gate_cx : gate_cx - x1;
    assign dy      = (y1 > gate_cy) ? y1 - gate_cy : gate_cy - y1;
    assign in_gate = (dx <= gate_hx) && (dy <= gate_hy);

    logic [1:0] warm;                     // frames recorded since reset (memory valid at 2)
    logic       mov;                      // pixel was not target-colored last frame
    assign mov = !prev_q && (warm == 2'd2);

    // ---------------- pixel -> window / slot A / slot B ----------------
    logic       sA, sB;                   // slot seeded this frame
    logic [8:0] sxA, sxB;                 // seed position
    logic [7:0] syA, syB;
    logic       pg, pa, pb, candA, candB, regA, regB;
    logic [8:0] dxA, dxB;

    assign dxA  = (x1 > sxA) ? x1 - sxA : sxA - x1;
    assign dxB  = (x1 > sxB) ? x1 - sxB : sxB - x1;
    assign regA = sA && (dxA <= R) && (y1 >= syA) && (y1 - syA <= 2 * R);
    assign regB = sB && (dxB <= R) && (y1 >= syB) && (y1 - syB <= 2 * R);

    assign pg    = v1 && a1 && gate_en && in_gate;
    assign candA = v1 && a1 && !pg;                       // not the tracked target
    assign pa    = candA && (sA ? regA : 1'b1);           // in A (or seeds A)
    assign candB = candA && sA && !regA;                  // not in A either
    assign pb    = candB && (sB ? regB : 1'b1);           // in B (or seeds B)

    assign px_valid = v1;
    assign px_acc   = pg;
    assign px_x     = x1;
    assign px_y     = y1;

    // ---------------- accumulators: g = window, A, B ----------------
    logic [16:0] g_count, a_count, b_count, a_mov, b_mov;
    logic [24:0] g_sx, g_sy, a_sx, a_sy, b_sx, b_sy;
    logic [8:0]  g_x0, g_x1, a_x0, a_x1, b_x0, b_x1;
    logic [7:0]  g_y0, g_y1, a_y0, a_y1, b_y0, b_y1;

    // ---------------- latched values waiting for the dividers ----------------
    logic [1:0]  sel;                     // 0 = window, 1 = A, 2 = B
    logic        l_hit;                   // this frame has a target
    logic        l_track;                 // result came from the window (tracking)
    logic        l_lost;                  // give up tracking after this frame
    logic [16:0] l_count;
    logic [8:0]  l_x0, l_x1;
    logic [7:0]  l_y0, l_y1;
    logic        l2_hit;                  // second target
    logic [8:0]  l2_x0, l2_x1;
    logic [7:0]  l2_y0, l2_y1;
    logic        div_start, div_done_x, div_done_y;
    logic [24:0] qx, qy;
    logic [24:0] div_sx, div_sy;
    logic [16:0] div_cnt;
    logic [3:0]  miss;
    logic        switch_pend;

    always_comb begin
        case (sel)
            2'd0:    begin div_sx = g_sx; div_sy = g_sy; div_cnt = g_count; end
            2'd1:    begin div_sx = a_sx; div_sy = a_sy; div_cnt = a_count; end
            default: begin div_sx = b_sx; div_sy = b_sy; div_cnt = b_count; end
        endcase
    end

    serial_div #(.NW(25), .DW(17)) div_x (
        .clk(clk), .reset(reset), .start(div_start),
        .num(div_sx), .den(div_cnt), .quo(qx), .done(div_done_x)
    );
    serial_div #(.NW(25), .DW(17)) div_y (
        .clk(clk), .reset(reset), .start(div_start),
        .num(div_sy), .den(div_cnt), .quo(qy), .done(div_done_y)
    );

    // slot qualification at the end of a frame
    logic okA, okB, qA, qB, useA;
    assign okA  = (a_count >= MIN_PIXELS);
    assign okB  = (b_count >= MIN_PIXELS);
    assign qA   = acq_any ? okA : (a_mov >= MIN_MOTION);
    assign qB   = acq_any ? okB : (b_mov >= MIN_MOTION);
    assign useA = qA && (!qB || (a_count >= b_count));    // searching: target = A?

    // ---------------- motion prediction for next frame's window ----------------
    logic        prev_ok;
    logic [8:0]  prev_cx;
    logic [7:0]  prev_cy;
    logic signed [11:0] px_s, py_s;
    logic [8:0]  pred_x;
    logic [7:0]  pred_y;
    assign px_s = prev_ok ? ($signed({3'b0, qx[8:0]}) + $signed({3'b0, qx[8:0]}) - $signed({3'b0, prev_cx}))
                          :  $signed({3'b0, qx[8:0]});
    assign py_s = prev_ok ? ($signed({4'b0, qy[7:0]}) + $signed({4'b0, qy[7:0]}) - $signed({4'b0, prev_cy}))
                          :  $signed({4'b0, qy[7:0]});
    assign pred_x = (px_s < 0) ? 9'd0 : (px_s > 12'sd319) ? 9'd319 : px_s[8:0];
    assign pred_y = (py_s < 0) ? 8'd0 : (py_s > 12'sd239) ? 8'd239 : py_s[7:0];

    // window size from a box: half size + MARGIN, clamped to GMIN..GMAX
    function automatic logic [8:0] win(input logic [8:0] lo, input logic [8:0] hi);
        logic [9:0] h;
        h = {1'b0, (hi - lo) >> 1} + MARGIN;
        if (h < GMIN)      return 9'(GMIN);
        else if (h > GMAX) return 9'(GMAX);
        else               return h[8:0];
    endfunction

    always_ff @(posedge clk) begin
        div_start <= 1'b0;
        if (switch_tgt) switch_pend <= 1'b1;
        if (reset) begin
            g_count <= '0;  g_sx <= '0;  g_sy <= '0;
            g_x0 <= '1;     g_x1 <= '0;  g_y0 <= '1;  g_y1 <= '0;
            a_count <= '0;  a_sx <= '0;  a_sy <= '0;  a_mov <= '0;
            a_x0 <= '1;     a_x1 <= '0;  a_y0 <= '1;  a_y1 <= '0;
            b_count <= '0;  b_sx <= '0;  b_sy <= '0;  b_mov <= '0;
            b_x0 <= '1;     b_x1 <= '0;  b_y0 <= '1;  b_y1 <= '0;
            sA <= 1'b0;     sB <= 1'b0;
            sxA <= '0; syA <= '0; sxB <= '0; syB <= '0;
            run      <= '0;
            sel      <= 2'd1;
            l_hit    <= 1'b0;
            l_track  <= 1'b0;
            l_lost   <= 1'b0;
            l2_hit   <= 1'b0;
            miss     <= '0;
            warm     <= '0;
            found    <= 1'b0;
            found2   <= 1'b0;
            tracking <= 1'b0;
            count    <= '0;
            result_toggle <= 1'b0;
            gate_en  <= 1'b0;
            gate_cx  <= '0;
            gate_cy  <= '0;
            gate_hx  <= 9'(GMAX);
            gate_hy  <= 8'(GMAX);
            prev_ok  <= 1'b0;
            prev_cx  <= '0;
            prev_cy  <= '0;
            switch_pend <= 1'b0;
        end else begin
            if (frame_start) begin
                // pick this frame's result; next cycle div_start=1: dividers
                // grab the sums on the same edge that clears the accumulators
                div_start <= 1'b1;
                if (warm != 2'd2) warm <= warm + 1'b1;
                l_lost    <= 1'b0;
                if (gate_en) begin                          // TRACKING
                    sel     <= 2'd0;
                    l_track <= 1'b1;
                    l_hit   <= (g_count >= MIN_PIXELS);
                    l_lost  <= (g_count < MIN_PIXELS) && (miss >= LOST_N - 1);
                    l_count <= g_count;
                    l_x0 <= g_x0;  l_x1 <= g_x1;
                    l_y0 <= g_y0;  l_y1 <= g_y1;
                    // second target = the bigger slot
                    if (okA && (!okB || a_count >= b_count)) begin
                        l2_hit <= 1'b1;
                        l2_x0 <= a_x0;  l2_x1 <= a_x1;  l2_y0 <= a_y0;  l2_y1 <= a_y1;
                    end else begin
                        l2_hit <= okB;
                        l2_x0 <= b_x0;  l2_x1 <= b_x1;  l2_y0 <= b_y0;  l2_y1 <= b_y1;
                    end
                end else if (useA) begin                    // SEARCHING: A wins
                    sel     <= 2'd1;
                    l_track <= 1'b0;
                    l_hit   <= 1'b1;
                    l_count <= a_count;
                    l_x0 <= a_x0;  l_x1 <= a_x1;
                    l_y0 <= a_y0;  l_y1 <= a_y1;
                    l2_hit <= okB;
                    l2_x0 <= b_x0;  l2_x1 <= b_x1;  l2_y0 <= b_y0;  l2_y1 <= b_y1;
                end else begin                              // SEARCHING: B (or nothing)
                    sel     <= 2'd2;
                    l_track <= 1'b0;
                    l_hit   <= qB;
                    l_count <= b_count;
                    l_x0 <= b_x0;  l_x1 <= b_x1;
                    l_y0 <= b_y0;  l_y1 <= b_y1;
                    l2_hit <= qB && okA;
                    l2_x0 <= a_x0;  l2_x1 <= a_x1;  l2_y0 <= a_y0;  l2_y1 <= a_y1;
                end
            end

            // clear one cycle after frame_start, once the dividers have the sums
            if (div_start) begin
                g_count <= '0;  g_sx <= '0;  g_sy <= '0;
                g_x0 <= '1;     g_x1 <= '0;  g_y0 <= '1;  g_y1 <= '0;
                a_count <= '0;  a_sx <= '0;  a_sy <= '0;  a_mov <= '0;
                a_x0 <= '1;     a_x1 <= '0;  a_y0 <= '1;  a_y1 <= '0;
                b_count <= '0;  b_sx <= '0;  b_sy <= '0;  b_mov <= '0;
                b_x0 <= '1;     b_x1 <= '0;  b_y0 <= '1;  b_y1 <= '0;
                sA <= 1'b0;     sB <= 1'b0;
                run <= '0;
            end else begin
                if (pix_valid) run <= run_next;
                if (pg) begin
                    g_count <= g_count + 1'b1;
                    g_sx    <= g_sx + x1;
                    g_sy    <= g_sy + y1;
                    // the run started RUN-1 pixels ago; count those for the box
                    if (x1 - (RUN - 1) < g_x0) g_x0 <= x1 - (RUN - 1);
                    if (x1 > g_x1)             g_x1 <= x1;
                    if (y1 < g_y0)             g_y0 <= y1;
                    if (y1 > g_y1)             g_y1 <= y1;
                end
                if (pa) begin
                    if (!sA) begin sA <= 1'b1; sxA <= x1; syA <= y1; end
                    a_count <= a_count + 1'b1;
                    if (mov) a_mov <= a_mov + 1'b1;
                    a_sx    <= a_sx + x1;
                    a_sy    <= a_sy + y1;
                    if (x1 - (RUN - 1) < a_x0) a_x0 <= x1 - (RUN - 1);
                    if (x1 > a_x1)             a_x1 <= x1;
                    if (y1 < a_y0)             a_y0 <= y1;
                    if (y1 > a_y1)             a_y1 <= y1;
                end
                if (pb) begin
                    if (!sB) begin sB <= 1'b1; sxB <= x1; syB <= y1; end
                    b_count <= b_count + 1'b1;
                    if (mov) b_mov <= b_mov + 1'b1;
                    b_sx    <= b_sx + x1;
                    b_sy    <= b_sy + y1;
                    if (x1 - (RUN - 1) < b_x0) b_x0 <= x1 - (RUN - 1);
                    if (x1 > b_x1)             b_x1 <= x1;
                    if (y1 < b_y0)             b_y0 <= y1;
                    if (y1 > b_y1)             b_y1 <= y1;
                end
            end

            // publish a complete, consistent result set
            if (div_done_x) begin
                count    <= l_count;
                found    <= l_hit;
                tracking <= l_track && l_hit;
                found2   <= l2_hit;
                box2_x0 <= l2_x0;  box2_x1 <= l2_x1;
                box2_y0 <= l2_y0;  box2_y1 <= l2_y1;
                result_toggle <= ~result_toggle;
                if (l_hit) begin
                    box_x0 <= l_x0;  box_x1 <= l_x1;
                    box_y0 <= l_y0;  box_y1 <= l_y1;
                    cx     <= qx[8:0];
                    cy     <= qy[7:0];
                    // lock on: next frame only look around where it is heading
                    gate_en <= 1'b1;
                    gate_cx <= l_track ? pred_x : qx[8:0];
                    gate_cy <= l_track ? pred_y : qy[7:0];
                    gate_hx <= win(l_x0, l_x1);
                    gate_hy <= 8'(win({1'b0, l_y0}, {1'b0, l_y1}));
                    prev_ok <= l_track;
                    prev_cx <= qx[8:0];
                    prev_cy <= qy[7:0];
                    miss    <= '0;
                end else begin
                    // missing: keep the window where it was for a few frames
                    prev_ok <= 1'b0;
                    if (l_track) miss <= miss + 1'b1;
                    if (l_lost) begin
                        gate_en <= 1'b0;                    // give up -> search again
                        miss    <= '0;
                    end
                end
                // after a shot: move the window onto the second target
                if (switch_pend || switch_tgt) begin
                    switch_pend <= 1'b0;
                    if (l2_hit) begin
                        gate_en <= 1'b1;
                        gate_cx <= 9'((({1'b0, l2_x0} + {1'b0, l2_x1}) >> 1));
                        gate_cy <= 8'((({1'b0, l2_y0} + {1'b0, l2_y1}) >> 1));
                        gate_hx <= win(l2_x0, l2_x1);
                        gate_hy <= 8'(win({1'b0, l2_y0}, {1'b0, l2_y1}));
                        prev_ok <= 1'b0;
                        miss    <= '0;
                    end
                end
            end
        end
    end
endmodule
