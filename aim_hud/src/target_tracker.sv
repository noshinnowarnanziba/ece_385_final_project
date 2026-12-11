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
// LOCK ON TO THE MOVING TARGET, IGNORE OTHER RED THINGS
//   A 1-bit memory remembers which pixels were target-colored last frame.
//   "motion" pixel = target-colored now but NOT last frame (something moved in).
//
//   SEARCHING (no target yet):
//     only motion pixels count, so red objects that sit still are ignored.
//     MIN_MOTION moving pixels -> target acquired at their centroid.
//     (acq_any = 1: old behaviour, acquire on ALL target-colored pixels)
//   TRACKING (target acquired):
//     only pixels within +/-GATE of where the target is PREDICTED to be
//     (last centroid + last frame's motion) count - moving or not, so the
//     target is still followed if it stops. The rest of the image is ignored,
//     so other red objects can never pull it away.
//     Target missing from the window for LOST_N frames in a row -> SEARCHING.
//
// At the next frame_start (VSYNC) the chosen sums are latched, two serial
// dividers compute the centroid, and the accumulators are cleared. When the
// dividers finish, all results update together and `result_toggle` flips
// (used by the HDMI side and the turret to pick up a consistent result set).
//------------------------------------------------------------------------------
module target_tracker #(
    parameter int RUN        = 3,
    parameter int MIN_PIXELS = 25,      // tracking: pixels needed in the window
    parameter int MIN_MOTION = 40,      // searching: moving pixels needed
    parameter int GATE       = 60,      // half-size of tracking window, in 320x240 pixels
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

    output logic        found,
    output logic [8:0]  box_x0, box_x1,   // left, right
    output logic [7:0]  box_y0, box_y1,   // top, bottom
    output logic [8:0]  cx,               // centroid
    output logic [7:0]  cy,
    output logic [16:0] count,            // accepted pixels last frame
    output logic        result_toggle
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
    logic [8:0] gate_cx, dx;
    logic [7:0] gate_cy, dy;
    logic       in_gate;
    assign dx      = (x1 > gate_cx) ? x1 - gate_cx : gate_cx - x1;
    assign dy      = (y1 > gate_cy) ? y1 - gate_cy : gate_cy - y1;
    assign in_gate = (dx <= GATE) && (dy <= GATE);

    logic [1:0] warm;                     // frames recorded since reset (memory valid at 2)
    logic accept_g, accept_f, accept_m;
    assign accept_g = v1 && a1 && in_gate;    // tracking: everything in the window
    assign accept_f = v1 && a1;               // whole image (acq_any)
    assign accept_m = v1 && a1 && !prev_q && (warm == 2'd2); // moving pixels only (memory holds a full frame)

    // ---------------- accumulators: g = window, f = full, m = motion ----------------
    logic [16:0] g_count, f_count, m_count;
    logic [24:0] g_sx, g_sy, f_sx, f_sy, m_sx, m_sy;
    logic [8:0]  g_x0, g_x1, f_x0, f_x1, m_x0, m_x1;
    logic [7:0]  g_y0, g_y1, f_y0, f_y1, m_y0, m_y1;

    // ---------------- latched values waiting for the dividers ----------------
    logic [1:0]  sel;                     // 0 = window, 1 = full, 2 = motion
    logic        l_hit;                   // this frame has a target
    logic        l_track;                 // result came from the window (tracking)
    logic        l_lost;                  // give up tracking after this frame
    logic [16:0] l_count;
    logic [8:0]  l_x0, l_x1;
    logic [7:0]  l_y0, l_y1;
    logic        div_start, div_done_x, div_done_y;
    logic [24:0] qx, qy;
    logic [24:0] div_sx, div_sy;
    logic [16:0] div_cnt;
    logic [3:0]  miss;

    always_comb begin
        case (sel)
            2'd0:    begin div_sx = g_sx; div_sy = g_sy; div_cnt = g_count; end
            2'd1:    begin div_sx = f_sx; div_sy = f_sy; div_cnt = f_count; end
            default: begin div_sx = m_sx; div_sy = m_sy; div_cnt = m_count; end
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

    always_ff @(posedge clk) begin
        div_start <= 1'b0;
        if (reset) begin
            g_count <= '0;  g_sx <= '0;  g_sy <= '0;
            g_x0 <= '1;     g_x1 <= '0;  g_y0 <= '1;  g_y1 <= '0;
            f_count <= '0;  f_sx <= '0;  f_sy <= '0;
            f_x0 <= '1;     f_x1 <= '0;  f_y0 <= '1;  f_y1 <= '0;
            m_count <= '0;  m_sx <= '0;  m_sy <= '0;
            m_x0 <= '1;     m_x1 <= '0;  m_y0 <= '1;  m_y1 <= '0;
            run      <= '0;
            sel      <= 2'd2;
            l_hit    <= 1'b0;
            l_track  <= 1'b0;
            l_lost   <= 1'b0;
            miss     <= '0;
            warm     <= '0;
            found    <= 1'b0;
            count    <= '0;
            result_toggle <= 1'b0;
            gate_en  <= 1'b0;
            gate_cx  <= '0;
            gate_cy  <= '0;
            prev_ok  <= 1'b0;
            prev_cx  <= '0;
            prev_cy  <= '0;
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
                end else if (acq_any) begin                 // SEARCHING, any blob
                    sel     <= 2'd1;
                    l_track <= 1'b0;
                    l_hit   <= (f_count >= MIN_PIXELS);
                    l_count <= f_count;
                    l_x0 <= f_x0;  l_x1 <= f_x1;
                    l_y0 <= f_y0;  l_y1 <= f_y1;
                end else begin                              // SEARCHING, moving only
                    sel     <= 2'd2;
                    l_track <= 1'b0;
                    l_hit   <= (m_count >= MIN_MOTION);
                    l_count <= m_count;
                    l_x0 <= m_x0;  l_x1 <= m_x1;
                    l_y0 <= m_y0;  l_y1 <= m_y1;
                end
            end

            // clear one cycle after frame_start, once the dividers have the sums
            if (div_start) begin
                g_count <= '0;  g_sx <= '0;  g_sy <= '0;
                g_x0 <= '1;     g_x1 <= '0;  g_y0 <= '1;  g_y1 <= '0;
                f_count <= '0;  f_sx <= '0;  f_sy <= '0;
                f_x0 <= '1;     f_x1 <= '0;  f_y0 <= '1;  f_y1 <= '0;
                m_count <= '0;  m_sx <= '0;  m_sy <= '0;
                m_x0 <= '1;     m_x1 <= '0;  m_y0 <= '1;  m_y1 <= '0;
                run <= '0;
            end else begin
                if (pix_valid) run <= run_next;
                if (accept_g) begin
                    g_count <= g_count + 1'b1;
                    g_sx    <= g_sx + x1;
                    g_sy    <= g_sy + y1;
                    // the run started RUN-1 pixels ago; count those for the box
                    if (x1 - (RUN - 1) < g_x0) g_x0 <= x1 - (RUN - 1);
                    if (x1 > g_x1)             g_x1 <= x1;
                    if (y1 < g_y0)             g_y0 <= y1;
                    if (y1 > g_y1)             g_y1 <= y1;
                end
                if (accept_f) begin
                    f_count <= f_count + 1'b1;
                    f_sx    <= f_sx + x1;
                    f_sy    <= f_sy + y1;
                    if (x1 - (RUN - 1) < f_x0) f_x0 <= x1 - (RUN - 1);
                    if (x1 > f_x1)             f_x1 <= x1;
                    if (y1 < f_y0)             f_y0 <= y1;
                    if (y1 > f_y1)             f_y1 <= y1;
                end
                if (accept_m) begin
                    m_count <= m_count + 1'b1;
                    m_sx    <= m_sx + x1;
                    m_sy    <= m_sy + y1;
                    if (x1 - (RUN - 1) < m_x0) m_x0 <= x1 - (RUN - 1);
                    if (x1 > m_x1)             m_x1 <= x1;
                    if (y1 < m_y0)             m_y0 <= y1;
                    if (y1 > m_y1)             m_y1 <= y1;
                end
            end

            // publish a complete, consistent result set
            if (div_done_x) begin
                count  <= l_count;
                found  <= l_hit;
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
            end
        end
    end
endmodule
