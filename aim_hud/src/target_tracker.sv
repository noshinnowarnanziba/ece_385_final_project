`timescale 1ns / 1ps
module target_tracker #(
    parameter int RUN        = 3,
    parameter int MIN_PIXELS = 25,
    parameter int MIN_MOTION = 40,
    parameter int GATE       = 60,
    parameter int LOST_N     = 8
) (
    input  logic        clk,
    input  logic        reset,
    input  logic        frame_start,
    input  logic        pix_valid,
    input  logic [8:0]  pix_x,
    input  logic [7:0]  pix_y,
    input  logic        hit,
    input  logic        acq_any,

    output logic        found,
    output logic [8:0]  box_x0, box_x1,
    output logic [7:0]  box_y0, box_y1,
    output logic [8:0]  cx,
    output logic [7:0]  cy,
    output logic [16:0] count,
    output logic        result_toggle
);
    logic [2:0] run_len, run_len_next;

    always_comb begin
        if (!hit)                run_len_next = 3'd0;
        else if (pix_x == 9'd0)  run_len_next = 3'd1;
        else if (run_len >= RUN)     run_len_next = 3'(RUN);
        else                     run_len_next = run_len + 3'd1;
    end

    logic pixel_ok;
    assign pixel_ok = pix_valid && (run_len_next >= RUN);

    (* ram_style = "block" *) logic last_frame_mem [0:76799];
    logic [16:0] mem_addr;
    logic        was_hit_before;
    assign mem_addr = {pix_y, 8'b0} + {2'b0, pix_y, 6'b0} + {8'b0, pix_x};

    always_ff @(posedge clk) begin
        if (pix_valid) begin
            was_hit_before <= last_frame_mem[mem_addr];
            last_frame_mem[mem_addr] <= pixel_ok;
        end
    end

    logic       valid_d1, ok_d1;
    logic [8:0] x_d1;
    logic [7:0] y_d1;
    always_ff @(posedge clk) begin
        valid_d1 <= pix_valid && !reset;
        ok_d1 <= pixel_ok;
        x_d1 <= pix_x;
        y_d1 <= pix_y;
    end

    logic       gate_en;
    logic [8:0] gate_cx, dist_x;
    logic [7:0] gate_cy, dist_y;
    logic       in_gate;
    assign dist_x      = (x_d1 > gate_cx) ? x_d1 - gate_cx : gate_cx - x_d1;
    assign dist_y      = (y_d1 > gate_cy) ? y_d1 - gate_cy : gate_cy - y_d1;
    assign in_gate = (dist_x <= GATE) && (dist_y <= GATE);

    logic [1:0] frames_seen;
    logic accept_window, accept_full, accept_motion;
    assign accept_window = valid_d1 && ok_d1 && in_gate;
    assign accept_full = valid_d1 && ok_d1;
    assign accept_motion = valid_d1 && ok_d1 && !was_hit_before && (frames_seen == 2'd2);

    logic [16:0] win_count, full_count, mot_count;
    logic [24:0] win_sum_x, win_sum_y, full_sum_x, full_sum_y, mot_sum_x, mot_sum_y;
    logic [8:0]  win_x0, win_x1, full_x0, full_x1, mot_x0, mot_x1;
    logic [7:0]  win_y0, win_y1, full_y0, full_y1, mot_y0, mot_y1;

    logic [1:0]  source_sel;
    logic        latched_hit;
    logic        latched_track;
    logic        latched_lost;
    logic [16:0] latched_count;
    logic [8:0]  latched_x0, latched_x1;
    logic [7:0]  latched_y0, latched_y1;
    logic        div_start, div_done_x, div_done_y;
    logic [24:0] quot_x, quot_y;
    logic [24:0] div_sum_x, div_sum_y;
    logic [16:0] div_count;
    logic [3:0]  miss_count;

    always_comb begin
        case (source_sel)
            2'd0:    begin div_sum_x = win_sum_x; div_sum_y = win_sum_y; div_count = win_count; end
            2'd1:    begin div_sum_x = full_sum_x; div_sum_y = full_sum_y; div_count = full_count; end
            default: begin div_sum_x = mot_sum_x; div_sum_y = mot_sum_y; div_count = mot_count; end
        endcase
    end

    serial_div #(.NW(25), .DW(17)) div_x (
        .clk(clk), .reset(reset), .start(div_start),
        .num(div_sum_x), .den(div_count), .quo(quot_x), .done(div_done_x)
    );
    serial_div #(.NW(25), .DW(17)) div_y (
        .clk(clk), .reset(reset), .start(div_start),
        .num(div_sum_y), .den(div_count), .quo(quot_y), .done(div_done_y)
    );

    logic        prev_valid;
    logic [8:0]  prev_cx;
    logic [7:0]  prev_cy;
    logic signed [11:0] pred_x_s, pred_y_s;
    logic [8:0]  pred_x;
    logic [7:0]  pred_y;
    assign pred_x_s = prev_valid ? ($signed({3'b0, quot_x[8:0]}) + $signed({3'b0, quot_x[8:0]}) - $signed({3'b0, prev_cx}))
                          :  $signed({3'b0, quot_x[8:0]});
    assign pred_y_s = prev_valid ? ($signed({4'b0, quot_y[7:0]}) + $signed({4'b0, quot_y[7:0]}) - $signed({4'b0, prev_cy}))
                          :  $signed({4'b0, quot_y[7:0]});
    assign pred_x = (pred_x_s < 0) ? 9'd0 : (pred_x_s > 12'sd319) ? 9'd319 : pred_x_s[8:0];
    assign pred_y = (pred_y_s < 0) ? 8'd0 : (pred_y_s > 12'sd239) ? 8'd239 : pred_y_s[7:0];

    always_ff @(posedge clk) begin
        div_start <= 1'b0;
        if (reset) begin
            win_count <= '0;  win_sum_x <= '0;  win_sum_y <= '0;
            win_x0 <= '1;     win_x1 <= '0;  win_y0 <= '1;  win_y1 <= '0;
            full_count <= '0;  full_sum_x <= '0;  full_sum_y <= '0;
            full_x0 <= '1;     full_x1 <= '0;  full_y0 <= '1;  full_y1 <= '0;
            mot_count <= '0;  mot_sum_x <= '0;  mot_sum_y <= '0;
            mot_x0 <= '1;     mot_x1 <= '0;  mot_y0 <= '1;  mot_y1 <= '0;
            run_len      <= '0;
            source_sel      <= 2'd2;
            latched_hit    <= 1'b0;
            latched_track  <= 1'b0;
            latched_lost   <= 1'b0;
            miss_count     <= '0;
            frames_seen     <= '0;
            found    <= 1'b0;
            count    <= '0;
            result_toggle <= 1'b0;
            gate_en  <= 1'b0;
            gate_cx  <= '0;
            gate_cy  <= '0;
            prev_valid  <= 1'b0;
            prev_cx  <= '0;
            prev_cy  <= '0;
        end else begin
            if (frame_start) begin
                div_start <= 1'b1;
                if (frames_seen != 2'd2) frames_seen <= frames_seen + 1'b1;
                latched_lost    <= 1'b0;
                if (gate_en) begin
                    source_sel     <= 2'd0;
                    latched_track <= 1'b1;
                    latched_hit   <= (win_count >= MIN_PIXELS);
                    latched_lost  <= (win_count < MIN_PIXELS) && (miss_count >= LOST_N - 1);
                    latched_count <= win_count;
                    latched_x0 <= win_x0;  latched_x1 <= win_x1;
                    latched_y0 <= win_y0;  latched_y1 <= win_y1;
                end else if (acq_any) begin
                    source_sel     <= 2'd1;
                    latched_track <= 1'b0;
                    latched_hit   <= (full_count >= MIN_PIXELS);
                    latched_count <= full_count;
                    latched_x0 <= full_x0;  latched_x1 <= full_x1;
                    latched_y0 <= full_y0;  latched_y1 <= full_y1;
                end else begin
                    source_sel     <= 2'd2;
                    latched_track <= 1'b0;
                    latched_hit   <= (mot_count >= MIN_MOTION);
                    latched_count <= mot_count;
                    latched_x0 <= mot_x0;  latched_x1 <= mot_x1;
                    latched_y0 <= mot_y0;  latched_y1 <= mot_y1;
                end
            end

            if (div_start) begin
                win_count <= '0;  win_sum_x <= '0;  win_sum_y <= '0;
                win_x0 <= '1;     win_x1 <= '0;  win_y0 <= '1;  win_y1 <= '0;
                full_count <= '0;  full_sum_x <= '0;  full_sum_y <= '0;
                full_x0 <= '1;     full_x1 <= '0;  full_y0 <= '1;  full_y1 <= '0;
                mot_count <= '0;  mot_sum_x <= '0;  mot_sum_y <= '0;
                mot_x0 <= '1;     mot_x1 <= '0;  mot_y0 <= '1;  mot_y1 <= '0;
                run_len <= '0;
            end else begin
                if (pix_valid) run_len <= run_len_next;
                if (accept_window) begin
                    win_count <= win_count + 1'b1;
                    win_sum_x    <= win_sum_x + x_d1;
                    win_sum_y    <= win_sum_y + y_d1;
                    if (x_d1 - (RUN - 1) < win_x0) win_x0 <= x_d1 - (RUN - 1);
                    if (x_d1 > win_x1)             win_x1 <= x_d1;
                    if (y_d1 < win_y0)             win_y0 <= y_d1;
                    if (y_d1 > win_y1)             win_y1 <= y_d1;
                end
                if (accept_full) begin
                    full_count <= full_count + 1'b1;
                    full_sum_x    <= full_sum_x + x_d1;
                    full_sum_y    <= full_sum_y + y_d1;
                    if (x_d1 - (RUN - 1) < full_x0) full_x0 <= x_d1 - (RUN - 1);
                    if (x_d1 > full_x1)             full_x1 <= x_d1;
                    if (y_d1 < full_y0)             full_y0 <= y_d1;
                    if (y_d1 > full_y1)             full_y1 <= y_d1;
                end
                if (accept_motion) begin
                    mot_count <= mot_count + 1'b1;
                    mot_sum_x    <= mot_sum_x + x_d1;
                    mot_sum_y    <= mot_sum_y + y_d1;
                    if (x_d1 - (RUN - 1) < mot_x0) mot_x0 <= x_d1 - (RUN - 1);
                    if (x_d1 > mot_x1)             mot_x1 <= x_d1;
                    if (y_d1 < mot_y0)             mot_y0 <= y_d1;
                    if (y_d1 > mot_y1)             mot_y1 <= y_d1;
                end
            end

            if (div_done_x) begin
                count  <= latched_count;
                found  <= latched_hit;
                result_toggle <= ~result_toggle;
                if (latched_hit) begin
                    box_x0 <= latched_x0;  box_x1 <= latched_x1;
                    box_y0 <= latched_y0;  box_y1 <= latched_y1;
                    cx     <= quot_x[8:0];
                    cy     <= quot_y[7:0];
                    gate_en <= 1'b1;
                    gate_cx <= latched_track ? pred_x : quot_x[8:0];
                    gate_cy <= latched_track ? pred_y : quot_y[7:0];
                    prev_valid <= latched_track;
                    prev_cx <= quot_x[8:0];
                    prev_cy <= quot_y[7:0];
                    miss_count    <= '0;
                end else begin
                    prev_valid <= 1'b0;
                    if (latched_track) miss_count <= miss_count + 1'b1;
                    if (latched_lost) begin
                        gate_en <= 1'b0;
                        miss_count    <= '0;
                    end
                end
            end
        end
    end
endmodule
