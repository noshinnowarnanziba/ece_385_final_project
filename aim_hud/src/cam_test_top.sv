`timescale 1ns / 1ps
module cam_test_top #(
    parameter bit PANTILT_EN = 1
) (
    input  logic        Clk,
    input  logic        reset_rtl_0,
    input  logic        btn1,
    input  logic        btn2,
    input  logic        btn3,
    input  logic [15:0] sw,

    output logic        servo_tilt,
    output logic        servo_push,
    output logic        fly_gate,
    output logic        servo_pan,

    input  logic        cam_pclk,
    input  logic        cam_href,
    input  logic        cam_vsync,
    input  logic [7:0]  cam_d,
    output logic        cam_xclk,
    output logic        cam_scl,
    inout  wire         cam_sda,
    output logic        step_a,
    output logic        step_b,

    output logic [7:0]  hex_segA,
    output logic [3:0]  hex_gridA,
    output logic [7:0]  hex_segB,
    output logic [3:0]  hex_gridB,
    output logic [11:0] led,

    input  logic        uart_rtl_0_rxd,
    output logic        uart_rtl_0_txd,

    output logic        hdmi_tmds_clk_n,
    output logic        hdmi_tmds_clk_p,
    output logic [2:0]  hdmi_tmds_data_n,
    output logic [2:0]  hdmi_tmds_data_p
);
    assign uart_rtl_0_txd = 1'b1;

    logic clk_25, clk_125, locked;
    logic [2:0] rst100_sync, rst25_sync;
    logic rst_100, rst_25;

    clk_gen clocks (
        .clk_100(Clk), .reset(reset_rtl_0),
        .clk_25(clk_25), .clk_125(clk_125), .locked(locked)
    );

    always_ff @(posedge Clk)    rst100_sync <= {rst100_sync[1:0], reset_rtl_0 | ~locked};
    always_ff @(posedge clk_25) rst25_sync  <= {rst25_sync[1:0],  reset_rtl_0 | ~locked};
    assign rst_100 = rst100_sync[2];
    assign rst_25  = rst25_sync[2];

    logic xclk_half = 1'b0;
    always_ff @(posedge clk_25) xclk_half <= ~xclk_half;
    ODDR #(.DDR_CLK_EDGE("SAME_EDGE"), .INIT(1'b0), .SRTYPE("SYNC")) xclk_oddr (
        .Q(cam_xclk), .C(clk_25), .CE(1'b1), .D1(xclk_half), .D2(xclk_half), .R(1'b0), .S(1'b0)
    );

    logic [15:0] sw_meta, sw_sync;
    logic [2:0] btn1_hist, btn2_hist, btn3_hist;
    logic btn1_clean, btn2_clean, btn3_clean;
    debounce db1 (.clk(Clk), .in(btn1), .out(btn1_clean));
    debounce db2 (.clk(Clk), .in(btn2), .out(btn2_clean));
    debounce db3 (.clk(Clk), .in(btn3), .out(btn3_clean));
    logic       tilt_flip;
    logic       pan_flip;
    logic       cam_restart;
    always_ff @(posedge Clk) begin
        sw_meta  <= sw;
        sw_sync   <= sw_meta;
        btn1_hist <= {btn1_hist[1:0], btn1_clean};
        btn2_hist <= {btn2_hist[1:0], btn2_clean};
        btn3_hist <= {btn3_hist[1:0], btn3_clean};
        if (rst_100)                       tilt_flip <= 1'b0;
        else if (btn2_hist[1] & ~btn2_hist[2])   tilt_flip <= ~tilt_flip;
        if (rst_100)                       pan_flip  <= 1'b0;
        else if (btn3_hist[1] & ~btn3_hist[2])   pan_flip  <= ~pan_flip;
    end
    logic btn1_press;
    assign btn1_press = btn1_hist[1] & ~btn1_hist[2];
    assign cam_restart    = btn1_press & ~sw_sync[15];

    logic sccb_scl, sda_pull_low, cfg_done;
    logic cam_rst_unused, cam_pwdn_unused;
    logic [7:0] cam_nacks;
    logic [3:0] cfg_status;

    ov7670_config config_i (
        .clk(Clk), .reset(rst_100), .restart(cam_restart),
        .test_bars(sw_sync[4]), .mirror(~sw_sync[6]), .vflip(sw_sync[7]),
        .tune(5'b00000),
        .cam_rst_n(cam_rst_unused), .cam_pwdn(cam_pwdn_unused),
        .scl(sccb_scl), .sda_drive_low(sda_pull_low), .sda_in(cam_sda),
        .done(cfg_done), .nack_count(cam_nacks), .status(cfg_status)
    );

    assign cam_scl = sccb_scl;
    assign cam_sda = sda_pull_low ? 1'b0 : 1'bz;

    logic        fb_we;
    logic [16:0] fb_waddr, fb_raddr;
    logic [15:0] cam_pixel;
    logic [16:0] fb_wdata, fb_rdata;
    logic [11:0] lines_per_frame, bytes_per_line;
    logic        pix_valid, frame_start, pclk_tick;
    logic [8:0]  pix_x;
    logic [7:0]  pix_y;
    logic [15:0] pix_raw;

    ov7670_capture capture_i (
        .clk(Clk),
        .pclk(cam_pclk), .d(cam_d), .href(cam_href), .vsync(cam_vsync),
        .gray_mode(1'b0), .byte_sel(1'b0),
        .we(fb_we), .waddr(fb_waddr), .wdata(cam_pixel),
        .pix_valid(pix_valid), .pix_x(pix_x), .pix_y(pix_y), .pix_raw(pix_raw),
        .frame_start(frame_start), .pclk_tick(pclk_tick),
        .lines_per_frame(lines_per_frame), .bytes_per_line(bytes_per_line)
    );

    logic        hit;
    logic        found;
    logic [8:0]  box_x0, box_x1, cx;
    logic [7:0]  box_y0, box_y1, cy;
    logic [16:0] target_size;
    logic        result_toggle;

    color_classify classify_i (
        .rgb565(pix_raw), .target_sel(sw_sync[9:8]), .loose(sw_sync[3]), .hit(hit)
    );

    target_tracker #(.RUN(3), .MIN_PIXELS(25)) tracker_i (
        .clk(Clk), .reset(rst_100),
        .frame_start(frame_start), .pix_valid(pix_valid),
        .pix_x(pix_x), .pix_y(pix_y), .hit(hit),
        .acq_any(sw_sync[10] & ~sw_sync[15]),
        .found(found),
        .box_x0(box_x0), .box_x1(box_x1), .box_y0(box_y0), .box_y1(box_y1),
        .cx(cx), .cy(cy), .count(target_size), .result_toggle(result_toggle)
    );

    logic       toggle_prev, new_result, frame_tick;
    logic [2:0] turret_status;

    always_ff @(posedge Clk) begin
        toggle_prev      <= result_toggle;
        new_result      <= (result_toggle != toggle_prev);
        frame_tick <= new_result;
    end

    localparam int SIDE_TOL = 35;

    logic [7:0] aim_off, aim_cy;
    always_comb begin
        case ({sw_sync[14], sw_sync[13]})
            2'b00:   aim_off = 8'd24;
            2'b01:   aim_off = 8'd12;
            2'b10:   aim_off = 8'd40;
            default: aim_off = 8'd0;
        endcase
        aim_cy = sw_sync[11] ? 8'd120 + aim_off : 8'd120 - aim_off;
    end

    logic signed [10:0] aim_row_signed;
    logic [7:0]  aim_row;
    logic [9:0]  tilt_pos, pan_pos;
    logic        x_ok, tilt_far;
    assign aim_row_signed = $signed({3'b0, cy}) - $signed({3'b0, aim_cy}) + 11'sd120;
    assign aim_row  = (aim_row_signed < 0) ? 8'd0 : (aim_row_signed > 11'sd239) ? 8'd239 : aim_row_signed[7:0];
    always_ff @(posedge Clk) begin
        tilt_pos <= tilt_flip ? (10'd319 - {1'b0, cx}) : {1'b0, cx};
        pan_pos  <= pan_flip  ? {2'b0, aim_row} : (10'd239 - {2'b0, aim_row});
        x_ok     <= (cy > aim_cy ? cy - aim_cy : aim_cy - cy) < SIDE_TOL;
        tilt_far <= (cx > 9'd160 ? cx - 9'd160 : 9'd160 - cx) >= SIDE_TOL;
    end

    logic pan_lim, tilt_lim, out_range;
    always_ff @(posedge Clk)
        out_range <= found && sw_sync[1] && ((pan_lim && !x_ok) || (tilt_lim && tilt_far));

    logic test_mode;
    assign test_mode = sw_sync[15];

    logic cam_tilt_pwm, cam_push_pwm, cam_fly_on, cam_pan_pwm;
    logic test_tilt_pwm, test_push_pwm, test_fly_on, test_pan_pwm;
    logic test_firing, test_reload;
    logic test_cycle_push, cam_push_on;

    logic [17:0] cal_push_end, cal_rest_end;
    always_comb begin
        case (sw_sync[9:8])
            2'b00: cal_push_end = 18'd50_000;
            2'b01: cal_push_end = 18'd70_000;
            2'b10: cal_push_end = 18'd100_000;
            default: cal_push_end = 18'd130_000;
        endcase
        case (sw_sync[7:6])
            2'b00: cal_rest_end = 18'd250_000;
            2'b01: cal_rest_end = 18'd230_000;
            2'b10: cal_rest_end = 18'd210_000;
            default: cal_rest_end = 18'd195_000;
        endcase
    end

    turret_test u_test (
        .clk(Clk),
        .en_tilt(sw_sync[10]), .en_pan(sw_sync[11]),
        .en_push(sw_sync[13] & sw_sync[0]),
        .en_fly (sw_sync[14] & sw_sync[0]),
        .en_cycle(sw_sync[12] & sw_sync[0]),
        .cyc_firing(test_firing), .cyc_reload(test_reload), .cyc_push(test_cycle_push),
        .rest_w(cal_rest_end), .fire_w(cal_push_end),
        .tilt_pwm(test_tilt_pwm), .pan_pwm(test_pan_pwm), .push_pwm(test_push_pwm), .fly_on(test_fly_on)
    );

    pan_ctrl #(
        .IMG_W(240),
        .GAIN(30)
    ) u_pan (
        .clk(Clk), .track_en(sw_sync[1]),
        .frame_tick(frame_tick),
        .obj_valid(found), .obj_x(pan_pos),
        .pan_pwm(cam_pan_pwm), .at_lim(pan_lim)
    );

    assign servo_tilt = !PANTILT_EN ? 1'b0 : test_mode ? test_tilt_pwm : cam_tilt_pwm;
    always_ff @(posedge Clk)
        servo_pan <= !PANTILT_EN ? 1'b0 : test_mode ? test_pan_pwm : cam_pan_pwm;
    assign servo_push = 1'b0;

    logic [11:0] step_count;
    always_comb begin
        case (sw_sync[9:8])
            2'b00:   step_count = 12'd1024;
            2'b01:   step_count = 12'd512;
            2'b10:   step_count = 12'd256;
            default: step_count = 12'd2048;
        endcase
    end

    logic test_cycle_push_prev, cam_push_on_prev;
    logic step_start, step_busy, step_fwd;
    always_ff @(posedge Clk) begin
        test_cycle_push_prev  <= test_cycle_push;
        cam_push_on_prev <= cam_push_on;
    end
    assign step_start = test_mode ? (sw_sync[0] & (btn1_press | (test_cycle_push & ~test_cycle_push_prev)))
                               : (cam_push_on & ~cam_push_on_prev);

    stepper_pusher u_step (
        .clk(Clk), .go(step_start),
        .spin(test_mode & sw_sync[13] & sw_sync[0]), .spin_rev(sw_sync[7]),
        .slow(test_mode & sw_sync[6]),
        .n_steps(step_count),
        .a(step_a), .b(step_b), .busy(step_busy), .fwd(step_fwd)
    );

    assign fly_gate = test_mode ? (test_fly_on | (sw_sync[12] & sw_sync[0] & step_fwd))
                                : (cam_fly_on | (sw_sync[0] & step_fwd));

    turret_ctrl #(
        .IMG_H(320),
        .GAIN(30),
        .LOCK_N(3),
        .MOVE_TH(8),
        .TILT_DIR(1'b0)
    ) u_ctrl (
        .clk(Clk), .arm(sw_sync[0] & ~test_mode), .track_en(sw_sync[1]),
        .frame_tick(frame_tick),
        .obj_valid(found), .obj_y(tilt_pos), .x_ok(x_ok),
        .tilt_pwm(cam_tilt_pwm), .push_pwm(cam_push_pwm), .push_on(cam_push_on), .fly_on(cam_fly_on),
        .status(turret_status), .tilt_lim(tilt_lim)
    );

    assign fb_wdata = {hit, cam_pixel};

    frame_buffer #(.WIDTH(17)) fb_i (
        .wclk(Clk), .we(fb_we), .waddr(fb_waddr), .wdata(fb_wdata),
        .rclk(clk_25), .raddr(fb_raddr), .rdata(fb_rdata)
    );

    (* ASYNC_REG = "TRUE" *) logic [2:0] toggle_sync;
    logic        hud_found;
    logic [8:0]  hud_x0, hud_x1, hud_cx;
    logic [7:0]  hud_y0, hud_y1, hud_cy;

    always_ff @(posedge clk_25) begin
        toggle_sync <= {toggle_sync[1:0], result_toggle};
        if (rst_25) begin
            hud_found <= 1'b0;
        end else if (toggle_sync[2] != toggle_sync[1]) begin
            hud_found <= found;
            hud_x0 <= box_x0;  hud_x1 <= box_x1;
            hud_y0 <= box_y0;  hud_y1 <= box_y1;
            hud_cx <= cx;      hud_cy <= cy;
        end
    end

    logic       hsync, vsync, video_on;
    logic [9:0] draw_x, draw_y;
    logic       hsync_d, vsync_d, video_on_d;
    logic [9:0] scr_x, scr_y;
    logic [7:0] red, green, blue;
    logic [2:0] show_mask_sync;
    logic [1:0] color_sel_meta, color_sel_25;
    logic [2:0] status_meta, status_25;
    logic [1:0] armed_sync, test_sync, oor_sync;
    logic [3:0] aim_sw_meta, aim_sw_25;

    video_timing timing_i (
        .clk(clk_25), .reset(rst_25),
        .hs(hsync), .vs(vsync), .de(video_on), .x(draw_x), .y(draw_y)
    );

    localparam logic [9:0] IMG_X0 = 10'd140, IMG_X1 = 10'd500;
    logic        in_img, in_img_d;
    logic [9:0]  img_dx;
    logic [20:0] u_scaled, v_scaled;
    logic [7:0]  rot_u;
    logic [8:0]  rot_v;
    logic [7:0]  src_y;
    assign in_img = (draw_x >= IMG_X0) && (draw_x < IMG_X1);
    assign img_dx     = draw_x - IMG_X0;
    assign u_scaled    = img_dx * 11'd1366;
    assign v_scaled    = draw_y * 11'd1366;
    assign rot_u  = u_scaled[18:11];
    assign rot_v  = v_scaled[19:11];
    assign src_y  = 8'd239 - rot_u;
    assign fb_raddr = {1'b0, src_y, 8'b0} + {3'b0, src_y, 6'b0} + {8'b0, rot_v};

    always_ff @(posedge clk_25) begin
        hsync_d <= hsync;  vsync_d <= vsync;  video_on_d <= video_on;
        scr_x  <= draw_x;
        scr_y  <= draw_y;
        in_img_d <= in_img;
        show_mask_sync <= {show_mask_sync[1:0], sw[2]};
        color_sel_meta <= sw[9:8];
        color_sel_25  <= color_sel_meta;
        status_meta     <= turret_status;      status_25 <= status_meta;
        armed_sync     <= {armed_sync[0],  sw[0]};
        test_sync    <= {test_sync[0], sw[15]};
        oor_sync     <= {oor_sync[0],  out_range};
        aim_sw_meta    <= {sw[1], sw[14], sw[13], sw[11]};
        aim_sw_25     <= aim_sw_meta;
    end

    logic in_swatch, swatch_border;
    logic [11:0] swatch_color;
    assign in_swatch     = (scr_x >= 10'd8) && (scr_x < 10'd32) && (scr_y >= 10'd8) && (scr_y < 10'd32);
    assign swatch_border = in_swatch && ((scr_x < 10'd10) || (scr_x >= 10'd30) || (scr_y < 10'd10) || (scr_y >= 10'd30));
    always_comb begin
        case (color_sel_25)
            2'b00:   swatch_color = 12'hF00;
            2'b01:   swatch_color = 12'h0F0;
            2'b10:   swatch_color = 12'h00F;
            default: swatch_color = 12'h000;
        endcase
    end

    logic [7:0] flip_y0, flip_y1, flip_cy;
    assign flip_y0 = 8'd239 - hud_y1;
    assign flip_y1 = 8'd239 - hud_y0;
    assign flip_cy = 8'd239 - hud_cy;
    logic [9:0] scr_box_x0, scr_box_x1, scr_box_y0, scr_box_y1, scr_cx, scr_cy;
    assign scr_box_x0 = IMG_X0 + {2'b0, flip_y0} + {3'b0, flip_y0[7:1]};
    assign scr_box_x1 = IMG_X0 + {2'b0, flip_y1} + {3'b0, flip_y1[7:1]} + 10'd1;
    assign scr_box_y0 = {1'b0, hud_x0} + {2'b0, hud_x0[8:1]};
    assign scr_box_y1 = {1'b0, hud_x1} + {2'b0, hud_x1[8:1]} + 10'd1;
    assign scr_cx = IMG_X0 + {2'b0, flip_cy} + {3'b0, flip_cy[7:1]};
    assign scr_cy = {1'b0, hud_cx} + {2'b0, hud_cx[8:1]};

    logic in_box, on_box, on_bracket, on_centroid;
    assign in_box = (scr_x >= scr_box_x0) && (scr_x <= scr_box_x1) && (scr_y >= scr_box_y0) && (scr_y <= scr_box_y1);
    assign on_box = in_box && ((scr_x <= scr_box_x0 + 1) || (scr_x + 1 >= scr_box_x1) ||
                               (scr_y <= scr_box_y0 + 1) || (scr_y + 1 >= scr_box_y1));
    assign on_bracket  = on_box && ((scr_x <= scr_box_x0 + 9) || (scr_x + 9 >= scr_box_x1)) &&
                                   ((scr_y <= scr_box_y0 + 9) || (scr_y + 9 >= scr_box_y1));
    assign on_centroid = (scr_x + 1 >= scr_cx) && (scr_x <= scr_cx + 2) && (scr_y + 1 >= scr_cy) && (scr_y <= scr_cy + 2);

    localparam logic [9:0] AIM_SCREEN_Y = 10'd240;
    logic [7:0] hud_aim_off, hud_aim_cy, hud_aim_flip;
    logic [9:0] aim_screen_x;
    always_comb begin
        case (aim_sw_25[2:1])
            2'b00:   hud_aim_off = 8'd24;
            2'b01:   hud_aim_off = 8'd12;
            2'b10:   hud_aim_off = 8'd40;
            default: hud_aim_off = 8'd0;
        endcase
        hud_aim_cy = aim_sw_25[0] ? 8'd120 + hud_aim_off : 8'd120 - hud_aim_off;
    end
    assign hud_aim_flip = 8'd239 - hud_aim_cy;
    assign aim_screen_x = IMG_X0 + {2'b0, hud_aim_flip} + {3'b0, hud_aim_flip[7:1]};

    logic        new_frame;
    logic [7:0]  vid_frame_count     = '0;
    logic [2:0]  prev_status  = '0;
    logic [6:0]  fire_radius   = '0;
    logic [3:0]  fire_age = 4'hF;
    logic        fire_on  = 1'b0;
    logic [7:0]  reload_frames       = '0;
    logic [15:0] ring_inner_sq = '0, ring_outer_sq = '0;
    assign new_frame = (scr_x == 10'd0) && (scr_y == 10'd480);
    always_ff @(posedge clk_25) begin
        if (new_frame) begin
            vid_frame_count    <= vid_frame_count + 1'b1;
            prev_status <= status_25;
            if (status_25 == 3'd4 && prev_status != 3'd4) begin
                fire_radius   <= 7'd16;
                fire_age <= 4'd0;
                fire_on  <= 1'b1;
            end else begin
                if (fire_age != 4'hF) fire_age <= fire_age + 1'b1;
                if (fire_radius >= 7'd112) fire_on <= 1'b0;
                else                  fire_radius  <= fire_radius + 7'd4;
            end
            if (status_25 == 3'd5) begin
                if (reload_frames != 8'd180) reload_frames <= reload_frames + 1'b1;
            end else
                reload_frames <= '0;
            ring_inner_sq <= 16'(fire_radius) * 16'(fire_radius);
            ring_outer_sq <= (16'(fire_radius) + 16'd3) * (16'(fire_radius) + 16'd3);
        end
    end

    logic [9:0]  aim_dx, aim_dy, bar_x;
    logic        near_aim;
    logic [15:0] aim_dist_sq;
    assign aim_dx  = (scr_x > aim_screen_x) ? scr_x - aim_screen_x : aim_screen_x - scr_x;
    assign aim_dy  = (scr_y > AIM_SCREEN_Y) ? scr_y - AIM_SCREEN_Y : AIM_SCREEN_Y - scr_y;
    assign near_aim = (aim_dx < 10'd128) && (aim_dy < 10'd128);
    assign aim_dist_sq   = 16'(aim_dx[6:0]) * 16'(aim_dx[6:0]) + 16'(aim_dy[6:0]) * 16'(aim_dy[6:0]);

    logic ret_ring, ret_ticks, ret_dot, aim_line, fire_ring, muzzle_flash, in_bar, bar_fill, oor_frame;
    assign ret_ring  = near_aim && (aim_dist_sq >= 16'd169) && (aim_dist_sq < 16'd225);
    assign ret_ticks = ((aim_dx == 10'd0) && (((aim_dy >= 10'd5)  && (aim_dy <= 10'd9)) ||
                                           ((aim_dy >= 10'd18) && (aim_dy <= 10'd26)))) ||
                       ((aim_dy == 10'd0) && (((aim_dx >= 10'd5)  && (aim_dx <= 10'd9)) ||
                                           ((aim_dx >= 10'd18) && (aim_dx <= 10'd26))));
    assign ret_dot   = near_aim && (aim_dist_sq <= 16'd2);
    assign aim_line  = in_img_d && (scr_y == AIM_SCREEN_Y) && (aim_dx > 10'd30) && scr_x[3];
    assign fire_ring = fire_on && near_aim && (aim_dist_sq >= ring_inner_sq) && (aim_dist_sq < ring_outer_sq);
    assign muzzle_flash     = fire_on && (fire_age < 4'd4) && near_aim && (aim_dist_sq < 16'd100);
    assign bar_x     = scr_x + 10'd30 - aim_screen_x;
    assign in_bar    = (status_25 == 3'd5) && (scr_y >= AIM_SCREEN_Y + 10'd22) && (scr_y < AIM_SCREEN_Y + 10'd26) &&
                       (scr_x + 10'd30 >= aim_screen_x) && (scr_x < aim_screen_x + 10'd30);
    assign bar_fill  = ({1'b0, bar_x} + {bar_x, 1'b0}) < {3'b0, reload_frames};
    assign oor_frame = oor_sync[1] && in_img_d && vid_frame_count[3] &&
                       ((scr_x < IMG_X0 + 10'd4) || (scr_x + 10'd4 >= IMG_X1) ||
                        (scr_y < 10'd4) || (scr_y >= 10'd476));

    logic [11:0] reticle_col, bracket_col;
    always_comb begin
        if      (status_25 == 3'd4)               reticle_col = 12'hF00;
        else if (status_25 == 3'd3 && armed_sync[1])   reticle_col = vid_frame_count[2] ? 12'hF80 : 12'hFF0;
        else if (status_25 == 3'd3)               reticle_col = 12'h0F0;
        else if (status_25 == 3'd5)               reticle_col = 12'hF80;
        else                                 reticle_col = 12'h0FF;
        bracket_col = oor_sync[1] ? 12'hF00 : (status_25 == 3'd3 || status_25 == 3'd4) ? 12'h0F0 : 12'hFF0;
    end

    localparam logic [4:0] C_SP = 5'd0,  C_A = 5'd1,  C_C = 5'd2,  C_D = 5'd3,
                           C_E  = 5'd4,  C_F = 5'd5,  C_G = 5'd6,  C_H = 5'd7,
                           C_I  = 5'd8,  C_K = 5'd9,  C_L = 5'd10, C_N = 5'd11,
                           C_O  = 5'd12, C_R = 5'd13, C_S = 5'd14, C_T = 5'd15,
                           C_U  = 5'd16, C_M = 5'd17, C_P = 5'd18;
    localparam logic [59:0]
        T_NOTGT  = {C_N,C_O,C_SP,C_T,C_A,C_R,C_G,C_E,C_T,C_SP,C_SP,C_SP},
        T_TRACK  = {C_T,C_R,C_A,C_C,C_K,C_I,C_N,C_G,C_SP,C_SP,C_SP,C_SP},
        T_TRKOFF = {C_T,C_R,C_A,C_C,C_K,C_I,C_N,C_G,C_SP,C_O,C_F,C_F},
        T_LOCK   = {C_L,C_O,C_C,C_K,C_E,C_D,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP},
        T_FIRE   = {C_F,C_I,C_R,C_E,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP},
        T_RELOAD = {C_R,C_E,C_L,C_O,C_A,C_D,C_I,C_N,C_G,C_SP,C_SP,C_SP},
        T_OOR    = {C_O,C_U,C_T,C_SP,C_O,C_F,C_SP,C_R,C_A,C_N,C_G,C_E},
        T_ARMED  = {C_A,C_R,C_M,C_E,C_D,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP},
        T_SAFE   = {C_S,C_A,C_F,C_E,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP},
        T_TEST   = {C_T,C_E,C_S,C_T,C_SP,C_M,C_O,C_D,C_E,C_SP,C_SP,C_SP};

    logic [59:0] bottom_str, left_str;
    logic [3:0]  bottom_len, left_len;
    logic [11:0] bottom_col, left_col;
    always_comb begin
        if (status_25 == 3'd4)        begin bottom_str = T_FIRE;   bottom_len = 4'd4;  bottom_col = 12'hF00; end
        else if (status_25 == 3'd5)   begin bottom_str = T_RELOAD; bottom_len = 4'd9;  bottom_col = 12'hF80; end
        else if (oor_sync[1])       begin bottom_str = T_OOR;    bottom_len = 4'd12; bottom_col = vid_frame_count[3] ? 12'hF00 : 12'h800; end
        else if (!aim_sw_25[3])      begin bottom_str = T_TRKOFF; bottom_len = 4'd12; bottom_col = 12'h888; end
        else if (status_25 == 3'd3)   begin bottom_str = T_LOCK;   bottom_len = 4'd6;  bottom_col = 12'h0F0; end
        else if (status_25 != 3'd0)   begin bottom_str = T_TRACK;  bottom_len = 4'd8;  bottom_col = 12'h0FF; end
        else                     begin bottom_str = T_NOTGT;  bottom_len = 4'd9;  bottom_col = 12'h888; end

        if (test_sync[1])           begin left_str = T_TEST;   left_len = 4'd9;  left_col = 12'hFF0; end
        else if (armed_sync[1])       begin left_str = T_ARMED;  left_len = 4'd5;  left_col = 12'hF00; end
        else                     begin left_str = T_SAFE;   left_len = 4'd4;  left_col = 12'h0F0; end
    end

    logic [9:0] bottom_x0, bottom_width;
    logic       bottom_txt, left_txt, bottom_bg, bottom_edge;
    assign bottom_width    = {2'b0, bottom_len, 3'b000} + {3'b0, bottom_len, 2'b00};
    assign bottom_x0   = 10'd320 - {3'b0, bottom_len, 2'b00} - {4'b0, bottom_len, 1'b0};
    assign bottom_bg   = (scr_y >= 10'd444) && (scr_y < 10'd472) && (scr_x + 10'd10 >= bottom_x0) && (scr_x < bottom_x0 + bottom_width + 10'd8);
    assign bottom_edge = bottom_bg && (scr_y == 10'd444);

    hud_text txt_bottom (.x(scr_x), .y(scr_y), .x0(bottom_x0),  .y0(10'd451), .str(bottom_str), .len(bottom_len), .on(bottom_txt));
    hud_text txt_left   (.x(scr_x), .y(scr_y), .x0(10'd8), .y0(10'd42),  .str(left_str), .len(left_len), .on(left_txt));

    logic [11:0] hud_color;
    logic        hud_on;
    always_comb begin
        hud_on = 1'b1;
        if (!video_on_d)                          hud_color = 12'h000;
        else if (bottom_txt || bottom_edge)           hud_color = bottom_col;
        else if (bottom_bg)                      hud_color = 12'h000;
        else if (left_txt)                     hud_color = left_col;
        else if (swatch_border)             hud_color = 12'hFFF;
        else if (in_swatch)                 hud_color = swatch_color;
        else if (muzzle_flash)                     hud_color = 12'hFFD;
        else if (fire_ring)                 hud_color = 12'hF60;
        else if (ret_ring || ret_ticks || ret_dot) hud_color = reticle_col;
        else if (in_bar)                    hud_color = bar_fill ? 12'hF80 : 12'h333;
        else if (hud_found && on_centroid)    hud_color = 12'hFFF;
        else if (hud_found && on_bracket)     hud_color = bracket_col;
        else if (oor_frame)                 hud_color = 12'hF00;
        else if (aim_line)                  hud_color = 12'h0AA;
        else if (!in_img_d)                    hud_color = 12'h000;
        else if (show_mask_sync[2] && fb_rdata[16]) hud_color = 12'hF0F;
        else begin
            hud_color    = 12'h000;
            hud_on = 1'b0;
        end
    end

    always_comb begin
        if (hud_on)
            {red, green, blue} = {hud_color[11:8], hud_color[11:8], hud_color[7:4], hud_color[7:4], hud_color[3:0], hud_color[3:0]};
        else
            {red, green, blue} = {fb_rdata[15:11], fb_rdata[15:13],
                                  fb_rdata[10:5],  fb_rdata[10:9],
                                  fb_rdata[4:0],   fb_rdata[4:2]};
    end

    hdmi_tx_v1_0 #(
        .MODE("HDMI"), .C_RED_WIDTH(8), .C_GREEN_WIDTH(8), .C_BLUE_WIDTH(8)
    ) hdmi_i (
        .pix_clk(clk_25), .pix_clkx5(clk_125), .pix_clk_locked(locked), .rst(rst_25),
        .red(red), .green(green), .blue(blue),
        .hsync(hsync_d), .vsync(vsync_d), .vde(video_on_d),
        .aux0_din(4'b0), .aux1_din(4'b0), .aux2_din(4'b0), .ade(1'b0),
        .TMDS_CLK_P(hdmi_tmds_clk_p), .TMDS_CLK_N(hdmi_tmds_clk_n),
        .TMDS_DATA_P(hdmi_tmds_data_p), .TMDS_DATA_N(hdmi_tmds_data_n)
    );

    logic [2:0]  href_sync;
    logic [15:0] frame_count;
    logic [24:0] href_seen;

    always_ff @(posedge Clk) begin
        href_sync <= {href_sync[1:0], cam_href};
        if (rst_100) begin
            frame_count <= '0;
            href_seen   <= '0;
        end else begin
            if (frame_start) frame_count <= frame_count + 1'b1;
            href_seen <= href_sync[2] ? '1 : (href_seen != 0 ? href_seen - 1'b1 : '0);
        end
    end

    assign led[0] = locked;
    assign led[1] = cfg_done;
    assign led[2] = (cam_nacks != 0);
    assign led[3] = found;
    assign led[4] = frame_count[3];
    assign led[5] = (href_seen != 0);
    assign led[6] = sw_sync[0];
    assign led[7] = test_mode ? test_reload : (turret_status == 3'd3);
    assign led[8] = test_mode ? test_firing : (turret_status == 3'd4);
    assign led[9]  = tilt_flip;
    assign led[10] = pan_flip;
    assign led[11] = test_mode;

    logic [7:0]  size_disp;
    assign size_disp = (target_size[16:12] != 0) ? 8'hFF : target_size[11:4];

    logic [15:0] hexA_val, hexB_val;
    always_comb begin
        if (sw_sync[5]) begin
            hexA_val = {cfg_status, lines_per_frame};
            hexB_val = frame_count;
        end else begin
            hexA_val = {(found ? 4'hF : 4'h0), 3'b000, cx};
            hexB_val = {cy, size_disp};
        end
    end

    logic [7:0] num_segA, num_segB, word_segA, word_segB;
    logic [3:0] num_gridA, num_gridB, word_gridA, word_gridB;

    hex_driver hexA (
        .clk(Clk), .reset(rst_100),
        .in({hexA_val[15:12], hexA_val[11:8], hexA_val[7:4], hexA_val[3:0]}),
        .hex_seg(num_segA), .hex_grid(num_gridA)
    );

    hex_driver hexB (
        .clk(Clk), .reset(rst_100),
        .in({hexB_val[15:12], hexB_val[11:8], hexB_val[7:4], hexB_val[3:0]}),
        .hex_seg(num_segB), .hex_grid(num_gridB)
    );

    status_display #(.SEG_LOW(1'b1), .GRID_LOW(1'b1), .REV(1'b0)) u_disp (
        .clk(Clk), .status(turret_status),
        .hex_segA(word_segA), .hex_gridA(word_gridA),
        .hex_segB(word_segB), .hex_gridB(word_gridB)
    );

    logic show_numbers;
    assign show_numbers = sw_sync[5] | sw_sync[12];
    assign hex_segA  = show_numbers ? num_segA  : word_segA;
    assign hex_gridA = show_numbers ? num_gridA : word_gridA;
    assign hex_segB  = show_numbers ? num_segB  : word_segB;
    assign hex_gridB = show_numbers ? num_gridB : word_gridB;

endmodule
