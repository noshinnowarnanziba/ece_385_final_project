`timescale 1ns / 1ps
//------------------------------------------------------------------------------
// cam_test_top.sv  -  ECE 385 Final Project (Vision Tracking Turret)
//
// Camera + hardware target detection, no MicroBlaze.
//   OV7670 -> capture (100 MHz oversampled) -> 320x240 frame buffer -> HDMI
//                    \-> color_classify -> target_tracker -> box/centroid HUD
//
// Port names Clk / reset_rtl_0 / uart_* / hdmi_* match the Lab 7 XDC.
// Camera, hex, LED and switch pins are in final_project_pins.xdc.
//
// CONTROLS
//   BTN0 (reset_rtl_0) : reset everything
//   BTN1               : re-run camera register setup (needed after SW4/6/7)
//   BTN2               : flip tilt direction (LED9 on = flipped)
//   BTN3               : flip pan direction  (LED10 on = flipped)
//   SW0     : ARM / SAFETY - nothing shoots (flywheel, pusher) unless up
//   SW1     : tracking on (tilt + pan follow the target)
//   SW2     : show mask - paint every pixel the FPGA thinks is target magenta
//   SW3     : loose threshold (catches more of the target, and more background)
//   SW4     : camera's own color bars             (press BTN1)
//   SW5     : hex displays show camera diagnostics
//   SW6     : turn mirroring OFF (mirrored is the default)  (press BTN1)
//   SW7     : flip image upside down              (press BTN1)
//   SW9 SW8 : target color  00 = red, 01 = green, 10 = blue, 11 = dark
//   SW12    : hex displays show target numbers
//   SW10    : (normal mode) lock onto ANY red object, moving or not.
//             Down (default) = only lock onto something that MOVES, then stay
//             on it and ignore other red objects; lost after ~0.5 s missing
//
// TEST MODE (SW15 up): camera no longer drives the turret, LED11 on
//   SW10 : tilt servo sweeps up/down          (off = parked at centre)
//   SW11 : pan servo sweeps left/right        (off = parked at centre)
//   SW13 : pusher strokes every 0.6 s (slow)  (needs SW0 up)
//   SW14 : flywheel spins                     (needs SW0 up)
//   SW12 : REAL fire cycle, repeating: spin 1 s -> 1 push -> reload 3 s
//          (needs SW0 up; LED8 = spin/burst, LED7 = reloading)
//   SW9 SW8 : pusher push end  00 =  500us 01 =  700us 10 = 1000us 11 = 1300us
//   SW7 SW6 : pusher rest end  00 = 2500us 01 = 2300us 10 = 2100us 11 = 1950us
//   all four up (+SW0) = everything moving at once
//
// TURRET (SW15 down = normal): tilt (turret_ctrl) + pan (pan_ctrl), auto-fire
//   SERVO0 = tilt servo, SERVO1 = pusher servo, SERVO2 = flywheel MOSFET gates,
//   SERVO3 = pan servo
//
// SCREEN
//   top-left square = color being detected (black = DARK mode)
//   crosshair = screen center (where the turret aims):
//               cyan = normal, green = LOCKEd, red = FIrE
//   green box      = target bounding box, red cross = target centroid
//
// HEX DISPLAYS  (SW5 = 0, SW12 = 0): status word from status_display
//   SEArCH / dEtEct / trAcIng / LOCKEd / FIrE / rELOAd
// HEX DISPLAYS  (SW12 = 1, target info)
//   left  (A): [F if target found, else 0][centroid X, 3 hex digits 000-13F]
//   right (B): [centroid Y, 2 hex digits 00-EF][target size = pixels/16]
// HEX DISPLAYS  (SW5 = 1, camera diagnostics, overrides SW12)
//   left  (A): [setup status D/E][lines per frame] -> expect "D1E0" (480 lines)
//   right (B): frame counter (about 15 per second)
//
// LEDS
//   LED0 clocks locked, LED1 camera setup done, LED2 camera NACK (wiring!),
//   LED3 TARGET FOUND, LED4 blinks with frames, LED5 HREF seen,
//   LED6 armed, LED7 locked, LED8 firing, LED9 tilt flipped, LED10 pan flipped,
//   LED11 TEST MODE
//------------------------------------------------------------------------------
module cam_test_top #(
    // 0 = pan + tilt servos switched off (no signal) for pusher/flywheel tests;
    //     camera, detection, lock-on and firing all still work
    parameter bit PANTILT_EN = 1
) (
    input  logic        Clk,              // 100 MHz
    input  logic        reset_rtl_0,      // BTN0, active high
    input  logic        btn1,             // BTN1: redo camera config
    input  logic        btn2,             // BTN2: flip tilt direction
    input  logic        btn3,             // BTN3: flip pan direction
    input  logic [15:0] sw,

    // turret (Urbana servo header, SIG row)
    output logic        servo_tilt,       // S0: tilt servo (DS3218)
    output logic        servo_push,       // S1: pusher servo (MG90S)
    output logic        fly_gate,         // S2: flywheel MOSFET gates (1 kHz PWM)
    output logic        servo_pan,        // S3: pan servo

    // OV7670 camera
    input  logic        cam_pclk,
    input  logic        cam_href,
    input  logic        cam_vsync,
    input  logic [7:0]  cam_d,
    output logic        cam_xclk,
    output logic        cam_scl,
    inout  wire         cam_sda,
    // camera RESET is now wired to 3V3 and PWDN to GND on the board;
    // their old pins (JB9 K16, JB10 J16) drive the stepper pusher instead
    output logic        step_a,           // JB9  -> ULN2003 IN1 (+ 74HC04 -> IN3)
    output logic        step_b,           // JB10 -> ULN2003 IN2 (+ 74HC04 -> IN4)

    // debug
    output logic [7:0]  hex_segA,
    output logic [3:0]  hex_gridA,
    output logic [7:0]  hex_segB,
    output logic [3:0]  hex_gridB,
    output logic [11:0] led,

    // unused here, kept so the Lab 7 XDC matches
    input  logic        uart_rtl_0_rxd,
    output logic        uart_rtl_0_txd,

    // HDMI
    output logic        hdmi_tmds_clk_n,
    output logic        hdmi_tmds_clk_p,
    output logic [2:0]  hdmi_tmds_data_n,
    output logic [2:0]  hdmi_tmds_data_p
);
    assign uart_rtl_0_txd = 1'b1;   // UART idle

    //--------------------------------------------------------------------------
    // Clocks and resets
    //--------------------------------------------------------------------------
    logic clk_25, clk_125, locked;
    logic [2:0] rst100_s, rst25_s;
    logic rst_100, rst_25;

    clk_gen clocks (
        .clk_100(Clk), .reset(reset_rtl_0),
        .clk_25(clk_25), .clk_125(clk_125), .locked(locked)
    );

    always_ff @(posedge Clk)    rst100_s <= {rst100_s[1:0], reset_rtl_0 | ~locked};
    always_ff @(posedge clk_25) rst25_s  <= {rst25_s[1:0],  reset_rtl_0 | ~locked};
    assign rst_100 = rst100_s[2];
    assign rst_25  = rst25_s[2];

    // Camera XCLK = 12.5 MHz (clk_25 / 2), sent out through an ODDR -> 15 fps.
    // Slower camera clock = slower PCLK = much more margin on jumper wires,
    // and lets the 100 MHz clock sample PCLK ~8 times per period.
    logic xclk_div = 1'b0;
    always_ff @(posedge clk_25) xclk_div <= ~xclk_div;
    ODDR #(.DDR_CLK_EDGE("SAME_EDGE"), .INIT(1'b0), .SRTYPE("SYNC")) xclk_oddr (
        .Q(cam_xclk), .C(clk_25), .CE(1'b1), .D1(xclk_div), .D2(xclk_div), .R(1'b0), .S(1'b0)
    );

    //--------------------------------------------------------------------------
    // Switches / button into the 100 MHz domain
    //--------------------------------------------------------------------------
    logic [15:0] sw_s1, sw_s;
    logic [2:0] btn1_s, btn2_s, btn3_s;
    logic btn1_db, btn2_db, btn3_db;
    debounce db1 (.clk(Clk), .in(btn1), .out(btn1_db));
    debounce db2 (.clk(Clk), .in(btn2), .out(btn2_db));
    debounce db3 (.clk(Clk), .in(btn3), .out(btn3_db));
    logic       tilt_flip;              // BTN2 toggles, LED9 shows it
    logic       pan_flip;                // BTN3 toggles, LED10 shows it
    logic       restart;
    always_ff @(posedge Clk) begin
        sw_s1  <= sw;
        sw_s   <= sw_s1;
        // debounced: a raw press bounces and counted as several presses
        btn1_s <= {btn1_s[1:0], btn1_db};
        btn2_s <= {btn2_s[1:0], btn2_db};
        btn3_s <= {btn3_s[1:0], btn3_db};
        if (rst_100)                       tilt_flip <= 1'b0;
        else if (btn2_s[1] & ~btn2_s[2])   tilt_flip <= ~tilt_flip;   // BTN2 press
        if (rst_100)                       pan_flip  <= 1'b0;
        else if (btn3_s[1] & ~btn3_s[2])   pan_flip  <= ~pan_flip;    // BTN3 press
    end
    // BTN1: redo camera setup in normal mode; in TEST mode it is one pusher stroke
    logic btn1_press;
    assign btn1_press = btn1_s[1] & ~btn1_s[2];       // rising edge
    assign restart    = btn1_press & ~sw_s[15];

    //--------------------------------------------------------------------------
    // Camera register setup over SCCB
    //--------------------------------------------------------------------------
    logic scl, sda_drive_low, cfg_done;
    logic cam_rst_unused, cam_pwdn_unused;
    logic [7:0] nack_count;
    logic [3:0] cfg_status;

    ov7670_config config_i (
        .clk(Clk), .reset(rst_100), .restart(restart),
        .test_bars(sw_s[4]), .mirror(~sw_s[6]), .vflip(sw_s[7]),
        .tune(5'b00000),                  // extra quality groups off = the "green" look chosen on the board
        .cam_rst_n(cam_rst_unused), .cam_pwdn(cam_pwdn_unused),   // pins now hard-wired
        .scl(scl), .sda_drive_low(sda_drive_low), .sda_in(cam_sda),
        .done(cfg_done), .nack_count(nack_count), .status(cfg_status)
    );

    assign cam_scl = scl;                              // push-pull
    assign cam_sda = sda_drive_low ? 1'b0 : 1'bz;      // open drain

    //--------------------------------------------------------------------------
    // Pixel capture (100 MHz domain, PCLK is sampled, not used as a clock)
    //--------------------------------------------------------------------------
    logic        fb_we;
    logic [16:0] fb_waddr, fb_raddr;
    logic [15:0] cap_wdata;
    logic [16:0] fb_wdata, fb_rdata;       // {mask bit, RGB565}
    logic [11:0] lines_per_frame, bytes_per_line;
    logic        pix_valid, frame_start, pclk_tick;
    logic [8:0]  pix_x;
    logic [7:0]  pix_y;
    logic [15:0] pix_raw;

    ov7670_capture capture_i (
        .clk(Clk),
        .pclk(cam_pclk), .d(cam_d), .href(cam_href), .vsync(cam_vsync),
        .gray_mode(1'b0), .byte_sel(1'b0),
        .we(fb_we), .waddr(fb_waddr), .wdata(cap_wdata),
        .pix_valid(pix_valid), .pix_x(pix_x), .pix_y(pix_y), .pix_raw(pix_raw),
        .frame_start(frame_start), .pclk_tick(pclk_tick),
        .lines_per_frame(lines_per_frame), .bytes_per_line(bytes_per_line)
    );

    //--------------------------------------------------------------------------
    // Detection (100 MHz domain, streaming)
    //--------------------------------------------------------------------------
    logic        hit;
    logic        found;
    logic [8:0]  box_x0, box_x1, cx;
    logic [7:0]  box_y0, box_y1, cy;
    logic [16:0] tgt_count;
    logic        result_toggle;

    color_classify classify_i (
        .rgb565(pix_raw), .target_sel(sw_s[9:8]), .loose(sw_s[3]), .hit(hit)
    );

    target_tracker #(.RUN(3), .MIN_PIXELS(25)) tracker_i (
        .clk(Clk), .reset(rst_100),
        .frame_start(frame_start), .pix_valid(pix_valid),
        .pix_x(pix_x), .pix_y(pix_y), .hit(hit),
        .acq_any(sw_s[10] & ~sw_s[15]),        // SW10: lock onto any red blob (old way)
        .found(found),
        .box_x0(box_x0), .box_x1(box_x1), .box_y0(box_y0), .box_y1(box_y1),
        .cx(cx), .cy(cy), .count(tgt_count), .result_toggle(result_toggle)
    );

    //--------------------------------------------------------------------------
    // Turret: tracker result -> tilt servo, pusher, flywheels (100 MHz)
    //
    // target_tracker already runs on this 100 MHz clock (the capture block
    // oversamples PCLK), so found/cy need no clock-domain crossing.
    // found/cx/cy are once-per-frame result registers: they change only when
    // result_toggle flips (about 26 clocks after the VSYNC rising edge, when the
    // centroid dividers finish) and then hold for the whole next frame.
    // frame_tick = the clock right after that flip, so turret_ctrl always
    // samples the brand-new, stable result.
    //--------------------------------------------------------------------------
    logic       tog_d, frame_tick;
    logic [2:0] status;

    // registered: 1 clock after the flip, so turret_ctrl's pipelined tilt
    // math (nt_q) has already seen the new cy
    always_ff @(posedge Clk) begin
        tog_d      <= result_toggle;
        frame_tick <= (result_toggle != tog_d);
    end

    // CAMERA IS MOUNTED SIDEWAYS (the HDMI picture is rotated 90 deg to look
    // upright), so real-world UP/DOWN = camera COLUMN (cx, 0..319) and
    // real-world LEFT/RIGHT = camera ROW (cy, 0..239).
    //   tilt follows cx; BTN2 flips the direction (mirrors cx), LED9 = flipped
    //   pan  follows cy; BTN3 flips the direction (mirrors cy), LED10 = flipped
    //   x_ok: target also centred left/right - only fire when it is actually
    //         in front of the barrel (pan brings it there)
    localparam int SIDE_TOL = 35;           // px, same as turret_ctrl LOCK_TOL
    logic [9:0] tilt_pos, pan_pos;
    logic       x_ok;
    assign tilt_pos = tilt_flip ? (10'd319 - {1'b0, cx}) : {1'b0, cx};
    // default direction reversed after board test (target left -> panned right)
    assign pan_pos  = pan_flip  ? {2'b0, cy} : (10'd239 - {2'b0, cy});
    assign x_ok     = (cy > 8'd120 ? cy - 8'd120 : 8'd120 - cy) < SIDE_TOL;

    // TEST MODE (SW15): manual patterns instead of the camera-driven turret
    logic test_mode;
    assign test_mode = sw_s[15];

    logic c_tilt, c_push, c_fly, c_pan;     // camera-driven (normal)
    logic t_tilt, t_push, t_fly, t_pan;     // test patterns
    logic t_firing, t_reload;               // fire-cycle test state (LEDs)
    logic t_cyc_push, c_push_on;            // "push now" from test cycle / turret_ctrl

    // PUSHER CALIBRATION (test mode only): pick the stroke ends with switches
    //   SW9 SW8 push end : 00 =  500 us  01 =  700 us  10 = 1000 us  11 = 1300 us
    //   SW7 SW6 rest end : 00 = 2500 us  01 = 2300 us  10 = 2100 us  11 = 1950 us
    // all down = push 500 / rest 2500 = the values turret_ctrl uses
    logic [17:0] cal_fire, cal_rest;
    always_comb begin
        case (sw_s[9:8])
            2'b00: cal_fire = 18'd50_000;
            2'b01: cal_fire = 18'd70_000;
            2'b10: cal_fire = 18'd100_000;
            default: cal_fire = 18'd130_000;
        endcase
        case (sw_s[7:6])
            2'b00: cal_rest = 18'd250_000;
            2'b01: cal_rest = 18'd230_000;
            2'b10: cal_rest = 18'd210_000;
            default: cal_rest = 18'd195_000;
        endcase
    end

    turret_test u_test (
        .clk(Clk),
        .en_tilt(sw_s[10]), .en_pan(sw_s[11]),
        .en_push(sw_s[13] & sw_s[0]),       // shooting parts need SW0 (safety)
        .en_fly (sw_s[14] & sw_s[0]),
        .en_cycle(sw_s[12] & sw_s[0]),      // real spin->burst->reload cycle
        .cyc_firing(t_firing), .cyc_reload(t_reload), .cyc_push(t_cyc_push),
        .rest_w(cal_rest), .fire_w(cal_fire),     // pusher stops picked by SW6-9
        .tilt_pwm(t_tilt), .pan_pwm(t_pan), .push_pwm(t_push), .fly_on(t_fly)
    );

    pan_ctrl #(
        .IMG_W(240),                      // pan axis = camera rows 0..239, centre 120
        .GAIN(30)                         // same speed as tilt at 15 fps
    ) u_pan (
        .clk(Clk), .track_en(sw_s[1]),
        .frame_tick(frame_tick),
        .obj_valid(found), .obj_x(pan_pos),
        .pan_pwm(c_pan)
    );

    assign servo_tilt = !PANTILT_EN ? 1'b0 : test_mode ? t_tilt : c_tilt;
    // pan now on SERVO1 (L17): registered so the pin only ever sees a clean PWM
    always_ff @(posedge Clk)
        servo_pan <= !PANTILT_EN ? 1'b0 : test_mode ? t_pan : c_pan;
    assign servo_push = 1'b0;   // SERVO3 (M14): suspected bad header, no signal at all

    //--------------------------------------------------------------------------
    // STEPPER PUSHER (28BYJ-48 on JB9/JB10)
    //   one push = turn n_steps FORWARD and stop (no return; next push
    //   continues the same way: 2 x 180 deg = one full turn)
    //   SW9 SW8 stroke: 00 = 180 deg  01 = 90 deg  10 = 45 deg  11 = 360 deg
    //   TEST mode: SW13+SW0 spin continuously (SW7 up = reverse)
    //              BTN1+SW0 one push,  SW12+SW0 spin wheels -> push -> reload
    //   NORMAL   : every time turret_ctrl fires, one push
    //   flywheels stay on while the stepper is pushing forward
    //--------------------------------------------------------------------------
    logic [11:0] step_n;
    always_comb begin
        case (sw_s[9:8])
            2'b00:   step_n = 12'd1024;    // 180 deg (default)
            2'b01:   step_n = 12'd512;     //  90 deg
            2'b10:   step_n = 12'd256;     //  45 deg
            default: step_n = 12'd2048;    // 360 deg
        endcase
    end

    logic t_cyc_d, c_push_d;
    logic step_go, step_busy, step_fwd;
    always_ff @(posedge Clk) begin
        t_cyc_d  <= t_cyc_push;
        c_push_d <= c_push_on;
    end
    assign step_go = test_mode ? (sw_s[0] & (btn1_press | (t_cyc_push & ~t_cyc_d)))
                               : (c_push_on & ~c_push_d);

    stepper_pusher u_step (
        .clk(Clk), .go(step_go),
        .spin(test_mode & sw_s[13] & sw_s[0]), .spin_rev(sw_s[7]),
        .slow(test_mode & sw_s[6]),          // SW6 (test): 0.5 s per step diagnostic
        .n_steps(step_n),
        .a(step_a), .b(step_b), .busy(step_busy), .fwd(step_fwd)
    );

    assign fly_gate = test_mode ? (t_fly | (sw_s[12] & sw_s[0] & step_fwd))
                                : (c_fly | (sw_s[0] & step_fwd));

    turret_ctrl #(
        .IMG_H(320),                      // tilt axis = camera columns 0..319, centre 160
        // camera runs 15 fps: turret_ctrl default per-frame numbers
        // (tilt speed, 10 frames = 0.67 s to lock, 8 px/frame = moving)
        .GAIN(30),
        .LOCK_N(3),
        .MOVE_TH(8),
        .TILT_DIR(1'b0)                   // direction now set live with BTN2
    ) u_ctrl (
        .clk(Clk), .arm(sw_s[0] & ~test_mode), .track_en(sw_s[1]),
        .frame_tick(frame_tick),
        .obj_valid(found), .obj_y(tilt_pos), .x_ok(x_ok),
        .tilt_pwm(c_tilt), .push_pwm(c_push), .push_on(c_push_on), .fly_on(c_fly),
        .status(status)
    );

    // store the raw hit as a 13th bit so the screen can show the mask
    assign fb_wdata = {hit, cap_wdata};

    frame_buffer #(.WIDTH(17)) fb_i (
        .wclk(Clk), .we(fb_we), .waddr(fb_waddr), .wdata(fb_wdata),
        .rclk(clk_25), .raddr(fb_raddr), .rdata(fb_rdata)
    );

    //--------------------------------------------------------------------------
    // Bring the per-frame results into the 25 MHz HDMI domain.
    // The tracker flips result_toggle AFTER the values are stable; we copy the
    // whole set when we see the flip, so the box never mixes two frames.
    //--------------------------------------------------------------------------
    (* ASYNC_REG = "TRUE" *) logic [2:0] tog_s;
    logic        d_found;
    logic [8:0]  d_x0, d_x1, d_cx;
    logic [7:0]  d_y0, d_y1, d_cy;

    always_ff @(posedge clk_25) begin
        tog_s <= {tog_s[1:0], result_toggle};
        if (rst_25) begin
            d_found <= 1'b0;
        end else if (tog_s[2] != tog_s[1]) begin
            d_found <= found;
            d_x0 <= box_x0;  d_x1 <= box_x1;
            d_y0 <= box_y0;  d_y1 <= box_y1;
            d_cx <= cx;      d_cy <= cy;
        end
    end

    //--------------------------------------------------------------------------
    // HDMI output + HUD overlay (25 MHz domain)
    //--------------------------------------------------------------------------
    logic       hs, vs, de;
    logic [9:0] draw_x, draw_y;
    logic       hs_d, vs_d, de_d;
    logic [9:0] x_d, y_d;
    logic [7:0] red, green, blue;
    logic [2:0] sw25_mask;
    logic [1:0] sw25_sel1, sw25_sel;     // target color, for the on-screen swatch
    logic [2:0] lock25, fire25;          // turret state, for the crosshair color

    video_timing timing_i (
        .clk(clk_25), .reset(rst_25),
        .hs(hs), .vs(vs), .de(de), .x(draw_x), .y(draw_y)
    );

    // DISPLAY ROTATED 90 deg CLOCKWISE (display only - detection, tracking and
    // the frame buffer still use normal camera coordinates).
    // Rotated image is 240 wide x 320 tall; scaled 1.5x -> 360x480, centred
    // on the 640x480 screen at x = 140..499 (black bars left and right).
    //   screen (X,Y) -> rotated pixel u = (X-140)*2/3, v = Y*2/3
    //   clockwise:     camera column sx = v, camera row sy = 239 - u
    // k*2/3 is done as (k*1366)>>11, exact (floor) for k < 480.
    localparam logic [9:0] IMG_X0 = 10'd140, IMG_X1 = 10'd500;
    logic        in_img, img_d;
    logic [9:0]  kx;
    logic [20:0] u_m, v_m;
    logic [7:0]  rot_u;                   // 0..239
    logic [8:0]  rot_v;                   // 0..319
    logic [7:0]  src_y;
    assign in_img = (draw_x >= IMG_X0) && (draw_x < IMG_X1);
    assign kx     = draw_x - IMG_X0;
    assign u_m    = kx * 11'd1366;
    assign v_m    = draw_y * 11'd1366;
    assign rot_u  = u_m[18:11];
    assign rot_v  = v_m[19:11];
    assign src_y  = 8'd239 - rot_u;
    // src_y*320 + src_x == src_y*256 + src_y*64 + src_x
    assign fb_raddr = {1'b0, src_y, 8'b0} + {3'b0, src_y, 6'b0} + {8'b0, rot_v};

    // delay sync/position by one clock to line up with the BRAM read
    always_ff @(posedge clk_25) begin
        hs_d <= hs;  vs_d <= vs;  de_d <= de;
        x_d  <= draw_x;
        y_d  <= draw_y;
        img_d <= in_img;
        sw25_mask <= {sw25_mask[1:0], sw[2]};
        sw25_sel1 <= sw[9:8];
        sw25_sel  <= sw25_sel1;
        lock25    <= {lock25[1:0], (status == 3'd3)};
        fire25    <= {fire25[1:0], (status == 3'd4)};
    end

    // 24x24 swatch in the top-left corner showing the color being hunted,
    // with a 2-pixel white border (DARK mode = black square)
    logic in_swatch, swatch_border;
    logic [11:0] swatch_color;
    assign in_swatch     = (x_d >= 10'd8) && (x_d < 10'd32) && (y_d >= 10'd8) && (y_d < 10'd32);
    assign swatch_border = in_swatch && ((x_d < 10'd10) || (x_d >= 10'd30) || (y_d < 10'd10) || (y_d >= 10'd30));
    always_comb begin
        case (sw25_sel)
            2'b00:   swatch_color = 12'hF00;
            2'b01:   swatch_color = 12'h0F0;
            2'b10:   swatch_color = 12'h00F;
            default: swatch_color = 12'h000;
        endcase
    end

    // target box/centroid in ROTATED screen coordinates:
    //   camera row y -> screen X = 140 + 1.5*(239 - y)
    //   camera col x -> screen Y = 1.5*x
    logic [7:0] ry0, ry1, rcy;            // 239 - camera row
    assign ry0 = 8'd239 - d_y1;           // bottom row of box -> left edge
    assign ry1 = 8'd239 - d_y0;           // top row of box    -> right edge
    assign rcy = 8'd239 - d_cy;
    logic [9:0] bx0, bx1, by0, by1, ccx, ccy;
    assign bx0 = IMG_X0 + {2'b0, ry0} + {3'b0, ry0[7:1]};
    assign bx1 = IMG_X0 + {2'b0, ry1} + {3'b0, ry1[7:1]} + 10'd1;
    assign by0 = {1'b0, d_x0} + {2'b0, d_x0[8:1]};
    assign by1 = {1'b0, d_x1} + {2'b0, d_x1[8:1]} + 10'd1;
    assign ccx = IMG_X0 + {2'b0, rcy} + {3'b0, rcy[7:1]};
    assign ccy = {1'b0, d_cx} + {2'b0, d_cx[8:1]};

    logic in_box, on_box, on_centroid, crosshair;
    assign in_box = (x_d >= bx0) && (x_d <= bx1) && (y_d >= by0) && (y_d <= by1);
    // 2-pixel thick outline
    assign on_box = in_box && ((x_d <= bx0 + 1) || (x_d + 1 >= bx1) ||
                               (y_d <= by0 + 1) || (y_d + 1 >= by1));
    // small cross at the centroid, arms 8 px long
    assign on_centroid = ((y_d == ccy || y_d == ccy + 1) && (x_d + 8 >= ccx) && (x_d <= ccx + 9)) ||
                         ((x_d == ccx || x_d == ccx + 1) && (y_d + 8 >= ccy) && (y_d <= ccy + 9));
    // fixed aim crosshair at screen center, with a gap in the middle
    assign crosshair = (((y_d == 10'd239) || (y_d == 10'd240)) &&
                        (x_d >= 10'd300) && (x_d <= 10'd340) && !(x_d >= 10'd316 && x_d <= 10'd323)) ||
                       (((x_d == 10'd319) || (x_d == 10'd320)) &&
                        (y_d >= 10'd220) && (y_d <= 10'd260) && !(y_d >= 10'd236 && y_d <= 10'd243));

    // HUD / background color in RGB444 (hud_on = 0 -> show the camera pixel)
    logic [11:0] hud;
    logic        hud_on;
    always_comb begin
        hud_on = 1'b1;
        if (!de_d)
            hud = 12'h000;
        else if (swatch_border)
            hud = 12'hFFF;                          // white frame around swatch
        else if (in_swatch)
            hud = swatch_color;                     // what we're looking for
        else if (d_found && on_centroid)
            hud = 12'hF00;                          // red: centroid
        else if (d_found && on_box)
            hud = 12'h0F0;                          // green: bounding box
        else if (crosshair)
            hud = fire25[2] ? 12'hF00 :             // red: firing
                  lock25[2] ? 12'h0F0 :             // green: locked
                              12'h0FF;              // cyan: normal
        else if (!img_d)
            hud = 12'h000;                          // black bars beside the rotated image
        else if (sw25_mask[2] && fb_rdata[16])
            hud = 12'hF0F;                          // magenta: mask
        else begin
            hud    = 12'h000;
            hud_on = 1'b0;
        end
    end

    // 8 bits per color to HDMI. HUD nibbles are doubled (F -> FF); camera
    // RGB565 is stretched by repeating its top bits (5'h1F -> 8'hFF).
    always_comb begin
        if (hud_on)
            {red, green, blue} = {hud[11:8], hud[11:8], hud[7:4], hud[7:4], hud[3:0], hud[3:0]};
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
        .hsync(hs_d), .vsync(vs_d), .vde(de_d),
        .aux0_din(4'b0), .aux1_din(4'b0), .aux2_din(4'b0), .ade(1'b0),
        .TMDS_CLK_P(hdmi_tmds_clk_p), .TMDS_CLK_N(hdmi_tmds_clk_n),
        .TMDS_DATA_P(hdmi_tmds_data_p), .TMDS_DATA_N(hdmi_tmds_data_n)
    );

    //--------------------------------------------------------------------------
    // Debug: frame counter, LEDs, hex displays (100 MHz domain)
    //--------------------------------------------------------------------------
    logic [2:0]  href_s;
    logic [15:0] frame_count;
    logic [24:0] href_seen;      // stretches HREF activity so the LED is visible

    always_ff @(posedge Clk) begin
        href_s <= {href_s[1:0], cam_href};
        if (rst_100) begin
            frame_count <= '0;
            href_seen   <= '0;
        end else begin
            if (frame_start) frame_count <= frame_count + 1'b1;
            href_seen <= href_s[2] ? '1 : (href_seen != 0 ? href_seen - 1'b1 : '0);
        end
    end

    assign led[0] = locked;
    assign led[1] = cfg_done;
    assign led[2] = (nack_count != 0);
    assign led[3] = found;
    assign led[4] = frame_count[3];        // toggles every 8 frames
    assign led[5] = (href_seen != 0);
    assign led[6] = sw_s[0];                // armed
    assign led[7] = test_mode ? t_reload : (status == 3'd3);  // locked / spinning up (test: reloading)
    assign led[8] = test_mode ? t_firing : (status == 3'd4);  // firing (test: spin+burst)
    assign led[9]  = tilt_flip;             // BTN2: tilt direction flipped
    assign led[10] = pan_flip;              // BTN3: pan direction flipped
    assign led[11] = test_mode;             // SW15: test mode

    logic [7:0]  size_disp;
    assign size_disp = (tgt_count[16:12] != 0) ? 8'hFF : tgt_count[11:4];  // pixels/16, max FF

    // numbers mode: SW5 = camera diagnostics, SW12 = target info
    logic [15:0] hexA_val, hexB_val;
    always_comb begin
        if (sw_s[5]) begin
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

    // status word. hex_driver is active-low with in[0] = leftmost digit and
    // gfedcba segment order, which matches SEG_LOW=1, GRID_LOW=1, REV=0.
    status_display #(.SEG_LOW(1'b1), .GRID_LOW(1'b1), .REV(1'b0)) u_disp (
        .clk(Clk), .status(status),
        .hex_segA(word_segA), .hex_gridA(word_gridA),
        .hex_segB(word_segB), .hex_gridB(word_gridB)
    );

    logic show_numbers;
    assign show_numbers = sw_s[5] | sw_s[12];
    assign hex_segA  = show_numbers ? num_segA  : word_segA;
    assign hex_gridA = show_numbers ? num_gridA : word_gridA;
    assign hex_segB  = show_numbers ? num_segB  : word_segB;
    assign hex_gridB = show_numbers ? num_gridB : word_gridB;

endmodule
