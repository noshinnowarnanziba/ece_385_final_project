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
//   SW14 SW13 : AIM OFFSET (barrel is right of the camera): 00 = 24 px (default)
//               01 = 12 px, 10 = 40 px, 11 = none.  SW11: offset to the other side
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
//   SERVO0 = tilt servo, SERVO1 = pan servo, SERVO2 = flywheel MOSFET gates,
//   SERVO3 = unused; stepper pusher on JB9/JB10
//
// SCREEN
//   top-left square = color being detected (black = DARK mode)
//   reticle   = AIM POINT (where the barrel hits, right of centre), with a
//               dashed aim line; flash + shockwave on FIRE, bar on RELOAD
//               cyan = tracking, green = locked, orange = spinning up, red = fire
//   bottom text = NO TARGET / TRACKING / LOCKED / FIRE / RELOADING / OUT OF RANGE
//   left text   = SAFE / ARMED / TEST MODE;  red blinking frame = out of range
//   corner brackets = target (yellow tracking, green locked, red out of range)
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
    parameter bit PANTILT_EN = 1,
    // optional features (each bitstream variant turns some of them off)
    parameter bit EN_MULTI   = 1,   // second target box + shoot each target once
    parameter bit EN_SHAPE   = 1,   // traced outline + CIRCLE/SQUARE/TRIANGLE label
    parameter bit EN_HITMISS = 1,   // HIT / MISS after each shot
    parameter bit EN_SEARCH  = 1    // slow search sweep when the target is lost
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
    logic        tgt_tracking, found2, switch_tgt;
    logic [8:0]  box2_x0, box2_x1;
    logic [7:0]  box2_y0, box2_y1;
    logic        trk_v, trk_acc;
    logic [8:0]  trk_x;
    logic [7:0]  trk_y;
    logic [7:0]  src_y;                   // HDMI read position (camera row / column)
    logic [8:0]  rot_v;

    color_classify classify_i (
        .rgb565(pix_raw), .target_sel(sw_s[9:8]), .loose(sw_s[3]), .hit(hit)
    );

    target_tracker #(.RUN(3), .MIN_PIXELS(25)) tracker_i (
        .clk(Clk), .reset(rst_100),
        .frame_start(frame_start), .pix_valid(pix_valid),
        .pix_x(pix_x), .pix_y(pix_y), .hit(hit),
        .acq_any(sw_s[10] & ~sw_s[15]),        // SW10: lock onto any red blob (old way)
        .switch_tgt(switch_tgt),
        .found(found),
        .box_x0(box_x0), .box_x1(box_x1), .box_y0(box_y0), .box_y1(box_y1),
        .cx(cx), .cy(cy), .count(tgt_count), .tracking(tgt_tracking),
        .found2(found2),
        .box2_x0(box2_x0), .box2_x1(box2_x1), .box2_y0(box2_y0), .box2_y1(box2_y1),
        .result_toggle(result_toggle),
        .px_valid(trk_v), .px_acc(trk_acc), .px_x(trk_x), .px_y(trk_y)
    );

    // outline of the tracked target, for the screen
    logic outline_on;
    shape_outline #(.RUN(3)) outline_i (
        .clk(Clk), .frame_start(frame_start),
        .v(trk_v), .acc(trk_acc), .x(trk_x), .y(trk_y),
        .clk25(clk_25), .rd_row(src_y), .rd_col(rot_v), .on(outline_on)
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
    logic       tog_d, tick0, frame_tick;
    logic [2:0] status;

    // frame_tick comes 2 clocks after the flip: clock 1 registers the aim
    // positions below (pan_pos/tilt_pos/x_ok), clock 2 lets the controllers'
    // pipelined math (nt_q) see them
    always_ff @(posedge Clk) begin
        tog_d      <= result_toggle;
        tick0      <= (result_toggle != tog_d);
        frame_tick <= tick0;
    end

    // CAMERA IS MOUNTED SIDEWAYS (the HDMI picture is rotated 90 deg to look
    // upright), so real-world UP/DOWN = camera COLUMN (cx, 0..319) and
    // real-world LEFT/RIGHT = camera ROW (cy, 0..239).
    //   tilt follows cx; BTN2 flips the direction (mirrors cx), LED9 = flipped
    //   pan  follows cy; BTN3 flips the direction (mirrors cy), LED10 = flipped
    //   x_ok: target also centred left/right - only fire when it is actually
    //         in front of the barrel (pan brings it there)
    localparam int SIDE_TOL = 35;           // px, same as turret_ctrl LOCK_TOL

    // AIM OFFSET (parallax): the barrel sits ~10 cm to the RIGHT of the camera,
    // so centring the target in the camera made every dart land ~10 cm right.
    // Instead the turret now brings the target to an AIM POINT right of the
    // image centre (camera row aim_cy = 120 - aim_off = right side of the
    // rotated screen). ~25 px matches 10 cm at about 1-1.5 m.
    //   normal mode SW14 SW13: 00 = 24 px  01 = 12 px  10 = 40 px  11 = 0 (off)
    //   normal mode SW11     : put the aim point on the OTHER side (use this
    //                          if the darts end up even further right)
    logic [7:0] aim_off, aim_cy;
    always_comb begin
        case ({sw_s[14], sw_s[13]})
            2'b00:   aim_off = 8'd24;
            2'b01:   aim_off = 8'd12;
            2'b10:   aim_off = 8'd40;
            default: aim_off = 8'd0;
        endcase
        aim_cy = sw_s[11] ? 8'd120 + aim_off : 8'd120 - aim_off;
    end

    // cy shifted so the aim point lands where the controllers expect centre
    // (120); clamped to 0..239. Registered (one stage) for timing.
    logic signed [10:0] cy_sh;
    logic [7:0]  cy_s;
    logic [9:0]  tilt_pos, pan_pos;
    logic        x_ok, tilt_far;
    assign cy_sh = $signed({3'b0, cy}) - $signed({3'b0, aim_cy}) + 11'sd120;
    assign cy_s  = (cy_sh < 0) ? 8'd0 : (cy_sh > 11'sd239) ? 8'd239 : cy_sh[7:0];
    always_ff @(posedge Clk) begin
        tilt_pos <= tilt_flip ? (10'd319 - {1'b0, cx}) : {1'b0, cx};
        // default direction reversed after board test (target left -> panned right)
        pan_pos  <= pan_flip  ? {2'b0, cy_s} : (10'd239 - {2'b0, cy_s});
        x_ok     <= (cy > aim_cy ? cy - aim_cy : aim_cy - cy) < SIDE_TOL;
        tilt_far <= (cx > 9'd160 ? cx - 9'd160 : 9'd160 - cx) >= SIDE_TOL;
    end

    // OUT OF RANGE: target seen, but the servo that should bring it to the
    // aim point is already at its end stop and the target is still far off
    logic pan_lim, tilt_lim, out_range;
    always_ff @(posedge Clk)
        out_range <= found && sw_s[1] && ((pan_lim && !x_ok) || (tilt_lim && tilt_far));

    //--------------------------------------------------------------------------
    // SEARCH: target missing for SEARCH_N camera frames (~1 s) while tracking
    // is on -> pan sweeps slowly, tilt drifts between three heights.
    //--------------------------------------------------------------------------
    localparam int SEARCH_N = 15;
    logic [7:0] lost_n = '0;
    logic       searching, sweep_turn;
    always_ff @(posedge Clk)
        if (frame_tick) lost_n <= found ? 8'd0 : (lost_n == 8'hFF ? lost_n : lost_n + 1'b1);

    //--------------------------------------------------------------------------
    // SHOOT EACH TARGET ONCE
    //   After the first shot (when RELOAD ends) the tracker is told to switch
    //   to the second target, which then gets one shot. After that, or if
    //   there was no second target, firing stops: ALL CLEAR on screen.
    //   SW0 down (safe) resets the count, SW0 up again starts over.
    //--------------------------------------------------------------------------
    logic [2:0] st_d;
    logic [1:0] shots = '0;
    logic       all_done = 1'b0, switched = 1'b0;
    always_ff @(posedge Clk) begin
        st_d       <= status;
        switch_tgt <= 1'b0;
        if (!sw_s[0] || sw_s[15] || !EN_MULTI) begin      // safe / test mode / feature off
            shots    <= '0;
            all_done <= 1'b0;
            switched <= 1'b0;
        end else begin
            if (status == 3'd4 && st_d != 3'd4 && shots != 2'd3)
                shots <= shots + 1'b1;                      // a shot started
            if (st_d == 3'd5 && status != 3'd5) begin      // reload finished
                if (shots >= 2'd2 || !found2) all_done <= 1'b1;
                else begin
                    switch_tgt <= 1'b1;                     // next target
                    switched   <= 1'b1;
                end
            end
        end
    end
    assign searching = EN_SEARCH && sw_s[1] && !sw_s[15] && !all_done && (lost_n >= SEARCH_N);

    //--------------------------------------------------------------------------
    // HIT / MISS: after a shot starts, watch the target for 3 s. If it
    // disappears or shrinks to under half its size (knocked over / moved
    // away) -> HIT, otherwise MISS. The answer stays on screen for 2 s.
    //--------------------------------------------------------------------------
    logic        hm_act = 1'b0;
    logic [5:0]  hm_fr  = '0, hm_show = '0;
    logic [16:0] hm_ref = '0;
    logic        hm_hit = 1'b0;
    always_ff @(posedge Clk) begin
        if (status == 3'd4 && st_d != 3'd4) begin
            hm_act <= 1'b1;
            hm_fr  <= '0;
            hm_ref <= tgt_count;
        end else if (frame_tick) begin
            if (hm_show != 0) hm_show <= hm_show - 1'b1;
            if (hm_act) begin
                hm_fr <= hm_fr + 1'b1;
                if (hm_fr >= 6'd6 && (!found || {tgt_count, 1'b0} < {1'b0, hm_ref})) begin
                    hm_act <= 1'b0;  hm_hit <= 1'b1;  hm_show <= 6'd30;
                end else if (hm_fr == 6'd45) begin
                    hm_act <= 1'b0;  hm_hit <= 1'b0;  hm_show <= 6'd30;
                end
            end
        end
    end

    //--------------------------------------------------------------------------
    // SHAPE: how much of its box the tracked target fills.
    //   square ~100 %, circle ~79 %, triangle ~50 %.
    //   (the run filter drops the first RUN-1 pixels of each run: added back)
    //   shape: 0 = unknown, 1 = circle, 2 = square, 3 = triangle
    //--------------------------------------------------------------------------
    logic [8:0]  sh_w;
    logic [7:0]  sh_h;
    logic [16:0] sh_area;
    logic [17:0] sh_adj;
    logic [23:0] sh_a64;
    logic [23:0] sh_k55, sh_k42, sh_k40, sh_k23;
    logic [1:0]  shape = '0;
    logic        sh_ok;
    always_ff @(posedge Clk) begin                  // values hold for a whole frame
        sh_w    <= box_x1 - box_x0 + 1'b1;
        sh_h    <= box_y1 - box_y0 + 1'b1;
        sh_area <= sh_w * sh_h;
        sh_adj  <= {1'b0, tgt_count} + {9'b0, sh_h, 1'b0};
        sh_a64  <= {sh_adj, 6'b0};
        sh_k55  <= sh_area * 6'd55;
        sh_k42  <= sh_area * 6'd42;
        sh_k40  <= sh_area * 6'd40;
        sh_k23  <= sh_area * 6'd23;
        sh_ok   <= found && tgt_tracking && (sh_area >= 17'd300);
        if (!sh_ok)                 shape <= 2'd0;
        else if (sh_a64 >= sh_k55)  shape <= 2'd2;   // >= 86 %: square
        else if (sh_a64 >= sh_k42)  shape <= 2'd1;   // 66..86 %: circle
        else if (sh_a64 >= sh_k23 && sh_a64 < sh_k40) shape <= 2'd3;   // 36..62 %: triangle
        else                        shape <= 2'd0;
    end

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
        .pan_pwm(c_pan), .at_lim(pan_lim),
        .search(searching), .sweep_turn(sweep_turn)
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
        .clk(Clk), .arm(sw_s[0] & ~test_mode & ~all_done), .track_en(sw_s[1]),
        .frame_tick(frame_tick),
        .obj_valid(found), .obj_y(tilt_pos), .x_ok(x_ok),
        .tilt_pwm(c_tilt), .push_pwm(c_push), .push_on(c_push_on), .fly_on(c_fly),
        .status(status), .tilt_lim(tilt_lim),
        .search(searching), .sweep_turn(sweep_turn)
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
    logic        d_found, d_track, d_found2;
    logic [8:0]  d_x0, d_x1, d_cx, d2_x0, d2_x1;
    logic [7:0]  d_y0, d_y1, d_cy, d2_y0, d2_y1;
    logic [1:0]  d_shape;

    always_ff @(posedge clk_25) begin
        tog_s <= {tog_s[1:0], result_toggle};
        if (rst_25) begin
            d_found  <= 1'b0;
            d_found2 <= 1'b0;
            d_track  <= 1'b0;
        end else if (tog_s[2] != tog_s[1]) begin
            d_found <= found;
            d_track <= tgt_tracking;
            d_x0 <= box_x0;  d_x1 <= box_x1;
            d_y0 <= box_y0;  d_y1 <= box_y1;
            d_cx <= cx;      d_cy <= cy;
            d_found2 <= found2;
            d2_x0 <= box2_x0;  d2_x1 <= box2_x1;
            d2_y0 <= box2_y0;  d2_y1 <= box2_y1;
            d_shape <= shape;      // from the frame before: good enough for a label
        end
    end

    // slow 100 MHz flags -> 25 MHz
    logic [1:0] done25, srch25, shot25, hmshow25, hmhit25;
    always_ff @(posedge clk_25) begin
        done25   <= {done25[0],   all_done};
        srch25   <= {srch25[0],   searching};
        shot25   <= {shot25[0],   switched};       // second box = the one already shot
        hmshow25 <= {hmshow25[0], (hm_show != 0)};
        hmhit25  <= {hmhit25[0],  hm_hit};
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
    logic [2:0] st25a, st25;             // turret status (0 none .. 5 reload)
    logic [1:0] arm25, test25, oor25;    // SW0, SW15, out-of-range
    logic [3:0] aim25a, aim25;           // {SW1, SW14, SW13, SW11}: tracking on, aim offset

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
        // slow-changing 100 MHz signals -> 25 MHz (2 flops; a one-pixel
        // glitch while a multi-bit value changes is invisible)
        st25a     <= status;      st25 <= st25a;
        arm25     <= {arm25[0],  sw[0]};
        test25    <= {test25[0], sw[15]};
        oor25     <= {oor25[0],  out_range};
        aim25a    <= {sw[1], sw[14], sw[13], sw[11]};
        aim25     <= aim25a;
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

    // target: corner brackets (2 px thick, 10 px arms) + small centre dot
    logic in_box, on_box, on_bracket, on_centroid;
    assign in_box = (x_d >= bx0) && (x_d <= bx1) && (y_d >= by0) && (y_d <= by1);
    assign on_box = in_box && ((x_d <= bx0 + 1) || (x_d + 1 >= bx1) ||
                               (y_d <= by0 + 1) || (y_d + 1 >= by1));
    assign on_bracket  = on_box && ((x_d <= bx0 + 9) || (x_d + 9 >= bx1)) &&
                                   ((y_d <= by0 + 9) || (y_d + 9 >= by1));
    assign on_centroid = (x_d + 1 >= ccx) && (x_d <= ccx + 2) && (y_d + 1 >= ccy) && (y_d <= ccy + 2);

    // SECOND target: corner brackets (light blue = next, grey = already shot)
    logic [7:0] ry20, ry21;
    assign ry20 = 8'd239 - d2_y1;
    assign ry21 = 8'd239 - d2_y0;
    logic [9:0] b2x0, b2x1, b2y0, b2y1;
    assign b2x0 = IMG_X0 + {2'b0, ry20} + {3'b0, ry20[7:1]};
    assign b2x1 = IMG_X0 + {2'b0, ry21} + {3'b0, ry21[7:1]} + 10'd1;
    assign b2y0 = {1'b0, d2_x0} + {2'b0, d2_x0[8:1]};
    assign b2y1 = {1'b0, d2_x1} + {2'b0, d2_x1[8:1]} + 10'd1;
    logic in_box2, on_box2, on_bracket2;
    assign in_box2 = (x_d >= b2x0) && (x_d <= b2x1) && (y_d >= b2y0) && (y_d <= b2y1);
    assign on_box2 = in_box2 && ((x_d <= b2x0 + 1) || (x_d + 1 >= b2x1) ||
                                 (y_d <= b2y0 + 1) || (y_d + 1 >= b2y1));
    assign on_bracket2 = on_box2 && ((x_d <= b2x0 + 9) || (x_d + 9 >= b2x1)) &&
                                     ((y_d <= b2y0 + 9) || (y_d + 9 >= b2y1));

    // tracked target: its real OUTLINE (from shape_outline) instead of a box
    logic on_outline;
    assign on_outline = EN_SHAPE && outline_on && img_d && d_found && d_track;

    //--------------------------------------------------------------------------
    // AIM POINT = where the barrel actually hits (not the screen centre).
    // Same aim offset as the 100 MHz side: camera row a_cy -> screen X.
    // Tilt aims at camera column 160 -> screen Y = 240.
    //--------------------------------------------------------------------------
    localparam logic [9:0] AYP = 10'd240;
    logic [7:0] a_off, a_cy, a_r;
    logic [9:0] axp;
    always_comb begin
        case (aim25[2:1])
            2'b00:   a_off = 8'd24;
            2'b01:   a_off = 8'd12;
            2'b10:   a_off = 8'd40;
            default: a_off = 8'd0;
        endcase
        a_cy = aim25[0] ? 8'd120 + a_off : 8'd120 - a_off;
    end
    assign a_r = 8'd239 - a_cy;
    assign axp = IMG_X0 + {2'b0, a_r} + {3'b0, a_r[7:1]};

    // per-video-frame (60 Hz) animation state
    logic        new_frame;
    logic [7:0]  fcnt     = '0;           // free-running frame count (blinking)
    logic [2:0]  st_prev  = '0;
    logic [6:0]  fire_r   = '0;           // shockwave radius
    logic [3:0]  fire_age = 4'hF;         // frames since FIRE started
    logic        fire_on  = 1'b0;
    logic [7:0]  rl       = '0;           // frames since RELOAD started (3 s = 180)
    logic [15:0] r2a = '0, r2b = '0;      // shockwave ring: r^2 .. (r+3)^2
    assign new_frame = (x_d == 10'd0) && (y_d == 10'd480);
    always_ff @(posedge clk_25) begin
        if (new_frame) begin
            fcnt    <= fcnt + 1'b1;
            st_prev <= st25;
            if (st25 == 3'd4 && st_prev != 3'd4) begin      // FIRE just started
                fire_r   <= 7'd16;
                fire_age <= 4'd0;
                fire_on  <= 1'b1;
            end else begin
                if (fire_age != 4'hF) fire_age <= fire_age + 1'b1;
                if (fire_r >= 7'd112) fire_on <= 1'b0;
                else                  fire_r  <= fire_r + 7'd4;
            end
            if (st25 == 3'd5) begin
                if (rl != 8'd180) rl <= rl + 1'b1;
            end else
                rl <= '0;
            r2a <= 16'(fire_r) * 16'(fire_r);
            r2b <= (16'(fire_r) + 16'd3) * (16'(fire_r) + 16'd3);
        end
    end

    // distance from the aim point
    logic [9:0]  dxa, dya, bar_x;
    logic        near;
    logic [15:0] d2;
    assign dxa  = (x_d > axp) ? x_d - axp : axp - x_d;
    assign dya  = (y_d > AYP) ? y_d - AYP : AYP - y_d;
    assign near = (dxa < 10'd128) && (dya < 10'd128);
    assign d2   = 16'(dxa[6:0]) * 16'(dxa[6:0]) + 16'(dya[6:0]) * 16'(dya[6:0]);

    logic ret_ring, ret_ticks, ret_dot, aim_line, fire_ring, flash, in_bar, bar_fill, oor_frame;
    assign ret_ring  = near && (d2 >= 16'd169) && (d2 < 16'd225);              // r 13..15
    assign ret_ticks = ((dxa == 10'd0) && (((dya >= 10'd5)  && (dya <= 10'd9)) ||
                                           ((dya >= 10'd18) && (dya <= 10'd26)))) ||
                       ((dya == 10'd0) && (((dxa >= 10'd5)  && (dxa <= 10'd9)) ||
                                           ((dxa >= 10'd18) && (dxa <= 10'd26))));
    assign ret_dot   = near && (d2 <= 16'd2);
    // dashed horizontal line through the aim point, across the image
    assign aim_line  = img_d && (y_d == AYP) && (dxa > 10'd30) && x_d[3];
    // FIRE: white muzzle flash, then an expanding shockwave ring
    assign fire_ring = fire_on && near && (d2 >= r2a) && (d2 < r2b);
    assign flash     = fire_on && (fire_age < 4'd4) && near && (d2 < 16'd100);
    // RELOAD: progress bar under the reticle (fills over the 3 s)
    assign bar_x     = x_d + 10'd30 - axp;
    assign in_bar    = (st25 == 3'd5) && (y_d >= AYP + 10'd22) && (y_d < AYP + 10'd26) &&
                       (x_d + 10'd30 >= axp) && (x_d < axp + 10'd30);
    assign bar_fill  = ({1'b0, bar_x} + {bar_x, 1'b0}) < {3'b0, rl};       // bar_x*3 < frames
    // OUT OF RANGE: blinking red frame around the image
    assign oor_frame = oor25[1] && img_d && fcnt[3] &&
                       ((x_d < IMG_X0 + 10'd4) || (x_d + 10'd4 >= IMG_X1) ||
                        (y_d < 10'd4) || (y_d >= 10'd476));

    logic [11:0] ret_col, br_col;
    always_comb begin
        if      (st25 == 3'd4)               ret_col = 12'hF00;                       // fire
        else if (st25 == 3'd3 && arm25[1])   ret_col = fcnt[2] ? 12'hF80 : 12'hFF0;   // spinning up
        else if (st25 == 3'd3)               ret_col = 12'h0F0;                       // locked (safe)
        else if (st25 == 3'd5)               ret_col = 12'hF80;                       // reload
        else                                 ret_col = 12'h0FF;                       // tracking
        br_col = oor25[1] ? 12'hF00 : (st25 == 3'd3 || st25 == 3'd4) ? 12'h0F0 : 12'hFF0;
    end

    //--------------------------------------------------------------------------
    // TEXT: status line at the bottom, ARMED / SAFE / TEST MODE on the left
    //--------------------------------------------------------------------------
    localparam logic [4:0] C_SP = 5'd0,  C_A = 5'd1,  C_C = 5'd2,  C_D = 5'd3,
                           C_E  = 5'd4,  C_F = 5'd5,  C_G = 5'd6,  C_H = 5'd7,
                           C_I  = 5'd8,  C_K = 5'd9,  C_L = 5'd10, C_N = 5'd11,
                           C_O  = 5'd12, C_R = 5'd13, C_S = 5'd14, C_T = 5'd15,
                           C_U  = 5'd16, C_M = 5'd17, C_P = 5'd18, C_Q = 5'd19;   // same as hud_text
    localparam logic [59:0]
        T_NOTGT  = {C_N,C_O,C_SP,C_T,C_A,C_R,C_G,C_E,C_T,C_SP,C_SP,C_SP},   // 9
        T_TRACK  = {C_T,C_R,C_A,C_C,C_K,C_I,C_N,C_G,C_SP,C_SP,C_SP,C_SP},   // 8
        T_TRKOFF = {C_T,C_R,C_A,C_C,C_K,C_I,C_N,C_G,C_SP,C_O,C_F,C_F},      // 12
        T_LOCK   = {C_L,C_O,C_C,C_K,C_E,C_D,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP}, // 6
        T_FIRE   = {C_F,C_I,C_R,C_E,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP}, // 4
        T_RELOAD = {C_R,C_E,C_L,C_O,C_A,C_D,C_I,C_N,C_G,C_SP,C_SP,C_SP},    // 9
        T_OOR    = {C_O,C_U,C_T,C_SP,C_O,C_F,C_SP,C_R,C_A,C_N,C_G,C_E},     // 12
        T_ARMED  = {C_A,C_R,C_M,C_E,C_D,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP}, // 5
        T_SAFE   = {C_S,C_A,C_F,C_E,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP}, // 4
        T_TEST   = {C_T,C_E,C_S,C_T,C_SP,C_M,C_O,C_D,C_E,C_SP,C_SP,C_SP},   // 9
        T_SEARCH = {C_S,C_E,C_A,C_R,C_C,C_H,C_I,C_N,C_G,C_SP,C_SP,C_SP},   // 9
        T_CLEAR  = {C_A,C_L,C_L,C_SP,C_C,C_L,C_E,C_A,C_R,C_SP,C_SP,C_SP},  // 9
        T_CIRCLE = {C_C,C_I,C_R,C_C,C_L,C_E,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP}, // 6
        T_SQUARE = {C_S,C_Q,C_U,C_A,C_R,C_E,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP}, // 6
        T_TRI    = {C_T,C_R,C_I,C_A,C_N,C_G,C_L,C_E,C_SP,C_SP,C_SP,C_SP},  // 8
        T_HIT    = {C_H,C_I,C_T,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP}, // 3
        T_MISS   = {C_M,C_I,C_S,C_S,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP,C_SP}; // 4

    logic [59:0] b_str, l_str;
    logic [3:0]  b_len, l_len;
    logic [11:0] b_col, l_col;
    always_comb begin
        if (st25 == 3'd4)        begin b_str = T_FIRE;   b_len = 4'd4;  b_col = 12'hF00; end
        else if (st25 == 3'd5)   begin b_str = T_RELOAD; b_len = 4'd9;  b_col = 12'hF80; end
        else if (done25[1] && arm25[1]) begin b_str = T_CLEAR; b_len = 4'd9; b_col = 12'h0F0; end
        else if (oor25[1])       begin b_str = T_OOR;    b_len = 4'd12; b_col = fcnt[3] ? 12'hF00 : 12'h800; end
        else if (!aim25[3])      begin b_str = T_TRKOFF; b_len = 4'd12; b_col = 12'h888; end
        else if (srch25[1])      begin b_str = T_SEARCH; b_len = 4'd9;  b_col = fcnt[4] ? 12'h0FF : 12'h088; end
        else if (st25 == 3'd3)   begin b_str = T_LOCK;   b_len = 4'd6;  b_col = 12'h0F0; end
        else if (st25 != 3'd0)   begin b_str = T_TRACK;  b_len = 4'd8;  b_col = 12'h0FF; end
        else                     begin b_str = T_NOTGT;  b_len = 4'd9;  b_col = 12'h888; end

        if (test25[1])           begin l_str = T_TEST;   l_len = 4'd9;  l_col = 12'hFF0; end
        else if (arm25[1])       begin l_str = T_ARMED;  l_len = 4'd5;  l_col = 12'hF00; end
        else                     begin l_str = T_SAFE;   l_len = 4'd4;  l_col = 12'h0F0; end
    end

    // bottom line centred on x = 320, on a black strip with a colored top edge
    logic [9:0] b_x0, b_w;
    logic       b_txt, l_txt, b_bg, b_edge;
    assign b_w    = {2'b0, b_len, 3'b000} + {3'b0, b_len, 2'b00};          // len*12
    assign b_x0   = 10'd320 - {3'b0, b_len, 2'b00} - {4'b0, b_len, 1'b0};  // 320 - len*6
    assign b_bg   = (y_d >= 10'd444) && (y_d < 10'd472) && (x_d + 10'd10 >= b_x0) && (x_d < b_x0 + b_w + 10'd8);
    assign b_edge = b_bg && (y_d == 10'd444);

    hud_text txt_bottom (.x(x_d), .y(y_d), .x0(b_x0),  .y0(10'd451), .str(b_str), .len(b_len), .on(b_txt));
    hud_text txt_left   (.x(x_d), .y(y_d), .x0(10'd8), .y0(10'd42),  .str(l_str), .len(l_len), .on(l_txt));

    // shape name just above the target (below it if the target is at the top)
    logic [59:0] s_str;
    logic [3:0]  s_len;
    logic [9:0]  s_y0;
    logic        s_txt;
    always_comb begin
        case (d_shape)
            2'd1:    begin s_str = T_CIRCLE; s_len = 4'd6; end
            2'd2:    begin s_str = T_SQUARE; s_len = 4'd6; end
            2'd3:    begin s_str = T_TRI;    s_len = 4'd8; end
            default: begin s_str = T_CIRCLE; s_len = 4'd0; end
        endcase
        if (!(EN_SHAPE && d_found && d_track)) s_len = 4'd0;
    end
    assign s_y0 = (by0 >= 10'd22) ? by0 - 10'd20 : by1 + 10'd6;
    hud_text txt_shape (.x(x_d), .y(y_d), .x0(bx0), .y0(s_y0), .str(s_str), .len(s_len), .on(s_txt));

    // HIT / MISS above the reticle for 2 s after each shot
    logic [3:0] h_len;
    logic [9:0] h_x0;
    logic       h_txt;
    assign h_len = (!EN_HITMISS || !hmshow25[1]) ? 4'd0 : hmhit25[1] ? 4'd3 : 4'd4;
    assign h_x0  = axp - {3'b0, h_len, 2'b00} - {4'b0, h_len, 1'b0};      // centred on the aim point
    hud_text txt_hm (.x(x_d), .y(y_d), .x0(h_x0), .y0(AYP - 10'd52),
                     .str(hmhit25[1] ? T_HIT : T_MISS), .len(h_len), .on(h_txt));

    // HUD / background color in RGB444 (hud_on = 0 -> show the camera pixel)
    logic [11:0] hud;
    logic        hud_on;
    always_comb begin
        hud_on = 1'b1;
        if (!de_d)                          hud = 12'h000;
        else if (b_txt || b_edge)           hud = b_col;            // status text
        else if (b_bg)                      hud = 12'h000;
        else if (l_txt)                     hud = l_col;            // ARMED / SAFE
        else if (h_txt)                     hud = hmhit25[1] ? 12'h0F0 : 12'hF00;   // HIT / MISS
        else if (s_txt)                     hud = 12'hFFF;          // shape name
        else if (swatch_border)             hud = 12'hFFF;          // white frame around swatch
        else if (in_swatch)                 hud = swatch_color;     // what we're looking for
        else if (flash)                     hud = 12'hFFD;          // muzzle flash
        else if (fire_ring)                 hud = 12'hF60;          // shockwave
        else if (ret_ring || ret_ticks || ret_dot) hud = ret_col;   // aim reticle
        else if (in_bar)                    hud = bar_fill ? 12'hF80 : 12'h333;   // reload bar
        else if (d_found && on_centroid)    hud = 12'hFFF;          // target centre
        else if (on_outline)                hud = br_col;           // tracked target: outline
        else if (d_found && (!d_track || !EN_SHAPE) && on_bracket) hud = br_col;   // brackets
        else if (EN_MULTI && d_found2 && on_bracket2) hud = shot25[1] ? 12'h777 : 12'h0CF;  // second target
        else if (oor_frame)                 hud = 12'hF00;          // out of range
        else if (aim_line)                  hud = 12'h0AA;          // aim line
        else if (!img_d)                    hud = 12'h000;          // black bars beside the image
        else if (sw25_mask[2] && fb_rdata[16]) hud = 12'hF0F;      // magenta: mask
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
