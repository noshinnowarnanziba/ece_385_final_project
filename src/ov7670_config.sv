`timescale 1ns / 1ps
//------------------------------------------------------------------------------
// ov7670_config.sv  -  ECE 385 Final Project (Vision Tracking Turret)
//
// Power-up sequence + register setup for the OV7670:
//   1. hold camera RESET low for 1 ms (PWDN kept low = powered on)
//   2. release RESET, wait 10 ms
//   3. write every entry of ov7670_regs through sccb_master
//   4. raise done
// Pulse `restart` (button) to run the whole thing again, e.g. after flipping
// the test-bar switch.
//
// status nibble (shown on the hex display):
//   0 = powering up, 1 = writing registers, D = done OK, E = done but some
//   writes were not ACKed (check SDA/SCL wiring and pull-ups)
//------------------------------------------------------------------------------
module ov7670_config #(
    parameter int CLK_HZ = 100_000_000
) (
    input  logic       clk,
    input  logic       reset,
    input  logic       restart,         // 1-cycle pulse
    input  logic       test_bars,
    input  logic       mirror,
    input  logic       vflip,
    input  logic [4:0] tune,            // optional image-quality register groups (see ov7670_regs)
    output logic       cam_rst_n,       // to camera RESET (active low)
    output logic       cam_pwdn,        // to camera PWDN  (active high)
    output logic       scl,
    output logic       sda_drive_low,
    input  logic       sda_in,
    output logic       done,
    output logic [7:0] nack_count,
    output logic [3:0] status
);
    localparam int T_1MS  = CLK_HZ / 1000;
    localparam int T_10MS = CLK_HZ / 100;

    typedef enum logic [2:0] {S_RESET, S_WAIT, S_FETCH, S_WRITE, S_BUSY, S_DELAY, S_DONE} state_t;
    state_t state;

    logic [$clog2(T_10MS+1)-1:0] timer;
    logic [7:0]  idx;
    logic [15:0] entry;
    logic        sccb_start, sccb_busy, sccb_done, sccb_nack;

    ov7670_regs regs_i (
        .addr(idx), .test_bars(test_bars), .mirror(mirror), .vflip(vflip), .tune(tune), .dout(entry)
    );

    sccb_master #(.CLK_HZ(CLK_HZ)) sccb_i (
        .clk(clk), .reset(reset),
        .start(sccb_start),
        .dev_addr(8'h42), .reg_addr(entry[15:8]), .reg_data(entry[7:0]),
        .busy(sccb_busy), .done(sccb_done), .nack(sccb_nack),
        .scl(scl), .sda_drive_low(sda_drive_low), .sda_in(sda_in)
    );

    assign cam_pwdn = 1'b0;

    always_ff @(posedge clk) begin
        sccb_start <= 1'b0;
        if (reset || restart) begin
            state      <= S_RESET;
            timer      <= '0;
            idx        <= '0;
            cam_rst_n  <= 1'b0;
            done       <= 1'b0;
            nack_count <= '0;
        end else begin
            case (state)
                S_RESET: begin                       // camera hard reset, 1 ms
                    cam_rst_n <= 1'b0;
                    timer     <= timer + 1'b1;
                    if (timer == T_1MS) begin
                        cam_rst_n <= 1'b1;
                        timer     <= '0;
                        state     <= S_WAIT;
                    end
                end
                S_WAIT: begin                        // let the camera wake up
                    timer <= timer + 1'b1;
                    if (timer == T_10MS) begin
                        timer <= '0;
                        state <= S_FETCH;
                    end
                end
                S_FETCH: begin
                    if (entry == 16'hFFFF)      state <= S_DONE;
                    else if (entry == 16'hFFF0) state <= S_DELAY;
                    else                        state <= S_WRITE;
                end
                S_WRITE: begin
                    sccb_start <= 1'b1;
                    state      <= S_BUSY;
                end
                S_BUSY: begin
                    if (sccb_done) begin
                        if (sccb_nack && nack_count != 8'hFF) nack_count <= nack_count + 1'b1;
                        idx   <= idx + 1'b1;
                        state <= S_FETCH;
                    end
                end
                S_DELAY: begin
                    timer <= timer + 1'b1;
                    if (timer == T_10MS) begin
                        timer <= '0;
                        idx   <= idx + 1'b1;
                        state <= S_FETCH;
                    end
                end
                S_DONE: done <= 1'b1;
                default: state <= S_RESET;
            endcase
        end
    end

    always_comb begin
        case (state)
            S_RESET, S_WAIT: status = 4'h0;
            S_DONE:          status = (nack_count == 0) ? 4'hD : 4'hE;
            default:         status = 4'h1;
        endcase
    end
endmodule
