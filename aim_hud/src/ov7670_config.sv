`timescale 1ns / 1ps
module ov7670_config #(
    parameter int CLK_HZ = 100_000_000
) (
    input  logic       clk,
    input  logic       reset,
    input  logic       restart,
    input  logic       test_bars,
    input  logic       mirror,
    input  logic       vflip,
    input  logic [4:0] tune,
    output logic       cam_rst_n,
    output logic       cam_pwdn,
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

    logic [$clog2(T_10MS+1)-1:0] wait_timer;
    logic [7:0]  reg_index;
    logic [15:0] reg_entry;
    logic        sccb_start, sccb_busy, sccb_done, sccb_nack;

    ov7670_regs regs_i (
        .addr(reg_index), .test_bars(test_bars), .mirror(mirror), .vflip(vflip), .tune(tune), .dout(reg_entry)
    );

    sccb_master #(.CLK_HZ(CLK_HZ)) sccb_i (
        .clk(clk), .reset(reset),
        .start(sccb_start),
        .dev_addr(8'h42), .reg_addr(reg_entry[15:8]), .reg_data(reg_entry[7:0]),
        .busy(sccb_busy), .done(sccb_done), .nack(sccb_nack),
        .scl(scl), .sda_drive_low(sda_drive_low), .sda_in(sda_in)
    );

    assign cam_pwdn = 1'b0;

    always_ff @(posedge clk) begin
        sccb_start <= 1'b0;
        if (reset || restart) begin
            state      <= S_RESET;
            wait_timer      <= '0;
            reg_index        <= '0;
            cam_rst_n  <= 1'b0;
            done       <= 1'b0;
            nack_count <= '0;
        end else begin
            case (state)
                S_RESET: begin
                    cam_rst_n <= 1'b0;
                    wait_timer     <= wait_timer + 1'b1;
                    if (wait_timer == T_1MS) begin
                        cam_rst_n <= 1'b1;
                        wait_timer     <= '0;
                        state     <= S_WAIT;
                    end
                end
                S_WAIT: begin
                    wait_timer <= wait_timer + 1'b1;
                    if (wait_timer == T_10MS) begin
                        wait_timer <= '0;
                        state <= S_FETCH;
                    end
                end
                S_FETCH: begin
                    if (reg_entry == 16'hFFFF)      state <= S_DONE;
                    else if (reg_entry == 16'hFFF0) state <= S_DELAY;
                    else                        state <= S_WRITE;
                end
                S_WRITE: begin
                    sccb_start <= 1'b1;
                    state      <= S_BUSY;
                end
                S_BUSY: begin
                    if (sccb_done) begin
                        if (sccb_nack && nack_count != 8'hFF) nack_count <= nack_count + 1'b1;
                        reg_index   <= reg_index + 1'b1;
                        state <= S_FETCH;
                    end
                end
                S_DELAY: begin
                    wait_timer <= wait_timer + 1'b1;
                    if (wait_timer == T_10MS) begin
                        wait_timer <= '0;
                        reg_index   <= reg_index + 1'b1;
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
