`timescale 1ns / 1ps
module sccb_master #(
    parameter int CLK_HZ  = 100_000_000,
    parameter int SCCB_HZ = 100_000
) (
    input  logic       clk,
    input  logic       reset,
    input  logic       start,
    input  logic [7:0] dev_addr,
    input  logic [7:0] reg_addr,
    input  logic [7:0] reg_data,
    output logic       busy,
    output logic       done,
    output logic       nack,
    output logic       scl,
    output logic       sda_drive_low,
    input  logic       sda_in
);
    localparam int QTR = CLK_HZ / (SCCB_HZ * 4);

    typedef enum logic [2:0] {IDLE, START1, START2, BITS, STOP1, STOP2, STOP3} state_t;
    state_t state;

    logic [$clog2(QTR)-1:0] qtr_count;
    logic        qtr_tick;
    logic [26:0] shift_reg;
    logic [4:0]  bit_num;
    logic [1:0]  quarter;
    logic        sda_level;
    logic [1:0]  sda_sync;

    assign qtr_tick          = (qtr_count == QTR - 1);
    assign sda_drive_low = ~sda_level;

    always_ff @(posedge clk) sda_sync <= {sda_sync[0], sda_in};

    always_ff @(posedge clk) begin
        done <= 1'b0;
        if (reset) begin
            state   <= IDLE;
            qtr_count     <= '0;
            scl     <= 1'b1;
            sda_level <= 1'b1;
            busy    <= 1'b0;
            nack    <= 1'b0;
            bit_num    <= '0;
            quarter       <= '0;
            shift_reg   <= '0;
        end else begin
            qtr_count <= (state == IDLE || qtr_tick) ? '0 : qtr_count + 1'b1;

            case (state)
                IDLE: begin
                    scl     <= 1'b1;
                    sda_level <= 1'b1;
                    busy    <= 1'b0;
                    if (start) begin
                        busy  <= 1'b1;
                        nack  <= 1'b0;
                        shift_reg <= {dev_addr, 1'b1, reg_addr, 1'b1, reg_data, 1'b1};
                        bit_num  <= '0;
                        quarter     <= '0;
                        state <= START1;
                    end
                end

                START1: if (qtr_tick) begin sda_level <= 1'b0; state <= START2; end
                START2: if (qtr_tick) begin scl     <= 1'b0; state <= BITS;   end

                BITS: if (qtr_tick) begin
                    case (quarter)
                        2'd0: sda_level <= shift_reg[26];
                        2'd1: scl     <= 1'b1;
                        2'd2: if ((bit_num == 5'd8 || bit_num == 5'd17 || bit_num == 5'd26) && sda_sync[1])
                                  nack <= 1'b1;
                        2'd3: begin
                            scl   <= 1'b0;
                            shift_reg <= {shift_reg[25:0], 1'b0};
                            if (bit_num == 5'd26) state <= STOP1;
                            else               bit_num  <= bit_num + 1'b1;
                        end
                    endcase
                    quarter <= quarter + 1'b1;
                end

                STOP1: if (qtr_tick) begin sda_level <= 1'b0; state <= STOP2; end
                STOP2: if (qtr_tick) begin scl     <= 1'b1; state <= STOP3; end
                STOP3: if (qtr_tick) begin
                    sda_level <= 1'b1;
                    done    <= 1'b1;
                    state   <= IDLE;
                end

                default: state <= IDLE;
            endcase
        end
    end
endmodule
