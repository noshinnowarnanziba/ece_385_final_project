`timescale 1ns / 1ps
//------------------------------------------------------------------------------
// sccb_master.sv  -  ECE 385 Final Project (Vision Tracking Turret)
//
// Minimal SCCB (OmniVision's I2C-like bus) WRITE master for the OV7670.
// One 3-phase write = START, device ID (0x42), register address, data, STOP.
// Each byte is followed by a 9th "don't care" bit where we release SDA.
// The OV7670 normally pulls it low (like an I2C ACK), so we record a NACK
// if it stays high - very useful for checking the SDA/SCL wiring.
//
// Each bit is split into 4 quarter periods:
//   q0: SCL low,  put data on SDA
//   q1: SCL high
//   q2: SCL high, sample SDA (ACK bits only)
//   q3: SCL low
//
// SDA is open drain: this module only says "pull low" or "let go".
// SCL is driven push-pull by the top level (the camera never stretches it).
//------------------------------------------------------------------------------
module sccb_master #(
    parameter int CLK_HZ  = 100_000_000,
    parameter int SCCB_HZ = 100_000
) (
    input  logic       clk,
    input  logic       reset,
    input  logic       start,          // 1-cycle pulse, ignored while busy
    input  logic [7:0] dev_addr,       // 8-bit write address (0x42 for OV7670)
    input  logic [7:0] reg_addr,
    input  logic [7:0] reg_data,
    output logic       busy,
    output logic       done,           // 1-cycle pulse when the STOP finishes
    output logic       nack,           // valid with done: 1 = a byte was not ACKed
    output logic       scl,            // level for SIOC
    output logic       sda_drive_low,  // 1 = pull SIOD low, 0 = release (pull-up)
    input  logic       sda_in          // raw SIOD pin level
);
    localparam int QTR = CLK_HZ / (SCCB_HZ * 4);   // clocks per quarter bit

    typedef enum logic [2:0] {IDLE, START1, START2, BITS, STOP1, STOP2, STOP3} state_t;
    state_t state;

    logic [$clog2(QTR)-1:0] cnt;
    logic        tick;
    logic [26:0] shreg;       // {dev,1,reg,1,data,1}  (1 = release for ACK)
    logic [4:0]  bitn;        // 0..26
    logic [1:0]  q;
    logic        sda_out;     // 1 = high (released), 0 = low
    logic [1:0]  sda_sync;

    assign tick          = (cnt == QTR - 1);
    assign sda_drive_low = ~sda_out;

    always_ff @(posedge clk) sda_sync <= {sda_sync[0], sda_in};

    always_ff @(posedge clk) begin
        done <= 1'b0;
        if (reset) begin
            state   <= IDLE;
            cnt     <= '0;
            scl     <= 1'b1;
            sda_out <= 1'b1;
            busy    <= 1'b0;
            nack    <= 1'b0;
            bitn    <= '0;
            q       <= '0;
            shreg   <= '0;
        end else begin
            cnt <= (state == IDLE || tick) ? '0 : cnt + 1'b1;

            case (state)
                IDLE: begin
                    scl     <= 1'b1;
                    sda_out <= 1'b1;
                    busy    <= 1'b0;
                    if (start) begin
                        busy  <= 1'b1;
                        nack  <= 1'b0;
                        shreg <= {dev_addr, 1'b1, reg_addr, 1'b1, reg_data, 1'b1};
                        bitn  <= '0;
                        q     <= '0;
                        state <= START1;
                    end
                end

                // START: SDA falls while SCL is high, then SCL falls
                START1: if (tick) begin sda_out <= 1'b0; state <= START2; end
                START2: if (tick) begin scl     <= 1'b0; state <= BITS;   end

                BITS: if (tick) begin
                    case (q)
                        2'd0: sda_out <= shreg[26];
                        2'd1: scl     <= 1'b1;
                        2'd2: if ((bitn == 5'd8 || bitn == 5'd17 || bitn == 5'd26) && sda_sync[1])
                                  nack <= 1'b1;
                        2'd3: begin
                            scl   <= 1'b0;
                            shreg <= {shreg[25:0], 1'b0};
                            if (bitn == 5'd26) state <= STOP1;
                            else               bitn  <= bitn + 1'b1;
                        end
                    endcase
                    q <= q + 1'b1;
                end

                // STOP: SDA low, SCL high, then SDA rises while SCL is high
                STOP1: if (tick) begin sda_out <= 1'b0; state <= STOP2; end
                STOP2: if (tick) begin scl     <= 1'b1; state <= STOP3; end
                STOP3: if (tick) begin
                    sda_out <= 1'b1;
                    done    <= 1'b1;
                    state   <= IDLE;
                end

                default: state <= IDLE;
            endcase
        end
    end
endmodule
