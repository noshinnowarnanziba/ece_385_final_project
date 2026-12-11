`timescale 1ns / 1ps
//------------------------------------------------------------------------------
// shape_outline.sv  -  ECE 385 Final Project (Vision Tracking Turret)
//
// Remembers the OUTLINE of the tracked target so the HDMI side can draw it
// (instead of a plain box):
//   per camera ROW    : leftmost and rightmost target pixel  (row RAM, 240)
//   per camera COLUMN : topmost and bottommost target pixel  (col RAM, 320)
// A screen pixel is on the outline when it is (within 1 pixel) one of those
// extremes for its row or its column, so the drawn shape follows the real
// edge of the object, concave parts included.
//
// Double-buffered: camera frame k writes bank k[0] while the screen reads the
// bank of the finished frame k-1. Column entries carry a 1-bit tag (k[1]) so
// entries left over from frame k-2 count as empty (no clearing pass needed).
// Row entries are simply rewritten at the start of every row.
//------------------------------------------------------------------------------
module shape_outline #(
    parameter int RUN = 3                   // tracker's run filter: runs start RUN-1 earlier
)(
    // write side (100 MHz, tracker pixel stream)
    input  logic       clk,
    input  logic       frame_start,
    input  logic       v,                   // a pixel
    input  logic       acc,                 // it belongs to the tracked target
    input  logic [8:0] x,
    input  logic [7:0] y,
    // read side (25 MHz, HDMI)
    input  logic       clk25,
    input  logic [7:0] rd_row,              // camera row of the screen pixel
    input  logic [8:0] rd_col,              // camera column of the screen pixel
    output logic       on                   // valid one clk25 after rd_row/rd_col
);
    // ---------------- frame counter / banks (100 MHz) ----------------
    logic [1:0] fc = '0;                    // frames; bank = fc[0], tag = fc[1]
    logic       rb_100 = 1'b0, rt_100 = 1'b0; // bank/tag of the finished frame
    always_ff @(posedge clk)
        if (frame_start) begin
            fc     <= fc + 1'b1;
            rb_100 <= fc[0];                // the frame that just ended
            rt_100 <= fc[1];
        end

    // ---------------- row RAM: {valid, min x, max x} ----------------
    (* ram_style = "block" *) logic [18:0] row_ram [0:511];
    initial for (int i = 0; i < 512; i++) row_ram[i] = '0;
    logic       r_val = 1'b0;
    logic [8:0] r_min = '0, r_max = '0;
    logic [8:0] xs;
    assign xs = x - 9'(RUN - 1);            // the run really started here

    always_ff @(posedge clk) begin
        if (v && x == 9'd0) begin           // new row: start empty
            r_val <= 1'b0;
            row_ram[{fc[0], y}] <= '0;
        end else if (v && acc) begin
            r_val <= 1'b1;
            r_min <= r_val ? r_min : xs;
            r_max <= x;
            row_ram[{fc[0], y}] <= {1'b1, (r_val ? r_min : xs), x};
        end
    end

    // ---------------- column RAM: {tag, min y, max y}, read-modify-write ----------------
    (* ram_style = "block" *) logic [16:0] col_ram [0:1023];
    initial for (int i = 0; i < 1024; i++) col_ram[i] = '0;
    // one port at 100 MHz: read the entry when the pixel arrives, write it
    // back the next clock (pixels are many clocks apart, so they never clash)
    logic [16:0] c_q, c_wd;
    logic        c_go = 1'b0;
    logic [8:0]  c_x;
    logic [7:0]  c_y;
    logic [9:0]  c_addr;
    assign c_addr = c_go ? {fc[0], c_x} : {fc[0], x};
    assign c_wd   = (c_q[16] == fc[1])          // already has data this frame
                  ? {fc[1], (c_y < c_q[15:8] ? c_y : c_q[15:8]), (c_y > c_q[7:0] ? c_y : c_q[7:0])}
                  : {fc[1], c_y, c_y};
    always_ff @(posedge clk) begin
        c_go <= v && acc;
        if (v && acc) begin
            c_x <= x;
            c_y <= y;
        end
        if (c_go) col_ram[c_addr] <= c_wd;
        c_q <= col_ram[c_addr];
    end
    // the first pixel of a run also extends its column range: only the run's
    // last pixel is reported, which is fine for the row/column extremes the
    // outline needs (columns inside a run are covered by the row entry).

    // ---------------- read side (25 MHz) ----------------
    (* ASYNC_REG = "TRUE" *) logic [1:0] rb_s = '0, rt_s = '0;
    logic [18:0] row_q;
    logic [16:0] col_q;
    logic [7:0]  rr;
    logic [8:0]  rc;
    always_ff @(posedge clk25) begin
        rb_s  <= {rb_s[0], rb_100};
        rt_s  <= {rt_s[0], rt_100};
        row_q <= row_ram[{rb_s[1], rd_row}];
        col_q <= col_ram[{rb_s[1], rd_col}];
        rr    <= rd_row;
        rc    <= rd_col;
    end

    function automatic logic near1(input logic [8:0] a, input logic [8:0] b);
        return (a > b) ? (a - b <= 9'd1) : (b - a <= 9'd1);
    endfunction

    logic row_hit, col_hit;
    assign row_hit = row_q[18] && (rc >= row_q[17:9]) && (rc <= row_q[8:0]) &&
                     (near1(rc, row_q[17:9]) || near1(rc, row_q[8:0]));
    assign col_hit = (col_q[16] == rt_s[1]) && (rr >= col_q[15:8]) && (rr <= col_q[7:0]) &&
                     (near1({1'b0, rr}, {1'b0, col_q[15:8]}) || near1({1'b0, rr}, {1'b0, col_q[7:0]}));
    assign on = row_hit || col_hit;
endmodule
