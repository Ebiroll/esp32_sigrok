// LilyGO T-FPGA: the red LED (IOB5A) blinks at 0.8 Hz from the 27 MHz oscillator
module top(input clk, output led);
    reg [24:0] count = 0;
    always @(posedge clk) count <= count + 1;
    assign led = count[24];
endmodule
