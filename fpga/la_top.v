// 100 MS/s logic analyzer for the LilyGO T-FPGA: D0-D7 on P5 pins 1-8 (3.3 V only!),
// read out by the ESP32-S3. The red LED is on while it waits for a trigger.
module top(input clk, input [7:0] in, input link, input cs_n, input sck, input mosi, output miso, output led);
    wire clk100, lock;
    wire [2:0] state;
    reg  [1:0] lock_s = 0;
    pll100 pll(.clkin(clk), .clkout(clk100), .lock(lock));
    always @(posedge clk100) lock_s <= {lock_s[0], lock};
    la la(.clk(clk100), .rst(~lock_s[1]), .in(in), .link(link), .cs_n(cs_n), .sck(sck), .mosi(mosi),
          .miso(miso), .state_o(state));
    assign led = (state == 1) | (state == 2);
endmodule
