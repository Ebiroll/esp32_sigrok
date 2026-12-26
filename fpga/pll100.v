// 27 MHz -> 27 * 26 / 7 = 100.286 MHz (from Apicula's gowin_pll; exactly 100 is not possible)
module pll100(input clkin, output clkout, output lock);
    PLLVR #(
        .FCLKIN("27.0"), .IDIV_SEL(6), .FBDIV_SEL(25), .ODIV_SEL(8)
    ) pll (
        .CLKIN(clkin), .CLKOUT(clkout), .LOCK(lock),
        .CLKOUTP(), .CLKOUTD(), .CLKOUTD3(), .RESET(1'b0), .RESET_P(1'b0), .CLKFB(1'b0),
        .FBDSEL(6'b0), .IDSEL(6'b0), .ODSEL(6'b0), .PSDA(4'b0), .DUTYDA(4'b0), .FDLY(4'b0),
        .VREN(1'b1)
    );
endmodule
