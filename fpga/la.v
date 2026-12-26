// Logic analyzer core: 8 inputs, 16384 samples, one sample per clock at best.
// Read out over SPI (mode 0, MSB first, at most clk/10 = 10 MHz). See la_top.v for the pins.
//
// Every command is one byte after CS goes low:
//   9F  -> 4 bytes: 'L' 'A' version log2(depth)
//   02  <- 9 bytes: flags divider(2) mask value rise fall pretrigger(2), high byte first
//          flags bit 0: record a counter instead of the inputs (self test)
//                bit 1: input 0 is "link", a wire from the ESP32-S3, for test signals
//          one sample every divider + 1 clocks
//          trigger: all inputs in "mask" equal "value", and an edge on any input in
//          "rise" or "fall". Without edges the level is enough; all zero = at once.
//          pretrigger: 1..16382 samples before the trigger
//   06  start,  07  trigger now,  04  stop
//   05  -> state: 0 idle, 1 filling the pretrigger, 2 waiting, 3 triggered, 4 done
//   03  -> all samples, oldest first (only when done). The trigger is at "pretrigger".
module la #(parameter AW = 14) (
    input            clk,
    input            rst,
    input      [7:0] in,
    input            link,
    input            cs_n, sck, mosi,
    output           miso,
    output     [2:0] state_o
);
    localparam IDLE = 0, PRE = 1, WAITING = 2, POST = 3, DONE = 4;

    // ---- SPI, sampled with clk ------------------------------------------------------
    reg [2:0] cs_s = 7, sck_s = 0;
    reg [1:0] mosi_s = 0;
    always @(posedge clk) begin
        cs_s   <= {cs_s[1:0], cs_n};
        sck_s  <= {sck_s[1:0], sck};
        mosi_s <= {mosi_s[0], mosi};
    end
    wire selected = ~cs_s[1];
    wire sck_rise = selected & sck_s[1] & ~sck_s[2];
    wire sck_fall = selected & ~sck_s[1] & sck_s[2];

    reg [2:0] bitn = 0;
    reg [7:0] rx = 0, cmd = 0, tx = 0;
    reg [3:0] byten = 0;            // 0 = command byte, stops at 15
    reg       got = 0;              // one clock: rx is a complete byte
    always @(posedge clk) begin
        got <= 0;
        if (!selected) begin
            bitn  <= 0;
        end else if (sck_rise) begin
            rx   <= {rx[6:0], mosi_s[1]};
            bitn <= bitn + 1;
            got  <= (bitn == 7);
        end
    end

    // ---- Settings and commands ------------------------------------------------------
    reg        test = 0, use_link = 0;
    reg [15:0] div = 0;
    reg [7:0]  mask = 0, value = 0, rise = 0, fall = 0;
    reg [AW-1:0] pre = 1;
    reg [7:0]  pre_h = 0;
    reg        arm = 0, force_t = 0, stop = 0;
    always @(posedge clk) begin
        arm <= 0; force_t <= 0; stop <= 0;
        if (!selected) begin
            byten <= 0;
            cmd   <= 0;
        end else if (got) begin
            if (byten != 15) byten <= byten + 1;
            if (byten == 0) begin
                cmd     <= rx;
                arm     <= (rx == 8'h06);
                force_t <= (rx == 8'h07);
                stop    <= (rx == 8'h04);
            end else if (cmd == 8'h02) case (byten)
                1: {use_link, test} <= rx[1:0];
                2: div[15:8]  <= rx;
                3: div[7:0]   <= rx;
                4: mask       <= rx;
                5: value      <= rx;
                6: rise       <= rx;
                7: fall       <= rx;
                8: pre_h      <= rx;
                9: pre        <= {pre_h[AW-9:0], rx};
                default: ;
            endcase
        end
    end

    // ---- Sampling: s0, s1 synchronise the inputs ------------------------------------
    reg [7:0]  s0 = 0, s1 = 0, count = 0;
    reg [15:0] divn = 0;
    reg        tick = 0;
    always @(posedge clk) begin
        s0 <= {in[7:1], use_link ? link : in[0]};
        s1 <= s0;
        if (arm || divn == 0) divn <= div; else divn <= divn - 1;
        tick <= (divn == 0) & ~arm;
        if (tick) count <= count + 1;
    end

    // The trigger takes three steps; the samples are delayed by the same time
    reg [7:0] a = 0, a_prev = 0, b = 0, c = 0;
    reg       va = 0, vb = 0, vc = 0, level = 0, edge_r = 0, edge_f = 0, no_edge = 0, hit = 0;
    always @(posedge clk) begin
        va <= tick;
        if (tick) begin a <= test ? count : s1; a_prev <= a; end
        vb <= va; b <= a;
        level   <= ((a ^ value) & mask) == 0;
        edge_r  <= (a & ~a_prev & rise) != 0;
        edge_f  <= (~a & a_prev & fall) != 0;
        no_edge <= (rise | fall) == 0;
        vc <= vb; c <= b;
        hit <= level & (no_edge | edge_r | edge_f);
    end

    // ---- Capture into a ring buffer -------------------------------------------------
    reg [7:0]    mem [0:(1 << AW)-1];
    reg [AW-1:0] wptr = 0, left = 0;
    reg [2:0]    state = IDLE;
    reg          forced = 0, last = 0;
    wire         running = (state == PRE) | (state == WAITING) | (state == POST);
    wire         we = vc & running;
    assign state_o = state;
    always @(posedge clk) if (we) mem[wptr] <= c;
    always @(posedge clk) begin
        if (we) wptr <= wptr + 1;
        if (force_t) forced <= 1;
        case (state)
            PRE: if (vc) begin                      // "left" samples still to come
                left <= left - 1;
                if (left == 1) state <= WAITING;
            end
            WAITING: begin
                left <= ~pre;                       // depth - 1 - pre
                if (vc && (hit | forced)) state <= POST;
            end
            POST: if (vc) begin
                left <= left - 1;
                if (left == 1) state <= DONE;
            end
            default: ;
        endcase
        if (arm) begin state <= PRE; left <= pre; forced <= 0; end
        if (stop | rst) state <= IDLE;
    end

    // ---- Reading --------------------------------------------------------------------
    wire         next = sck_fall & (bitn == 0);     // tx takes the next byte
    reg [AW-1:0] rptr = 0;
    reg [7:0]    q = 0;
    always @(posedge clk) q <= mem[rptr];
    always @(posedge clk) begin
        if (!selected) rptr <= wptr;                // the oldest sample
        else if (next && cmd == 8'h03) rptr <= rptr + 1;
    end
    reg [7:0] reply = 0;
    always @(posedge clk) case (cmd)
        8'h03: reply <= q;
        8'h05: reply <= {5'b0, state};
        8'h9F: reply <= byten == 1 ? "L" : byten == 2 ? "A" : byten == 3 ? 8'd2 : AW;
        default: reply <= 0;
    endcase
    // Bits change 3 to 4 clocks after the falling edge of SCK. The ESP32-S3 reads them well
    // after the rising edge, so they must not change earlier
    always @(posedge clk) begin
        if (next) tx <= reply;
        else if (sck_fall) tx <= {tx[6:0], 1'b0};
    end
    assign miso = tx[7];
endmodule
