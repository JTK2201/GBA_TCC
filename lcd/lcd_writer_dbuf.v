module lcd_writer_dbuf #(
    parameter integer COLS = 240,   // source frame width  (GBA)
    parameter integer ROWS = 160    // source frame height (GBA)
) (
    input  wire clk_W,          // PPU-side write clock
    input  wire clk_R,          // LCD-side read clock
    input  wire nrst,
    input  wire nEN,            // active-low global enable

    input  wire [15:0] pixel_i, // captured source pixel (already RGB565), row-major order
    input  wire        pixel_valid,

    output wire        ppu_en,        // 1 = the current source frame is being captured

    input  wire        rd_go,         // clk_R: a new frame may start streaming while high
                                      // (tie 1, or the synchronized panel TE output)
    input  wire        rd_en,         // consumer takes the presented scaled pixel
    output wire        pixel_valid_o, // 1 = pixel_o is valid
    output wire [15:0] pixel_o,

    // frame_start is a 1-cycle clk_W pulse at each source-frame boundary, BEFORE that frame's
    // first pixel. A frame is captured into the buffer that is neither the latest complete frame
    // nor the one being streamed; if the reader is still streaming that buffer the WHOLE frame is
    // skipped (frame_dropped) - the latest complete frame is kept, never overwritten.
    input  wire        frame_start,
    output wire        frame_dropped  // high while the current source frame is being skipped
);
    // Two whole source frames (2*COLS*ROWS RGB565 words, M10K) for a TRANSPOSING 2x2 upscaler.
    // The ILI9488 refreshes along its native 480 lines of 320 pixels; in landscape those lines
    // are source COLUMNS. Streaming in native order (MADCTL MV=0, window 320 cols x 480 pages)
    // keeps the panel write parallel to its scan, so no diagonal tear - but the first native line
    // needs every source row, hence a full frame. Two frames let the PPU fill one while the other
    // streams, so a streamed frame is never mixed with the next one.
    //
    // Output order (native panel order): for each source column x (twice, horizontal 2x), for
    // each source row y (twice, vertical 2x) -> pixel(x, y). COLS*ROWS*4 pixels per frame.
    //
    // Clock crossing is frame-granular. Writer -> reader: `latest` (index of the newest complete
    // buffer) is updated one clk_W before `pub_tog` toggles, so by the time the reader sees the
    // toggle through its 2-FF sync, the synchronized `latest` has long been stable. Reader ->
    // writer: `rd_busy`/`rd_buf`, sampled only at frame_start (the reader only ever starts on
    // `latest`, which the writer never targets, so a stale view can only cause a spurious drop).
    localparam integer FRAME = COLS * ROWS;
    localparam integer AW    = $clog2(2 * FRAME);
    localparam integer FW    = $clog2(FRAME);

    reg [15:0] buf_mem [0:2*FRAME-1];        // buffer b at [b*FRAME, b*FRAME+FRAME-1]

    // ---- write side (producer, clk_W) ----
    reg          wbuf      = 1'b0;           // buffer being captured
    reg          latest    = 1'b1;           // newest complete buffer (none yet: first target 0)
    reg          pub_tog   = 1'b0;           // toggles once per published frame
    reg          publish   = 1'b0;           // delay latest -> pub_tog by one clk_W
    reg          capturing = 1'b0;
    reg          dropped   = 1'b0;
    reg [FW-1:0] w         = 0;              // pixel index within the frame (row-major)

    reg          rd_busy = 1'b0, rd_buf = 1'b0;          // reader state (clk_R)
    reg  [1:0]   busy_s = 2'b00, rbuf_s = 2'b00;         // ... synced into clk_W

    wire         target   = ~latest;
    wire         conflict = busy_s[1] && (rbuf_s[1] == target);

    always @(posedge clk_W or negedge nrst) begin
        if (!nrst) begin
            wbuf <= 1'b0; latest <= 1'b1; pub_tog <= 1'b0; publish <= 1'b0;
            capturing <= 1'b0; dropped <= 1'b0; w <= 0;
        end else begin
            publish <= 1'b0;
            if (publish) pub_tog <= ~pub_tog;
            if (frame_start) begin
                capturing <= !nEN && !conflict;  // an unfinished frame is simply abandoned
                dropped   <= !nEN &&  conflict;
                wbuf      <= target;
                w         <= 0;
            end else if (capturing && pixel_valid) begin
                buf_mem[(wbuf ? FRAME : 0) + w] <= pixel_i;
                if (w == FRAME-1) begin
                    capturing <= 1'b0;
                    latest    <= wbuf;
                    publish   <= 1'b1;
                end else begin
                    w <= w + 1'b1;
                end
            end
        end
    end

    always @(posedge clk_W or negedge nrst)
        if (!nrst) begin busy_s <= 2'b00; rbuf_s <= 2'b00; end
        else begin busy_s <= {busy_s[0], rd_busy}; rbuf_s <= {rbuf_s[0], rd_buf}; end

    assign ppu_en        = capturing;
    assign frame_dropped = dropped;

    // ---- read side (consumer, clk_R) ----
    reg  [2:0]   tog_s = 3'b000;             // pub_tog sync + edge detect
    reg  [1:0]   latest_s = 2'b00;
    reg          pending = 1'b0;             // a published frame has not been streamed yet

    reg  [$clog2(COLS)-1:0] rx = 0;          // source column
    reg  [$clog2(ROWS)-1:0] ry = 0;          // source row
    reg  [FW-1:0]           roff = 0;        // ry * COLS
    reg                     hx = 1'b0, hy = 1'b0;   // 2x replication phases

    wire start = !nEN && !rd_busy && pending && rd_go;
    wire adv   = !nEN && rd_busy && rd_en;

    always @(posedge clk_R or negedge nrst) begin
        if (!nrst) begin
            tog_s <= 3'b000; latest_s <= 2'b00; pending <= 1'b0;
            rd_busy <= 1'b0; rd_buf <= 1'b0;
            rx <= 0; ry <= 0; roff <= 0; hx <= 1'b0; hy <= 1'b0;
        end else begin
            tog_s    <= {tog_s[1:0], pub_tog};
            latest_s <= {latest_s[0], latest};
            if (tog_s[2] != tog_s[1]) pending <= 1'b1;
            if (start) begin
                pending <= 1'b0;
                rd_busy <= 1'b1;
                rd_buf  <= latest_s[1];
                rx <= 0; ry <= 0; roff <= 0; hx <= 1'b0; hy <= 1'b0;
            end else if (adv) begin
                hy <= ~hy;
                if (hy) begin
                    if (ry == ROWS-1) begin
                        ry <= 0; roff <= 0;
                        hx <= ~hx;
                        if (hx) begin
                            if (rx == COLS-1) rd_busy <= 1'b0;   // whole frame streamed
                            else              rx <= rx + 1'b1;
                        end
                    end else begin
                        ry   <= ry + 1'b1;
                        roff <= roff + COLS;
                    end
                end
            end
        end
    end

    // Synchronous read (M10K). As in lcd_writer_fifo, the output lags the address by one clk_R,
    // so pixel_valid_o is masked for the cycle after every address change (start or advance).
    wire [AW-1:0] rd_addr = (rd_buf ? FRAME : 0) + roff + rx;
    reg  [15:0]   pixel_o_r    = 16'd0;
    reg           addr_changed = 1'b1;
    always @(posedge clk_R or negedge nrst) begin
        if (!nrst) begin
            pixel_o_r    <= 16'd0;
            addr_changed <= 1'b1;
        end else begin
            pixel_o_r    <= buf_mem[rd_addr];
            addr_changed <= start | adv;
        end
    end

    assign pixel_valid_o = !nEN && rd_busy && !addr_changed;
    assign pixel_o       = pixel_o_r;

endmodule
