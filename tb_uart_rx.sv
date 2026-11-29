`timescale 1ns/1ps

module tb_uart_rx;

    // ---------------------------------------------------------
    // Parameters
    // ---------------------------------------------------------
    localparam int DATA_UART = 8;
    localparam int CLK_FREQ  = 100_000_000;
    localparam int BAUD_RATE = 115_200;
    localparam int OVRSAMP   = 16;

    localparam int OS_DIV    = (CLK_FREQ + (BAUD_RATE * OVRSAMP) / 2) / (BAUD_RATE * OVRSAMP); // 54
    localparam int BIT_CLKS  = OS_DIV * OVRSAMP; // 864 clk cycles per UART bit

    // ---------------------------------------------------------
    // Signals
    // ---------------------------------------------------------
    logic                 clk;
    logic                 rst_n;
    logic                 os_tick;
    logic                 rx;
    logic                 ready;
    logic                 rx_valid;
    logic [DATA_UART-1:0] rx_data;

    int pass_cnt = 0;
    int fail_cnt = 0;

    // ---------------------------------------------------------
    // DUT Instantiation
    // ---------------------------------------------------------
    uart_rx #(
        .DATA_UART (DATA_UART),
        .CLK_FREQ  (CLK_FREQ),
        .BAUD_RATE (BAUD_RATE),
        .OVRSAMP   (OVRSAMP)
    ) dut (
        .clk      (clk),
        .rst_n    (rst_n),
        .os_tick  (os_tick),
        .rx       (rx),
        .ready    (ready),
        .rx_valid (rx_valid),
        .rx_data  (rx_data)
    );

    // ---------------------------------------------------------
    // 100 MHz Clock & Oversampling Tick Generator
    // ---------------------------------------------------------
    initial clk = 1'b0;
    always #5 clk = ~clk;

    int os_div_cnt;
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            os_div_cnt <= 0;
            os_tick    <= 1'b0;
        end else begin
            if (os_div_cnt == OS_DIV - 1) begin
                os_div_cnt <= 0;
                os_tick    <= 1'b1;
            end else begin
                os_div_cnt <= os_div_cnt + 1;
                os_tick    <= 1'b0;
            end
        end
    end

    // ---------------------------------------------------------
    // Helper Tasks
    // ---------------------------------------------------------
    task automatic apply_reset();
        rst_n = 1'b0;
        rx    = 1'b1; // UART idle high
        ready = 1'b1;
        repeat (5) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);
    endtask

    // Drives one 8N1 UART frame (LSB first). Set bad_stop=1 to inject a framing error.
    task automatic send_uart_frame(input logic [7:0] data, input bit bad_stop = 1'b0);
        // Start bit (0)
        @(negedge clk);
        rx = 1'b0;
        repeat (BIT_CLKS) @(posedge clk);

        // 8 Data bits (LSB first)
        for (int i = 0; i < 8; i++) begin
            @(negedge clk);
            rx = data[i];
            repeat (BIT_CLKS) @(posedge clk);
        end

        // Stop bit (1 = valid, 0 = framing error)
        @(negedge clk);
        rx = bad_stop ? 1'b0 : 1'b1;
        repeat (BIT_CLKS) @(posedge clk);

        // Return line to idle high
        @(negedge clk);
        rx = 1'b1;
    endtask

    // Waits for rx_valid, optionally stalls ready for stall_cycles, and checks rx_data
    task automatic expect_rx_byte(input logic [7:0] expected, input int stall_cycles = 0);
        int timeout = 0;

        @(negedge clk);
        ready = (stall_cycles == 0) ? 1'b1 : 1'b0;

        // Wait for rx_valid with timeout guard
        while (!rx_valid) begin
            @(posedge clk);
            timeout++;
            if (timeout > BIT_CLKS * 12) begin
                $error("[TB] TIMEOUT waiting for rx_valid (expected 0x%02h)", expected);
                fail_cnt++;
                return;
            end
        end

        // If testing backpressure, hold ready=0 and verify rx_valid & rx_data stay stable
        if (stall_cycles > 0) begin
            repeat (stall_cycles) begin
                @(posedge clk);
                if (!rx_valid || rx_data !== expected) begin
                    $error("[TB] Backpressure FAIL: rx_valid=%b rx_data=0x%02h (expected 0x%02h)",
                           rx_valid, rx_data, expected);
                    fail_cnt++;
                    return;
                end
            end
            @(negedge clk);
            ready = 1'b1;
        end

        // Handshake completes on this posedge
        @(posedge clk);
        if (rx_data === expected) begin
            $display("[TB] PASS: Received 0x%02h (stall=%0d cycles)", rx_data, stall_cycles);
            pass_cnt++;
        end else begin
            $error("[TB] FAIL: Got 0x%02h, expected 0x%02h", rx_data, expected);
            fail_cnt++;
        end
    endtask

    // ---------------------------------------------------------
    // Main Test Sequence
    // ---------------------------------------------------------
    initial begin
        $display("=== Starting uart_rx Testbench ===");
        apply_reset();

        // -----------------------------------------------------
        // TEST 1: Standard Byte Reception (ready = 1)
        // -----------------------------------------------------
        $display("\n--- Test 1: Normal Reception (0xA5, 0x00, 0xFF, 0x5A) ---");
        begin
            logic [7:0] test_vec [4] = '{8'hA5, 8'h00, 8'hFF, 8'h5A};
            foreach (test_vec[i]) begin
                fork
                    send_uart_frame(test_vec[i]);
                    expect_rx_byte(test_vec[i], 0);
                join
                repeat (50) @(posedge clk); // Small inter-frame idle
            end
        end

        // -----------------------------------------------------
        // TEST 2: Valid-Ready Backpressure (hits cover_backpressure)
        // -----------------------------------------------------
        $display("\n--- Test 2: Valid-Ready Backpressure (stall = 6 cycles) ---");
        fork
            send_uart_frame(8'h3C);
            expect_rx_byte(8'h3C, 6);
        join
        repeat (50) @(posedge clk);

        // -----------------------------------------------------
        // TEST 3: Start-Bit Glitch Rejection (hits cover_start_glitch)
        // -----------------------------------------------------
        $display("\n--- Test 3: Start-Bit Glitch Rejection ---");
        @(negedge clk);
        ready = 1'b1;
        rx    = 1'b0;
        repeat (OS_DIV * 3) @(posedge clk); // Dip low for only 3/16 of a bit (< half bit)
        @(negedge clk);
        rx    = 1'b1;
        repeat (BIT_CLKS * 2) begin
            @(posedge clk);
            if (rx_valid) begin
                $error("[TB] FAIL: rx_valid asserted on a start-bit glitch!");
                fail_cnt++;
            end
        end
        $display("[TB] PASS: Start-bit glitch cleanly rejected.");
        pass_cnt++;

        // -----------------------------------------------------
        // TEST 4: Framing Error (Low Stop Bit - hits cover_framing_err)
        // -----------------------------------------------------
        $display("\n--- Test 4: Framing Error (Bad Stop Bit) ---");
        fork
            send_uart_frame(8'hDE, 1'b1); // bad_stop = 1
            begin
                repeat (BIT_CLKS * 11) begin
                    @(posedge clk);
                    if (rx_valid) begin
                        $error("[TB] FAIL: rx_valid asserted despite framing error!");
                        fail_cnt++;
                    end
                end
            end
        join
        $display("[TB] PASS: Framing error suppressed rx_valid.");
        pass_cnt++;

        // Verify clean recovery after framing error
        fork
            send_uart_frame(8'hC3);
            expect_rx_byte(8'hC3, 0);
        join

        // -----------------------------------------------------
        // TEST 5: Back-to-Back Burst with Varying Stalls
        // -----------------------------------------------------
        $display("\n--- Test 5: Back-to-Back Burst (Zero Inter-Frame Gap) ---");
        begin
            logic [7:0] burst [4] = '{8'h11, 8'h22, 8'h44, 8'h88};
            int         stalls[4] = '{0, 3, 8, 1};
            fork
                begin
                    foreach (burst[i]) send_uart_frame(burst[i]);
                end
                begin
                    foreach (burst[i]) expect_rx_byte(burst[i], stalls[i]);
                end
            join
        end

        // -----------------------------------------------------
        // Summary
        // -----------------------------------------------------
        repeat (100) @(posedge clk);
        $display("\n========================================");
        $display("  TESTBENCH COMPLETE: %0d PASS, %0d FAIL", pass_cnt, fail_cnt);
        $display("========================================");
        if (fail_cnt > 0) $fatal(1, "Simulation failed.");
        $finish;
    end

endmodule