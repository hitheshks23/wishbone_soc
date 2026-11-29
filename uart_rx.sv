`timescale 1ns/1ps

//When DATA1 is waiting to be read, DATA2 is in the pipeline, DATA3 might overwrite DATA2
//in this design.

module uart_rx #(
    parameter   int DATA_UART=8,
    //parameter   int CLK_FREQ =100_000_000,
    //parameter   int BAUD_RATE=115_200,
    parameter   int OVRSAMP  =16
)(
    input   logic   clk,rst_n,
    input   logic   os_tick,
    input   logic   rx,
    input   logic   ready,
    output  logic   rx_valid,
    output  logic   [DATA_UART-1:0]   rx_data
    );

    typedef enum logic[1:0] {IDLE,START,DATA,STOP} state;
    state   ps;

    localparam OS = $clog2(OVRSAMP);
    localparam BT = $clog2(DATA_UART);

    logic   [OS-1:0]    os_cnt;
    logic   [BT-1:0]    bit_cnt;
    logic   [DATA_UART-1:0]  rx_shift;
    
    logic   rx_d;
    //os_tick is heartbeat once every 54 cycles
    //os_cnt counts number of os_ticks (16)(OVRSAMP)
    //bit_cnt counts number of bits (8)(DATA_UART)

    //nsync reset
    always_ff @(posedge clk)begin
        if(!rst_n)begin
            ps <= IDLE;
            os_cnt <= 0;
            bit_cnt <= 0;
            rx_data <= '0;
            rx_valid <= 1'b0;
            rx_d <= 1'b1;
            rx_shift <= '0;
        end
        else begin
            rx_d <= rx;
            if(rx_valid && ready)
                rx_valid<=1'b0;
            case(ps)
                IDLE: begin
                    if(rx_d && !rx)begin //falling edge strictly not just low!
                        os_cnt<='0;
                        ps<=START;
                    end
                end
                START: begin
                    if(os_tick == 1)begin
                        if(os_cnt == OS'(OVRSAMP/2 -1) )begin
                            if(rx == 0)begin
                                os_cnt<='0;
                                bit_cnt<='0;
                                ps<=DATA;
                            end
                            else
                                ps<=IDLE;
                        end
                        else begin
                            ps<=START;
                            os_cnt<=os_cnt + 1'b1;
                        end
                    end
                    else
                        ps<=START;
                end
                DATA: begin
                    if(os_tick == 1)begin
                        if(os_cnt == OS'(OVRSAMP -1))begin
                            os_cnt<='0;
                            rx_shift<={rx,rx_shift[1 +: (DATA_UART-1)]};
                            if(bit_cnt == BT'(DATA_UART-1))begin
                                ps<=STOP;
                            end else begin
                                bit_cnt<=bit_cnt + 1'b1;
                                ps<=DATA;
                            end
                        end else begin
                            os_cnt<=os_cnt + 1'b1;
                            ps<=DATA;
                        end
                    end else begin
                        ps<=DATA;
                    end
                end
                STOP: begin
                    if(os_tick == 1'b1)begin
                        if(os_cnt == OS'(OVRSAMP-1))begin
                            if(rx == 1'b1)begin
                                //Lock rx_data if previous byte is still unread (rx_valid && !ready)
                                if(!rx_valid || ready)begin
                                    rx_data<=rx_shift;
                                    rx_valid<=1'b1;
                                end
                            end
                            // Always return to IDLE cleanly after stop bit
                            os_cnt<='0;
                            ps<=IDLE;
                        end else begin
                            os_cnt<=os_cnt + 1'b1;
                            ps<=STOP;
                        end
                    end else begin
                        ps<=STOP;
                    end
                end
            endcase
        end
    end

    // the synthesis keyword is always in comments and read by the synthesizer
    // ---------------------------------------------------------
    // SystemVerilog Assertions (SVA)
    // ---------------------------------------------------------
    // synthesis translate_off
    `ifndef SYNTHESIS

    // 1. Synchronous Reset Check (no disable iff)
    assert_reset_clean: assert property (
        @(posedge clk) !rst_n |=> (ps == IDLE && rx_valid == 1'b0 && os_cnt == '0 && bit_cnt == '0 && rx_data == '0)
    ) else $error("[UART_RX] Reset failed: FSM or outputs did not clear.");

    // 2. Valid-Ready Handshake Protocol
    assert_valid_hold: assert property (
        @(posedge clk) disable iff (!rst_n)
        (rx_valid && !ready) |=> (rx_valid && $stable(rx_data))
    ) else $error("[UART_RX] Handshake violation: rx_valid dropped or rx_data changed before ready!");

    assert_no_x_valid: assert property (
        @(posedge clk) disable iff (!rst_n)
        !$isunknown(rx_valid)
    ) else $error("[UART_RX] rx_valid is X/Z!");

    assert_no_x_data: assert property (
        @(posedge clk) disable iff (!rst_n)
        rx_valid |-> !$isunknown(rx_data)
    ) else $error("[UART_RX] rx_data is X/Z while rx_valid is high!");

    // 3. System-Level Stop-and-Wait Contract (Overrun Guard)
    assert_no_overrun: assert property (
        @(posedge clk) disable iff (!rst_n)
        (ps == STOP && os_tick && (os_cnt == OS'(OVRSAMP - 1)) && (rx == 1'b1)) |-> !(rx_valid && !ready)
    ) else $error("[UART_RX] Overrun: new byte arrived while previous byte was still unread!");

    // 4. Legal FSM State Transitions
    assert_fsm_idle: assert property (
        @(posedge clk) disable iff (!rst_n)
        (ps == IDLE) |=> (ps inside {IDLE, START})
    ) else $error("[UART_RX] Illegal transition from IDLE!");

    assert_fsm_start: assert property (
        @(posedge clk) disable iff (!rst_n)
        (ps == START) |=> (ps inside {START, DATA, IDLE})
    ) else $error("[UART_RX] Illegal transition from START!");

    assert_fsm_data: assert property (
        @(posedge clk) disable iff (!rst_n)
        (ps == DATA) |=> (ps inside {DATA, STOP})
    ) else $error("[UART_RX] Illegal transition from DATA!");

    assert_fsm_stop: assert property (
        @(posedge clk) disable iff (!rst_n)
        (ps == STOP) |=> (ps inside {STOP, IDLE})
    ) else $error("[UART_RX] Illegal transition from STOP!");

    // 5. Sampling, Glitch Rejection & Framing Integrity
    assert_start_glitch_reject: assert property (
        @(posedge clk) disable iff (!rst_n)
        (ps == START && os_tick && (os_cnt == OS'(OVRSAMP/2 - 1)) && (rx == 1'b1)) |=> (ps == IDLE)
    ) else $error("[UART_RX] Start-bit glitch was not rejected!");

    assert_stop_framing_err: assert property (
        @(posedge clk) disable iff (!rst_n)
        (ps == STOP && os_tick && (os_cnt == OS'(OVRSAMP - 1)) && (rx == 1'b0) && !rx_valid) |=> (!rx_valid && ps == IDLE)
    ) else $error("[UART_RX] Framing error: asserted rx_valid on a low stop bit!");

    assert_os_cnt_freeze: assert property (
        @(posedge clk) disable iff (!rst_n)
        ((ps inside {START, DATA, STOP}) && !os_tick) |=> $stable(os_cnt)
    ) else $error("[UART_RX] os_cnt changed without os_tick!");

    // 6. Functional Coverage
    cover_rx_handshake: cover property (
        @(posedge clk) disable iff (!rst_n)
        (rx_valid && ready)
    );

    cover_backpressure: cover property (
        @(posedge clk) disable iff (!rst_n)
        (rx_valid && !ready) ##[1:10] ready
    );

    cover_start_glitch: cover property (
        @(posedge clk) disable iff (!rst_n)
        (ps == START && os_tick && (os_cnt == OS'(OVRSAMP/2 - 1)) && (rx == 1'b1))
    );

    cover_framing_err: cover property (
        @(posedge clk) disable iff (!rst_n)
        (ps == STOP && os_tick && (os_cnt == OS'(OVRSAMP - 1)) && (rx == 1'b0))
    );

    `endif
    // synthesis translate_on

endmodule