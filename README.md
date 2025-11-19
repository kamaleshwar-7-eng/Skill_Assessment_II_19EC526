# Seismic Signal Detector – FPGA (Spartan-7 Boolean Board)



## Aim  
To design and simulate a **seismic vibration detector** using Verilog and implement it on the Spartan-7 Boolean FPGA board.

---

## Objectives  
- Generate pseudo-random vibration signals  
- Compare intensity with threshold  
- Use FSM to trigger SAFE / WARNING / ALARM  
- Display system status on 7-segment + LEDs  
- Verify operation using simulation and FPGA hardware  

---

## Apparatus  
- Vivado 2024.1  
- Spartan-7 Boolean Board (XC7S50-CSGA324)  

---
## Block Diagram  

<img width="1024" height="1024" alt="89383e5b-748a-40b8-b88e-66111cf15dd4" src="https://github.com/user-attachments/assets/ba6ebb58-0531-4879-86c3-1071e5fc5c70" />

---

# ⭐ **VERILOG CODE**

```verilog
module sensor_emulator(
    input wire clk,
    input wire reset,
    output reg [7:0] vibration_value
);
    wire feedback;
    assign feedback = vibration_value[7] ^ vibration_value[5] ^
                      vibration_value[4] ^ vibration_value[3];

    always @(posedge clk or posedge reset) begin
        if (reset)
            vibration_value <= 8'h5A;
        else
            vibration_value <= {vibration_value[6:0], feedback};
    end
endmodule


module intensity_comparator(
    input wire [7:0] vibration_value,
    input wire [7:0] threshold,
    output wire above_threshold
);
    assign above_threshold = (vibration_value >= threshold);
endmodule


module alarm_fsm(
    input wire clk,
    input wire reset,
    input wire above_threshold,
    output reg [1:0] state,
    output reg alarm,
    output reg warning_led
);
    localparam SAFE    = 2'b00;
    localparam WARNING = 2'b01;
    localparam ALARM   = 2'b10;

    reg [3:0] high_count, low_count;

    localparam HIGH_WARN = 3;
    localparam HIGH_ALRM = 5;
    localparam LOW_SAFE  = 4;

    always @(posedge clk or posedge reset) begin
        if (reset) begin
            state <= SAFE;
            high_count <= 0;
            low_count  <= 0;
            alarm      <= 0;
            warning_led<= 0;
        end else begin
            case (state)

            SAFE: begin
                alarm = 0;
                warning_led = 0;

                if (above_threshold) begin
                    high_count <= high_count + 1;
                    if (high_count >= HIGH_WARN) begin
                        state <= WARNING;
                        high_count <= 0;
                    end
                end else high_count <= 0;
            end

            WARNING: begin
                warning_led = 1;

                if (above_threshold) begin
                    high_count <= high_count + 1;
                    if (high_count >= HIGH_ALRM) begin
                        state <= ALARM;
                        high_count <= 0;
                    end
                end else begin
                    low_count <= low_count + 1;
                    if (low_count >= LOW_SAFE) begin
                        state <= SAFE;
                        low_count <= 0;
                    end
                end
            end

            ALARM: begin
                alarm = 1;
                warning_led = 1;

                if (!above_threshold) begin
                    low_count <= low_count + 1;
                    if (low_count >= LOW_SAFE) begin
                        state <= SAFE;
                        low_count <= 0;
                    end
                end
            end
            endcase
        end
    end
endmodule


module seven_seg_driver(
    input wire clk,
    input wire reset,
    input wire [7:0] vibration_value,
    input wire [1:0] state,
    output reg [7:0] seg,
    output reg [3:0] an
);

    localparam LOW_MAX = 8'd85;
    localparam MED_MAX = 8'd170;

    reg [17:0] clk_div = 0;
    wire refresh_clk = clk_div[17];

    always @(posedge clk)
        clk_div <= clk_div + 1;

    reg [1:0] digit_select;

    always @(posedge refresh_clk or posedge reset) begin
        if (reset)
            digit_select <= 0;
        else
            digit_select <= digit_select + 1;
    end

    reg [3:0] digit_data;

    always @(*) begin
        case (digit_data)
            4'h0: seg = 8'b11000000;
            4'h1: seg = 8'b11111001;
            4'hA: seg = 8'b11000111; // L
            4'hB: seg = 8'b11001000; // M
            4'hC: seg = 8'b10001001; // H
            default: seg = 8'b11111111;
        endcase
    end

    always @(*) begin
        case (digit_select)
        2'b00: begin
            an = 4'b1110;
            if (vibration_value <= LOW_MAX) digit_data = 4'hA;
            else if (vibration_value <= MED_MAX) digit_data = 4'hB;
            else digit_data = 4'hC;
        end
        2'b01: begin
            an = 4'b1101;
            case(state)
                2'b00: digit_data = 4'h5;
                2'b01: digit_data = 4'h1;
                2'b10: digit_data = 4'hA;
            endcase
        end
        2'b10: begin an = 4'b1011; digit_data = vibration_value[7:4]; end
        2'b11: begin an = 4'b0111; digit_data = vibration_value[3:0]; end
        endcase
    end
endmodule


module clock_divider(
    input wire clk_in,
    input wire reset,
    output reg clk_out
);
    reg [23:0] count = 0;
    localparam DIV = 24'd8_388_608;

    always @(posedge clk_in or posedge reset) begin
        if (reset) begin
            clk_out <= 0;
            count <= 0;
        end else begin
            if (count == DIV) begin
                count <= 0;
                clk_out <= ~clk_out;
            end else count <= count + 1;
        end
    end
endmodule


module seismic_detector_top(
    input wire clk,
    input wire btn_reset_n,
    output wire [7:0] D0_SEG,
    output wire [3:0] D0_AN,
    output wire [15:0] led
);
    wire reset = ~btn_reset_n;

    wire slow_clk;
    wire [7:0] vibration_value;
    wire above_threshold;
    wire [1:0] state;
    wire alarm, warning_led;
    wire [7:0] threshold = 8'd150;

    assign led[15:8] = vibration_value;
    assign led[7] = alarm;
    assign led[6] = warning_led;
    assign led[5] = above_threshold;
    assign led[4:3] = state;
    assign led[2:0] = {alarm, warning_led, ~alarm & ~warning_led};

    clock_divider u1(clk, reset, slow_clk);
    sensor_emulator u2(slow_clk, reset, vibration_value);
    intensity_comparator u3(vibration_value, threshold, above_threshold);
    alarm_fsm u4(clk, reset, above_threshold, state, alarm, warning_led);
    seven_seg_driver u5(clk, reset, vibration_value, state, D0_SEG, D0_AN);
endmodule
```
# **TESTBENCH**
```verilog

module tb_seismic_detector;
    reg clk = 0;
    reg btn_reset_n;
    wire [7:0] D0_SEG;
    wire [3:0] D0_AN;
    wire [15:0] led;

    seismic_detector_top dut(clk, btn_reset_n, D0_SEG, D0_AN, led);

    always #5 clk = ~clk;

    initial begin
        btn_reset_n = 0;
        #100 btn_reset_n = 1;
        #5000 $finish;
    end
endmodule
```
## Constraint file ##
```verilog
# Boolean Board – Seismic Detector Constraints

set_property CFGBVS VCCO [current_design]
set_property CONFIG_VOLTAGE 3.3 [current_design]

create_clock -period 10.000 -name clk -waveform {0 5} [get_ports clk]

set_property -dict {PACKAGE_PIN J2 IOSTANDARD LVCMOS33} [get_ports btn_reset_n]

set_property -dict {PACKAGE_PIN G1 IOSTANDARD LVCMOS33} [get_ports led[0]]
set_property -dict {PACKAGE_PIN G2 IOSTANDARD LVCMOS33} [get_ports led[1]]
set_property -dict {PACKAGE_PIN F1 IOSTANDARD LVCMOS33} [get_ports led[2]]
set_property -dict {PACKAGE_PIN F2 IOSTANDARD LVCMOS33} [get_ports led[3]]
set_property -dict {PACKAGE_PIN E1 IOSTANDARD LVCMOS33} [get_ports led[4]]
set_property -dict {PACKAGE_PIN E2 IOSTANDARD LVCMOS33} [get_ports led[5]]
set_property -dict {PACKAGE_PIN E3 IOSTANDARD LVCMOS33} [get_ports led[6]]
set_property -dict {PACKAGE_PIN E5 IOSTANDARD LVCMOS33} [get_ports led[7]]
set_property -dict {PACKAGE_PIN E6 IOSTANDARD LVCMOS33} [get_ports led[8]]
set_property -dict {PACKAGE_PIN C3 IOSTANDARD LVCMOS33} [get_ports led[9]]
set_property -dict {PACKAGE_PIN B2 IOSTANDARD LVCMOS33} [get_ports led[10]]
set_property -dict {PACKAGE_PIN A2 IOSTANDARD LVCMOS33} [get_ports led[11]]
set_property -dict {PACKAGE_PIN B3 IOSTANDARD LVCMOS33} [get_ports led[12]]
set_property -dict {PACKAGE_PIN A3 IOSTANDARD LVCMOS33} [get_ports led[13]]
set_property -dict {PACKAGE_PIN B4 IOSTANDARD LVCMOS33} [get_ports led[14]]
set_property -dict {PACKAGE_PIN A4 IOSTANDARD LVCMOS33} [get_ports led[15]]

set_property -dict {PACKAGE_PIN D5 IOSTANDARD LVCMOS33} [get_ports {D0_AN[0]}]
set_property -dict {PACKAGE_PIN C4 IOSTANDARD LVCMOS33} [get_ports {D0_AN[1]}]
set_property -dict {PACKAGE_PIN C7 IOSTANDARD LVCMOS33} [get_ports {D0_AN[2]}]
set_property -dict {PACKAGE_PIN A8 IOSTANDARD LVCMOS33} [get_ports {D0_AN[3]}]

set_property -dict {PACKAGE_PIN D7 IOSTANDARD LVCMOS33} [get_ports {D0_SEG[0]}]
set_property -dict {PACKAGE_PIN C5 IOSTANDARD LVCMOS33} [get_ports {D0_SEG[1]}]
set_property -dict {PACKAGE_PIN A5 IOSTANDARD LVCMOS33} [get_ports {D0_SEG[2]}]
set_property -dict {PACKAGE_PIN B7 IOSTANDARD LVCMOS33} [get_ports {D0_SEG[3]}]
set_property -dict {PACKAGE_PIN A7 IOSTANDARD LVCMOS33} [get_ports {D0_SEG[4]}]
set_property -dict {PACKAGE_PIN D6 IOSTANDARD LVCMOS33} [get_ports {D0_SEG[5]}]
set_property -dict {PACKAGE_PIN B5 IOSTANDARD LVCMOS33} [get_ports {D0_SEG[6]}]
set_property -dict {PACKAGE_PIN A6 IOSTANDARD LVCMOS33} [get_ports {D0_SEG[7]}]

```
## Simulation output 
<img width="1920" height="1200" alt="image" src="https://github.com/user-attachments/assets/1d8a50d9-31e9-4eda-a2a9-b4c888cb248d" />

## Report
- This project implements a real-time Seismic Signal Detector using Verilog on a Spartan-7 FPGA.  
- A pseudo-random vibration generator simulates ground movement, which is compared to a threshold to classify activity as SAFE, WARNING, or ALARM.  
- A finite state machine handles all transitions using hysteresis to avoid false triggers.  
- Vibration intensity and system state are displayed on a multiplexed 7-segment unit, while LEDs provide instant visual alerts.  
- The design was simulated in Vivado and implemented successfully on hardware.  
- The system demonstrates LFSR generation, FSM design, threshold detection, and FPGA-based display control.
  

## Result 
The seismic detector successfully simulated and operated on the FPGA, accurately displaying vibration level and state transitions on both LEDs and the 7-segment display.
The system reliably detected SAFE, WARNING, and ALARM conditions.
