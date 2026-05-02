// ============================================================================
// Testbench: led_blink_tb
// Description: LED点灯模块仿真验证
// ============================================================================
`timescale 1ns / 1ps

module led_blink_tb;

    // 仿真参数 - 使用较小的频率值加快仿真速度
    parameter CLK_FREQ   = 100;  // 仿真用小值，方便观察
    parameter BLINK_FREQ = 1;
    parameter LED_NUM    = 4;

    // 信号声明
    reg                  clk;
    reg                  rst_n;
    reg                  mode;
    wire [LED_NUM-1:0]   led;

    // 实例化被测模块
    led_blink #(
        .CLK_FREQ   (CLK_FREQ),
        .BLINK_FREQ (BLINK_FREQ),
        .LED_NUM    (LED_NUM)
    ) u_led_blink (
        .clk    (clk),
        .rst_n  (rst_n),
        .mode   (mode),
        .led    (led)
    );

    // 时钟生成: 10ns周期 (100MHz)
    initial clk = 1'b0;
    always #5 clk = ~clk;

    // 仿真流程
    initial begin
        // 初始化
        rst_n = 1'b0;
        mode  = 1'b0;

        // 复位
        #20;
        rst_n = 1'b1;
        $display("[%0t] Reset released", $time);

        // --------------------------------------------------
        // 测试模式0: 全部LED闪烁
        // --------------------------------------------------
        $display("[%0t] === Mode 0: Blink ===", $time);
        mode = 1'b0;
        repeat (5) begin
            @(posedge u_led_blink.tick);
            @(posedge clk);
            $display("[%0t] LED = %b", $time, led);
        end

        // --------------------------------------------------
        // 测试模式1: 流水灯
        // --------------------------------------------------
        $display("[%0t] === Mode 1: Running LED ===", $time);
        mode = 1'b1;
        repeat (8) begin
            @(posedge u_led_blink.tick);
            @(posedge clk);
            $display("[%0t] LED = %b", $time, led);
        end

        $display("[%0t] === Simulation Done ===", $time);
        $finish;
    end

    // 波形输出（可用 GTKWave 查看）
    initial begin
        $dumpfile("led_blink_tb.vcd");
        $dumpvars(0, led_blink_tb);
    end

endmodule
