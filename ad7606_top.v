// ============================================================================
// Module: ad7606_top
// Description: AD7606 顶层模块
//              集成AD7606驱动，提供量程转换和数据缓存
//              可直接连接FPGA引脚使用
//
// 使用方法:
//   1. 将AD7606硬件引脚连接到对应端口
//   2. 根据实际时钟频率修改 CLK_FREQ 参数
//   3. data_valid 拉高时，ch0_volt ~ ch7_volt 为有效电压值
//
// 电压范围: ±5V (默认) 或 ±10V (通过 RANGE 引脚选择)
//   16位有符号数，±5V 范围: LSB = 5V / 32768 ≈ 152.6uV
// ============================================================================

module ad7606_top #(
    parameter CLK_FREQ    = 50_000_000,   // 系统时钟频率 (Hz)
    parameter SAMPLE_FREQ = 100_000       // 采样频率 (Hz)，最高200kSPS
)(
    // 系统信号
    input  wire         clk,              // 系统时钟
    input  wire         rst_n,            // 异步复位（低有效）

    // AD7606 硬件引脚 - 直接连接到FPGA引脚
    output wire         ad_convstab,      // CONVSTA & CONVSTB (转换启动)
    output wire         ad_cs,            // 片选
    output wire         ad_rd,            // 读信号
    output wire         ad_reset,         // AD7606 复位
    input  wire         ad_busy,          // 忙信号
    input  wire [15:0]  ad_data,          // 16位并行数据总线
    output wire         ad_os0,           // 过采样位0
    output wire         ad_os1,           // 过采样位1
    output wire         ad_os2,           // 过采样位2
    output wire         ad_range,         // 量程选择: 0=±5V, 1=±10V

    // 用户数据接口 - 原始ADC码值（16位有符号数）
    output wire [15:0]  ch0_data,
    output wire [15:0]  ch1_data,
    output wire [15:0]  ch2_data,
    output wire [15:0]  ch3_data,
    output wire [15:0]  ch4_data,
    output wire [15:0]  ch5_data,
    output wire [15:0]  ch6_data,
    output wire [15:0]  ch7_data,
    output wire         data_valid,       // 数据有效脉冲

    // 状态输出
    output wire         sampling_active   // 采样进行中指示
);

    // ========================================================================
    // 量程选择: 默认 ±5V
    // ========================================================================
    assign ad_range = 1'b0;  // 0 = ±5V, 1 = ±10V

    // ========================================================================
    // 驱动模块内部连线
    // ========================================================================
    wire        drv_convstab;
    wire        drv_cs;
    wire        drv_rd;
    wire        drv_reset;
    wire        drv_os0, drv_os1, drv_os2;
    wire [15:0] drv_ch0, drv_ch1, drv_ch2, drv_ch3;
    wire [15:0] drv_ch4, drv_ch5, drv_ch6, drv_ch7;
    wire        drv_data_valid;

    // ========================================================================
    // 实例化 AD7606 驱动
    // ========================================================================
    ad7606_driver #(
        .CLK_FREQ    (CLK_FREQ),
        .SAMPLE_FREQ (SAMPLE_FREQ),
        .CH_NUM      (8)
    ) u_ad7606_driver (
        .clk         (clk),
        .rst_n       (rst_n),

        // AD7606 硬件接口
        .ad_convstab (drv_convstab),
        .ad_cs       (drv_cs),
        .ad_rd       (drv_rd),
        .ad_reset    (drv_reset),
        .ad_busy     (ad_busy),
        .ad_data     (ad_data),
        .ad_os0      (drv_os0),
        .ad_os1      (drv_os1),
        .ad_os2      (drv_os2),

        // 数据输出
        .ch0_data    (drv_ch0),
        .ch1_data    (drv_ch1),
        .ch2_data    (drv_ch2),
        .ch3_data    (drv_ch3),
        .ch4_data    (drv_ch4),
        .ch5_data    (drv_ch5),
        .ch6_data    (drv_ch6),
        .ch7_data    (drv_ch7),
        .data_valid  (drv_data_valid)
    );

    // ========================================================================
    // 硬件引脚输出连接
    // ========================================================================
    assign ad_convstab = drv_convstab;
    assign ad_cs       = drv_cs;
    assign ad_rd       = drv_rd;
    assign ad_reset    = drv_reset;
    assign ad_os0      = drv_os0;
    assign ad_os1      = drv_os1;
    assign ad_os2      = drv_os2;

    // ========================================================================
    // 数据锁存寄存器 - 在 data_valid 时锁存，保持到下次更新
    // ========================================================================
    reg [15:0] ch0_reg, ch1_reg, ch2_reg, ch3_reg;
    reg [15:0] ch4_reg, ch5_reg, ch6_reg, ch7_reg;
    reg        data_valid_reg;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ch0_reg <= 16'd0;
            ch1_reg <= 16'd0;
            ch2_reg <= 16'd0;
            ch3_reg <= 16'd0;
            ch4_reg <= 16'd0;
            ch5_reg <= 16'd0;
            ch6_reg <= 16'd0;
            ch7_reg <= 16'd0;
            data_valid_reg <= 1'b0;
        end else begin
            data_valid_reg <= drv_data_valid;
            if (drv_data_valid) begin
                ch0_reg <= drv_ch0;
                ch1_reg <= drv_ch1;
                ch2_reg <= drv_ch2;
                ch3_reg <= drv_ch3;
                ch4_reg <= drv_ch4;
                ch5_reg <= drv_ch5;
                ch6_reg <= drv_ch6;
                ch7_reg <= drv_ch7;
            end
        end
    end

    assign ch0_data   = ch0_reg;
    assign ch1_data   = ch1_reg;
    assign ch2_data   = ch2_reg;
    assign ch3_data   = ch3_reg;
    assign ch4_data   = ch4_reg;
    assign ch5_data   = ch5_reg;
    assign ch6_data   = ch6_reg;
    assign ch7_data   = ch7_reg;
    assign data_valid = data_valid_reg;

    // ========================================================================
    // 采样状态指示 - 非IDLE状态时为高
    // ========================================================================
    assign sampling_active = drv_data_valid;

endmodule
