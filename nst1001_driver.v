// ============================================================================
// Module: nst1001_driver
// Description: NST1001 数字温度传感器驱动模块 (纳芯微/NOVOSENSE)
//              NST1001 采用单线PWM输出接口，高电平脉宽与低电平脉宽的
//              比值编码温度信息。
//
//              温度计算公式:
//              Temperature (°C) = (t_HIGH / t_LOW) × 410 - 272.15
//
//              为避免浮点运算，内部使用定点数计算，输出温度放大100倍
//              （即 temp_data = 2500 表示 25.00°C, temp_data = 4000 表示 -40.00°C 时 temp_sign=1）
//
//              测量范围: -40°C ~ +125°C
//              传感器输出频率: ~1kHz（周期约1ms）
//              默认系统时钟: 50MHz
// ============================================================================

module nst1001_driver #(
    parameter CLK_FREQ = 50_000_000    // 系统时钟频率，默认50MHz
)(
    input  wire        clk,            // 系统时钟
    input  wire        rst_n,          // 复位信号（低有效）
    input  wire        nst_data,       // NST1001 传感器数据线（单线PWM输入）
    output reg         data_valid,     // 温度数据有效标志（脉冲，持续1个时钟周期）
    output reg  [15:0] temp_data,      // 温度绝对值 (放大100倍, 如2500=25.00°C)
    output reg         temp_sign       // 温度符号: 0=正温度, 1=负温度
);

    // ========================================================================
    // 参数定义
    // ========================================================================
    // 超时阈值: 如果超过5ms没有边沿变化，认为超时（传感器周期约1ms）
    localparam TIMEOUT_CNT = CLK_FREQ / 200;  // 5ms

    // 计数器位宽: 需要能容纳超时计数值
    localparam CNT_W = $clog2(TIMEOUT_CNT + 1);

    // 除法位宽 (乘以41000后最大约32位)
    localparam DIV_BITS = 32;

    // ========================================================================
    // 内部信号
    // ========================================================================
    // 输入同步与边沿检测
    reg [2:0] nst_sync;               // 三级同步寄存器（消除亚稳态）
    wire      nst_pos;                 // 上升沿检测
    wire      nst_neg;                 // 下降沿检测

    // 脉宽计数器
    reg [CNT_W-1:0] pulse_cnt;        // 脉冲宽度计数器
    reg [CNT_W-1:0] high_width;       // 高电平脉宽（时钟周期数）
    reg [CNT_W-1:0] low_width;        // 低电平脉宽（时钟周期数）

    // 主状态机
    localparam S_IDLE      = 3'd0;    // 空闲，等待第一个上升沿
    localparam S_HIGH      = 3'd1;    // 测量高电平脉宽
    localparam S_LOW       = 3'd2;    // 测量低电平脉宽
    localparam S_CALC_INIT = 3'd3;    // 初始化除法
    localparam S_CALC_DIV  = 3'd4;    // 执行逐位除法
    localparam S_DONE      = 3'd5;    // 输出结果

    reg [2:0] state;

    // 除法运算寄存器
    reg [DIV_BITS-1:0] dividend;      // 被除数 (high_width × 41000)
    reg [DIV_BITS-1:0] divisor;       // 除数 (low_width)
    reg [DIV_BITS-1:0] quotient;      // 商
    reg [DIV_BITS:0]   acc;           // 累加器 (比被除数宽1位)
    reg [5:0]          bit_cnt;       // 除法位计数器

    // 温度计算临时变量
    reg [31:0] temp_calc;             // 除法结果（ratio × 100）

    // ========================================================================
    // 输入同步 - 三级同步消除亚稳态
    // ========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            nst_sync <= 3'b000;
        else
            nst_sync <= {nst_sync[1:0], nst_data};
    end

    assign nst_pos = (nst_sync[1] == 1'b1) && (nst_sync[2] == 1'b0);  // 上升沿
    assign nst_neg = (nst_sync[1] == 1'b0) && (nst_sync[2] == 1'b1);  // 下降沿

    // ========================================================================
    // 主状态机 - 测量脉宽并计算温度
    // ========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= S_IDLE;
            pulse_cnt  <= {CNT_W{1'b0}};
            high_width <= {CNT_W{1'b0}};
            low_width  <= {CNT_W{1'b0}};
            data_valid <= 1'b0;
            temp_data  <= 16'd0;
            temp_sign  <= 1'b0;
            dividend   <= 32'd0;
            divisor    <= 32'd0;
            quotient   <= 32'd0;
            acc        <= 33'd0;
            bit_cnt    <= 6'd0;
            temp_calc  <= 32'd0;
        end else begin
            // 默认清除 data_valid
            data_valid <= 1'b0;

            case (state)
                // ============================================================
                // 空闲状态：等待上升沿开始测量
                // ============================================================
                S_IDLE: begin
                    pulse_cnt <= {CNT_W{1'b0}};
                    if (nst_pos) begin
                        state     <= S_HIGH;
                        pulse_cnt <= {{(CNT_W-1){1'b0}}, 1'b1};
                    end
                end

                // ============================================================
                // 测量高电平脉宽
                // ============================================================
                S_HIGH: begin
                    if (nst_neg) begin
                        // 下降沿到来，记录高电平脉宽
                        high_width <= pulse_cnt;
                        pulse_cnt  <= {{(CNT_W-1){1'b0}}, 1'b1};
                        state      <= S_LOW;
                    end else if (pulse_cnt >= TIMEOUT_CNT[CNT_W-1:0]) begin
                        // 超时，回到空闲状态
                        state     <= S_IDLE;
                        pulse_cnt <= {CNT_W{1'b0}};
                    end else begin
                        pulse_cnt <= pulse_cnt + 1'b1;
                    end
                end

                // ============================================================
                // 测量低电平脉宽
                // ============================================================
                S_LOW: begin
                    if (nst_pos) begin
                        // 上升沿到来，记录低电平脉宽，开始计算
                        low_width <= pulse_cnt;
                        state     <= S_CALC_INIT;
                    end else if (pulse_cnt >= TIMEOUT_CNT[CNT_W-1:0]) begin
                        // 超时，回到空闲状态
                        state     <= S_IDLE;
                        pulse_cnt <= {CNT_W{1'b0}};
                    end else begin
                        pulse_cnt <= pulse_cnt + 1'b1;
                    end
                end

                // ============================================================
                // 初始化除法运算
                // Temperature × 100 = (high × 41000) / low - 27215
                // ============================================================
                S_CALC_INIT: begin
                    // 检查除数是否为0
                    if (low_width == {CNT_W{1'b0}}) begin
                        state <= S_IDLE;
                    end else begin
                        // 被除数 = high_width × 41000
                        dividend <= {{(32-CNT_W){1'b0}}, high_width} * 32'd41000;
                        divisor  <= {{(32-CNT_W){1'b0}}, low_width};
                        quotient <= 32'd0;
                        acc      <= 33'd0;
                        bit_cnt  <= 6'd31;     // 从最高位开始
                        state    <= S_CALC_DIV;
                    end
                end

                // ============================================================
                // 逐位除法（恢复余数法）
                // 每个时钟周期处理1位，共需32个周期
                // ============================================================
                S_CALC_DIV: begin
                    // 将被除数的当前位移入累加器
                    acc <= {acc[31:0], dividend[bit_cnt]};

                    // 注意: 比较和减法使用移位后的值
                    // 由于时序要求，我们在下一拍对上一拍的acc做判断
                    // 这里采用组合逻辑方式：先移位，再比较
                    if ({acc[31:0], dividend[bit_cnt]} >= {1'b0, divisor}) begin
                        acc <= {acc[31:0], dividend[bit_cnt]} - {1'b0, divisor};
                        quotient[bit_cnt] <= 1'b1;
                    end else begin
                        quotient[bit_cnt] <= 1'b0;
                    end

                    if (bit_cnt == 6'd0) begin
                        state <= S_DONE;
                    end else begin
                        bit_cnt <= bit_cnt - 1'b1;
                    end
                end

                // ============================================================
                // 输出温度结果
                // quotient = (high_width × 41000) / low_width
                // temp_celsius × 100 = quotient - 27215
                // 例: 25°C → quotient = 29715, temp_data = 2500
                //    -40°C → quotient = 23215, temp_data = 4000, temp_sign = 1
                // ============================================================
                S_DONE: begin
                    temp_calc <= quotient;

                    if (quotient >= 32'd27215) begin
                        // 正温度或零度
                        temp_data <= quotient[15:0] - 16'd27215;
                        temp_sign <= 1'b0;
                    end else begin
                        // 负温度
                        temp_data <= 16'd27215 - quotient[15:0];
                        temp_sign <= 1'b1;
                    end
                    data_valid <= 1'b1;
                    state      <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
