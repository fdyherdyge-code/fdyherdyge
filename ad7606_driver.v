// ============================================================================
// Module: ad7606_driver
// Description: AD7606 8通道16位ADC并行接口驱动
//              支持8通道同步采样，并行数据读取
//              时序符合AD7606数据手册规范
//
// AD7606 关键时序参数 (参考数据手册):
//   - t_CONV (转换时间):  最大 4us
//   - t_CS   (CS建立时间): 最小 0ns
//   - t_RD   (RD低电平宽度): 最小 25ns
//   - t_RD_H (RD高电平恢复): 最小 25ns
//   - t_ACC  (数据访问时间): 最大 21ns
//
// 状态机流程:
//   IDLE -> CONV_START -> WAIT_BUSY -> READ_CH -> READ_DONE -> IDLE
// ============================================================================

module ad7606_driver #(
    parameter CLK_FREQ    = 50_000_000,   // 系统时钟频率 (Hz)
    parameter SAMPLE_FREQ = 200_000,      // 采样频率 (Hz)，最高200kSPS
    parameter CH_NUM      = 8             // 通道数量 (1~8)
)(
    // 系统信号
    input  wire                 clk,       // 系统时钟
    input  wire                 rst_n,     // 异步复位（低有效）

    // AD7606 硬件接口
    output reg                  ad_convstab, // 转换启动信号 (CONVSTA & CONVSTB，active low)
    output reg                  ad_cs,       // 片选信号 (active low)
    output reg                  ad_rd,       // 读信号 (active low)
    output wire                 ad_reset,    // AD7606 复位信号 (active high)
    input  wire                 ad_busy,     // 忙信号 (转换中为高)
    input  wire [15:0]          ad_data,     // 16位并行数据总线
    output wire                 ad_os0,      // 过采样设置位0
    output wire                 ad_os1,      // 过采样设置位1
    output wire                 ad_os2,      // 过采样设置位2

    // 用户数据接口
    output reg  [15:0]          ch0_data,    // 通道0数据
    output reg  [15:0]          ch1_data,    // 通道1数据
    output reg  [15:0]          ch2_data,    // 通道2数据
    output reg  [15:0]          ch3_data,    // 通道3数据
    output reg  [15:0]          ch4_data,    // 通道4数据
    output reg  [15:0]          ch5_data,    // 通道5数据
    output reg  [15:0]          ch6_data,    // 通道6数据
    output reg  [15:0]          ch7_data,    // 通道7数据
    output reg                  data_valid   // 数据有效标志（一次采样完成后拉高一个时钟周期）
);

    // ========================================================================
    // 过采样配置: 000 = 无过采样 (默认)
    // ========================================================================
    assign ad_os0 = 1'b0;
    assign ad_os1 = 1'b0;
    assign ad_os2 = 1'b0;

    // ========================================================================
    // 参数计算
    // ========================================================================
    // 采样周期计数器
    localparam SAMPLE_CNT_MAX = CLK_FREQ / SAMPLE_FREQ - 1;
    localparam SAMPLE_CNT_W   = $clog2(SAMPLE_CNT_MAX + 1);

    // CONVST脉冲宽度: 至少50ns → 取100ns保证余量
    localparam CONV_PULSE_CNT = CLK_FREQ / 10_000_000;  // ≈ 100ns
    // RD低电平宽度: 至少25ns → 取100ns保证余量
    localparam RD_LOW_CNT     = CLK_FREQ / 10_000_000;  // ≈ 100ns
    // RD高电平恢复时间: 至少25ns → 取100ns
    localparam RD_HIGH_CNT    = CLK_FREQ / 10_000_000;  // ≈ 100ns
    // 复位脉冲宽度: 至少50ns → 取1us
    localparam RESET_CNT_MAX  = CLK_FREQ / 1_000_000;   // ≈ 1us

    // ========================================================================
    // 状态机定义
    // ========================================================================
    localparam [2:0] S_RESET      = 3'd0;  // 上电复位AD7606
    localparam [2:0] S_IDLE       = 3'd1;  // 空闲，等待采样时刻
    localparam [2:0] S_CONV_START = 3'd2;  // 发起转换（CONVST拉低）
    localparam [2:0] S_WAIT_BUSY  = 3'd3;  // 等待BUSY信号变低（转换完成）
    localparam [2:0] S_READ_CH    = 3'd4;  // 逐通道读取数据
    localparam [2:0] S_READ_DONE  = 3'd5;  // 读取完成

    reg [2:0] state;
    reg [2:0] next_state;

    // ========================================================================
    // 内部信号
    // ========================================================================
    reg [SAMPLE_CNT_W-1:0] sample_cnt;    // 采样周期计数器
    reg [15:0]             delay_cnt;      // 通用延时计数器
    reg [3:0]              ch_index;       // 当前读取的通道号
    reg [1:0]              rd_phase;       // RD时序阶段: 0=CS/RD拉低, 1=锁存数据, 2=RD拉高恢复

    // 上电复位控制
    reg                    ad_reset_reg;
    reg [15:0]             reset_cnt;

    assign ad_reset = ad_reset_reg;

    // ========================================================================
    // 采样周期计数器 - 控制采样速率
    // ========================================================================
    wire sample_tick;
    assign sample_tick = (sample_cnt == SAMPLE_CNT_MAX[SAMPLE_CNT_W-1:0]);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            sample_cnt <= {SAMPLE_CNT_W{1'b0}};
        else if (state == S_IDLE) begin
            if (sample_tick)
                sample_cnt <= {SAMPLE_CNT_W{1'b0}};
            else
                sample_cnt <= sample_cnt + 1'b1;
        end else
            sample_cnt <= {SAMPLE_CNT_W{1'b0}};
    end

    // ========================================================================
    // BUSY信号同步（跨时钟域处理）
    // ========================================================================
    reg ad_busy_d0, ad_busy_d1;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ad_busy_d0 <= 1'b0;
            ad_busy_d1 <= 1'b0;
        end else begin
            ad_busy_d0 <= ad_busy;
            ad_busy_d1 <= ad_busy_d0;
        end
    end

    // ========================================================================
    // 状态机 - 时序逻辑（状态转移）
    // ========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            state <= S_RESET;
        else
            state <= next_state;
    end

    // ========================================================================
    // 状态机 - 组合逻辑（次态判断）
    // ========================================================================
    always @(*) begin
        next_state = state;
        case (state)
            S_RESET: begin
                if (reset_cnt >= RESET_CNT_MAX[15:0])
                    next_state = S_IDLE;
            end

            S_IDLE: begin
                if (sample_tick)
                    next_state = S_CONV_START;
            end

            S_CONV_START: begin
                if (delay_cnt >= CONV_PULSE_CNT[15:0])
                    next_state = S_WAIT_BUSY;
            end

            S_WAIT_BUSY: begin
                if (!ad_busy_d1)  // BUSY变低，转换完成
                    next_state = S_READ_CH;
            end

            S_READ_CH: begin
                if (ch_index >= CH_NUM[3:0] && rd_phase == 2'd0)
                    next_state = S_READ_DONE;
            end

            S_READ_DONE: begin
                next_state = S_IDLE;
            end

            default: next_state = S_RESET;
        endcase
    end

    // ========================================================================
    // 上电复位计数器
    // ========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            reset_cnt    <= 16'd0;
            ad_reset_reg <= 1'b1;  // 复位有效
        end else if (state == S_RESET) begin
            if (reset_cnt < RESET_CNT_MAX[15:0])
                reset_cnt <= reset_cnt + 1'b1;
            else
                ad_reset_reg <= 1'b0;  // 释放复位
        end else begin
            ad_reset_reg <= 1'b0;
        end
    end

    // ========================================================================
    // CONVST信号控制
    // ========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            ad_convstab <= 1'b1;  // 空闲为高
        else if (state == S_CONV_START)
            ad_convstab <= 1'b0;  // 转换期间拉低
        else
            ad_convstab <= 1'b1;
    end

    // ========================================================================
    // 延时计数器（用于CONVST脉冲宽度计时）
    // ========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            delay_cnt <= 16'd0;
        else if (state == S_CONV_START)
            delay_cnt <= delay_cnt + 1'b1;
        else
            delay_cnt <= 16'd0;
    end

    // ========================================================================
    // 数据读取控制 - CS, RD 信号及通道计数
    //
    // 读取每个通道的时序:
    //   rd_phase 0: CS=0, RD=0 (拉低，开始读)
    //   rd_phase 1: 保持RD=0，等待数据稳定后锁存
    //   rd_phase 2: RD=1 (拉高恢复)，准备下一通道
    // ========================================================================
    reg [15:0] rd_delay_cnt;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ad_cs        <= 1'b1;
            ad_rd        <= 1'b1;
            ch_index     <= 4'd0;
            rd_phase     <= 2'd0;
            rd_delay_cnt <= 16'd0;
        end else if (state == S_READ_CH) begin
            case (rd_phase)
                2'd0: begin
                    // 拉低CS和RD
                    ad_cs    <= 1'b0;
                    ad_rd    <= 1'b0;
                    rd_phase <= 2'd1;
                    rd_delay_cnt <= 16'd0;
                end

                2'd1: begin
                    // 等待RD低电平保持时间，然后锁存数据
                    if (rd_delay_cnt >= RD_LOW_CNT[15:0]) begin
                        // 锁存当前通道数据
                        case (ch_index)
                            4'd0: ch0_data <= ad_data;
                            4'd1: ch1_data <= ad_data;
                            4'd2: ch2_data <= ad_data;
                            4'd3: ch3_data <= ad_data;
                            4'd4: ch4_data <= ad_data;
                            4'd5: ch5_data <= ad_data;
                            4'd6: ch6_data <= ad_data;
                            4'd7: ch7_data <= ad_data;
                            default: ;
                        endcase
                        ad_rd    <= 1'b1;  // RD拉高
                        rd_phase <= 2'd2;
                        rd_delay_cnt <= 16'd0;
                    end else begin
                        rd_delay_cnt <= rd_delay_cnt + 1'b1;
                    end
                end

                2'd2: begin
                    // 等待RD高电平恢复时间
                    if (rd_delay_cnt >= RD_HIGH_CNT[15:0]) begin
                        ch_index <= ch_index + 1'b1;
                        rd_phase <= 2'd0;
                        rd_delay_cnt <= 16'd0;
                    end else begin
                        rd_delay_cnt <= rd_delay_cnt + 1'b1;
                    end
                end

                default: rd_phase <= 2'd0;
            endcase
        end else begin
            // 非读取状态，信号恢复空闲
            ad_cs        <= 1'b1;
            ad_rd        <= 1'b1;
            ch_index     <= 4'd0;
            rd_phase     <= 2'd0;
            rd_delay_cnt <= 16'd0;
        end
    end

    // ========================================================================
    // 数据有效标志 - 所有通道读取完成后拉高一个时钟周期
    // ========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            data_valid <= 1'b0;
        else if (state == S_READ_DONE)
            data_valid <= 1'b1;
        else
            data_valid <= 1'b0;
    end

endmodule
