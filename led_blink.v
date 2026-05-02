// ============================================================================
// Module: led_blink
// Description: LED blinking module (LED点灯/流水灯)
//              Supports single LED blink and running LED (流水灯) modes.
//              Default clock: 50MHz (adjustable via parameter)
// ============================================================================

module led_blink #(
    parameter CLK_FREQ   = 50_000_000,  // 时钟频率，默认50MHz
    parameter BLINK_FREQ = 1,           // 闪烁频率，默认1Hz
    parameter LED_NUM    = 4            // LED数量，默认4个
)(
    input  wire                 clk,    // 系统时钟
    input  wire                 rst_n,  // 复位信号（低有效）
    input  wire                 mode,   // 模式选择: 0=闪烁, 1=流水灯
    output reg  [LED_NUM-1:0]   led     // LED输出
);

    // ========================================================================
    // 计数器参数计算
    // ========================================================================
    localparam MAX_CNT = CLK_FREQ / BLINK_FREQ - 1;  // 计数器最大值
    localparam CNT_W   = $clog2(MAX_CNT + 1);        // 计数器位宽

    // ========================================================================
    // 内部信号
    // ========================================================================
    reg [CNT_W-1:0] cnt;          // 分频计数器
    wire            tick;          // 节拍信号（每个闪烁周期产生一次）
    reg [LED_NUM-1:0] shift_reg;  // 流水灯移位寄存器
    reg             blink_state;   // 闪烁状态

    // ========================================================================
    // 分频计数器 - 将高频时钟分频到可见的闪烁频率
    // ========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            cnt <= {CNT_W{1'b0}};
        else if (cnt >= MAX_CNT[CNT_W-1:0])
            cnt <= {CNT_W{1'b0}};
        else
            cnt <= cnt + 1'b1;
    end

    assign tick = (cnt == MAX_CNT[CNT_W-1:0]);

    // ========================================================================
    // 模式0: LED全部闪烁
    // ========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            blink_state <= 1'b0;
        else if (tick)
            blink_state <= ~blink_state;
    end

    // ========================================================================
    // 模式1: 流水灯（跑马灯）
    // ========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            shift_reg <= {{(LED_NUM-1){1'b0}}, 1'b1};  // 初始：最低位亮
        else if (tick) begin
            if (shift_reg[LED_NUM-1])
                shift_reg <= {{(LED_NUM-1){1'b0}}, 1'b1};  // 回到起点
            else
                shift_reg <= shift_reg << 1;                // 左移一位
        end
    end

    // ========================================================================
    // LED输出选择
    // ========================================================================
    always @(*) begin
        case (mode)
            1'b0: led = {LED_NUM{blink_state}};  // 全部同时闪烁
            1'b1: led = shift_reg;                // 流水灯
            default: led = {LED_NUM{1'b0}};
        endcase
    end

endmodule
