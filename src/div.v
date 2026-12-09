//==============================================================================
// div.v —— 32 位除法 / 取余器（恢复余数法，多周期）
//
// 端口：
//   div_clk    : 时钟
//   resetn     : 低有效异步复位
//   div        : 启动信号（高有效），上升后开始计算
//   div_signed : 1=有符号除法，0=无符号除法
//   x          : 被除数
//   y          : 除数
//   s          : 商
//   r          : 余数
//   complete   : 计算完成标志，有效时 s/r 可读；div 撤销后回空闲
//
// 语义（与 LoongArch 及黄金 trace 一致）：
//   有符号：商向零取整，余数符号跟随被除数；
//   无符号：直接按 32 位无符号数相除。
//   除数为 0 时，商与余数均返回 0（与原实现保持一致，避免仿真异常）。
//
// 实现说明：
//   先取 |x|、|y| 做无符号迭代，最后按符号还原。
//   每拍完成 1 位：余数左移并移入被除数位，试减除数；
//   不够减则恢复（保持左移值），商位记 0，否则记 1。
//   32 次迭代 + 1 拍锁存 = 约 33 拍完成，满足 testbench 的 34 拍上限。
//==============================================================================

module div (
    input  wire        div_clk,
    input  wire        resetn,
    input  wire        div,
    input  wire        div_signed,
    input  wire [31:0] x,
    input  wire [31:0] y,
    output reg  [31:0] s,
    output reg  [31:0] r,
    output reg         complete
);

    localparam [1:0] IDLE = 2'd0,
                     CALC = 2'd1,
                     DONE = 2'd2;

    reg [1:0]  state;       // 状态机
    reg [4:0]  cnt;         // 迭代计数 0..31
    reg [32:0] rem;         // 余数（33 位，便于判断正负）
    reg [31:0] quo;         // 商（逐位构建）
    reg [31:0] x_abs, y_abs;// 绝对值
    reg        x_sign, y_sign; // 被除数/除数符号位

    // 除数零扩展成 33 位无符号
    wire [32:0] y_ext     = {1'b0, y_abs};
    // 余数左移 1 位并移入被除数对应位
    wire [32:0] rem_shift = {rem[31:0], x_abs[31 - cnt]};
    // 试减
    wire [32:0] rem_sub   = rem_shift - y_ext;
    wire        rem_neg   = rem_sub[32];              // 试减结果为负
    wire [32:0] rem_next  = rem_neg ? rem_shift : rem_sub; // 负则恢复
    wire [31:0] quo_next  = {quo[30:0], ~rem_neg};    // 左移并移入本拍商位

    always @(posedge div_clk) begin
        if (!resetn) begin
            state    <= IDLE;
            cnt      <= 5'd0;
            rem      <= 33'd0;
            quo      <= 32'd0;
            x_abs    <= 32'd0;
            y_abs    <= 32'd1;
            x_sign   <= 1'b0;
            y_sign   <= 1'b0;
            s        <= 32'd0;
            r        <= 32'd0;
            complete <= 1'b0;
        end
        else begin
            case (state)
            //------------------------------------------------------------
            // 空闲：等待启动，锁存操作数并求绝对值
            //------------------------------------------------------------
            IDLE: begin
                complete <= 1'b0;
                if (div) begin
                    if (y == 32'd0) begin
                        // 除零：商、余数均返回 0
                        s        <= 32'd0;
                        r        <= 32'd0;
                        complete <= 1'b1;
                        state    <= DONE;
                    end
                    else begin
                        x_sign <= div_signed & x[31];
                        y_sign <= div_signed & y[31];
                        x_abs  <= (div_signed & x[31]) ? (~x + 32'd1) : x;
                        y_abs  <= (div_signed & y[31]) ? (~y + 32'd1) : y;
                        rem    <= 33'd0;
                        quo    <= 32'd0;
                        cnt    <= 5'd0;
                        state  <= CALC;
                    end
                end
            end
            //------------------------------------------------------------
            // 迭代：每拍 1 位，共 32 次
            //------------------------------------------------------------
            CALC: begin
                rem <= rem_next;
                quo <= quo_next;
                if (cnt == 5'd31) begin
                    // 最后一次迭代，同时按符号还原并输出
                    s        <= (x_sign ^ y_sign) ? (~quo_next + 32'd1) : quo_next;
                    r        <= x_sign ? (~rem_next[31:0] + 32'd1) : rem_next[31:0];
                    complete <= 1'b1;
                    state    <= DONE;
                end
                else begin
                    cnt <= cnt + 5'd1;
                end
            end
            //------------------------------------------------------------
            // 完成：保持输出，待 div 撤销后回空闲以便下一次启动
            //------------------------------------------------------------
            DONE: begin
                if (!div) begin
                    complete <= 1'b0;
                    state    <= IDLE;
                end
            end
            default: state <= IDLE;
            endcase
        end
    end

endmodule
