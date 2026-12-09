//==============================================================================
// mul.v —— 32x32 -> 64 位乘法器（单级流水）
//
// 端口：
//   mul_clk    : 时钟
//   resetn     : 低有效异步复位（与 testbench 及 CPU 风格一致）
//   mul_signed : 1=有符号乘法，0=无符号乘法
//   x, y       : 32 位乘数
//   result     : 64 位乘积，比输入延迟 1 个时钟
//
// 实现说明：
//   用一次 33x33 有符号乘法同时覆盖有符号与无符号两种语义：
//     mul_signed=1 时把 x/y 按符号扩展成 33 位（值不变）；
//     mul_signed=0 时补最高位 0（即当作无符号正数）。
//   乘积取低 64 位，即 32x32 的完整乘积（|积| < 2^63，64 位足够）。
//   输入寄存 + 乘法（综合时推断 DSP48）构成一级流水，兼顾面积与时序。
//==============================================================================

module mul (
    input  wire               mul_clk,
    input  wire               resetn,
    input  wire               mul_signed,
    input  wire [31:0]        x,
    input  wire [31:0]        y,
    output reg  signed [63:0] result
);

    // 符号扩展：有符号时补符号位，无符号时补 0
    wire signed [32:0] x_ext = {mul_signed & x[31], x};
    wire signed [32:0] y_ext = {mul_signed & y[31], y};

    // 33x33 有符号乘积（66 位），低 64 位即所需结果
    wire signed [65:0] product = x_ext * y_ext;

    always @(posedge mul_clk) begin
        if (!resetn) result <= 64'sd0;
        else         result <= product[63:0];
    end

endmodule
