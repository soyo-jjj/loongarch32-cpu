# LoongArch32 CPU

基于 Verilog 实现的 **LoongArch32（精简版）五级流水线 CPU**，目标器件 Xilinx Artix-7（Vivado 2019.2）。

> A 5-stage pipelined LoongArch32 (LA32R) CPU in Verilog: pipeline, AXI4, CSR/trap subsystem and a 16-entry TLB.

## 项目简介

本项目从课程提供的**单周期 CPU 框架**出发，自行实现并大幅扩展了：

- **五级流水线**：IF / ID / EXE / MEM / WB，含前递、load-use 停顿、乘除法停顿、访存握手停顿；
- **总线**：类 SRAM 握手接口经 2x1 仲裁桥转换为单路 AXI4 主口（取指 + 访存）；
- **系统控制**：CSR 文件（CRMD/PRMD/ECFG/ESTAT/ERA/BADV/EENTRY/SAVE0-3/TID/TCFG/TVAL/TICLR）、中断、异常（SYS/BRK/INE/ADEF/ALE）、ERTN；
- **MMU**：16 项全相联 TLB，双并行查找端口、独立读写端口、INVTLB；TLBSRCH/TLBRD/TLBWR/TLBFILL/INVTLB 五条指令；TLBIDX/TLBEHI/TLBELO0/TLBELO1/ASID/TLBRENTRY 六个 CSR；
- **运算单元**：MUL/DIV/MOD（有符号/无符号）多周期单元。

## 架构

```
        ┌────────┐   ┌────────┐   ┌────────┐   ┌────────┐   ┌────────┐
  PC ──►│   IF   │──►│   ID   │──►│  EXE   │──►│  MEM   │──►│   WB   │
        └────────┘   └────────┘   └────────┘   └────────┘   └────────┘
             │             │            │            │
             ▼             ▼            ▼            ▼
        inst_sram      regfile      alu/mul/div   data_sram
             │             │            │            │
             └─────────────┴────────────┴────────────┘
                         AXI4 2x1 bridge
                              │
                        single AXI master
```

- 取指与访存由 `axi_bridge_2x1.v` 轮询仲裁；
- CSR、异常与 ERTN 集中在 `csr.v`，异常在 WB 级提交；
- TLB 指令在 WB 级执行，保证前序 `csrwr` 写入的 CSR 已生效。

## 文件说明

| 文件 | 说明 |
|---|---|
| `src/mycpu_top.v` | 顶层：流水线、控制、CSR/TLB 集成、AXI 桥封装 |
| `src/csr.v` | CSR 文件、计时器、中断/异常处理、TLB CSR |
| `src/tlb.v` | 16 项全相联 TLB（4KB/4MB 页、双查找端口、INVTLB） |
| `src/alu.v` | ALU |
| `src/mul.v` / `src/div.v` | 多周期乘/除 |
| `src/regfile.v` | 32x32 通用寄存器堆 |
| `src/decoder_*.v` | 指令译码器 |
| `src/axi_bridge_2x1.v` | 类 SRAM → AXI4 桥 |
| `src/*.tcl` | 工程/板卡脚本 |

## 设计要点

- **4KB / 4MB 页**：4KB 比较 `VPPN[18:0]`；4MB 比较 `VPPN[18:9]`（10 位，`VA[31:22]`），符合架构规范。
- **双查找端口**：取指与访存可同拍完成地址转换。
- **INVTLB 子条件**：`cond1=~G`、`cond2=G`、`cond3=ASID`、`cond4=VPPN`，按 op 0~6 组合；保留 op 触发 INE。
- **WB 级 TLB 指令**：避免 CSR 读后写冒险，无需额外前递。
- **Store 抑制**：老指令在 MEM/WB 重定向时抑制年轻 store 写内存。

## 来源与致谢

本项目基于**龙芯中科“计算机组成原理”课程提供的单周期 CPU 框架**扩展而来。五级流水线、AXI4 桥、CSR/异常/中断、运算单元与 MMU/TLB 子系统由作者实现并大量修改。原始课程框架及衍生文件版权归龙芯中科技术股份有限公司所有；本仓库仅用于学习与作品展示。

## 许可证

仓库中个人实现部分采用 MIT License（见 `LICENSE`）；框架衍生部分保留原版权（龙芯中科技术股份有限公司）。
