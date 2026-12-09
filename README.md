# LoongArch32 CPU

A 5-stage pipelined CPU implementing the **LoongArch32 (reduced) instruction set**, written in Verilog, targeting the Xilinx Artix-7 (Vivado 2019.2).

> 基于课程提供的单周期 CPU 框架扩展而来：流水线、AXI4 总线桥、CSR/异常/中断、乘除法、TLB 子系统与大部分数据通路均为自行实现。

## Overview / 项目简介

- **ISA**: LoongArch32 reduced (LA32R)
- **Pipeline**: IF / ID / EXE / MEM / WB, with forwarding, load-use / MUL-DIV / memory stalls
- **Bus**: class-SRAM handshaking converted to a single AXI4 master through a 2x1 bridge (instruction + data)
- **System**: CSR file (CRMD/PRMD/ECFG/ESTAT/ERA/BADV/EENTRY/SAVE0-3/TID/TCFG/TVAL/TICLR), interrupts, exceptions (SYS/BRK/INE/ADEF/ALE), ERTN
- **MMU**: 16-entry fully-associative TLB with two parallel search ports, dedicated read/write ports, INVTLB; TLB instructions (TLBSRCH/TLBRD/TLBWR/TLBFILL/INVTLB) and TLB CSRs (TLBIDX/TLBEHI/TLBELO0/TLBELO1/ASID/TLBRENTRY)
- **Arithmetic**: MUL/DIV/MOD (signed/unsigned) multi-cycle units

## Architecture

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

- Fetch and data accesses are arbitrated by `axi_bridge_2x1.v`.
- CSR / exception / ERTN handling is centralized in `csr.v`; exceptions are committed in WB.
- TLB instructions execute in WB so that preceding CSR writes are visible.

## Files

| File | Description |
|---|---|
| `src/mycpu_top.v` | Top-level: pipeline, control, CSR integration, TLB integration, AXI bridge wrapper |
| `src/csr.v` | CSR file, timer, interrupt/exception handling, TLB CSRs |
| `src/tlb.v` | 16-entry fully-associative TLB (4KB / 4MB pages, dual search, INVTLB) |
| `src/alu.v` | ALU |
| `src/mul.v` / `src/div.v` | Multi-cycle multiply / divide |
| `src/regfile.v` | 32x32 register file |
| `src/decoder_*.v` | Instruction decoders |
| `src/axi_bridge_2x1.v` | Class-SRAM to AXI4 bridge |
| `src/*.tcl` | Project setup / board scripts |

## Design highlights

- **4KB / 4MB pages**: TLB compares `VPPN[18:0]` for 4KB and `VPPN[18:9]` for 4MB (10 bits, `VA[31:22]`), matching the architecture spec.
- **Dual search ports**: fetch and load/store can translate in the same cycle.
- **INVTLB sub-match**: `cond1=~G`, `cond2=G`, `cond3=ASID`, `cond4=VPPN`; op 0-6 combinations and reserved op → INE.
- **WB-stage TLB execution**: avoids CSR read-after-write hazards without extra forwarding.
- **Store suppression**: young stores are suppressed when an older instruction redirects in MEM/WB.

## Provenance & Acknowledgement

This project started from the **single-cycle CPU skeleton provided by the Loongson "Computer Organization" course**. The 5-stage pipeline, AXI4 bridge, CSR/exception/interrupt subsystem, arithmetic units and the MMU/TLB subsystem were implemented and heavily modified by the author. The original course framework and any files derived from it remain the property of Loongson Technology Corporation Limited; this repository is shared for learning and portfolio purposes only.

## License

Personal code in this repository is released under the MIT License (see `LICENSE`). Framework-derived parts retain their original copyright (Loongson Technology Corporation Limited).
