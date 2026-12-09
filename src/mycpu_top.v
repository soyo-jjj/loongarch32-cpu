// OLD: module mycpu_top(
module mycpu_core(                                  // NEW: 原类 SRAM 接口 CPU 核心
    input  wire        clk,
    input  wire        resetn,
    // inst sram interface (handshaking)
    output wire        inst_sram_req,
    output wire        inst_sram_wr,
    output wire [ 1:0] inst_sram_size,
    output wire [ 3:0] inst_sram_wstrb,
    output wire [31:0] inst_sram_addr,
    output wire [31:0] inst_sram_wdata,
    input  wire        inst_sram_addr_ok,
    input  wire        inst_sram_data_ok,
    input  wire [31:0] inst_sram_rdata,
    // data sram interface (handshaking)
    output wire        data_sram_req,
    output wire        data_sram_wr,
    output wire [ 1:0] data_sram_size,
    output wire [ 3:0] data_sram_wstrb,
    output wire [31:0] data_sram_addr,
    output wire [31:0] data_sram_wdata,
    input  wire        data_sram_addr_ok,
    input  wire        data_sram_data_ok,
    input  wire [31:0] data_sram_rdata,
    // trace debug interface
    output wire [31:0] debug_wb_pc,
    output wire [ 3:0] debug_wb_rf_we,
    output wire [ 4:0] debug_wb_rf_wnum,
    output wire [31:0] debug_wb_rf_wdata
);
reg         reset;
always @(posedge clk) reset <= ~resetn;

reg         valid;
always @(posedge clk) begin
    if (reset) begin
        valid <= 1'b0;
    end
    else begin
        valid <= 1'b1;
    end
end

wire [31:0] seq_pc;
wire [31:0] nextpc;
wire        br_taken;
wire [31:0] br_target;
reg  [31:0] pc;

wire [11:0] alu_op;
wire        load_op;
wire        src1_is_pc;
wire        src2_is_imm;
wire        res_from_mem;
wire        dst_is_r1;
wire        gr_we;
wire        mem_we;
wire        src_reg_is_rd;
wire [4: 0] dest;
wire [31:0] rj_value;
wire [31:0] rkd_value;
wire [31:0] imm;
wire [31:0] br_offs;
wire [31:0] jirl_offs;

wire [ 5:0] op_31_26;
wire [ 3:0] op_25_22;
wire [ 1:0] op_21_20;
wire [ 4:0] op_19_15;
wire [ 4:0] rd;
wire [ 4:0] rj;
wire [ 4:0] rk;
wire [11:0] i12;
wire [19:0] i20;
wire [15:0] i16;
wire [25:0] i26;

wire [63:0] op_31_26_d;
wire [15:0] op_25_22_d;
wire [ 3:0] op_21_20_d;
wire [31:0] op_19_15_d;

wire        inst_add_w;
wire        inst_sub_w;
wire        inst_slt;
wire        inst_sltu;
wire        inst_nor;
wire        inst_and;
wire        inst_or;
wire        inst_xor;
wire        inst_slli_w;
wire        inst_srli_w;
wire        inst_srai_w;
wire        inst_addi_w;
wire        inst_ld_w;
wire        inst_st_w;
wire        inst_jirl;
wire        inst_b;
wire        inst_bl;
wire        inst_beq;
wire        inst_bne;
wire        inst_lu12i_w;
//添加新指令，算术逻辑运算类
wire        inst_slti;
wire        inst_sltui;
wire        inst_andi;
wire        inst_ori;
wire        inst_xori;
wire        inst_sll_w;
wire        inst_srl_w;
wire        inst_sra_w;
wire        inst_pcaddu12i;
//添加新指令，乘除余数类
wire        inst_mul_w;
wire        inst_mulh_w;
wire        inst_mulh_wu;
wire        inst_div_w;
wire        inst_mod_w;
wire        inst_div_wu;
wire        inst_mod_wu;
//添加新指令，分支转移类
wire        inst_blt;
wire        inst_bge;
wire        inst_bltu;
wire        inst_bgeu;
//添加新指令，访存类
wire        inst_ld_b;
wire        inst_ld_h;
wire        inst_ld_bu;
wire        inst_ld_hu;
wire        inst_st_b;
wire        inst_st_h;

wire        need_ui12;
wire        need_ui5;
wire        need_si12;
wire        need_si16;
wire        need_si20;
wire        need_si26;
wire        src2_is_4;

wire [ 4:0] rf_raddr1;
wire [31:0] rf_rdata1;
wire [ 4:0] rf_raddr2;
wire [31:0] rf_rdata2;

wire [31:0] alu_src1   ;
wire [31:0] alu_src2   ;
wire [31:0] alu_result ;

wire [31:0] mem_result;

//==========================================================================
// NEW: exp13 异常/中断相关信号
//==========================================================================
// --- 取指地址错 ADEF ---
wire        id_adef;            // ID 阶段指令 PC 非 4 字节对齐
wire        id_valid_eff;       // 经 ADEF 消毒后的 ID 有效指示
reg         exe_adef;
reg         mem_adef;
reg         wb_adef;

// --- 地址非对齐 ALE ---
wire        exe_ale_w;          // 字访问地址非对齐
wire        exe_ale_h;          // 半字访问地址非对齐
wire        exe_ale_now;        // EXE 阶段产生 ALE
reg         mem_ale;
reg         wb_ale;
reg  [31:0] mem_badv;           // ALE 的出错地址
reg  [31:0] wb_badv;

// --- 流水线有效指示（供中断精确取点）---
reg         exe_valid;
reg         mem_valid;
reg         wb_valid;

// --- 异常/中断汇聚 ---
wire        wb_exc;             // 指令引发的异常（SYS/BRK/INE/ADEF/ALE）
wire        wb_int;             // 中断
wire        mem_exc;            // MEM 级异常集合（用于提前一拍抑制年轻 store）
wire        mem_int;            // MEM 级中断预判（同上）
wire [31:0] int_entry;          // 中断入口地址
wire        badv_we;            // BADV 硬件写使能
wire [31:0] badv_wdata;         // BADV 硬件写数据

// NEW: 前向声明的流水线停顿信号（定义见后文）
wire if_freeze;   // IF/ID 冻结（out_stall 或 mem_stall）
wire mem_stall;   // MEM 级访存等待 data_ok
wire out_stall;   // load-use 冲突停顿
wire md_stall;    // NEW: EXE 级乘除法未完成导致的停顿（前向声明，定义见后文）
wire redirect_taken; // NEW: 重定向（前向声明，避免"使用先于声明"）
reg  wb_ertn;        // NEW: ERTN 冲刷（前向声明，修复 use-before-declare，原声明在 WB 级）

// NEW: 以下 wire 在上文（IF 级 nextpc、EXE 级 csr 数据选择等）就被使用，
//      统一前向声明，修复 XSim/综合的 use-before-declare 问题（原声明在 WB 级）
wire [31:0] csr_rdata;
wire [31:0] eentry_out;
wire [31:0] era_out;
wire        csr_int_pending;
wire [3:0]  csr_int_num;
wire [2:0]  csr_ecfg_vs;
wire [63:0] csr_stable_counter;
wire [31:0] csr_tid_out;
// exp18: TLB CSR outputs from csr.v
wire [31:0] tlb_idx_out;
wire [31:0] tlbehi_out;
wire [31:0] tlbelo0_out;
wire [31:0] tlbelo1_out;
wire [31:0] asid_out;
wire [31:0] tlbrentry_out;
wire        wb_ex;
wire [5 :0] wb_ecode;
wire data_fsm_done;  // NEW: 数据访存 FSM 到达完成拍（前向声明，定义见后文）

// NEW: 取指握手状态机（单 outstanding）
localparam [0:0] IF_REQ  = 1'b0;  // 请求阶段：等待 addr_ok
localparam [0:0] IF_DATA = 1'b1;  // 数据阶段：等待 data_ok
reg if_state;

reg        inst_flush_wait;  // 重定向/跳转后，排空在途取指数据
reg [31:0] if_inst;          // IF 级锁存的指令
reg [31:0] if_pc;            // IF 级锁存的 pc
reg        if_valid;         // IF 级取指结果待 ID 消耗

// ID 接受 IF 结果的条件：流水线未冻结、IF 有结果、且当前 ID 指令非跳转
wire id_accept = !if_freeze && if_valid && !br_taken;
// NEW: 取指地址非对齐(ADEF 前导)检测。非对齐取指被接受后，pc 不得顺序推进、
//      也不得再发新取指，否则会连续取非对齐地址、反复触发 ADEF，卡在异常入口。
wire if_pc_adef = (if_pc[1:0] != 2'b00);

// 取指请求：复位/重定向/跳转/停顿/排空/结果未消耗时禁止
assign inst_sram_req    = (if_state == IF_REQ) && valid && !reset
                          && !redirect_taken && !br_taken && !if_freeze
                          && !inst_flush_wait && !if_valid;
assign inst_sram_wr     = 1'b0;
assign inst_sram_size   = 2'd2;   // 取指恒为 4 字节字读
assign inst_sram_wstrb  = 4'b0;
assign inst_sram_addr   = pc;
assign inst_sram_wdata  = 32'b0;

// 取指完成（本拍 data_ok 返回有效数据）
wire fetch_done = (if_state == IF_DATA) && inst_sram_data_ok;
// flush 触发：异常/中断重定向，或分支跳转（仅在无停顿时生效）
wire if_flush_req = redirect_taken || (br_taken && !out_stall && !mem_stall && !md_stall);
// 在途数据是否残留：IF_DATA 且 data_ok 未返回（数据会留在 sram_wrap 的 FIFO）
wire inst_inflight = (if_state == IF_DATA) && !inst_sram_data_ok;

always @(posedge clk) begin
    if (reset) begin
        if_state        <= IF_REQ;
        if_inst         <= 32'b0;
        if_pc           <= 32'b0;
        if_valid        <= 1'b0;
        inst_flush_wait <= 1'b0;
    end
    else if (if_flush_req) begin
        // 丢弃错路取指结果；若有在途数据则排空
        if_valid        <= 1'b0;
        if_inst         <= 32'b0;
        if_pc           <= 32'b0;
        if_state        <= IF_REQ;
        inst_flush_wait <= inst_inflight;
    end
    else if (inst_flush_wait) begin
        // 排空模式：丢弃 FIFO 中的残留数据
        if (inst_sram_data_ok) inst_flush_wait <= 1'b0;
    end
    // NEW: fetch_done 必须无条件锁存（不受 if_freeze 控制）。
    //      否则当 MEM 级访存(mem_stall)冻结取指 FSM 时，inst_sram 的 data_ok
    //      （尤其 fast-return 单拍脉冲）会被错过；而 sram_wrap 的 rdata FIFO
    //      会在 data_ok 期间被自动消耗，导致 if_state 永远卡在 IF_DATA 死锁。
    else if (fetch_done) begin
        if_inst  <= inst_sram_rdata;
        if_pc    <= pc;
        if_valid <= 1'b1;
        if_state <= IF_REQ;
    end
    else if (!if_freeze) begin
        // 正常取指状态机
        case (if_state)
        IF_REQ:  if (inst_sram_req && inst_sram_addr_ok) if_state <= IF_DATA;
        IF_DATA: if (inst_sram_data_ok)                    if_state <= IF_REQ;
        endcase

        if (id_accept && !if_pc_adef) begin
            if_valid <= 1'b0;  // 结果已被 ID 消耗
        end
    end
end

// NEW: pc 更新（取指完成且被 ID 接受后顺序推进；跳转/重定向立即改流）
always @(posedge clk) begin
    if (reset) begin
        pc <= 32'h1bfffffc;     //trick: to make nextpc be 0x1c000000 during reset 
    end
    else if (redirect_taken) begin
        pc <= nextpc;
    end
    else if (br_taken && !out_stall && !mem_stall && !md_stall) begin
        pc <= br_target;
    end
    else if (id_accept && !if_pc_adef) begin
        pc <= seq_pc;
    end
    else if (!valid) begin
        // NEW: 复位释放后第一拍，pc 从 trick 值推进到入口 0x1c000000
        pc <= seq_pc;
    end
end
//IF stage================================
assign seq_pc       = pc + 32'h4;
// NEW: 重定向优先级：ERTN > 指令异常(SYS/BRK/INE/ADEF/ALE) > 中断 > 分支 > 顺序
assign nextpc       = wb_ertn  ? era_out    :
                      wb_exc   ? eentry_out :
                      wb_int   ? int_entry  :
                      br_taken ? br_target  : seq_pc;
//IF stage end=============================

//IF-ID：ID 级改为显式寄存器（指令在取指完成时已锁存到 if_inst）
reg [31:0] id_pc;
reg [31:0] id_inst;
reg        id_valid;
always @(posedge clk) begin
    if (reset) begin
        id_pc    <= 32'b0;
        id_inst  <= 32'b0;
        id_valid <= 1'b0;
    end
    else if (redirect_taken) begin
        id_valid <= 1'b0;
    end
    else if (!if_freeze) begin
        if (id_accept) begin
            id_pc    <= if_pc;
            id_inst  <= if_inst;
            id_valid <= 1'b1;
        end
        else begin
            id_valid <= 1'b0;
        end
    end
end
//ID stage===============================

// NEW: 取指地址错（ADEF）检测 —— 当前 ID 指令的 PC 非 4 字节对齐
assign id_adef      = (id_pc[1:0] != 2'b00);
// NEW: 消毒后的有效指示。ADEF 指令的译码结果取自未初始化存储器（可能全为 X），
//      必须屏蔽其一切副作用（写回/访存/跳转/CSR 写）；
//      同时用原始 id_valid 把异常单独沿流水线带下去。
assign id_valid_eff = id_valid & ~id_adef;

assign op_31_26  = id_inst[31:26];
assign op_25_22  = id_inst[25:22];
assign op_21_20  = id_inst[21:20];
assign op_19_15  = id_inst[19:15];

assign rd   = id_inst[ 4: 0];
assign rj   = id_inst[ 9: 5];
assign rk   = id_inst[14:10];

assign i12  = id_inst[21:10];
assign i20  = id_inst[24: 5];
assign i16  = id_inst[25:10];
assign i26  = {id_inst[ 9: 0], id_inst[25:10]};

decoder_6_64 u_dec0(.in(op_31_26 ), .out(op_31_26_d ));
decoder_4_16 u_dec1(.in(op_25_22 ), .out(op_25_22_d ));
decoder_2_4  u_dec2(.in(op_21_20 ), .out(op_21_20_d ));
decoder_5_32 u_dec3(.in(op_19_15 ), .out(op_19_15_d ));

assign inst_add_w  = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h00];
assign inst_sub_w  = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h02];
assign inst_slt    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h04];
assign inst_sltu   = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h05];
assign inst_nor    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h08];
assign inst_and    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h09];
assign inst_or     = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h0a];
assign inst_xor    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h0b];
assign inst_slli_w = op_31_26_d[6'h00] & op_25_22_d[4'h1] & op_21_20_d[2'h0] & op_19_15_d[5'h01];
assign inst_srli_w = op_31_26_d[6'h00] & op_25_22_d[4'h1] & op_21_20_d[2'h0] & op_19_15_d[5'h09];
assign inst_srai_w = op_31_26_d[6'h00] & op_25_22_d[4'h1] & op_21_20_d[2'h0] & op_19_15_d[5'h11];
assign inst_addi_w = op_31_26_d[6'h00] & op_25_22_d[4'ha];
assign inst_ld_w   = op_31_26_d[6'h0a] & op_25_22_d[4'h2];
assign inst_st_w   = op_31_26_d[6'h0a] & op_25_22_d[4'h6];
assign inst_jirl   = op_31_26_d[6'h13];
assign inst_b      = op_31_26_d[6'h14];
assign inst_bl     = op_31_26_d[6'h15];
assign inst_beq    = op_31_26_d[6'h16];
assign inst_bne    = op_31_26_d[6'h17];
assign inst_lu12i_w= op_31_26_d[6'h05] & ~id_inst[25];
//添加新指令，算术逻辑运算类
assign inst_slti   = op_31_26_d[6'h00] & op_25_22_d[4'h8];
assign inst_sltui  = op_31_26_d[6'h00] & op_25_22_d[4'h9];
assign inst_andi   = op_31_26_d[6'h00] & op_25_22_d[4'hd];
assign inst_ori    = op_31_26_d[6'h00] & op_25_22_d[4'he];
assign inst_xori   = op_31_26_d[6'h00] & op_25_22_d[4'hf];
assign inst_sll_w   = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h0e];
assign inst_srl_w   = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h0f];
assign inst_sra_w   = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h10];
assign inst_pcaddu12i = op_31_26_d[6'h07] & ~id_inst[25];
//添加新指令，乘除余数类
assign inst_mul_w   = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h18];
assign inst_mulh_w  = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h19];
assign inst_mulh_wu = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h1a];
assign inst_div_w   = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h2] & op_19_15_d[5'h00];
assign inst_mod_w   = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h2] & op_19_15_d[5'h01];
assign inst_div_wu  = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h2] & op_19_15_d[5'h02];
assign inst_mod_wu  = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h2] & op_19_15_d[5'h03];
//添加新指令，分支转移类
assign inst_blt    = op_31_26_d[6'h18];
assign inst_bge    = op_31_26_d[6'h19];
assign inst_bltu   = op_31_26_d[6'h1a];
assign inst_bgeu   = op_31_26_d[6'h1b];
//添加新指令，访存类
assign inst_ld_b   = op_31_26_d[6'h0a] & op_25_22_d[4'h0];
assign inst_ld_h   = op_31_26_d[6'h0a] & op_25_22_d[4'h1];
assign inst_st_b   = op_31_26_d[6'h0a] & op_25_22_d[4'h4];
assign inst_st_h   = op_31_26_d[6'h0a] & op_25_22_d[4'h5];
assign inst_ld_bu  = op_31_26_d[6'h0a] & op_25_22_d[4'h8];
assign inst_ld_hu  = op_31_26_d[6'h0a] & op_25_22_d[4'h9];
//添加新指令，异常中断类
wire inst_csrrd   = (id_inst[31:24] == 8'h04) && (id_inst[9:5] == 5'h00);
wire inst_csrwr   = (id_inst[31:24] == 8'h04) && (id_inst[9:5] == 5'h01);
wire inst_csrxchg = (id_inst[31:24] == 8'h04) && (id_inst[9:5] >= 5'h02); 
wire inst_ertn    = (id_inst[31:0]  == 32'h06483800);
wire inst_syscall = (id_inst[31:15] == 17'h00056);
wire inst_break = (id_inst[31:15] == 17'h00054);
wire inst_rdcntvl_w = (id_inst[31:10] == 22'h000018) && (rj == 5'd0);
wire inst_rdcntvh_w = (id_inst[31:10] == 22'h000019) && (rj == 5'd0);
wire inst_rdcntid   = (id_inst[31:10] == 22'h000018) && (rd == 5'd0);

// exp18: TLB instructions (encodings from manual Appendix B / func coe)
wire inst_tlbsrch = (id_inst == 32'h06482800);
wire inst_tlbrd   = (id_inst == 32'h06482c00);
wire inst_tlbwr   = (id_inst == 32'h06483000);
wire inst_tlbfill = (id_inst == 32'h06483400);
wire inst_invtlb  = (id_inst[31:15] == 17'h0c93);
wire [4:0] id_invtlb_op = id_inst[4:0];
wire inst_tlb = inst_tlbsrch | inst_tlbrd | inst_tlbwr | inst_tlbfill | inst_invtlb;
// invtlb with op>6 is a reserved instruction -> INE exception
wire inst_invtlb_ine = inst_invtlb && (id_invtlb_op > 5'd6);

wire inst_known = inst_add_w | inst_sub_w | inst_slt | inst_sltu | inst_nor | inst_and | inst_or | inst_xor |
                  inst_slli_w | inst_srli_w | inst_srai_w | inst_addi_w | inst_ld_w | inst_st_w |
                  inst_jirl | inst_b | inst_bl | inst_beq | inst_bne | inst_lu12i_w |
                  inst_slti | inst_sltui | inst_andi | inst_ori | inst_xori |
                  inst_sll_w | inst_srl_w | inst_sra_w |
                  inst_pcaddu12i |
                  inst_mul_w  |  inst_mulh_w  |  inst_mulh_wu  |
                  inst_div_w  |  inst_mod_w   |  inst_div_wu   |  inst_mod_wu   |
                  inst_blt    |  inst_bge     |  inst_bltu     |  inst_bgeu     |
                  inst_ld_b   |  inst_ld_h    |  inst_st_b     |  inst_st_h     |
                  inst_ld_bu  |  inst_ld_hu   |  inst_csrrd    |  inst_csrwr    |
                  inst_csrxchg | inst_ertn    |  inst_syscall  |  inst_break    |
                  inst_rdcntvl_w  |  inst_rdcntvh_w  |  inst_rdcntid  |  inst_tlb;
wire inst_ine = ~inst_known | inst_invtlb_ine;

assign alu_op[ 0] = inst_add_w | inst_addi_w | inst_ld_w | inst_st_w
                    | inst_ld_b | inst_ld_h | inst_ld_bu | inst_ld_hu
                    | inst_st_b | inst_st_h                           
                    | inst_jirl | inst_bl | inst_pcaddu12i;
assign alu_op[ 1] = inst_sub_w;
assign alu_op[ 2] = inst_slt | inst_slti;
assign alu_op[ 3] = inst_sltu | inst_sltui;
assign alu_op[ 4] = inst_and | inst_andi;
assign alu_op[ 5] = inst_nor;
assign alu_op[ 6] = inst_or | inst_ori;
assign alu_op[ 7] = inst_xor | inst_xori;
assign alu_op[ 8] = inst_slli_w | inst_sll_w;
assign alu_op[ 9] = inst_srli_w | inst_srl_w;
assign alu_op[10] = inst_srai_w | inst_sra_w;
assign alu_op[11] = inst_lu12i_w;

//针对乘除法的译码部分
wire [2:0] mul_op; // 独热码: [0]:mul.w, [1]:mulh.w, [2]:mulh.wu
wire [3:0] div_op; // 独热码: [0]:div.w, [1]:mod.w, [2]:div.wu, [3]:mod.wu

assign mul_op[0] = inst_mul_w;
assign mul_op[1] = inst_mulh_w;
assign mul_op[2] = inst_mulh_wu;

assign div_op[0] = inst_div_w;
assign div_op[1] = inst_mod_w;
assign div_op[2] = inst_div_wu;
assign div_op[3] = inst_mod_wu;

wire res_from_mul_div;
assign res_from_mul_div = (|mul_op) | (|div_op); // 该指令是否由乘除法器出结果
//针对乘除法的译码部分结束

//针对CSR寄存器的译码部分
wire [13:0] id_csr_num = id_inst[23:10];
wire csr_inst;
wire id_csr_we;
wire [31:0] id_csr_wdata;
wire [31:0] id_csr_wmask;

assign csr_inst = inst_csrrd | inst_csrwr | inst_csrxchg;
assign id_csr_we = inst_csrwr | inst_csrxchg;
assign id_csr_wdata = rkd_value;
assign id_csr_wmask = inst_csrwr ? 32'hffffffff :
                      inst_csrxchg ? rj_value : 32'h0;
//针对CSR寄存器的译码部分结束

assign need_ui12  =  inst_andi | inst_ori | inst_xori;
assign need_ui5   =  inst_slli_w | inst_srli_w | inst_srai_w;
assign need_si12  = inst_addi_w | inst_ld_w | inst_st_w | inst_slti | inst_sltui
                    | inst_ld_b | inst_ld_h | inst_ld_bu | inst_ld_hu
                    | inst_st_b | inst_st_h;
assign need_si16  =  inst_jirl | inst_beq | inst_bne | inst_blt | inst_bge | inst_bltu | inst_bgeu;
assign need_si20  =  inst_lu12i_w | inst_pcaddu12i;
assign need_si26  =  inst_b | inst_bl;
assign src2_is_4  =  inst_jirl | inst_bl;

assign imm = src2_is_4 ? 32'h4                      :
             need_si20 ? {i20[19:0], 12'b0}         :
             need_ui12 ? {{20'b0}, i12[11:0]}       : 
/*need_ui5 || need_si12*/{{20{i12[11]}}, i12[11:0]} ;

assign br_offs = need_si26 ? {{ 4{i26[25]}}, i26[25:0], 2'b0} :
                             {{14{i16[15]}}, i16[15:0], 2'b0} ;

assign jirl_offs = {{14{i16[15]}}, i16[15:0], 2'b0};

assign src_reg_is_rd = inst_beq | inst_bne | inst_st_w |
                       inst_blt | inst_bge | inst_bltu |
                       inst_bgeu| inst_st_b| inst_st_h |
                       inst_csrwr | inst_csrxchg;

assign src1_is_pc    = inst_jirl | inst_bl | inst_pcaddu12i;

assign src2_is_imm   = inst_slli_w | inst_srli_w | inst_srai_w | inst_addi_w | inst_lu12i_w
                       | inst_jirl | inst_bl | inst_pcaddu12i | inst_slti | inst_sltui 
                       | inst_andi | inst_ori | inst_xori
                       | inst_ld_w  | inst_st_w
                       | inst_ld_b  | inst_ld_h | inst_ld_bu | inst_ld_hu
                       | inst_st_b  | inst_st_h;

assign res_from_mem  = inst_ld_w | inst_ld_b | inst_ld_h | inst_ld_bu | inst_ld_hu;
assign dst_is_r1     = inst_bl;
assign gr_we         = ~inst_st_w & ~inst_st_b & ~inst_st_h & 
                       ~inst_beq  & ~inst_bne  & ~inst_b    & 
                       ~inst_blt  & ~inst_bge  & ~inst_bltu & ~inst_bgeu &
                       ~inst_ertn & ~inst_syscall & ~inst_break &
                       ~inst_ine &
                       ~inst_tlb;
assign mem_we        = inst_st_w | inst_st_b | inst_st_h;
assign dest          = inst_rdcntid ? rj :
                       dst_is_r1    ? 5'd1 : rd;

assign rf_raddr1 = rj;
assign rf_raddr2 = src_reg_is_rd ? rd :rk;
// NEW: WB 级写回信号提前声明（regfile 例化需引用，避免先使用后声明）
reg [31:0] wb_pc;
reg        wb_gr_we;
reg [ 4:0] wb_dest;
reg [31:0] wb_final_result;
regfile u_regfile(
    .clk    (clk      ),
    .raddr1 (rf_raddr1),
    .rdata1 (rf_rdata1),
    .raddr2 (rf_raddr2),
    .rdata2 (rf_rdata2),
    .we     (wb_gr_we ),
    .waddr  (wb_dest  ),
    .wdata  (wb_final_result) 
    );

//阻塞信号的检测，用于解决写后读冲突
// 1. 译码当前指令是否真的需要读取寄存器
wire id_use_rj;
wire id_use_rkd;

assign id_use_rj   = (~inst_b & ~inst_bl & ~inst_lu12i_w & ~inst_pcaddu12i &
                      ~inst_csrrd & ~inst_csrwr & ~inst_rdcntid &
                      ~inst_rdcntvh_w & ~inst_rdcntvl_w
                      ) && id_valid_eff;    // NEW: OLD 为 id_valid，改用消毒后的有效指示
assign id_use_rkd   = (inst_add_w | inst_sub_w | inst_slt | inst_sltu | 
                       inst_nor   | inst_and   | inst_or  | inst_xor  | 
                       inst_st_w  | inst_beq   | inst_bne |
                       inst_blt   | inst_bge   | inst_bltu| inst_bgeu | // ★ 新增：这四条分支指令需要读取 rkd
                       inst_st_b  | inst_st_h  |                         // ★ 顺便把 st 指令也补上
                       inst_sll_w | inst_srl_w | inst_sra_w | 
                       inst_mul_w | inst_mulh_w | inst_mulh_wu | 
                       inst_div_w | inst_mod_w  | inst_div_wu  | inst_mod_wu |
                       inst_csrwr | inst_csrxchg
                       ) && id_valid_eff;    // NEW: OLD 为 id_valid，改用消毒后的有效指示

// 2. 针对 EXE 级和 MEM 级建立冲突检测墙

// 升级版：冲突检测墙（只需要挡住 Load-Use 冲突即可）
wire load_use_hazard_r1;
wire load_use_hazard_r2;

// 前一条是 load 指令（在 EXE 级），并且当前 ID 级要读同一个寄存器
assign load_use_hazard_r1 = id_use_rj  && (rf_raddr1 != 5'b0) && (exe_res_from_mem && exe_dest == rf_raddr1);
assign load_use_hazard_r2 = id_use_rkd && (rf_raddr2 != 5'b0) && (exe_res_from_mem && exe_dest == rf_raddr2);

assign out_stall = load_use_hazard_r1 || load_use_hazard_r2;

// NEW: 数据访存在 MEM 级等待 data_ok 时，整个流水线冻结
//      mem_access 表示 MEM 级有访存指令（load 或 store）尚未完成
wire mem_access = mem_res_from_mem || mem_mem_we;
// NEW: 访存完成以数据访存 FSM 的 D_DONE 拍为准（该拍 load 读数据已锁存进寄存器，
//      不再依赖 data_ok 与 MEM-WB 锁存同拍）
assign mem_stall = mem_access && !data_fsm_done;
// NEW: 乘除法在 EXE 级多周期执行（见 mul.v / div.v），期间同样冻结流水线
assign if_freeze = out_stall || mem_stall || md_stall;

//阻塞阶段建立 WB 级内部旁路
wire [31:0] rf_rdata1_final;
wire [31:0] rf_rdata2_final;

// 升级版：全套前递通路
assign rf_rdata1_final = 
    // 1. 如果最新数据在 EXE 级（且不是 load 指令），直接前递
    (exe_gr_we && !exe_res_from_mem && (exe_dest == rf_raddr1) && (rf_raddr1 != 5'b0)) ? exe_final_result :
    // 2. 如果最新数据在 MEM 级，直接前递
    (mem_gr_we && (mem_dest == rf_raddr1) && (rf_raddr1 != 5'b0)) ? mem_final_result :
    // 3. 如果最新数据在 WB 级，直接前递
    (wb_gr_we  && (wb_dest  == rf_raddr1) && (rf_raddr1 != 5'b0)) ? wb_final_result  :
    // 4. 否则，去读寄存器堆的老值
                                                                    rf_rdata1;

assign rf_rdata2_final = 
    (exe_gr_we && !exe_res_from_mem && (exe_dest == rf_raddr2) && (rf_raddr2 != 5'b0)) ? exe_final_result :
    (mem_gr_we && (mem_dest == rf_raddr2) && (rf_raddr2 != 5'b0)) ? mem_final_result :
    (wb_gr_we  && (wb_dest  == rf_raddr2) && (rf_raddr2 != 5'b0)) ? wb_final_result  :
                                                                    rf_rdata2;

assign rj_value  = rf_rdata1_final;
assign rkd_value = rf_rdata2_final;

wire   rj_eq_rd;   // NEW: 显式声明，消除隐式 net 告警
assign rj_eq_rd = (rj_value == rkd_value);
wire rj_lt_rkd_signed   = $signed(rj_value) < $signed(rkd_value);
wire rj_ge_rkd_signed   = $signed(rj_value) >= $signed(rkd_value);
wire rj_lt_rkd_unsigned = rj_value < rkd_value;
wire rj_ge_rkd_unsigned = rkd_value <= rj_value;

assign br_taken = (   inst_beq   &&  rj_eq_rd
                   || inst_bne   && !rj_eq_rd
                   || inst_blt   &&  rj_lt_rkd_signed
                   || inst_bge   &&  rj_ge_rkd_signed
                   || inst_bltu  &&  rj_lt_rkd_unsigned
                   || inst_bgeu  &&  rj_ge_rkd_unsigned
                   || inst_jirl
                   || inst_bl
                   || inst_b
                ) && id_valid_eff          // 消毒后的有效指示
                  && !exe_syscall
                  && !mem_syscall
                  && !wb_syscall
                  && !exe_break
                  && !mem_break
                  && !wb_break
                  && !exe_ine
                  && !mem_ine
                  && !wb_ine
                  && !exe_adef            // NEW: 老指令产生异常时不允许年轻分支重定向
                  && !mem_adef            // NEW
                  && !wb_adef             // NEW
                  && !exe_ale_now         // NEW
                  && !mem_ale             // NEW
                  && !wb_ale              // NEW
                  && !wb_int;             // NEW: 中断优先于年轻分支

assign br_target = (inst_beq || inst_bne || inst_bl || inst_b || 
                    inst_blt || inst_bge || inst_bltu || inst_bgeu) ? (id_pc + br_offs) :
                                                       /*inst_jirl*/ (rj_value + jirl_offs);

wire [31:0] id_alu_src1;
wire [31:0] id_alu_src2;
assign id_alu_src1 = src1_is_pc  ? id_pc[31:0] : rj_value;
assign id_alu_src2 = src2_is_imm ? imm : rkd_value;
//ID stage end=============================

//ID-EXE
reg [31:0] exe_pc;
reg [11:0] exe_alu_op;
reg [31:0] exe_alu_src1;
reg [31:0] exe_alu_src2;
reg [31:0] exe_rkd_value;
reg        exe_res_from_mem;
reg        exe_gr_we;
reg        exe_mem_we;
reg [ 4:0] exe_dest;
//增设乘除法部分
reg [ 2:0] exe_mul_op;
reg [ 3:0] exe_div_op;
reg        exe_res_from_mul_div;
//增设访存部分
reg exe_inst_ld_b;
reg exe_inst_ld_h;
reg exe_inst_ld_bu;
reg exe_inst_ld_hu;
reg exe_inst_ld_w;
reg exe_inst_st_b;
reg exe_inst_st_h;
reg exe_inst_st_w;
//增设异常处理部分
reg        exe_csr_inst;
reg        exe_csr_we;
reg [13:0] exe_csr_num;
reg [31:0] exe_csr_wdata;
reg [31:0] exe_csr_wmask;
reg        exe_syscall;
reg        exe_break;
reg        exe_ertn;
reg        exe_rdcntvl_w;
reg        exe_rdcntvh_w;
reg        exe_rdcntid;
reg        exe_ine;
reg        exe_tlb_srch;
reg        exe_tlb_rd;
reg        exe_tlb_wr;
reg        exe_tlb_fill;
reg        exe_tlb_inv;
reg [4:0]  exe_tlb_op;
reg [31:0] exe_tlb_rj;
reg [31:0] exe_tlb_rk;

always @(posedge clk) begin
    if (reset || redirect_taken || (out_stall && !mem_stall && !md_stall)) begin
        exe_pc          <= 32'b0;
        exe_alu_op      <= 12'b0;
        exe_alu_src1    <= 32'b0;
        exe_alu_src2    <= 32'b0;
        exe_rkd_value   <= 32'b0;
        exe_res_from_mem<= 1'b0;
        exe_gr_we       <= 1'b0;
        exe_mem_we      <= 1'b0;
        exe_dest        <= 5'b0;
        exe_mul_op      <= 3'b0;
        exe_div_op      <= 4'b0;
        exe_res_from_mul_div <= 1'b0;
        exe_inst_ld_b   <= 1'b0;
        exe_inst_ld_h   <= 1'b0;
        exe_inst_ld_bu  <= 1'b0;
        exe_inst_ld_hu  <= 1'b0;
        exe_inst_ld_w   <= 1'b0;
        exe_inst_st_b   <= 1'b0;
        exe_inst_st_h   <= 1'b0;
        exe_inst_st_w   <= 1'b0;
        exe_csr_inst    <= 1'b0;
        exe_csr_we      <= 1'b0;
        exe_csr_num     <= 14'b0;
        exe_csr_wdata   <= 32'b0;
        exe_csr_wmask   <= 32'b0;
        exe_syscall     <= 1'b0;
        exe_ertn        <= 1'b0;
        exe_rdcntvl_w   <= 1'b0;
        exe_rdcntvh_w   <= 1'b0;
        exe_rdcntid     <= 1'b0;
        exe_ine         <= 1'b0;
        exe_tlb_srch    <= 1'b0;
        exe_tlb_rd      <= 1'b0;
        exe_tlb_wr      <= 1'b0;
        exe_tlb_fill    <= 1'b0;
        exe_tlb_inv     <= 1'b0;
        exe_tlb_op      <= 5'b0;
        exe_tlb_rj      <= 32'b0;
        exe_tlb_rk      <= 32'b0;
        exe_break       <= 1'b0;
        exe_adef        <= 1'b0;    // NEW
        exe_valid       <= 1'b0;    // NEW
    end
    else if (mem_stall || md_stall) begin
        // NEW: MEM 级访存等待 data_ok，或 EXE 级乘除法未完成，EXE 级保持
    end
    else begin
        exe_pc          <= id_pc;
        exe_alu_op      <= alu_op;
        exe_alu_src1    <= id_alu_src1;
        exe_alu_src2    <= id_alu_src2;
        exe_rkd_value   <= rkd_value;
        // NEW: 以下控制信号全部改用消毒后的 id_valid_eff
        //      （OLD 实现中这些位置均为 "... && id_valid"，
        //        以免 ADEF 指令的 X 译码结果产生写回/访存/CSR 写等副作用）
        exe_res_from_mem<= res_from_mem && id_valid_eff;
        exe_gr_we       <= gr_we && id_valid_eff;
        exe_mem_we      <= mem_we && id_valid_eff;
        exe_dest        <= dest;
        exe_mul_op      <= mul_op;
        exe_div_op      <= div_op;
        exe_res_from_mul_div <= res_from_mul_div && id_valid_eff;
        exe_inst_ld_b   <= inst_ld_b && id_valid_eff;
        exe_inst_ld_h   <= inst_ld_h && id_valid_eff;
        exe_inst_ld_bu  <= inst_ld_bu && id_valid_eff;
        exe_inst_ld_hu  <= inst_ld_hu && id_valid_eff;
        exe_inst_ld_w   <= inst_ld_w && id_valid_eff;
        exe_inst_st_b   <= inst_st_b && id_valid_eff;
        exe_inst_st_h   <= inst_st_h && id_valid_eff;
        exe_inst_st_w   <= inst_st_w && id_valid_eff;
        exe_csr_inst  <= csr_inst && id_valid_eff;
        exe_csr_we    <= id_csr_we && id_valid_eff;
        exe_csr_num   <= id_csr_num;
        exe_csr_wdata <= id_csr_wdata;
        exe_csr_wmask <= id_csr_wmask;
        exe_syscall   <= inst_syscall && id_valid_eff;
        exe_ertn      <= inst_ertn && id_valid_eff;
        exe_rdcntvl_w <= inst_rdcntvl_w && id_valid_eff;
        exe_rdcntvh_w <= inst_rdcntvh_w && id_valid_eff;
        exe_rdcntid   <= inst_rdcntid && id_valid_eff;
        exe_ine       <= inst_ine && id_valid_eff;
        exe_tlb_srch  <= inst_tlbsrch && id_valid_eff;
        exe_tlb_rd    <= inst_tlbrd   && id_valid_eff;
        exe_tlb_wr    <= inst_tlbwr   && id_valid_eff;
        exe_tlb_fill  <= inst_tlbfill && id_valid_eff;
        exe_tlb_inv   <= inst_invtlb  && id_valid_eff;
        exe_tlb_op    <= id_invtlb_op;
        exe_tlb_rj    <= rj_value;
        exe_tlb_rk    <= rkd_value;
        exe_break     <= inst_break && id_valid_eff;
        // NEW: ADEF 异常标志（用原始 id_valid，异常必须被记录下来）
        exe_adef      <= id_adef && id_valid;
        // NEW: 流水线有效指示，供中断在 WB 级精确取点
        exe_valid     <= id_valid_eff;
    end
end

//EXE stage===============================
wire [31:0] exe_alu_result;
//异常处理部分
// 1. 侦测 MEM 级是否正在写当前 EXE 级要读的 CSR 寄存器
wire mem_csr_hazard = mem_csr_we && (mem_csr_num == exe_csr_num);

// 2. 如果存在冲突，利用 wmask 将旧数据与新数据拼接前递；否则直接使用 csr.v 传来的读出数据
wire [31:0] mem_csr_fwd_data = (csr_rdata & ~mem_csr_wmask) | (mem_csr_wdata & mem_csr_wmask);

wire [31:0] exe_csr_old_value;
assign exe_csr_old_value = exe_csr_inst ? (mem_csr_hazard ? mem_csr_fwd_data : csr_rdata) : 32'b0;

alu u_alu(
    .alu_op     (exe_alu_op    ),
    .alu_src1   (exe_alu_src1  ),
    .alu_src2   (exe_alu_src2  ),
    .alu_result (exe_alu_result)
    );

// 乘法器与除法器由独立模块实现（myCPU/mul.v、myCPU/div.v）：
//        mul 为 1 级流水，div 为多周期迭代（恢复余数法），均支持有符号/无符号。
//        源操作数直接取 exe_alu_src1 / exe_alu_src2（即 rj / rk）。
//        div 除零时商、余数返回 0，与原实现保持一致。
wire [63:0] md_mul_result;      // 乘法结果（延迟 1 拍）
wire [31:0] md_div_s;           // 除法商
wire [31:0] md_div_r;           // 除法余数
wire        md_div_complete;    // 除法完成标志
wire        md_div_start;       // 除法启动脉冲

wire md_is_mul = |exe_mul_op;   // 当前 EXE 指令是乘法
wire md_is_div = |exe_div_op;   // 当前 EXE 指令是除法

mul u_mul (
    .mul_clk    (clk),
    .resetn     (resetn),
    .mul_signed (exe_mul_op[0] | exe_mul_op[1]),   // mul.w / mulh.w 有符号；mulh.wu 无符号
    .x          (exe_alu_src1),
    .y          (exe_alu_src2),
    .result     (md_mul_result)
);

div u_div (
    .div_clk    (clk),
    .resetn     (resetn),
    .div        (md_div_start),
    .div_signed (exe_div_op[0] | exe_div_op[1]),   // div.w / mod.w 有符号；*wu 无符号
    .x          (exe_alu_src1),
    .y          (exe_alu_src2),
    .s          (md_div_s),
    .r          (md_div_r),
    .complete   (md_div_complete)
);

//--------------------------------------------------------------------------
// NEW: 乘除法执行控制 —— 进入 EXE 后阻塞流水线，直到结果算完
//   md_issue : EXE 首次出现乘除指令（发射）
//   md_ready : 结果就绪（mul 发射后下一拍；div 等 complete）
//   md_stall : 未就绪期间冻结流水线（参与 if_freeze / 流水线保持）
//--------------------------------------------------------------------------
reg  md_busy;    // EXE 级乘除法尚未完成
reg  md_wait_div;// 当前等待的是除法

wire md_issue = exe_res_from_mul_div && !md_busy && !redirect_taken;
wire md_ready = md_busy && (md_wait_div ? md_div_complete : 1'b1);
assign md_stall = exe_res_from_mul_div && !md_ready;

assign md_div_start = md_issue && md_is_div;

always @(posedge clk) begin
    if (reset || redirect_taken) begin
        md_busy     <= 1'b0;
        md_wait_div <= 1'b0;
    end
    else if (md_issue) begin
        md_busy     <= 1'b1;
        md_wait_div <= md_is_div;
    end
    else if (md_ready) begin
        md_busy  <= 1'b0;
    end
end

// NEW: 乘除法结果多路选择器（mul.w 取低 32 位；mulh.w / mulh.wu 取高 32 位）
wire [31:0] exe_mul_div_result;
assign exe_mul_div_result = exe_mul_op[0] ? md_mul_result[31:0] : // mul.w
                            exe_mul_op[1] ? md_mul_result[63:32]: // mulh.w
                            exe_mul_op[2] ? md_mul_result[63:32]: // mulh.wu
                            exe_div_op[0] ? md_div_s            : // div.w
                            exe_div_op[1] ? md_div_r            : // mod.w
                            exe_div_op[2] ? md_div_s            : // div.wu
                            exe_div_op[3] ? md_div_r            : // mod.wu
                                            32'b0;

// NEW: TID 写前递 —— csrwr 在 WB 级写 TID 时，同一拍处于 EXE 级的 rdcntid 必须看到新值。
//      否则 "csrwr t1,csr_tid / rdcntvl.w / rdcntid t0" 中 rdcntid 会读到旧 TID，
//      使 n58 的 "bne t0,s7,inst_error" 误判，导致功能点 58 失败。
//      写法与既有的 exe_csr_old_value 前递一致（wmask 重组）。
wire [31:0] csr_tid_fwd;
assign csr_tid_fwd = (wb_csr_we && (wb_csr_num == 14'h0040))
                     ? ((csr_tid_out & ~wb_csr_wmask) | (wb_csr_wdata & wb_csr_wmask))
                     : csr_tid_out;

// 4. 将常规 ALU 结果与乘除法结果与读csr结果进行最终融合
wire [31:0] exe_final_result;
assign exe_final_result =
        exe_csr_inst          ? exe_csr_old_value :
        exe_rdcntvl_w         ? csr_stable_counter[31:0] :
        exe_rdcntvh_w         ? csr_stable_counter[63:32] :
        exe_rdcntid           ? csr_tid_fwd :
        exe_res_from_mul_div  ? exe_mul_div_result :
                                exe_alu_result;

// 5. 访存阶段的 SRAM 信号
wire [1:0] exe_addr_lsb = exe_final_result[1:0];

// NEW: 地址非对齐（ALE）检测 —— 字访问需 4 字节对齐，半字访问需 2 字节对齐；
//      字节访问永远不会非对齐，故不参与检测
assign exe_ale_w   = (exe_inst_ld_w | exe_inst_st_w) & (|exe_addr_lsb);
assign exe_ale_h   = (exe_inst_ld_h | exe_inst_ld_hu | exe_inst_st_h) & exe_addr_lsb[0];
assign exe_ale_now = exe_ale_w | exe_ale_h;

// NEW: 老指令在 MEM 级产生任一重定向(SYS/BRK/INE/ADEF/ALE/ERTN/INT)时，
//      必须抑制 EXE 级年轻 store 的写内存（store 抢在重定向提交前写内存）。
wire exe_store_suppress = exe_mem_we && (mem_syscall || mem_break || mem_ine
                                         || mem_adef || mem_ale || mem_ertn || mem_int);
// NEW: store 写数据（字节/半字复制到 4 字节）
wire [31:0] exe_data_wdata = exe_inst_st_b ? {4{exe_rkd_value[7:0]}} :
                             exe_inst_st_h ? {2{exe_rkd_value[15:0]}} :
                                             exe_rkd_value; // ST.W 保持原样
//EXE stage end=============================

//EXE-MEM
reg [31:0] mem_pc;
reg        mem_res_from_mem;
reg        mem_gr_we;
reg [ 4:0] mem_dest;
reg [31:0] mem_alu_result;
//新增关于load指令的控制信号
reg        mem_inst_ld_b;
reg        mem_inst_ld_h;
reg        mem_inst_ld_bu;
reg        mem_inst_ld_hu;
// NEW: store 指令的控制信号（握手访存移至 MEM 级发射）
reg        mem_mem_we;
reg        mem_inst_st_b;
reg        mem_inst_st_h;
reg        mem_inst_st_w;
reg [31:0] mem_store_data;
//新增关于异常处理的控制信号
reg        mem_csr_inst;//可能的无用信号
reg        mem_csr_we;
reg [13:0] mem_csr_num;
reg [31:0] mem_csr_wdata;
reg [31:0] mem_csr_wmask;
reg        mem_syscall;
reg        mem_break;
reg        mem_ertn;
reg        mem_ine;
reg        mem_tlb_srch;
reg        mem_tlb_rd;
reg        mem_tlb_wr;
reg        mem_tlb_fill;
reg        mem_tlb_inv;
reg [4:0]  mem_tlb_op;
reg [31:0] mem_tlb_rj;
reg [31:0] mem_tlb_rk;

always @(posedge clk) begin
    // NEW: EXE 级乘除法未完成时写入空泡（结果未就绪，不推进到 MEM）；
    //      但 mem_stall（MEM 级访存等待 data_ok）优先级更高，此时必须保持而非清空
    if (reset || redirect_taken || (md_stall && !mem_stall)) begin
        mem_pc          <= 32'b0;
        mem_res_from_mem<= 1'b0;
        mem_gr_we       <= 1'b0;
        mem_dest        <= 5'b0;
        mem_alu_result  <= 32'b0;
        mem_inst_ld_b   <= 1'b0;
        mem_inst_ld_h   <= 1'b0;
        mem_inst_ld_bu  <= 1'b0;
        mem_inst_ld_hu  <= 1'b0;
        mem_mem_we      <= 1'b0;    // NEW
        mem_inst_st_b   <= 1'b0;    // NEW
        mem_inst_st_h   <= 1'b0;    // NEW
        mem_inst_st_w   <= 1'b0;    // NEW
        mem_store_data  <= 32'b0;   // NEW
        mem_csr_inst    <= 1'b0;
        mem_csr_we      <= 1'b0;
        mem_csr_num     <= 14'b0;
        mem_csr_wdata   <= 32'b0;
        mem_csr_wmask   <= 32'b0;
        mem_syscall     <= 1'b0;
        mem_ertn        <= 1'b0;
        mem_ine         <= 1'b0;
        mem_tlb_srch    <= 1'b0;
        mem_tlb_rd      <= 1'b0;
        mem_tlb_wr      <= 1'b0;
        mem_tlb_fill    <= 1'b0;
        mem_tlb_inv     <= 1'b0;
        mem_tlb_op      <= 5'b0;
        mem_tlb_rj      <= 32'b0;
        mem_tlb_rk      <= 32'b0;
        mem_break       <= 1'b0;
        mem_adef        <= 1'b0;    // NEW
        mem_ale         <= 1'b0;    // NEW
        mem_badv        <= 32'b0;   // NEW
        mem_valid       <= 1'b0;    // NEW
    end
    else if (mem_stall) begin
        // NEW: MEM 级访存等待 data_ok，保持，不接收 EXE 级新指令
    end
    else begin
        mem_pc          <= exe_pc;
        // NEW: ALE 指令既不回写寄存器，也不产生访存结果
        mem_res_from_mem<= exe_res_from_mem && !exe_ale_now;
        mem_gr_we       <= exe_gr_we && !exe_ale_now;
        mem_dest        <= exe_dest;
        mem_alu_result  <= exe_final_result;
        // NEW: 异常信息继续随流水线传递（ADEF 的 BADV 用 wb_pc，ALE 用访存地址）
        mem_adef        <= exe_adef;
        mem_ale         <= exe_ale_now;
        mem_badv        <= exe_final_result;
        mem_valid       <= exe_valid;
        mem_inst_ld_b   <= exe_inst_ld_b;
        mem_inst_ld_h   <= exe_inst_ld_h;
        mem_inst_ld_bu  <= exe_inst_ld_bu;
        mem_inst_ld_hu  <= exe_inst_ld_hu;
        // NEW: store 信号传递（ALE 或 store 抑制时置 0，store 变为无副作用 NOP）
        mem_mem_we      <= exe_mem_we && !exe_ale_now && !exe_store_suppress;
        mem_inst_st_b   <= exe_inst_st_b && !exe_ale_now && !exe_store_suppress;
        mem_inst_st_h   <= exe_inst_st_h && !exe_ale_now && !exe_store_suppress;
        mem_inst_st_w   <= exe_inst_st_w && !exe_ale_now && !exe_store_suppress;
        mem_store_data  <= exe_data_wdata;
        mem_csr_inst    <= exe_csr_inst;
        mem_csr_we      <= exe_csr_we;
        mem_csr_num     <= exe_csr_num;
        mem_csr_wdata   <= exe_csr_wdata;
        mem_csr_wmask   <= exe_csr_wmask;
        mem_syscall     <= exe_syscall;
        mem_ertn        <= exe_ertn;
        mem_ine         <= exe_ine;
        mem_tlb_srch    <= exe_tlb_srch;
        mem_tlb_rd      <= exe_tlb_rd;
        mem_tlb_wr      <= exe_tlb_wr;
        mem_tlb_fill    <= exe_tlb_fill;
        mem_tlb_inv     <= exe_tlb_inv;
        mem_tlb_op      <= exe_tlb_op;
        mem_tlb_rj      <= exe_tlb_rj;
        mem_tlb_rk      <= exe_tlb_rk;
        mem_break       <= exe_break;
    end
end

//MEM stage===============================
wire [1:0] mem_addr_lsb = mem_alu_result[1:0];

// NEW: 数据访存握手状态机（单 outstanding，MEM 级发射）
localparam [1:0] D_IDLE = 2'd0;  // 空闲
localparam [1:0] D_REQ  = 2'd1;  // 请求阶段：等待 addr_ok
localparam [1:0] D_DATA = 2'd2;  // 数据阶段：等待 data_ok
localparam [1:0] D_DONE = 2'd3;  // NEW: 完成拍（读数据已锁存，留一拍给写回）
reg [1:0] data_state;

reg        data_flush_wait;   // 重定向后排空在途数据
reg        data_wr_ff;
reg [1:0]  data_size_ff;
reg [3:0]  data_wstrb_ff;
reg [31:0] data_addr_ff;
reg [31:0] data_wdata_ff;
// NEW: load 读数据与选择信息的锁存寄存器（在 data_ok 那一拍写入）
reg [31:0] data_rdata_ff;
reg [5:0]  data_ld_sel_ff;    // {ld_hu, ld_h, ld_bu, ld_b, addr_lsb[1:0]}

// NEW: load 读数据改从 FSM 锁存寄存器取（不再组合穿透 data_sram_rdata），
//      与 store 把写数据经 FSM 送出对称，缩短 MEM 级组合路径。
wire [1:0] data_ld_lsb = data_ld_sel_ff[1:0];
wire       data_ld_b   = data_ld_sel_ff[2];
wire       data_ld_bu  = data_ld_sel_ff[3];
wire       data_ld_h   = data_ld_sel_ff[4];
wire       data_ld_hu  = data_ld_sel_ff[5];

wire [7:0]  src_byte = (data_ld_lsb == 2'b00) ? data_rdata_ff[7:0]   :
                       (data_ld_lsb == 2'b01) ? data_rdata_ff[15:8]  :
                       (data_ld_lsb == 2'b10) ? data_rdata_ff[23:16] : data_rdata_ff[31:24];

wire [15:0] src_half = (data_ld_lsb[1] == 1'b0) ? data_rdata_ff[15:0] : data_rdata_ff[31:16];
wire [31:0] ld_b_res  = {{24{src_byte[7]}}, src_byte}; // ld.b
wire [31:0] ld_bu_res = {24'b0, src_byte};             // ld.bu
wire [31:0] ld_h_res  = {{16{src_half[15]}}, src_half};// ld.h
wire [31:0] ld_hu_res = {16'b0, src_half};             // ld.hu
wire [31:0] ld_w_res  = data_rdata_ff;                 // ld.w (原样返回)

assign mem_result = data_ld_b  ? ld_b_res  :
                    data_ld_bu ? ld_bu_res :
                    data_ld_h  ? ld_h_res  :
                    data_ld_hu ? ld_hu_res :
                                 ld_w_res;  // 默认是整个字的加载
wire [31:0] mem_final_result;
assign mem_final_result = mem_res_from_mem ? mem_result : mem_alu_result;

// 访存大小：b=0, h=1, w=2（MEM 级无 mem_inst_ld_w，ld_w 由"非字节/半字"推断）
wire mem_is_byte = mem_inst_ld_b || mem_inst_ld_bu || mem_inst_st_b;
wire mem_is_half = mem_inst_ld_h || mem_inst_ld_hu || mem_inst_st_h;
wire [1:0] mem_data_size = mem_is_half ? 2'd1 : (mem_is_byte ? 2'd0 : 2'd2);
// 写字节选通（store 用，load 恒 0）
wire [3:0] mem_st_b_wstrb = (mem_addr_lsb == 2'b00) ? 4'b0001 :
                            (mem_addr_lsb == 2'b01) ? 4'b0010 :
                            (mem_addr_lsb == 2'b10) ? 4'b0100 : 4'b1000;
wire [3:0] mem_st_h_wstrb = (mem_addr_lsb[1] == 1'b0) ? 4'b0011 : 4'b1100;
wire [3:0] mem_data_wstrb = mem_inst_st_b ? mem_st_b_wstrb :
                            mem_inst_st_h ? mem_st_h_wstrb :
                            mem_inst_st_w ? 4'hf : 4'h0;

// 发射条件：MEM 级访存有效、状态机空闲、非重定向
wire data_launch = mem_access && !redirect_taken
                   && (data_state == D_IDLE) && !data_flush_wait;

assign data_sram_req    = (data_state == D_REQ) && !data_flush_wait && !redirect_taken;
assign data_sram_wr     = data_wr_ff;
assign data_sram_size   = data_size_ff;
assign data_sram_wstrb  = data_wstrb_ff;
assign data_sram_addr   = data_addr_ff;
assign data_sram_wdata  = data_wdata_ff;

// 在途数据是否残留：D_DATA 且 data_ok 未返回
wire data_inflight = (data_state == D_DATA) && !data_sram_data_ok;

always @(posedge clk) begin
    if (reset) begin
        data_state      <= D_IDLE;
        data_flush_wait <= 1'b0;
        data_wr_ff      <= 1'b0;
        data_size_ff    <= 2'd0;
        data_wstrb_ff   <= 4'b0;
        data_addr_ff    <= 32'b0;
        data_wdata_ff   <= 32'b0;
        data_rdata_ff   <= 32'b0;
        data_ld_sel_ff  <= 6'b0;
    end
    else if (redirect_taken) begin
        data_state      <= D_IDLE;
        data_flush_wait <= data_inflight;
    end
    else if (data_flush_wait) begin
        // 排空模式：丢弃 FIFO 中的残留数据
        if (data_sram_data_ok) data_flush_wait <= 1'b0;
    end
    else begin
        case (data_state)
        D_IDLE: begin
            if (data_launch) begin
                data_wr_ff    <= mem_mem_we;
                data_size_ff  <= mem_data_size;
                data_wstrb_ff <= mem_data_wstrb;
                data_addr_ff  <= mem_alu_result;
                data_wdata_ff <= mem_store_data;
                data_state    <= D_REQ;
            end
        end
        D_REQ: begin
            if (data_sram_addr_ok) data_state <= D_DATA;
        end
        D_DATA: begin
            if (data_sram_data_ok) begin
                // NEW: data_ok 那一拍锁存读数据与 load 选择信息
                data_rdata_ff  <= data_sram_rdata;
                data_ld_sel_ff <= {mem_inst_ld_hu, mem_inst_ld_h, mem_inst_ld_bu,
                                   mem_inst_ld_b, mem_addr_lsb};
                data_state     <= D_DONE;
            end
        end
        D_DONE: begin
            // NEW: 完成拍，读数据已锁存，供 MEM-WB 写回
            data_state <= D_IDLE;
        end
        default: data_state <= D_IDLE;
        endcase
    end
end

// NEW: 数据访存完成标志（D_DONE 拍）
assign data_fsm_done = (data_state == D_DONE);
//MEM stage end===========================

//MEM-WB
//新增关于异常处理的控制信号
reg        wb_csr_inst;
reg        wb_csr_we;
reg [13:0] wb_csr_num;
reg [31:0] wb_csr_wdata;
reg [31:0] wb_csr_wmask;
reg        wb_syscall;
reg        wb_break;
// OLD: reg        wb_ertn;   // NEW: 已前移至模块前部声明，避免 use-before-declare
reg        wb_ine;
reg        wb_tlb_srch;
reg        wb_tlb_rd;
reg        wb_tlb_wr;
reg        wb_tlb_fill;
reg        wb_tlb_inv;
reg [4:0]  wb_tlb_op;
reg [31:0] wb_tlb_rj;
reg [31:0] wb_tlb_rk;

always @(posedge clk) begin
    if (reset || redirect_taken || mem_stall) begin
        wb_pc           <= 32'b0;
        wb_gr_we        <= 1'b0;
        wb_dest         <= 5'b0;
        wb_final_result <= 32'b0;
        wb_csr_inst     <= 1'b0;
        wb_csr_we       <= 1'b0;
        wb_csr_num      <= 14'b0;
        wb_csr_wdata    <= 32'b0;
        wb_csr_wmask    <= 32'b0;
        wb_syscall      <= 1'b0;
        wb_ertn         <= 1'b0;
        wb_ine          <= 1'b0;
        wb_tlb_srch     <= 1'b0;
        wb_tlb_rd       <= 1'b0;
        wb_tlb_wr       <= 1'b0;
        wb_tlb_fill     <= 1'b0;
        wb_tlb_inv      <= 1'b0;
        wb_tlb_op       <= 5'b0;
        wb_tlb_rj       <= 32'b0;
        wb_tlb_rk       <= 32'b0;
        wb_break        <= 1'b0;
        wb_adef         <= 1'b0;    // NEW
        wb_ale          <= 1'b0;    // NEW
        wb_badv         <= 32'b0;   // NEW
        wb_valid        <= 1'b0;    // NEW
    end else begin
        wb_pc           <= mem_pc;
        wb_gr_we        <= mem_gr_we;
        wb_dest         <= mem_dest;
        wb_final_result <= mem_final_result;
        wb_csr_inst     <= mem_csr_inst;
        wb_csr_we       <= mem_csr_we;
        wb_csr_num      <= mem_csr_num;
        wb_csr_wdata    <= mem_csr_wdata;
        wb_csr_wmask    <= mem_csr_wmask;
        wb_syscall      <= mem_syscall;
        wb_ertn         <= mem_ertn;
        wb_ine          <= mem_ine;
        wb_tlb_srch     <= mem_tlb_srch;
        wb_tlb_rd       <= mem_tlb_rd;
        wb_tlb_wr       <= mem_tlb_wr;
        wb_tlb_fill     <= mem_tlb_fill;
        wb_tlb_inv      <= mem_tlb_inv;
        wb_tlb_op       <= mem_tlb_op;
        wb_tlb_rj       <= mem_tlb_rj;
        wb_tlb_rk       <= mem_tlb_rk;
        wb_break        <= mem_break;
        // NEW: 异常标志与流水线有效指示进入 WB 级
        wb_adef         <= mem_adef;
        wb_ale          <= mem_ale;
        wb_badv         <= mem_badv;
        wb_valid        <= mem_valid;
    end
end

//WB stage============================
//异常处理部分
// OLD: 以下声明已前移至模块前部（避免 use-before-declare）
// wire [31:0] csr_rdata;
// wire [31:0] eentry_out;
// wire [31:0] era_out;
// wire        csr_int_pending;
// wire [3:0]  csr_int_num;
// wire [2:0]  csr_ecfg_vs;
// wire [63:0] csr_stable_counter;
// wire [31:0] csr_tid_out;
// wire        wb_ex;
// wire [5 :0] wb_ecode;

// NEW: 指令异常集合（新增 ADEF / ALE）
assign wb_exc = wb_syscall | wb_break | wb_ine | wb_adef | wb_ale;
// NEW: MEM 级异常集合与中断预判 —— 只用于提前一拍抑制 EXE 级的年轻 store
//      （store 在 EXE 就写内存，而重定向要到 WB 才提交，存在一拍空窗）。
//      中断的真实提交点仍在 WB 的 wb_int，这里只是预判，不改变 ERA 语义。
assign mem_exc = mem_syscall | mem_break | mem_ine | mem_adef | mem_ale;
assign mem_int = csr_int_pending & mem_valid & ~mem_exc & ~mem_ertn;
// NEW: 中断取点 —— 仅当 WB 级确实承载一条有效指令（wb_valid），
//      且该指令本身不产生异常、也不是 ERTN。
//      本 CPU 的 "b 1b" 自跳转是 2 周期/次，pc 在 {L, L+4} 间交替并多取一条错路指令；
//      用 wb_valid 过滤后，被中断指令的 PC 必为循环指令地址 L，ERA 才能精确。
assign wb_int     = csr_int_pending & wb_valid & ~wb_exc & ~wb_ertn;
assign wb_ex      = wb_exc | wb_int;
assign redirect_taken = wb_ertn | wb_ex;
// NEW: ECODE 优先级 ADE(0x8) > ALE(0x9) > BRK(0xc) > INE(0xd) > SYS(0xb) > INT(0x0)
assign wb_ecode =
       wb_adef    ? 6'h08 :
       wb_ale     ? 6'h09 :
       wb_break   ? 6'h0c :
       wb_ine     ? 6'h0d :
       wb_syscall ? 6'h0b :
                    6'h00;
// NEW: BADV 硬件写 —— ADEF 记录取指非对齐地址(即 wb_pc)，ALE 记录访存非对齐地址
assign badv_we    = wb_adef | wb_ale;
assign badv_wdata = wb_adef ? wb_pc : wb_badv;
// NEW: 中断入口地址。ECFG.VS=0 时所有中断统一进入 EENTRY；
//      VS!=0 时按 "EENTRY + int_num * (1<<VS) * 4" 向量化（func 未覆盖该分支）
assign int_entry  = (csr_ecfg_vs == 3'b0) ? eentry_out :
                    (eentry_out + ({28'b0, csr_int_num} << (csr_ecfg_vs + 2)));

//==========================================================================
// exp18: TLB instruction execution (WB stage, same stage as CSR commit)
//==========================================================================
wire [31:0] tlb_idx_csr  = tlb_idx_out;
wire [31:0] tlbehi_csr   = tlbehi_out;
wire [31:0] tlbelo0_csr  = tlbelo0_out;
wire [31:0] tlbelo1_csr  = tlbelo1_out;
wire [9:0]  tlb_asid     = asid_out[9:0];

wire tlb_srch_vld = wb_tlb_srch && wb_valid && !wb_ex && !wb_ertn;
wire tlb_rd_vld   = wb_tlb_rd   && wb_valid && !wb_ex && !wb_ertn;
wire tlb_wr_vld   = (wb_tlb_wr || wb_tlb_fill) && wb_valid && !wb_ex && !wb_ertn;
wire tlb_inv_vld  = wb_tlb_inv  && wb_valid && !wb_ex && !wb_ertn;

// s1 port multiplexer: TLBSRCH / INVTLB share the load/store search port
wire [18:0] tlb_s1_vppn = tlb_srch_vld ? tlbehi_csr[31:13] :
                          tlb_inv_vld  ? wb_tlb_rk[31:13]  : 19'b0;
wire [9:0]  tlb_s1_asid = tlb_srch_vld ? tlb_asid :
                          tlb_inv_vld  ? wb_tlb_rj[9:0]   : 10'b0;

wire        tlb_s1_found;
wire [3:0]  tlb_s1_index;
wire [19:0] tlb_s1_ppn;
wire [5:0]  tlb_s1_ps;
wire [1:0]  tlb_s1_plv;
wire [1:0]  tlb_s1_mat;
wire        tlb_s1_d;
wire        tlb_s1_v;

wire        tlb_r_e;
wire [18:0] tlb_r_vppn;
wire [5:0]  tlb_r_ps;
wire [9:0]  tlb_r_asid;
wire        tlb_r_g;
wire [19:0] tlb_r_ppn0;
wire [1:0]  tlb_r_plv0;
wire [1:0]  tlb_r_mat0;
wire        tlb_r_d0;
wire        tlb_r_v0;
wire [19:0] tlb_r_ppn1;
wire [1:0]  tlb_r_plv1;
wire [1:0]  tlb_r_mat1;
wire        tlb_r_d1;
wire        tlb_r_v1;

// TLBFILL uses a rotating index (hardware random choice; any entry is legal)
reg [3:0] tlb_fill_idx;
always @(posedge clk) begin
    if (reset)
        tlb_fill_idx <= 4'b0;
    else if (tlb_wr_vld && wb_tlb_fill)
        tlb_fill_idx <= tlb_fill_idx + 1'b1;
end

tlb #(.TLBNUM(16)) u_tlb (
    .clk          (clk),
    .rst_n        (~reset),
    .s0_vppn      (if_pc[31:13]),
    .s0_va_bit12  (if_pc[12]),
    .s0_asid      (tlb_asid),
    .s0_found     (),
    .s0_index     (),
    .s0_ppn       (),
    .s0_ps        (),
    .s0_plv       (),
    .s0_mat       (),
    .s0_d         (),
    .s0_v         (),
    .s1_vppn      (tlb_s1_vppn),
    .s1_va_bit12  (1'b0),
    .s1_asid      (tlb_s1_asid),
    .s1_found     (tlb_s1_found),
    .s1_index     (tlb_s1_index),
    .s1_ppn       (tlb_s1_ppn),
    .s1_ps        (tlb_s1_ps),
    .s1_plv       (tlb_s1_plv),
    .s1_mat       (tlb_s1_mat),
    .s1_d         (tlb_s1_d),
    .s1_v         (tlb_s1_v),
    .invtlb_valid (tlb_inv_vld),
    .invtlb_op    (wb_tlb_op),
    .we           (tlb_wr_vld),
    .w_index      (wb_tlb_wr ? tlb_idx_csr[3:0] : tlb_fill_idx),
    .w_e          (~tlb_idx_csr[31]),
    .w_vppn       (tlbehi_csr[31:13]),
    .w_ps         (tlb_idx_csr[29:24]),
    .w_asid       (tlb_asid),
    .w_g          (tlbelo0_csr[6] & tlbelo1_csr[6]),
    .w_ppn0       (tlbelo0_csr[27:8]),
    .w_plv0       (tlbelo0_csr[3:2]),
    .w_mat0       (tlbelo0_csr[5:4]),
    .w_d0         (tlbelo0_csr[1]),
    .w_v0         (tlbelo0_csr[0]),
    .w_ppn1       (tlbelo1_csr[27:8]),
    .w_plv1       (tlbelo1_csr[3:2]),
    .w_mat1       (tlbelo1_csr[5:4]),
    .w_d1         (tlbelo1_csr[1]),
    .w_v1         (tlbelo1_csr[0]),
    .r_index      (tlb_idx_csr[3:0]),
    .r_e          (tlb_r_e),
    .r_vppn       (tlb_r_vppn),
    .r_ps         (tlb_r_ps),
    .r_asid       (tlb_r_asid),
    .r_g          (tlb_r_g),
    .r_ppn0       (tlb_r_ppn0),
    .r_plv0       (tlb_r_plv0),
    .r_mat0       (tlb_r_mat0),
    .r_d0         (tlb_r_d0),
    .r_v0         (tlb_r_v0),
    .r_ppn1       (tlb_r_ppn1),
    .r_plv1       (tlb_r_plv1),
    .r_mat1       (tlb_r_mat1),
    .r_d1         (tlb_r_d1),
    .r_v1         (tlb_r_v1)
);

wire [31:0] tlb_rd_lo0 = {4'b0, tlb_r_ppn0, 1'b0, tlb_r_g,
                           tlb_r_mat0, tlb_r_plv0, tlb_r_d0, tlb_r_v0};
wire [31:0] tlb_rd_lo1 = {4'b0, tlb_r_ppn1, 1'b0, tlb_r_g,
                           tlb_r_mat1, tlb_r_plv1, tlb_r_d1, tlb_r_v1};

csr u_csr(
    .clk          (clk              ),
    .reset        (reset            ),
    // 与CPU的软件接口
    .csr_we       (wb_csr_we        ),
    .csr_rnum     (exe_csr_num      ),
    .csr_wnum     (wb_csr_num       ),
    .csr_wdata    (wb_csr_wdata     ),
    .csr_wmask    (wb_csr_wmask     ),
    .csr_rdata    (csr_rdata        ),
    // 已统一为完整 trap 接口 —— SYS/BRK/INE/ADEF/ALE/中断 共用 wb_ex + wb_ecode
    .wb_ex        (wb_ex),
    .wb_pc        (wb_pc            ),
    .wb_ecode     (wb_ecode         ),
    .wb_esubcode  (9'b0             ),
    .ertn_flush   (wb_ertn           ),
    .eentry_out         (eentry_out       ),
    .era_out            (era_out          ),

    .int_pending        (csr_int_pending  ),
    .int_num            (csr_int_num      ),
    .ecfg_vs_out        (csr_ecfg_vs      ),
    .stable_counter_out (csr_stable_counter),
    .tid_out            (csr_tid_out      ),
    .tlb_idx_out        (tlb_idx_out      ),
    .tlbehi_out         (tlbehi_out       ),
    .tlbelo0_out        (tlbelo0_out      ),
    .tlbelo1_out        (tlbelo1_out      ),
    .asid_out           (asid_out         ),
    .tlbrentry_out      (tlbrentry_out    ),
    .tlb_srch_we        (tlb_srch_vld     ),
    .tlb_srch_index     (tlb_s1_index     ),
    .tlb_srch_ne        (~tlb_s1_found    ),
    .tlb_rd_we          (tlb_rd_vld       ),
    .tlb_rd_e           (tlb_r_e          ),
    .tlb_rd_vppn        (tlb_r_vppn       ),
    .tlb_rd_ps          (tlb_r_ps         ),
    .tlb_rd_asid        (tlb_r_asid       ),
    .tlb_rd_lo0         (tlb_rd_lo0       ),
    .tlb_rd_lo1         (tlb_rd_lo1       ),
    .hw_int_in          (8'b0             ),
    // NEW: 硬件异常(ADEF/ALE)的 BADV 写通路
    .badv_we            (badv_we          ),
    .badv_wdata         (badv_wdata       )
    );

// debug info generate
assign debug_wb_pc       = wb_pc;
assign debug_wb_rf_we   = {4{wb_gr_we}};
assign debug_wb_rf_wnum  = wb_dest;
assign debug_wb_rf_wdata = wb_final_result;


//WB stage end========================

endmodule

//*************************************************************************
// NEW (exp15): AXI4 接口 CPU 顶层
//   u_core   : mycpu_core —— 实践13/14 完成的类 SRAM 握手接口 CPU
//   u_bridge : axi_bridge_2x1 —— 类 SRAM 2x1 -> AXI4 转接桥
//                              （取指/数据 轮询仲裁，内部完成访问合并）
//   对外只有一条 AXI4 主口，端口命名/位宽与 soc_verify/soc_axi 环境一致
//*************************************************************************
module mycpu_top (
    input  wire        aclk,
    input  wire        aresetn,

    //----------------- AXI4 读地址通道 ----------------
    output wire [ 3:0] arid,
    output wire [31:0] araddr,
    output wire [ 7:0] arlen,
    output wire [ 2:0] arsize,
    output wire [ 1:0] arburst,
    output wire [ 1:0] arlock,
    output wire [ 3:0] arcache,
    output wire [ 2:0] arprot,
    output wire        arvalid,
    input  wire        arready,
    //----------------- AXI4 读数据通道 ----------------
    input  wire [ 3:0] rid,
    input  wire [31:0] rdata,
    input  wire [ 1:0] rresp,
    input  wire        rlast,
    input  wire        rvalid,
    output wire        rready,
    //----------------- AXI4 写地址通道 ----------------
    output wire [ 3:0] awid,
    output wire [31:0] awaddr,
    output wire [ 7:0] awlen,
    output wire [ 2:0] awsize,
    output wire [ 1:0] awburst,
    output wire [ 1:0] awlock,
    output wire [ 3:0] awcache,
    output wire [ 2:0] awprot,
    output wire        awvalid,
    input  wire        awready,
    //----------------- AXI4 写数据通道 ----------------
    output wire [ 3:0] wid,
    output wire [31:0] wdata,
    output wire [ 3:0] wstrb,
    output wire        wlast,
    output wire        wvalid,
    input  wire        wready,
    //----------------- AXI4 写响应通道 ----------------
    input  wire [ 3:0] bid,
    input  wire [ 1:0] bresp,
    input  wire        bvalid,
    output wire        bready,

    //----------------- trace debug 接口 -----------------
    output wire [31:0] debug_wb_pc,
    output wire [ 3:0] debug_wb_rf_we,
    output wire [ 4:0] debug_wb_rf_wnum,
    output wire [31:0] debug_wb_rf_wdata
);

    // core 与桥之间的类 SRAM 接口
    wire        inst_sram_req;
    wire        inst_sram_wr;
    wire [ 1:0] inst_sram_size;
    wire [ 3:0] inst_sram_wstrb;
    wire [31:0] inst_sram_addr;
    wire [31:0] inst_sram_wdata;
    wire        inst_sram_addr_ok;
    wire        inst_sram_data_ok;
    wire [31:0] inst_sram_rdata;

    wire        data_sram_req;
    wire        data_sram_wr;
    wire [ 1:0] data_sram_size;
    wire [ 3:0] data_sram_wstrb;
    wire [31:0] data_sram_addr;
    wire [31:0] data_sram_wdata;
    wire        data_sram_addr_ok;
    wire        data_sram_data_ok;
    wire [31:0] data_sram_rdata;

    //----------------- CPU 核心（类 SRAM 接口，原 mycpu_top 内容）-----------------
    mycpu_core u_core (
        .clk               (aclk              ),
        .resetn            (aresetn           ),

        .inst_sram_req     (inst_sram_req     ),
        .inst_sram_wr      (inst_sram_wr      ),
        .inst_sram_size    (inst_sram_size    ),
        .inst_sram_wstrb   (inst_sram_wstrb   ),
        .inst_sram_addr    (inst_sram_addr    ),
        .inst_sram_wdata   (inst_sram_wdata   ),
        .inst_sram_addr_ok (inst_sram_addr_ok ),
        .inst_sram_data_ok (inst_sram_data_ok ),
        .inst_sram_rdata   (inst_sram_rdata   ),

        .data_sram_req     (data_sram_req     ),
        .data_sram_wr      (data_sram_wr      ),
        .data_sram_size    (data_sram_size    ),
        .data_sram_wstrb   (data_sram_wstrb   ),
        .data_sram_addr    (data_sram_addr    ),
        .data_sram_wdata   (data_sram_wdata   ),
        .data_sram_addr_ok (data_sram_addr_ok ),
        .data_sram_data_ok (data_sram_data_ok ),
        .data_sram_rdata   (data_sram_rdata   ),

        .debug_wb_pc       (debug_wb_pc       ),
        .debug_wb_rf_we    (debug_wb_rf_we    ),
        .debug_wb_rf_wnum  (debug_wb_rf_wnum  ),
        .debug_wb_rf_wdata (debug_wb_rf_wdata )
    );

    //----------------- 2x1 转接桥：类 SRAM -> AXI4 -----------------
    axi_bridge_2x1 u_bridge (
        .clk          (aclk          ),
        .resetn       (aresetn       ),

        .inst_req     (inst_sram_req     ),
        .inst_size    (inst_sram_size    ),
        .inst_addr    (inst_sram_addr    ),
        .inst_addr_ok (inst_sram_addr_ok ),
        .inst_data_ok (inst_sram_data_ok ),
        .inst_rdata   (inst_sram_rdata   ),

        .data_req     (data_sram_req     ),
        .data_wr      (data_sram_wr      ),
        .data_size    (data_sram_size    ),
        .data_wstrb   (data_sram_wstrb   ),
        .data_addr    (data_sram_addr    ),
        .data_wdata   (data_sram_wdata   ),
        .data_addr_ok (data_sram_addr_ok ),
        .data_data_ok (data_sram_data_ok ),
        .data_rdata   (data_sram_rdata   ),

        .arid         (arid    ),
        .araddr       (araddr  ),
        .arlen        (arlen   ),
        .arsize       (arsize  ),
        .arburst      (arburst ),
        .arlock       (arlock  ),
        .arcache      (arcache ),
        .arprot       (arprot  ),
        .arvalid      (arvalid ),
        .arready      (arready ),
        .rid          (rid     ),
        .rdata        (rdata   ),
        .rresp        (rresp   ),
        .rlast        (rlast   ),
        .rvalid       (rvalid  ),
        .rready       (rready  ),
        .awid         (awid    ),
        .awaddr       (awaddr  ),
        .awlen        (awlen   ),
        .awsize       (awsize  ),
        .awburst      (awburst ),
        .awlock       (awlock  ),
        .awcache      (awcache ),
        .awprot       (awprot  ),
        .awvalid      (awvalid ),
        .awready      (awready ),
        .wid          (wid     ),
        .wdata        (wdata   ),
        .wstrb        (wstrb   ),
        .wlast        (wlast   ),
        .wvalid       (wvalid  ),
        .wready       (wready  ),
        .bid          (bid     ),
        .bresp        (bresp   ),
        .bvalid       (bvalid  ),
        .bready       (bready  )
    );

    // 取指通道恒为读，其写相关输出在 AXI 侧不使用，此处显式忽略以避免告警
    wire _unused_inst = &{1'b0, inst_sram_wr, inst_sram_wstrb, inst_sram_wdata};

endmodule
