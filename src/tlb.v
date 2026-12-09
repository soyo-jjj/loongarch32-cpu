//==============================================================================
// 模块名: tlb
// 功能  : LoongArch 精简版 TLB（Translation Lookaside Buffer）
//         为取指(s0)与访存(s1)两路并行提供虚实地址转换，同时支持
//         TLBSRCH 查找、TLBWR/TLBFILL 写入、TLBRD 读出、INVTLB 无效操作。
//
// 存储  : 每个表项包含
//         - 参与查找比较：E, VPPN, PS(内部1bit), ASID, G
//         - 仅参与读写  ：PPN0, PLV0, MAT0, D0, V0, PPN1, PLV1, MAT1, D1, V1
//
// 页大小: 精简版只支持 4KB 与 4MB，内部用 1bit (tlb_ps4mb) 存放
//         6'h0c(12) 表示 4KB -> tlb_ps4mb = 0
//         6'h15(21) 表示 4MB -> tlb_ps4mb = 1
//
// 查找  : 全并行比较，TLBNUM 项同时与查询地址比较，产生 match0/match1 位向量
//         - 4MB 页：页内偏移更大，只比较 vppn[18:10]
//         - 4KB 页：比较 vppn[18:0]
//         - ASID 匹配或 G=1 时有效，且表项必须 E=1
//         命中项唯一，index 取最低命中项。
//
// 4MB页 : 物理页号输出 s_ppn = {PPN0[19:10], 查询虚地址 vppn[9:0]}，
//         页属性取第 0 组（PPN0/PLV0/MAT0/D0/V0），与验证环境期望一致。
//         4KB 页则按 va_bit12 选择第 0 组（偶页）或第 1 组（奇页）。
//
// 复位  : rst_n 同步低有效，复位时清 tlb_e/tlb_ps4mb（全部表项无效）；
//         表项内容由写端口（TLBWR/TLBFILL）维护，软件也可用 INVTLB 初始化。
//==============================================================================
module tlb
#(
    parameter TLBNUM = 16
)
(
    input  wire                       clk,
    input  wire                       rst_n,   // NEW: synchronous active-low reset

    // 查找端口 0（取指）
    input  wire [18:0]                s0_vppn,
    input  wire                       s0_va_bit12,
    input  wire [9:0]                 s0_asid,
    output wire                       s0_found,
    output wire [$clog2(TLBNUM)-1:0]  s0_index,
    output wire [19:0]                s0_ppn,
    output wire [5:0]                 s0_ps,
    output wire [1:0]                 s0_plv,
    output wire [1:0]                 s0_mat,
    output wire                       s0_d,
    output wire                       s0_v,

    // 查找端口 1（访存，同时用于 INVTLB 的匹配）
    input  wire [18:0]                s1_vppn,
    input  wire                       s1_va_bit12,
    input  wire [9:0]                 s1_asid,
    output wire                       s1_found,
    output wire [$clog2(TLBNUM)-1:0]  s1_index,
    output wire [19:0]                s1_ppn,
    output wire [5:0]                 s1_ps,
    output wire [1:0]                 s1_plv,
    output wire [1:0]                 s1_mat,
    output wire                       s1_d,
    output wire                       s1_v,

    // INVTLB 控制
    input  wire                       invtlb_valid,
    input  wire [4:0]                 invtlb_op,

    // 写端口（TLBWR / TLBFILL）
    input  wire                       we,
    input  wire [$clog2(TLBNUM)-1:0]  w_index,
    input  wire                       w_e,
    input  wire [18:0]                w_vppn,
    input  wire [5:0]                 w_ps,
    input  wire [9:0]                 w_asid,
    input  wire                       w_g,
    input  wire [19:0]                w_ppn0,
    input  wire [1:0]                 w_plv0,
    input  wire [1:0]                 w_mat0,
    input  wire                       w_d0,
    input  wire                       w_v0,
    input  wire [19:0]                w_ppn1,
    input  wire [1:0]                 w_plv1,
    input  wire [1:0]                 w_mat1,
    input  wire                       w_d1,
    input  wire                       w_v1,

    // 读端口（TLBRD）
    input  wire [$clog2(TLBNUM)-1:0]  r_index,
    output wire                       r_e,
    output wire [18:0]                r_vppn,
    output wire [5:0]                 r_ps,
    output wire [9:0]                 r_asid,
    output wire                       r_g,
    output wire [19:0]                r_ppn0,
    output wire [1:0]                 r_plv0,
    output wire [1:0]                 r_mat0,
    output wire                       r_d0,
    output wire                       r_v0,
    output wire [19:0]                r_ppn1,
    output wire [1:0]                 r_plv1,
    output wire [1:0]                 r_mat1,
    output wire                       r_d1,
    output wire                       r_v1
);

// TLBNUM 对应索引位宽
localparam INDEX_W = $clog2(TLBNUM);
// 精简版支持的两种页大小编码
localparam [5:0] PS_4KB = 6'h0c;
localparam [5:0] PS_4MB = 6'h15;

//------------------------------------------------------------------------------
// 表项存储
//------------------------------------------------------------------------------
reg [TLBNUM-1:0] tlb_e;      // 表项有效位 E
reg [TLBNUM-1:0] tlb_ps4mb;  // 页大小：1=4MB，0=4KB

reg [18:0] tlb_vppn [TLBNUM-1:0];
reg [9:0]  tlb_asid [TLBNUM-1:0];
reg        tlb_g    [TLBNUM-1:0];

reg [19:0] tlb_ppn0 [TLBNUM-1:0];
reg [1:0]  tlb_plv0 [TLBNUM-1:0];
reg [1:0]  tlb_mat0 [TLBNUM-1:0]; //存储访问类型
reg        tlb_d0   [TLBNUM-1:0]; // dirty 位
reg        tlb_v0   [TLBNUM-1:0]; // 页有效

reg [19:0] tlb_ppn1 [TLBNUM-1:0];
reg [1:0]  tlb_plv1 [TLBNUM-1:0];
reg [1:0]  tlb_mat1 [TLBNUM-1:0];
reg        tlb_d1   [TLBNUM-1:0];
reg        tlb_v1   [TLBNUM-1:0];

//------------------------------------------------------------------------------
// 并行查找匹配
//   E=1 且 VPPN 匹配（4MB 只比高 9 位）且 (ASID 相等 或 G=1)
//------------------------------------------------------------------------------
wire [TLBNUM-1:0] match0;
wire [TLBNUM-1:0] match1;

genvar gi;
generate
    for (gi = 0; gi < TLBNUM; gi = gi + 1) begin : gen_match
        assign match0[gi] = tlb_e[gi]
                         && (s0_vppn[18:10] == tlb_vppn[gi][18:10])
                         && (tlb_ps4mb[gi] ? (s0_vppn[9] == tlb_vppn[gi][9])
                                           : (s0_vppn[9:0] == tlb_vppn[gi][9:0]))
                         && ((s0_asid == tlb_asid[gi]) || tlb_g[gi]);

        assign match1[gi] = tlb_e[gi]
                         && (s1_vppn[18:10] == tlb_vppn[gi][18:10])
                         && (tlb_ps4mb[gi] ? (s1_vppn[9] == tlb_vppn[gi][9])
                                           : (s1_vppn[9:0] == tlb_vppn[gi][9:0]))
                         && ((s1_asid == tlb_asid[gi]) || tlb_g[gi]);
    end
endgenerate

assign s0_found = |match0;
assign s1_found = |match1;

//------------------------------------------------------------------------------
// INVTLB 匹配
// INVTLB 为无效操作，匹配条件与普通查找不同，主要区别在于 G=1 时也可能匹配。
// 四个子条件：
//   cond1: G == 0
//   cond2: G == 1
//   cond3: s1_asid 等于表项 ASID
//   cond4: s1_vppn 匹配 VPPN 且页大小匹配
// 各 op 的组合：
//   op=0/1 -> cond1||cond2        （全部表项）
//   op=4   -> cond1&&cond3
//   op=5   -> cond1&&cond3&&cond4
//   op=6   -> (cond2||cond3)&&cond4（与普通查找匹配条件一致）
// 其他 op 不产生无效操作。
//------------------------------------------------------------------------------
wire [TLBNUM-1:0] inv_match;

generate
    for (gi = 0; gi < TLBNUM; gi = gi + 1) begin : gen_inv_match
        wire inv_cond1;
        wire inv_cond2;
        wire inv_cond3;
        wire inv_cond4;

        assign inv_cond1 = ~tlb_g[gi];
        assign inv_cond2 =  tlb_g[gi];
        assign inv_cond3 = (s1_asid == tlb_asid[gi]);
        assign inv_cond4 = (s1_vppn[18:10] == tlb_vppn[gi][18:10])
                        && (tlb_ps4mb[gi] ? (s1_vppn[9] == tlb_vppn[gi][9])
                                          : (s1_vppn[9:0] == tlb_vppn[gi][9:0]));

        assign inv_match[gi] = ((invtlb_op == 5'd0) || (invtlb_op == 5'd1)) ? (inv_cond1 || inv_cond2)
                             : (invtlb_op == 5'd2) ? inv_cond2
                             : (invtlb_op == 5'd3) ? inv_cond1
                             : (invtlb_op == 5'd4) ? (inv_cond1 && inv_cond3)
                             : (invtlb_op == 5'd5) ? (inv_cond1 && inv_cond3 && inv_cond4)
                             : (invtlb_op == 5'd6) ? ((inv_cond2 || inv_cond3) && inv_cond4)
                             : 1'b0;
    end
endgenerate

//------------------------------------------------------------------------------
// 写端口 + INVTLB 无效操作
// 写端口与 INVTLB 同拍且索引相同时，写操作优先（保持写入值）。
//------------------------------------------------------------------------------
integer wi;
always @(posedge clk) begin
    if (!rst_n) begin
        // NEW: synchronous reset clears valid bits (E=0 -> all entries invalid)
        tlb_e     <= {TLBNUM{1'b0}};
        tlb_ps4mb <= {TLBNUM{1'b0}};
    end
    else begin
        if (we) begin
            tlb_e    [w_index] <= w_e;
            tlb_ps4mb[w_index] <= (w_ps == PS_4MB);
            tlb_vppn [w_index] <= w_vppn;
            tlb_asid [w_index] <= w_asid;
            tlb_g    [w_index] <= w_g;
            tlb_ppn0 [w_index] <= w_ppn0;
            tlb_plv0 [w_index] <= w_plv0;
            tlb_mat0 [w_index] <= w_mat0;
            tlb_d0   [w_index] <= w_d0;
            tlb_v0   [w_index] <= w_v0;
            tlb_ppn1 [w_index] <= w_ppn1;
            tlb_plv1 [w_index] <= w_plv1;
            tlb_mat1 [w_index] <= w_mat1;
            tlb_d1   [w_index] <= w_d1;
            tlb_v1   [w_index] <= w_v1;
        end

        if (invtlb_valid) begin
            for (wi = 0; wi < TLBNUM; wi = wi + 1) begin
                if (inv_match[wi] && !(we && (w_index == wi[INDEX_W-1:0]))) begin
                    tlb_e[wi] <= 1'b0;
                end
            end
        end
    end
end

//------------------------------------------------------------------------------
// 读端口（TLBRD，组合读出）
//------------------------------------------------------------------------------
assign r_e    = tlb_e[r_index];
assign r_vppn = tlb_vppn[r_index];
assign r_ps   = tlb_ps4mb[r_index] ? PS_4MB : PS_4KB;
assign r_asid = tlb_asid[r_index];
assign r_g    = tlb_g[r_index];
assign r_ppn0 = tlb_ppn0[r_index];
assign r_plv0 = tlb_plv0[r_index];
assign r_mat0 = tlb_mat0[r_index];
assign r_d0   = tlb_d0[r_index];
assign r_v0   = tlb_v0[r_index];
assign r_ppn1 = tlb_ppn1[r_index];
assign r_plv1 = tlb_plv1[r_index];
assign r_mat1 = tlb_mat1[r_index];
assign r_d1   = tlb_d1[r_index];
assign r_v1   = tlb_v1[r_index];

//------------------------------------------------------------------------------
// 查找结果选择
// 从 match 位向量中选出命中项的表项信息：
//   - 4MB 页：物理页号低 10 位取查询虚地址 vppn[9:0]，属性取第 0 组
//   - 4KB 页：按 va_bit12 选第 0 组（偶页）或第 1 组（奇页）
// 未命中时输出全 0（ps 为 4KB 编码），index 为 0。
//------------------------------------------------------------------------------
reg [INDEX_W-1:0] s0_index_c;
reg [19:0]        s0_ppn_c;
reg [5:0]         s0_ps_c;
reg [1:0]         s0_plv_c;
reg [1:0]         s0_mat_c;
reg               s0_d_c;
reg               s0_v_c;

integer si;
always @(*) begin
    s0_index_c = {INDEX_W{1'b0}};
    s0_ppn_c   = 20'b0;
    s0_ps_c    = PS_4KB;
    s0_plv_c   = 2'b0;
    s0_mat_c   = 2'b0;
    s0_d_c     = 1'b0;
    s0_v_c     = 1'b0;

    // 倒序循环：多个命中时保留最低索引
    for (si = TLBNUM-1; si >= 0; si = si - 1) begin
        if (match0[si]) begin
            s0_index_c = si[INDEX_W-1:0];
            if (tlb_ps4mb[si]) begin
                // 4MB 页
                s0_ppn_c = {tlb_ppn0[si][19:10], s0_vppn[9:0]};
                s0_ps_c  = PS_4MB;
                s0_plv_c = tlb_plv0[si];
                s0_mat_c = tlb_mat0[si];
                s0_d_c   = tlb_d0[si];
                s0_v_c   = tlb_v0[si];
            end
            else if (s0_va_bit12) begin
                // 4KB 页，奇页使用第 1 组
                s0_ppn_c = tlb_ppn1[si];
                s0_ps_c  = PS_4KB;
                s0_plv_c = tlb_plv1[si];
                s0_mat_c = tlb_mat1[si];
                s0_d_c   = tlb_d1[si];
                s0_v_c   = tlb_v1[si];
            end
            else begin
                // 4KB 页，偶页使用第 0 组
                s0_ppn_c = tlb_ppn0[si];
                s0_ps_c  = PS_4KB;
                s0_plv_c = tlb_plv0[si];
                s0_mat_c = tlb_mat0[si];
                s0_d_c   = tlb_d0[si];
                s0_v_c   = tlb_v0[si];
            end
        end
    end
end

reg [INDEX_W-1:0] s1_index_c;
reg [19:0]        s1_ppn_c;
reg [5:0]         s1_ps_c;
reg [1:0]         s1_plv_c;
reg [1:0]         s1_mat_c;
reg               s1_d_c;
reg               s1_v_c;

integer ti;
always @(*) begin
    s1_index_c = {INDEX_W{1'b0}};
    s1_ppn_c   = 20'b0;
    s1_ps_c    = PS_4KB;
    s1_plv_c   = 2'b0;
    s1_mat_c   = 2'b0;
    s1_d_c     = 1'b0;
    s1_v_c     = 1'b0;

    // 倒序循环：多个命中时保留最低索引
    for (ti = TLBNUM-1; ti >= 0; ti = ti - 1) begin
        if (match1[ti]) begin
            s1_index_c = ti[INDEX_W-1:0];
            if (tlb_ps4mb[ti]) begin
                // 4MB 页
                s1_ppn_c = {tlb_ppn0[ti][19:10], s1_vppn[9:0]};
                s1_ps_c  = PS_4MB;
                s1_plv_c = tlb_plv0[ti];
                s1_mat_c = tlb_mat0[ti];
                s1_d_c   = tlb_d0[ti];
                s1_v_c   = tlb_v0[ti];
            end
            else if (s1_va_bit12) begin
                // 4KB 页，奇页使用第 1 组
                s1_ppn_c = tlb_ppn1[ti];
                s1_ps_c  = PS_4KB;
                s1_plv_c = tlb_plv1[ti];
                s1_mat_c = tlb_mat1[ti];
                s1_d_c   = tlb_d1[ti];
                s1_v_c   = tlb_v1[ti];
            end
            else begin
                // 4KB 页，偶页使用第 0 组
                s1_ppn_c = tlb_ppn0[ti];
                s1_ps_c  = PS_4KB;
                s1_plv_c = tlb_plv0[ti];
                s1_mat_c = tlb_mat0[ti];
                s1_d_c   = tlb_d0[ti];
                s1_v_c   = tlb_v0[ti];
            end
        end
    end
end

assign s0_index = s0_index_c;
assign s0_ppn   = s0_ppn_c;
assign s0_ps    = s0_ps_c;
assign s0_plv   = s0_plv_c;
assign s0_mat   = s0_mat_c;
assign s0_d     = s0_d_c;
assign s0_v     = s0_v_c;

assign s1_index = s1_index_c;
assign s1_ppn   = s1_ppn_c;
assign s1_ps    = s1_ps_c;
assign s1_plv   = s1_plv_c;
assign s1_mat   = s1_mat_c;
assign s1_d     = s1_d_c;
assign s1_v     = s1_v_c;

endmodule
