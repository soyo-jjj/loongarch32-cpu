//*************************************************************************
//   > File Name   : axi_bridge_2x1.v          // NEW (exp15)
//   > Description : 类 SRAM 接口 2x1 转接桥
//                   把 CPU 的 inst/data 两套"类 SRAM 握手"接口
//                   合并成一条 AXI4 主口，AXI 侧单笔 outstanding、
//                   轮询（round-robin）仲裁。
//
//   类 SRAM 握手约定（与 myCPU/mycpu_top.v 内部实现一致）：
//     - req 保持有效，直到与 addr_ok 同拍握手；
//     - addr_ok 后请求被本桥锁存，最终必回一拍 data_ok；
//     - data_ok 为单拍脉冲，读数据在该拍有效。
//
//   本桥耗时：
//     读：AR 握手 -> R(rlast) 握手 -> 同拍回 data_ok + rdata
//     写：AW、W 各自握手完成 -> B 握手 -> 同拍回 data_ok
//   （不声明 `timescale，与 myCPU 内其它 RTL 保持一致，避免 XSim 混用报错）
//*************************************************************************

module axi_bridge_2x1 (
    input  wire        clk,             // i, CPU 时钟
    input  wire        resetn,          // i, 同步复位，低有效

    //----------------- inst 通道（类 SRAM 握手）-----------------
    input  wire        inst_req,
    input  wire [ 1:0] inst_size,
    input  wire [31:0] inst_addr,
    output wire        inst_addr_ok,
    output wire        inst_data_ok,
    output wire [31:0] inst_rdata,

    //----------------- data 通道（类 SRAM 握手）-----------------
    input  wire        data_req,
    input  wire        data_wr,
    input  wire [ 1:0] data_size,
    input  wire [ 3:0] data_wstrb,
    input  wire [31:0] data_addr,
    input  wire [31:0] data_wdata,
    output wire        data_addr_ok,
    output wire        data_data_ok,
    output wire [31:0] data_rdata,

    //----------------- AXI4 主口：读地址通道 ----------------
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
    //----------------- AXI4 主口：读数据通道 ----------------
    input  wire [ 3:0] rid,
    input  wire [31:0] rdata,
    input  wire [ 1:0] rresp,
    input  wire        rlast,
    input  wire        rvalid,
    output wire        rready,
    //----------------- AXI4 主口：写地址通道 ----------------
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
    //----------------- AXI4 主口：写数据通道 ----------------
    output wire [ 3:0] wid,
    output wire [31:0] wdata,
    output wire [ 3:0] wstrb,
    output wire        wlast,
    output wire        wvalid,
    input  wire        wready,
    //----------------- AXI4 主口：写响应通道 ----------------
    input  wire [ 3:0] bid,
    input  wire [ 1:0] bresp,
    input  wire        bvalid,
    output wire        bready
);

    //=====================================================================
    // 两路请求槽：槽空即可接收新请求，接收后在 AXI 侧排队发送
    //=====================================================================
    reg        i_v;       // inst 槽有效
    reg [31:0] i_addr;    // inst 请求地址
    reg [1:0]  i_size;    // inst 访问宽度（取指恒为 2）

    reg        d_v;       // data 槽有效
    reg        d_wr;      // 写标志
    reg [1:0]  d_size;    // 访问宽度
    reg [3:0]  d_wstrb;   // 写字节选通
    reg [31:0] d_addr;    // 访问地址
    reg [31:0] d_wdata;   // 写数据

    //=====================================================================
    // AXI 事务状态机（单笔 outstanding）
    //=====================================================================
    localparam [2:0] S_IDLE = 3'd0,   // 空闲，等待仲裁
                     S_AR   = 3'd1,   // 发送读地址，等待 arready
                     S_AW   = 3'd2,   // 发送写地址/写数据，等待 awready & wready
                     S_R    = 3'd3,   // 等待读数据，rready 常 1
                     S_B    = 3'd4;   // 等待写响应，bready 常 1

    reg [2:0] state;
    reg       cur_inst;    // 当前事务所属通道：1=inst，0=data
    reg       last_grant;  // 轮询指针：1 表示上次服务的是 data 通道
    reg       aw_done;     // 写地址已握手
    reg       w_done;      // 写数据已握手

    //------------------------- 完成（退休）信号 -------------------------
    wire r_fin    = (state == S_R) && rvalid && rlast;
    wire b_fin    = (state == S_B) && bvalid;
    wire i_retire =  cur_inst && (r_fin || b_fin);
    wire d_retire = !cur_inst && (r_fin || b_fin);

    //------------------------- 类 SRAM 侧输出 ---------------------------
    // addr_ok 由"槽空"组合产生：CPU 的 req 与本信号同拍握手即接收
    assign inst_addr_ok = !i_v;
    assign data_addr_ok = !d_v;
    // 完成当拍给出一拍 data_ok；读数据随该拍返回
    assign inst_data_ok = i_retire;
    assign data_data_ok = d_retire;
    assign inst_rdata   = rdata;
    assign data_rdata   = rdata;

    //------------------------- inst 请求槽更新 --------------------------
    always @(posedge clk) begin
        if (!resetn) begin
            i_v    <= 1'b0;
            i_addr <= 32'd0;
            i_size <= 2'd2;
        end
        else if (i_retire) begin
            // AXI 事务完成，释放槽位（与 data_ok 同拍，CPU 下一拍可发新请求）
            i_v    <= 1'b0;
        end
        else if (inst_req && inst_addr_ok) begin
            // 与 CPU 完成 req/addr_ok 握手，锁存请求
            i_v    <= 1'b1;
            i_addr <= inst_addr;
            i_size <= inst_size;
        end
    end

    //------------------------- data 请求槽更新 --------------------------
    always @(posedge clk) begin
        if (!resetn) begin
            d_v     <= 1'b0;
            d_wr    <= 1'b0;
            d_size  <= 2'd0;
            d_wstrb <= 4'd0;
            d_addr  <= 32'd0;
            d_wdata <= 32'd0;
        end
        else if (d_retire) begin
            d_v     <= 1'b0;
        end
        else if (data_req && data_addr_ok) begin
            d_v     <= 1'b1;
            d_wr    <= data_wr;
            d_size  <= data_size;
            d_wstrb <= data_wstrb;
            d_addr  <= data_addr;
            d_wdata <= data_wdata;
        end
    end

    //=====================================================================
    // 轮询仲裁：优先服务"上次未服务"的通道，避免饿死
    //=====================================================================
    wire pick_inst = i_v && (!d_v || last_grant);
    wire pick_data = d_v && (!i_v || !last_grant);

    always @(posedge clk) begin
        if (!resetn) begin
            state      <= S_IDLE;
            cur_inst   <= 1'b0;
            last_grant <= 1'b0;
            aw_done    <= 1'b0;
            w_done     <= 1'b0;
        end
        else begin
            case (state)
            S_IDLE: begin
                if (pick_inst) begin
                    // inst 通道恒为读
                    cur_inst   <= 1'b1;
                    last_grant <= 1'b0;
                    aw_done    <= 1'b0;
                    w_done     <= 1'b0;
                    state      <= S_AR;
                end
                else if (pick_data) begin
                    cur_inst   <= 1'b0;
                    last_grant <= 1'b1;
                    aw_done    <= 1'b0;
                    w_done     <= 1'b0;
                    state      <= d_wr ? S_AW : S_AR;
                end
            end

            S_AR: begin
                if (arready) state <= S_R;
            end

            S_R: begin
                if (rvalid && rlast) state <= S_IDLE;
            end

            S_AW: begin
                // AW 与 W 可独立握手，两个都完成后才等 B
                if (awready) aw_done <= 1'b1;
                if (wready ) w_done  <= 1'b1;
                if ((aw_done | awready) && (w_done | wready)) state <= S_B;
            end

            S_B: begin
                if (bvalid) state <= S_IDLE;
            end

            default: state <= S_IDLE;
            endcase
        end
    end

    //=====================================================================
    // AXI4 主口输出（单拍传输：len=0、burst=INCR）
    //=====================================================================
    // 读地址通道
    assign arid    = 4'd0;
    // NEW(exp15 fix): 统一按 4 字节对齐访问。
    //   Xilinx blk_mem_gen(axi_ram) 的 AXI4 接口不支持窄传输(arsize<2)，
    //   而 CPU 的类 SRAM 接口本来就是"整字"语义，字节/半字选择由 CPU 完成：
    //     load  : 从返回的整字中按 addr_lsb 选字节（见 mycpu_core 中 data_ld_sel_ff）
    //     store : 用 WSTRB 选字节，wdata 保持原始整字
    //   因此这里把地址低 2 位清零、arsize 固定为 3'b010(4B)，
    //   既避免 BMG 不响应窄读，也保证 confreg 的字访问语义不变。
    assign araddr  = { (cur_inst ? i_addr[31:2] : d_addr[31:2]), 2'b00 };
    assign arlen   = 8'd0;
    assign arsize  = 3'b010;                     // 固定 4 字节
    assign arburst = 2'b01;                      // INCR
    assign arlock  = 2'b00;
    assign arcache = 4'b0000;
    assign arprot  = 3'b000;
    assign arvalid = (state == S_AR);
    // 读数据通道
    assign rready  = (state == S_R);
    // 写地址通道（只有 data 通道会写）
    assign awid    = 4'd0;
    assign awaddr  = { d_addr[31:2], 2'b00 };    // NEW(exp15 fix): 同读，4 字节对齐
    assign awlen   = 8'd0;
    assign awsize  = 3'b010;                     // NEW(exp15 fix): 固定 4 字节
    assign awburst = 2'b01;                      // INCR
    assign awlock  = 2'b00;
    assign awcache = 4'b0000;
    assign awprot  = 3'b000;
    // NEW(exp15 fix3): AW 握手后撤销 awvalid，避免向从机重复发起同一笔写地址。
    //   AXI 协议要求 valid 保持到 ready 握手，握手后应撤销；若从机 ready 未立即
    //   回落（例如有寄存输出），保持 awvalid 会导致"重复 AW 握手"，进而把
    //   confreg 的 busy/R_or_W 状态打乱。
    assign awvalid = (state == S_AW) && !aw_done;
    // 写数据通道
    assign wid     = 4'd0;
    assign wdata   = d_wdata;
    assign wstrb   = d_wstrb;
    assign wlast   = 1'b1;                       // 单拍传输，恒为最后一拍
    // NEW(exp15 fix2): W 必须在 AW 握手之后才有效（AW-first）。
    //   confreg 的 wready 由 aw_enter 置位，若 W 先于 AW 握手会：
    //     a) 把写数据写进上一笔的地址（buf_addr 尚未更新）；
    //     b) 使 conf_wready_reg 在 aw_enter 中残留为 1，导致后续写全部错位、
    //        并最终把 confreg 的 busy/R_or_W 状态搞乱、读 AR 卡死。
    //   因此这里让 wvalid 依赖 AW 握手完成（aw_done 或同拍的 awready）。
    assign wvalid  = (state == S_AW) && (aw_done | awready);
    // 写响应通道
    assign bready  = (state == S_B);

    // 说明：rid / bid / rresp / bresp 在单笔、固定 ID 的场景下无需判别，
    //       故不参与控制逻辑（Vivado 会对未使用输入给出 INFO 级提示）。
    wire _unused = &{1'b0, rid, rresp, bid, bresp};



endmodule
