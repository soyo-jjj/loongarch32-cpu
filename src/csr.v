//==============================================================================
// LoongArch LA32 CSR module - exp13 step 1
//
// This version keeps the existing exp12 CSR interface/behavior and adds the
// CSR/timer infrastructure required by exp13:
//   CRMD   0x000
//   PRMD   0x001
//   ECFG   0x004
//   ESTAT  0x005
//   ERA    0x006
//   BADV   0x007
//   EENTRY 0x00c
//   SAVE0~3 0x030~0x033
//   TID    0x040
//   TCFG   0x041
//   TVAL   0x042
//   TICLR  0x044
//
// New hardware-side signals are intentionally exposed now so that the next
// step can connect interrupt entry and rdcnt instructions without changing
// the CSR interface again:
//   hw_int_in[7:0]      : HWI0~HWI7, active-high level signals
//   int_pending         : CRMD.IE && (ESTAT.IS & ECFG.LIE) != 0
//   int_num[3:0]        : highest-priority pending interrupt number
//   ecfg_vs_out[2:0]    : ECFG.VS
//   stable_counter_out  : 64-bit StableCounter
//   tid_out             : TID
//
// Timer implementation for this LA32 CPU:
//   - StableCounter increments once per clock and wraps naturally.
//   - TCFG[1:0] = {Periodic, En}.
//   - TCFG[31:2] is the 30-bit initial count value; low two bits are forced 0.
//   - Writing TCFG with En=1 loads TVAL from TCFG[31:2] << 2.
//   - Periodic expiration reloads TVAL and raises the timer interrupt flag.
//   - One-shot expiration raises the timer interrupt flag, disables En and
//     leaves TVAL at 0xffffffff, matching the architectural one-shot state.
//   - TICLR[0]=1 clears the timer interrupt flag; TICLR reads as zero.
//==============================================================================

module csr (
    input  wire        clk,
    input  wire        reset,

    //--------------------------------------------------------------------------
    // 1. Software CSR access
    //--------------------------------------------------------------------------
    input  wire [13:0] csr_rnum,
    input  wire [13:0] csr_wnum,
    input  wire        csr_we,
    input  wire [31:0] csr_wmask,
    input  wire [31:0] csr_wdata,
    output wire [31:0] csr_rdata,

    //--------------------------------------------------------------------------
    // 2. Hardware exception / exception return control
    //--------------------------------------------------------------------------
    input  wire        wb_ex,
    input  wire [31:0] wb_pc,
    input  wire [5:0]  wb_ecode,
    input  wire [8:0]  wb_esubcode,
    input  wire        ertn_flush,
    // NEW: 硬件异常(ADEF/ALE)的 BADV 写通路
    input  wire        badv_we,
    input  wire [31:0] badv_wdata,

    //--------------------------------------------------------------------------
    // 3. External interrupt input
    //--------------------------------------------------------------------------
    input  wire [7:0]  hw_int_in,

    //--------------------------------------------------------------------------
    // 4. Outputs for CPU PC redirection / interrupt handling
    //--------------------------------------------------------------------------
    output wire [31:0] eentry_out,
    output wire [31:0] era_out,
    output wire        int_pending,
    output wire [3:0]  int_num,
    output wire [2:0]  ecfg_vs_out,
    output wire [63:0] stable_counter_out,
    output wire [31:0] tid_out,

    //--------------------------------------------------------------------------
    // 5. TLB CSRs (exp18)
    //--------------------------------------------------------------------------
    output wire [31:0] tlb_idx_out,
    output wire [31:0] tlbehi_out,
    output wire [31:0] tlbelo0_out,
    output wire [31:0] tlbelo1_out,
    output wire [31:0] asid_out,
    output wire [31:0] tlbrentry_out,

    // TLB instruction hardware updates (priority over software CSR writes)
    input  wire        tlb_srch_we,
    input  wire [3:0]  tlb_srch_index,
    input  wire        tlb_srch_ne,
    input  wire        tlb_rd_we,
    input  wire        tlb_rd_e,
    input  wire [18:0] tlb_rd_vppn,
    input  wire [5:0]  tlb_rd_ps,
    input  wire [9:0]  tlb_rd_asid,
    input  wire [31:0] tlb_rd_lo0,
    input  wire [31:0] tlb_rd_lo1
);

    //==========================================================================
    // CSR numbers
    //==========================================================================

    localparam [13:0] CSR_CRMD   = 14'h0000;
    localparam [13:0] CSR_PRMD   = 14'h0001;
    localparam [13:0] CSR_ECFG   = 14'h0004;
    localparam [13:0] CSR_ESTAT  = 14'h0005;
    localparam [13:0] CSR_ERA    = 14'h0006;
    localparam [13:0] CSR_BADV   = 14'h0007;
    localparam [13:0] CSR_EENTRY = 14'h000c;

    localparam [13:0] CSR_SAVE0  = 14'h0030;
    localparam [13:0] CSR_SAVE1  = 14'h0031;
    localparam [13:0] CSR_SAVE2  = 14'h0032;
    localparam [13:0] CSR_SAVE3  = 14'h0033;

    localparam [13:0] CSR_TID    = 14'h0040;
    localparam [13:0] CSR_TCFG   = 14'h0041;
    localparam [13:0] CSR_TVAL   = 14'h0042;
    localparam [13:0] CSR_TICLR  = 14'h0044;

    localparam [13:0] CSR_TLBIDX    = 14'h0010;
    localparam [13:0] CSR_TLBEHI    = 14'h0011;
    localparam [13:0] CSR_TLBELO0   = 14'h0012;
    localparam [13:0] CSR_TLBELO1   = 14'h0013;
    localparam [13:0] CSR_ASID      = 14'h0018;
    localparam [13:0] CSR_TLBRENTRY = 14'h0088;

    //==========================================================================
    // CRMD
    //==========================================================================

    reg [1:0] crmd_plv;
    reg       crmd_ie;
    reg       crmd_da;
    reg       crmd_pg;
    reg [1:0] crmd_datf;
    reg [1:0] crmd_datm;
    reg       crmd_we;

    //==========================================================================
    // PRMD
    //==========================================================================

    reg [1:0] prmd_pplv;
    reg       prmd_pie;
    reg       prmd_pwe;

    //==========================================================================
    // ECFG
    //
    // [12:0] LIE : local interrupt enable
    // [18:16] VS : exception/interrupt vector spacing mode
    //==========================================================================

    reg [12:0] ecfg_lie;
    reg [2:0]  ecfg_vs;

    //==========================================================================
    // ESTAT
    //
    // Software-visible interrupt status is assembled from three sources:
    //   [1:0]   software interrupt bits, software RW
    //   [9:2]   HWI0~HWI7, direct level input from hw_int_in
    //   [11]     timer interrupt latch
    //   [12]     IPI, not implemented here, reads 0
    //   [10]     performance counter overflow, not implemented here, reads 0
    //
    // ECODE / ESUBCODE are still updated by the existing wb_ex interface. The
    // next step will generalize wb_ex into the full trap interface.
    //==========================================================================

    reg [1:0] estat_swi;
    reg [5:0] estat_ecode;
    reg [8:0] estat_esubcode;

    reg       timer_irq;

    wire [12:0] estat_is;
    assign estat_is = {1'b0,      // IS[12] IPI - not implemented
                       timer_irq, // IS[11] Timer
                       1'b0,      // IS[10] PMCOV - not implemented
                       hw_int_in, // IS[9:2] HWI7~HWI0
                       estat_swi  // IS[1:0] SWI1~SWI0
                      };

    wire [12:0] int_vec;
    assign int_vec = estat_is & ecfg_lie;
    assign int_pending = crmd_ie && (|int_vec);

    // Higher interrupt number has higher priority.
    assign int_num = int_vec[12] ? 4'd12 :
                     int_vec[11] ? 4'd11 :
                     int_vec[10] ? 4'd10 :
                     int_vec[9]  ? 4'd9  :
                     int_vec[8]  ? 4'd8  :
                     int_vec[7]  ? 4'd7  :
                     int_vec[6]  ? 4'd6  :
                     int_vec[5]  ? 4'd5  :
                     int_vec[4]  ? 4'd4  :
                     int_vec[3]  ? 4'd3  :
                     int_vec[2]  ? 4'd2  :
                     int_vec[1]  ? 4'd1  :
                                  4'd0;

    //==========================================================================
    // ERA / BADV
    //==========================================================================

    reg [31:0] era_pc;
    reg [31:0] badv;

    //==========================================================================
    // EENTRY
    //
    // Keep the existing exp12 representation unchanged: [31:12] is stored.
    //==========================================================================

    reg [19:0] eentry_vpn;

    //==========================================================================
    // SAVE0 ~ SAVE3
    //==========================================================================

    reg [31:0] save0;
    reg [31:0] save1;
    reg [31:0] save2;
    reg [31:0] save3;

    //==========================================================================
    // StableCounter / TID / Timer
    //==========================================================================

    reg [63:0] stable_counter;
    reg [31:0] tid;
    reg [31:0] tcfg;
    reg [31:0] tval;

    //==========================================================================
    // TLB CSRs (exp18)
    //==========================================================================
    reg [3:0]  tlb_idx_index;
    reg [5:0]  tlb_idx_ps;
    reg        tlb_idx_ne;     // NE = ~E of the selected TLB entry
    reg [18:0] tlbehi_vppn;
    reg [19:0] tlbelo0_ppn;
    reg [1:0]  tlbelo0_plv;
    reg [1:0]  tlbelo0_mat;
    reg        tlbelo0_d;
    reg        tlbelo0_v;
    reg        tlbelo0_g;
    reg [19:0] tlbelo1_ppn;
    reg [1:0]  tlbelo1_plv;
    reg [1:0]  tlbelo1_mat;
    reg        tlbelo1_d;
    reg        tlbelo1_v;
    reg        tlbelo1_g;
    reg [9:0]  asid;
    reg [25:0] tlbrentry_pa;   // PA[31:6], physical entry address

    wire timer_tcfg_we;
    wire timer_ticlr_we;
    wire [31:0] tcfg_merged;

    assign timer_tcfg_we  = csr_we && (csr_wnum == CSR_TCFG);
    assign timer_ticlr_we = csr_we && (csr_wnum == CSR_TICLR) &&
                            csr_wmask[0] && csr_wdata[0];

    assign tcfg_merged = (tcfg & ~csr_wmask) | (csr_wdata & csr_wmask);

    //==========================================================================
    // CRMD sequential logic
    //
    // Priority: reset > exception > ERTN > software CSR write
    //==========================================================================

    always @(posedge clk) begin
        if (reset) begin
            crmd_plv  <= 2'b00;
            crmd_ie   <= 1'b0;
            crmd_da   <= 1'b1;
            crmd_pg   <= 1'b0;
            crmd_datf <= 2'b00;
            crmd_datm <= 2'b00;
            crmd_we   <= 1'b0;
        end
        else if (wb_ex) begin
            crmd_plv <= 2'b00;
            crmd_ie  <= 1'b0;
            crmd_we  <= 1'b0;
        end
        else if (ertn_flush) begin
            crmd_plv <= prmd_pplv;
            crmd_ie  <= prmd_pie;
            crmd_we  <= prmd_pwe;
        end
        else if (csr_we && (csr_wnum == CSR_CRMD)) begin
            crmd_plv <= (csr_wdata[1:0] & csr_wmask[1:0]) |
                        (crmd_plv        & ~csr_wmask[1:0]);

            crmd_ie  <= (csr_wdata[2] & csr_wmask[2]) |
                        (crmd_ie       & ~csr_wmask[2]);

            crmd_da  <= (csr_wdata[3] & csr_wmask[3]) |
                        (crmd_da       & ~csr_wmask[3]);

            crmd_pg  <= (csr_wdata[4] & csr_wmask[4]) |
                        (crmd_pg       & ~csr_wmask[4]);

            crmd_datf <= (csr_wdata[6:5] & csr_wmask[6:5]) |
                         (crmd_datf       & ~csr_wmask[6:5]);

            crmd_datm <= (csr_wdata[8:7] & csr_wmask[8:7]) |
                         (crmd_datm       & ~csr_wmask[8:7]);

            crmd_we <= (csr_wdata[9] & csr_wmask[9]) |
                       (crmd_we       & ~csr_wmask[9]);
        end
    end

    //==========================================================================
    // PRMD sequential logic
    //==========================================================================

    always @(posedge clk) begin
        if (reset) begin
            prmd_pplv <= 2'b00;
            prmd_pie  <= 1'b0;
            prmd_pwe  <= 1'b0;
        end
        else if (wb_ex) begin
            prmd_pplv <= crmd_plv;
            prmd_pie  <= crmd_ie;
            prmd_pwe  <= crmd_we;
        end
        else if (csr_we && (csr_wnum == CSR_PRMD)) begin
            prmd_pplv <= (csr_wdata[1:0] & csr_wmask[1:0]) |
                         (prmd_pplv       & ~csr_wmask[1:0]);

            prmd_pie <= (csr_wdata[2] & csr_wmask[2]) |
                        (prmd_pie      & ~csr_wmask[2]);

            prmd_pwe <= (csr_wdata[3] & csr_wmask[3]) |
                        (prmd_pwe      & ~csr_wmask[3]);
        end
    end

    //==========================================================================
    // ECFG sequential logic
    //==========================================================================

    always @(posedge clk) begin
        if (reset) begin
            ecfg_lie <= 13'b0;
            ecfg_vs  <= 3'b0;
        end
        else if (csr_we && (csr_wnum == CSR_ECFG)) begin
            // OLD: ecfg_lie <= (csr_wdata[12:0] & csr_wmask[12:0]) |
            // OLD:             (ecfg_lie        & ~csr_wmask[12:0]);
            // NEW: LIE[10] 对应 PMCOV 中断，本实现未做该中断源（ESTAT.IS[10] 恒 0），
            //      故按保留位处理、恒读 0。依据：golden_trace 中 "csrwr t0, csr_ectl"
            //      读回旧值为 0x1bff，而写入值是 0x1fff，差异恰为 bit10。
            ecfg_lie <= ((csr_wdata[12:0] & csr_wmask[12:0]) |
                         (ecfg_lie        & ~csr_wmask[12:0])) & 13'h1bff;

            ecfg_vs  <= (csr_wdata[18:16] & csr_wmask[18:16]) |
                        (ecfg_vs          & ~csr_wmask[18:16]);
        end
    end

    //==========================================================================
    // ESTAT software interrupt bits / exception code
    //==========================================================================

    always @(posedge clk) begin
        if (reset) begin
            estat_swi       <= 2'b0;
            estat_ecode    <= 6'b0;
            estat_esubcode <= 9'b0;
        end
        else begin
            if (wb_ex) begin
                estat_ecode    <= wb_ecode;
                estat_esubcode <= wb_esubcode;
            end

            if (csr_we && (csr_wnum == CSR_ESTAT)) begin
                // Only software interrupt bits are software writable.
                estat_swi <= (csr_wdata[1:0] & csr_wmask[1:0]) |
                             (estat_swi        & ~csr_wmask[1:0]);
            end
        end
    end

    //==========================================================================
    // ERA sequential logic
    //==========================================================================

    always @(posedge clk) begin
        if (reset) begin
            era_pc <= 32'b0;
        end
        else if (wb_ex) begin
            era_pc <= wb_pc;
        end
        else if (csr_we && (csr_wnum == CSR_ERA)) begin
            era_pc <= (csr_wdata & csr_wmask) |
                      (era_pc    & ~csr_wmask);
        end
    end

    //==========================================================================
    // BADV sequential logic
    //
    // OLD: No synchronous bad-address source is connected yet. The next trap
    // OLD: pipeline step will add the hardware bad-address write path.
    // NEW: 硬件写通路已接入 —— ADEF 写取指非对齐地址，ALE 写访存非对齐地址。
    // NEW: 优先级：reset > badv_we(硬件异常) > csr_we(软件写)
    //==========================================================================

    always @(posedge clk) begin
        if (reset) begin
            badv <= 32'b0;
        end
        // OLD: else if (csr_we && (csr_wnum == CSR_BADV)) begin
        // OLD:     badv <= (csr_wdata & csr_wmask) |
        // OLD:             (badv      & ~csr_wmask);
        // OLD: end
        // NEW: 硬件异常优先写入 BADV
        else if (badv_we) begin
            badv <= badv_wdata;
        end
        // NEW: 软件写（csrwr / csrxchg）
        else if (csr_we && (csr_wnum == CSR_BADV)) begin
            badv <= (csr_wdata & csr_wmask) |
                    (badv      & ~csr_wmask);
        end
    end

    //==========================================================================
    // EENTRY sequential logic
    //==========================================================================

    always @(posedge clk) begin
        if (reset) begin
            eentry_vpn <= 20'b0;
        end
        else if (csr_we && (csr_wnum == CSR_EENTRY)) begin
            eentry_vpn <= (csr_wdata[31:12] & csr_wmask[31:12]) |
                          (eentry_vpn       & ~csr_wmask[31:12]);
        end
    end

    //==========================================================================
    // SAVE0 ~ SAVE3 sequential logic
    //==========================================================================

    always @(posedge clk) begin
        if (reset) begin
            save0 <= 32'b0;
            save1 <= 32'b0;
            save2 <= 32'b0;
            save3 <= 32'b0;
        end
        else if (csr_we) begin
            case (csr_wnum)
                CSR_SAVE0: save0 <= (csr_wdata & csr_wmask) |
                                    (save0     & ~csr_wmask);
                CSR_SAVE1: save1 <= (csr_wdata & csr_wmask) |
                                    (save1     & ~csr_wmask);
                CSR_SAVE2: save2 <= (csr_wdata & csr_wmask) |
                                    (save2     & ~csr_wmask);
                CSR_SAVE3: save3 <= (csr_wdata & csr_wmask) |
                                    (save3     & ~csr_wmask);
                default: begin end
            endcase
        end
    end

    //==========================================================================
    // TLB CSR sequential logic
    // Priority: reset > TLBSRCH > TLBRD > software CSR write
    //==========================================================================

    always @(posedge clk) begin
        if (reset) begin
            tlb_idx_index <= 4'b0;
            tlb_idx_ps    <= 6'b0;
            tlb_idx_ne    <= 1'b1;
            tlbehi_vppn   <= 19'b0;
            tlbelo0_ppn   <= 20'b0;
            tlbelo0_plv   <= 2'b0;
            tlbelo0_mat   <= 2'b0;
            tlbelo0_d     <= 1'b0;
            tlbelo0_v     <= 1'b0;
            tlbelo0_g     <= 1'b0;
            tlbelo1_ppn   <= 20'b0;
            tlbelo1_plv   <= 2'b0;
            tlbelo1_mat   <= 2'b0;
            tlbelo1_d     <= 1'b0;
            tlbelo1_v     <= 1'b0;
            tlbelo1_g     <= 1'b0;
            asid          <= 10'b0;
            tlbrentry_pa  <= 26'b0;
        end
        else if (tlb_srch_we) begin
            // TLBSRCH: only Index and NE are updated
            tlb_idx_index <= tlb_srch_index;
            tlb_idx_ne    <= tlb_srch_ne;
        end
        else if (tlb_rd_we) begin
            // TLBRD: valid entry loads all fields, invalid entry clears them
            if (tlb_rd_e) begin
                tlb_idx_ps  <= tlb_rd_ps;
                tlb_idx_ne  <= 1'b0;
                tlbehi_vppn <= tlb_rd_vppn;
                asid        <= tlb_rd_asid;
                tlbelo0_ppn <= tlb_rd_lo0[27:8];
                tlbelo0_g   <= tlb_rd_lo0[6];
                tlbelo0_mat <= tlb_rd_lo0[5:4];
                tlbelo0_plv <= tlb_rd_lo0[3:2];
                tlbelo0_d   <= tlb_rd_lo0[1];
                tlbelo0_v   <= tlb_rd_lo0[0];
                tlbelo1_ppn <= tlb_rd_lo1[27:8];
                tlbelo1_g   <= tlb_rd_lo1[6];
                tlbelo1_mat <= tlb_rd_lo1[5:4];
                tlbelo1_plv <= tlb_rd_lo1[3:2];
                tlbelo1_d   <= tlb_rd_lo1[1];
                tlbelo1_v   <= tlb_rd_lo1[0];
            end
            else begin
                tlb_idx_ps    <= 6'b0;
                tlb_idx_ne    <= 1'b1;
                tlbehi_vppn   <= 19'b0;
                tlbelo0_ppn   <= 20'b0;
                tlbelo0_plv   <= 2'b0;
                tlbelo0_mat   <= 2'b0;
                tlbelo0_d     <= 1'b0;
                tlbelo0_v     <= 1'b0;
                tlbelo0_g     <= 1'b0;
                tlbelo1_ppn   <= 20'b0;
                tlbelo1_plv   <= 2'b0;
                tlbelo1_mat   <= 2'b0;
                tlbelo1_d     <= 1'b0;
                tlbelo1_v     <= 1'b0;
                tlbelo1_g     <= 1'b0;
                asid          <= 10'b0;
            end
        end
        else if (csr_we) begin
            case (csr_wnum)
                CSR_TLBIDX: begin
                    tlb_idx_index <= (csr_wdata[3:0]   & csr_wmask[3:0])   |
                                     (tlb_idx_index    & ~csr_wmask[3:0]);
                    tlb_idx_ps    <= (csr_wdata[29:24] & csr_wmask[29:24]) |
                                     (tlb_idx_ps       & ~csr_wmask[29:24]);
                    tlb_idx_ne    <= (csr_wdata[31]    & csr_wmask[31])    |
                                     (tlb_idx_ne       & ~csr_wmask[31]);
                end
                CSR_TLBEHI: begin
                    tlbehi_vppn <= (csr_wdata[31:13] & csr_wmask[31:13]) |
                                   (tlbehi_vppn      & ~csr_wmask[31:13]);
                end
                CSR_TLBELO0: begin
                    tlbelo0_ppn <= (csr_wdata[27:8] & csr_wmask[27:8]) |
                                   (tlbelo0_ppn     & ~csr_wmask[27:8]);
                    tlbelo0_g   <= (csr_wdata[6]    & csr_wmask[6])    |
                                   (tlbelo0_g       & ~csr_wmask[6]);
                    tlbelo0_mat <= (csr_wdata[5:4]  & csr_wmask[5:4])  |
                                   (tlbelo0_mat     & ~csr_wmask[5:4]);
                    tlbelo0_plv <= (csr_wdata[3:2]  & csr_wmask[3:2])  |
                                   (tlbelo0_plv     & ~csr_wmask[3:2]);
                    tlbelo0_d   <= (csr_wdata[1]    & csr_wmask[1])    |
                                   (tlbelo0_d       & ~csr_wmask[1]);
                    tlbelo0_v   <= (csr_wdata[0]    & csr_wmask[0])    |
                                   (tlbelo0_v       & ~csr_wmask[0]);
                end
                CSR_TLBELO1: begin
                    tlbelo1_ppn <= (csr_wdata[27:8] & csr_wmask[27:8]) |
                                   (tlbelo1_ppn     & ~csr_wmask[27:8]);
                    tlbelo1_g   <= (csr_wdata[6]    & csr_wmask[6])    |
                                   (tlbelo1_g       & ~csr_wmask[6]);
                    tlbelo1_mat <= (csr_wdata[5:4]  & csr_wmask[5:4])  |
                                   (tlbelo1_mat     & ~csr_wmask[5:4]);
                    tlbelo1_plv <= (csr_wdata[3:2]  & csr_wmask[3:2])  |
                                   (tlbelo1_plv     & ~csr_wmask[3:2]);
                    tlbelo1_d   <= (csr_wdata[1]    & csr_wmask[1])    |
                                   (tlbelo1_d       & ~csr_wmask[1]);
                    tlbelo1_v   <= (csr_wdata[0]    & csr_wmask[0])    |
                                   (tlbelo1_v       & ~csr_wmask[0]);
                end
                CSR_ASID: begin
                    asid <= (csr_wdata[9:0] & csr_wmask[9:0]) |
                            (asid           & ~csr_wmask[9:0]);
                end
                CSR_TLBRENTRY: begin
                    tlbrentry_pa <= (csr_wdata[31:6] & csr_wmask[31:6]) |
                                    (tlbrentry_pa    & ~csr_wmask[31:6]);
                end
                default: begin end
            endcase
        end
    end

    //==========================================================================
    // StableCounter
    //==========================================================================

    always @(posedge clk) begin
        if (reset)
            stable_counter <= 64'b0;
        else
            stable_counter <= stable_counter + 64'd1;
    end

    //==========================================================================
    // TID sequential logic
    //==========================================================================

    always @(posedge clk) begin
        if (reset) begin
            tid <= 32'b0;
        end
        else if (csr_we && (csr_wnum == CSR_TID)) begin
            tid <= (csr_wdata & csr_wmask) |
                   (tid       & ~csr_wmask);
        end
    end

    //==========================================================================
    // TCFG / TVAL / timer IRQ
    //==========================================================================

    always @(posedge clk) begin
        if (reset) begin
            tcfg     <= 32'b0;
            tval     <= 32'b0;
            timer_irq <= 1'b0;
        end
        else begin
            // Reprogramming TCFG is treated as loading a new timer period when
            // En=1. Only bits [31:2] participate in the initial count value.
            if (timer_tcfg_we) begin
                tcfg <= tcfg_merged;

                if (tcfg_merged[0])
                    tval <= {tcfg_merged[31:2], 2'b00};

                // Disabling the timer stops further countdown. Do not clear
                // the pending timer interrupt here; TICLR owns that flag.
            end
            else if (tcfg[0]) begin
                if (tval > 32'd1) begin
                    tval <= tval - 32'd1;
                end
                else begin
                    // tval==1 reaches zero on this clock and fires the timer.
                    timer_irq <= 1'b1;

                    if (tcfg[1]) begin
                        // Periodic timer: reload initial value.
                        tval <= {tcfg[31:2], 2'b00};
                    end
                    else begin
                        // One-shot timer: stop and expose architectural -1.
                        tval  <= 32'b0;
                        tcfg[0] <= 1'b0;
                    end
                end
            end

            // TICLR has the final say if it is written in the same cycle.
            if (timer_ticlr_we)
                timer_irq <= 1'b0;
        end
    end

    //==========================================================================
    // CSR read values
    //==========================================================================

    wire [31:0] crmd_rdata;
    wire [31:0] prmd_rdata;
    wire [31:0] ecfg_rdata;
    wire [31:0] estat_rdata;
    wire [31:0] era_rdata;
    wire [31:0] badv_rdata;
    wire [31:0] eentry_rdata;
    wire [31:0] tcfg_rdata;
    wire [31:0] tval_rdata;

    assign crmd_rdata = {
        22'b0,
        crmd_we,
        crmd_datm,
        crmd_datf,
        crmd_pg,
        crmd_da,
        crmd_ie,
        crmd_plv
    };

    assign prmd_rdata = {
        28'b0,
        prmd_pwe,
        prmd_pie,
        prmd_pplv
    };

    assign ecfg_rdata = {
        13'b0,          // [31:19]
        ecfg_vs,        // [18:16]
        3'b0,           // [15:13]
        ecfg_lie        // [12:0]
    };

    assign estat_rdata = {
        1'b0,
        estat_esubcode,
        estat_ecode,
        3'b0,
        estat_is
    };

    assign era_rdata    = era_pc;
    assign badv_rdata   = badv;
    assign eentry_rdata = {eentry_vpn, 12'b0};
    assign tcfg_rdata   = tcfg;
    assign tval_rdata   = tval;

    wire [31:0] csr_reg_rdata;

    wire [31:0] tlb_idx_rdata;
    wire [31:0] tlbehi_rdata;
    wire [31:0] tlbelo0_rdata;
    wire [31:0] tlbelo1_rdata;
    wire [31:0] asid_rdata;
    wire [31:0] tlbrentry_rdata;

    assign tlb_idx_rdata    = {tlb_idx_ne, 1'b0, tlb_idx_ps, 8'b0, 12'b0, tlb_idx_index};
    assign tlbehi_rdata     = {tlbehi_vppn, 13'b0};
    assign tlbelo0_rdata    = {4'b0, tlbelo0_ppn, 1'b0, tlbelo0_g,
                               tlbelo0_mat, tlbelo0_plv, tlbelo0_d, tlbelo0_v};
    assign tlbelo1_rdata    = {4'b0, tlbelo1_ppn, 1'b0, tlbelo1_g,
                               tlbelo1_mat, tlbelo1_plv, tlbelo1_d, tlbelo1_v};
    assign asid_rdata       = {8'b0, 8'd10, 6'b0, asid};
    assign tlbrentry_rdata  = {tlbrentry_pa, 6'b0};

    assign csr_reg_rdata =
       (csr_rnum == CSR_CRMD)   ? crmd_rdata  :
       (csr_rnum == CSR_PRMD)   ? prmd_rdata  :
       (csr_rnum == CSR_ECFG)   ? ecfg_rdata  :
       (csr_rnum == CSR_ESTAT)  ? estat_rdata :
       (csr_rnum == CSR_ERA)    ? era_rdata   :
       (csr_rnum == CSR_BADV)   ? badv_rdata  :
       (csr_rnum == CSR_EENTRY) ? eentry_rdata:
       (csr_rnum == CSR_SAVE0)  ? save0       :
       (csr_rnum == CSR_SAVE1)  ? save1       :
       (csr_rnum == CSR_SAVE2)  ? save2       :
       (csr_rnum == CSR_SAVE3)  ? save3       :
       (csr_rnum == CSR_TID)    ? tid         :
       (csr_rnum == CSR_TCFG)   ? tcfg_rdata  :
       (csr_rnum == CSR_TVAL)   ? tval_rdata  :
       (csr_rnum == CSR_TICLR)  ? 32'b0       :
       (csr_rnum == CSR_TLBIDX)    ? tlb_idx_rdata    :
       (csr_rnum == CSR_TLBEHI)    ? tlbehi_rdata     :
       (csr_rnum == CSR_TLBELO0)   ? tlbelo0_rdata    :
       (csr_rnum == CSR_TLBELO1)   ? tlbelo1_rdata    :
       (csr_rnum == CSR_ASID)      ? asid_rdata       :
       (csr_rnum == CSR_TLBRENTRY) ? tlbrentry_rdata  :
                                  32'b0;

    // Internal WB-stage read-after-write forwarding. TICLR remains read-zero
    // even when a same-number WB write is in flight.
    wire csr_forward = csr_we && (csr_wnum == csr_rnum) &&
                       (csr_rnum != CSR_TICLR);

    assign csr_rdata =
        csr_forward ? ((csr_reg_rdata & ~csr_wmask) |
                       (csr_wdata     & csr_wmask)) :
                       csr_reg_rdata;

    //==========================================================================
    // CPU-facing outputs
    //==========================================================================

    assign eentry_out         = {eentry_vpn, 12'b0};
    assign era_out            = era_pc;
    assign ecfg_vs_out        = ecfg_vs;
    assign stable_counter_out = stable_counter;
    assign tid_out            = tid;

    assign tlb_idx_out        = tlb_idx_rdata;
    assign tlbehi_out         = tlbehi_rdata;
    assign tlbelo0_out        = tlbelo0_rdata;
    assign tlbelo1_out        = tlbelo1_rdata;
    assign asid_out           = asid_rdata;
    assign tlbrentry_out      = tlbrentry_rdata;

endmodule
