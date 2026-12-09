# =====================================================================
#   setup_soc_axi.tcl  (NEW, exp15)
#   ------------------------------------------------------------------
#   用途：在 soc_axi/run_vivado/project/loongson.xpr 工程中补齐 exp15
#         功能验证所需的全部文件（不改 soc_verify/ 下任何源文件）：
#           - RTL   : soc_lite_top.v / axi_wrap / CONFREG / ram_wrap / IP
#           - myCPU : mycpu_top.v（AXI 顶层）+ 其它 .v（含 axi_bridge_2x1.v）
#           - TB    : testbench/mycpu_tb.v   (top = tb_top)
#           - 约束  : run_vivado/constraints
#   用法：Vivado 2019.2 打开 loongson.xpr 后，在 Tcl Console 中执行
#         source E:/cdp_ede_local-master/mycpu_env/myCPU/setup_soc_axi.tcl
# =====================================================================

set proj_dir [get_property DIRECTORY [current_project]]
set soc_dir  [file normalize [file join $proj_dir .. ..]]
set rtl_dir  [file join $soc_dir rtl]
set tb_dir   [file join $soc_dir testbench]
set xdc_dir  [file join $soc_dir run_vivado constraints]
set cpu_dir  [file normalize [file join $proj_dir .. .. .. .. myCPU]]   ;# project->run_vivado->soc_axi->soc_verify->mycpu_env

puts "====================================================="
puts " proj_dir = $proj_dir"
puts " soc_dir  = $soc_dir"
puts " cpu_dir  = $cpu_dir"
puts "====================================================="

# 1) SoC RTL -----------------------------------------------------------
add_files -scan_for_includes -quiet [glob -nocomplain [file join $rtl_dir *.v]]
add_files -scan_for_includes -quiet [file join $rtl_dir axi_wrap]
add_files -scan_for_includes -quiet [file join $rtl_dir CONFREG]
add_files -scan_for_includes -quiet [file join $rtl_dir ram_wrap]

# 2) Xilinx IP（clk_pll / axi_ram / axi_crossbar_1x2）-------------------
add_files -quiet [glob -nocomplain [file join $rtl_dir xilinx_ip * *.xci]]

# 3) myCPU（新增的 axi_bridge_2x1.v 也会被目录扫描自动加入）-------------
add_files -scan_for_includes -quiet $cpu_dir

# 4) testbench 与约束 ---------------------------------------------------
add_files -fileset sim_1 -quiet $tb_dir
add_files -fileset constrs_1 -quiet $xdc_dir

# 5) top 设置（sources = soc_lite_top，sim_1 = tb_top）------------------
set_property top soc_lite_top [get_filesets sources_1]
set_property top tb_top       [get_filesets sim_1]
set_property xsim.simulate.log_all_signals 1 [get_filesets sim_1]

# 6) 生成 IP 输出产物（首次较慢，只需一次）-----------------------------
foreach ip [get_ips] {
    if {[catch {upgrade_ip $ip} err]} {
        puts "INFO: upgrade_ip skipped for $ip"
    }
    if {[get_property IS_GENERATED $ip] != 1} {
        puts "INFO: generating target for $ip"
        generate_target all $ip
    }
}

# 7) 刷新编译顺序 ------------------------------------------------------
update_compile_order -fileset sources_1
update_compile_order -fileset sim_1

puts "==== setup_soc_axi.tcl done: sources=soc_lite_top, sim=tb_top ===="
