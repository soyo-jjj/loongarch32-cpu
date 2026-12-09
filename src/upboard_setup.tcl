# =====================================================================
#   upboard_setup.tcl  (NEW, exp15 远程平台上板配置)
#   ------------------------------------------------------------------
#   用法：Vivado 2019.2 打开
#         soc_verify/soc_axi/run_vivado/project/loongson.xpr 后，在 Tcl Console 执行
#         source E:/cdp_ede_local-master/mycpu_env/myCPU/upboard_setup.tcl
#
#   作用：
#     1) 把远程平台的两个新增 RTL（loongson_remote_top.v / remote2local.v）
#        加入工程（这两个文件已由改造提前复制到 soc_axi/rtl/）
#     2) 综合顶层设为 looongson_remote_top（注意是三个 o）
#     3) Reset + Generate 所有 IP 输出：
#          - clk_pll ：输入频率已由 100MHz 改为远程板的 50MHz
#          - axi_ram ：重新生成才会把 func/obj/inst_ram.coe（exp15 程序）烧入 BRAM
#          - axi_crossbar_1x2 ：一并重新生成，保证一致
# =====================================================================

set proj_dir [get_property DIRECTORY [current_project]]
set soc_dir  [file normalize [file join $proj_dir .. ..]]
puts "====================================================="
puts " soc_dir = $soc_dir"
puts "====================================================="

# 1) 加入远程平台新增 RTL
add_files -quiet [file join $soc_dir rtl loongson_remote_top.v]
add_files -quiet [file join $soc_dir rtl remote2local.v]
update_compile_order -fileset sources_1

# 2) 加入远程板管脚/时序约束（constrs_1 文件集此前为空，必须显式加入）
add_files -fileset constrs_1 -quiet [file join $soc_dir run_vivado constraints soc_lite_top.xdc]
set xdc_files [get_files -quiet *soc_lite_top.xdc]
if {[llength $xdc_files] > 0} {
    set_property IS_ENABLED 1 $xdc_files
    puts "INFO: constraints added: $xdc_files"
} else {
    puts "WARNING: soc_lite_top.xdc 未加入 constrs_1，请检查路径"
}

# 3) 综合顶层切到远程板顶层（三个 o）
set_property top looongson_remote_top [get_filesets sources_1]

# 3) 重新生成 IP 输出产物
foreach ip [get_ips] {
    puts "INFO: reset + generate $ip"
    reset_target all $ip
    generate_target all $ip
}

update_compile_order -fileset sources_1
puts "==== upboard setup done: top = looongson_remote_top ===="
puts "==== 下一步：Run Synthesis -> Run Implementation -> Generate Bitstream ===="
