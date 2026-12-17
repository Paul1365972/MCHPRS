set part [lindex $argv 0]
set sources [lrange $argv 1 end]

file delete -force packaging ip kernel.xo
create_project -force -part $part packaging packaging
add_files -norecurse $sources
set_property file_type SystemVerilog [get_files *.sv]
set_property top mchprs_kernel [current_fileset]
set_property verilog_define {SYNTHESIS=1} [current_fileset]
update_compile_order -fileset sources_1

ipx::package_project -root_dir ip -vendor hhu.de -library mchprs -taxonomy /KernelIP -import_files -set_current false
ipx::unload_core ip/component.xml
ipx::edit_ip_in_project -upgrade true -name editing -directory ip ip/component.xml

set core [ipx::current_core]
set_property core_revision 1 $core
foreach parameter [ipx::get_user_parameters] {
    ipx::remove_user_parameter [get_property NAME $parameter] $core
}
set_property sdx_kernel true $core
set_property sdx_kernel_type rtl $core
set_property supported_families { } $core
set_property auto_family_support_level level_2 $core

ipx::associate_bus_interfaces -busif s_axi_control -clock ap_clk $core
ipx::associate_bus_interfaces -clock ap_clk -reset ap_rst_n $core

set registers [ipx::get_address_blocks reg0 -of_objects [ipx::get_memory_maps s_axi_control -of_objects $core]]
set_property range 4096 $registers

set_property xpm_libraries {XPM_CDC XPM_MEMORY XPM_FIFO} $core
set_property supported_families {virtexuplusHBM Production virtexuplus Production} $core

ipx::update_checksums $core
ipx::save_core $core
close_project -delete

package_xo -force -xo_path kernel.xo -kernel_name mchprs_kernel -ip_directory ip -kernel_xml kernel.xml
