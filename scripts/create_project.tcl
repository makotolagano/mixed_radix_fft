# Create a Vivado project for the mr_fft IP (RTL only, no block design).
#
# Usage (Vivado 2022.2):
#   vivado -mode batch -source scripts/create_project.tcl
#
# The project goes to scripts/vivado/. Synthesis top: mr_fft_top_wrap, with the
# 7.6 ns clock constraint of scripts/mr_fft_top.xdc. Simulation top:
# tb_mr_fft_top. Note: xsim 2022.2 cannot simulate the full chain (its debug
# database fails on the large elaboration-time constants); use GHDL
# (scripts/Makefile) for simulation.

# Get the directory where this script is located
set script_dir [file dirname [file normalize [info script]]]

# Change to script directory
cd $script_dir

# Set project name and location
set project_name "mr_fft"
set project_dir "./vivado"
# PYNQ-Z2: Zynq-7000 XC7Z020-1CLG400
set part "xc7z020clg400-1"

# Create project
create_project $project_name $project_dir -part $part -force

# Set project properties
set_property target_language VHDL [current_project]
set_property simulator_language VHDL [current_project]
set_property default_lib work [current_project]

# Parse a filelist (.f): ignore blank lines and comments, resolve relative paths.
proc read_filelist {base_dir filelist_name} {
    set filelist_path [file normalize [file join $base_dir $filelist_name]]
    if {![file exists $filelist_path]} {
        error "Filelist not found: $filelist_path"
    }

    set fp [open $filelist_path r]
    set content [read $fp]
    close $fp

    set files [list]
    foreach line [split $content "\n"] {
        set trimmed [string trim $line]
        if {$trimmed eq ""} {
            continue
        }
        if {[string match "#*" $trimmed] || [string match "//*" $trimmed]} {
            continue
        }

        lappend files [file normalize [file join $base_dir $trimmed]]
    }
    return $files
}

# Read filelists
set vhdl_files     [read_filelist $script_dir "filelist_vhdl.f"]
set tb_vhdl_files  [read_filelist $script_dir "filelist_vhdl_tb.f"]

# Add source files (VHDL-2008)
if {[llength $vhdl_files] > 0} {
    add_files -fileset sources_1 $vhdl_files
    set_property file_type {VHDL 2008} [get_files $vhdl_files]
}

# Add testbench files (VHDL-2008)
if {[llength $tb_vhdl_files] > 0} {
    add_files -fileset sim_1 $tb_vhdl_files
    set_property file_type {VHDL 2008} [get_files $tb_vhdl_files]
}

# Golden vectors of tb_mr_fft_top (generate with model/chain_ref.py). Vivado
# copies data files flat into the xsim working directory, where the TB finds them.
set vec_file [file normalize [file join $script_dir "../rtl/tb/chain_vectors.csv"]]
if {[file exists $vec_file]} {
    add_files -fileset sim_1 $vec_file
}

# Clock constraint for the standalone run
add_files -fileset constrs_1 [file normalize [file join $script_dir "mr_fft_top.xdc"]]

# Set top modules
set_property top mr_fft_top_wrap [get_filesets sources_1]
set_property top tb_mr_fft_top [get_filesets sim_1]

# Update compile order
update_compile_order -fileset sources_1
update_compile_order -fileset sim_1

puts "Project created successfully!"
