# Clock constraint for a standalone (out-of-context) run of mr_fft_top or
# mr_fft_top_wrap. 7.6 ns is the period of the reference timing report
# hw/mr_fft_top_timing_summary_routed.rpt (clock name sys_clk).
# In the PYNQ block design the PS gives the clock (FCLK_CLK0, 100 MHz) and this
# file is not needed.
create_clock -period 7.600 -name sys_clk [get_ports i_clk]
