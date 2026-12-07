# Legacy RTL

These files are not part of the IP or of the regression. They are kept for
reference only.

| File | Description |
|---|---|
| `fifo.vhd` | First synchronous FIFO (with `o_empty` and a run-time depth). The IP uses `rtl/src/fifo_fwft.vhd`. |
| `tb_fifo.vhd` | Testbench of `fifo.vhd`. `rtl/tb/tb_fifo_fwft.vhd` replaces it in the regression. |
| `full_adder.vhd`, `tb_full_adder.vhd` | Tool-flow test design |
| `tb_mr_fft_preadder.vhd` | First directed preadder testbench. `rtl/tb/tb_mr_fft_preadder_gen.vhd` replaces it. |
