# ---------------------------------------------------------------------------
# GHDL simulation / synthesis flow
#
# Usage (from the repo root):
#   make -C scripts sim                       run TB (default tb_mr_fft_stage)
#   make -C scripts sim TB=tb_fifo_fwft
#   make -C scripts vectors                   regenerate all golden vectors
#   make -C scripts sim-all                   all self-checking TBs
#   make -C scripts wave TB=tb_mr_fft_stage_cap1
#       -> writes outputs/ghdl/tb_mr_fft_stage_cap1.ghw; copy it to your
#          machine and open with:  gtkwave tb_mr_fft_stage_cap1.ghw
#   make -C scripts synth                     synthesizability check
#   make -C scripts clean
#
# Golden vectors are generated files; regenerate after model changes with
# `make vectors` (stage, preadder and twiddle packages, chain_vectors.csv).
# rtl/tb/chain_vectors.csv is read by tb_mr_fft_top at RUNTIME; sim-all makes
# it when it is missing.
# ---------------------------------------------------------------------------
SCRIPT_DIR := $(dir $(abspath $(lastword $(MAKEFILE_LIST))))
ROOT       := $(abspath $(SCRIPT_DIR)..)

GHDL      ?= ghdl
WORKDIR   := $(ROOT)/outputs/ghdl
GHDL_FLAGS := --std=08 --workdir=$(WORKDIR)
# --max-stack-alloc=0: tb_mr_fft_top has a 252 kB local array (GHDL 6 default limit 128 kB)
RUN_FLAGS ?= --ieee-asserts=disable --max-stack-alloc=0
PYTHON    ?= $(ROOT)/.venv/bin/python
VEC_CSV   := $(ROOT)/rtl/tb/chain_vectors.csv
TB        ?= tb_mr_fft_stage

SRC := $(ROOT)/rtl/src
TBD := $(ROOT)/rtl/tb

# analysis order matters (packages first, leaf entities before their users)
DESIGN_SRCS := \
	$(SRC)/mr_fft_pkg.vhd \
	$(SRC)/mr_fft_cfg_pkg.vhd \
	$(SRC)/twiddle_pkg.vhd \
	$(SRC)/twiddle_rom.vhd \
	$(SRC)/fifo_fwft.vhd \
	$(SRC)/fifo_lut.vhd \
	$(SRC)/mr_fft_fifo.vhd \
	$(SRC)/mr_fft_preadder.vhd \
	$(SRC)/mr_fft_rotator.vhd \
	$(SRC)/mr_fft_phase_delay_gen.vhd \
	$(SRC)/mr_fft_control.vhd \
	$(SRC)/mr_fft_stage.vhd \
	$(SRC)/mr_fft_scaler.vhd \
	$(SRC)/mr_fft_chain.vhd \
	$(SRC)/mr_fft_top.vhd \
	$(SRC)/mr_fft_top_wrap.vhd \
	$(SRC)/mr_fft_stage_synth.vhd

# generated golden-vector packages must be analyzed before the TBs using them
TB_SRCS := \
	$(TBD)/preadder_vectors_pkg.vhd \
	$(TBD)/tb_mr_fft_preadder_gen.vhd \
	$(TBD)/twiddle_vectors_pkg.vhd \
	$(TBD)/tb_twiddle_rom_gen.vhd \
	$(TBD)/stage_vectors_pkg.vhd \
	$(TBD)/stage_vectors_cap1_pkg.vhd \
	$(TBD)/stage_vectors_cap0_pkg.vhd \
	$(TBD)/tb_mr_fft_stage.vhd \
	$(TBD)/tb_mr_fft_stage_cap1.vhd \
	$(TBD)/tb_mr_fft_stage_cap0.vhd \
	$(TBD)/tb_mr_fft_top.vhd \
	$(TBD)/tb_fifo_fwft.vhd

ALL_TBS := tb_fifo_fwft tb_twiddle_rom_gen tb_mr_fft_preadder_gen \
	tb_mr_fft_stage tb_mr_fft_stage_cap1 tb_mr_fft_stage_cap0 tb_mr_fft_top

.PHONY: all analyze sim sim-all wave synth synth-chain vectors clean

all: sim-all

$(WORKDIR):
	mkdir -p $(WORKDIR)

analyze: | $(WORKDIR)
	$(GHDL) -a $(GHDL_FLAGS) $(DESIGN_SRCS) $(TB_SRCS)

sim: analyze
	$(GHDL) --elab-run $(GHDL_FLAGS) $(TB) $(RUN_FLAGS)

$(VEC_CSV):
	cd $(ROOT) && $(PYTHON) model/chain_ref.py --csv $(VEC_CSV)

vectors:
	cd $(ROOT) && $(PYTHON) model/stage_ref.py --cap 2
	cd $(ROOT) && $(PYTHON) model/stage_ref.py --cap 1
	cd $(ROOT) && $(PYTHON) model/stage_ref.py --cap 0
	cd $(ROOT) && $(PYTHON) model/preadder_ref.py
	cd $(ROOT) && $(PYTHON) model/twiddle_rom_ref.py
	cd $(ROOT) && $(PYTHON) model/chain_ref.py --csv $(VEC_CSV)

sim-all: analyze $(VEC_CSV)
	@for tb in $(ALL_TBS); do \
		echo "=== $$tb ==="; \
		$(GHDL) --elab-run $(GHDL_FLAGS) $$tb $(RUN_FLAGS) || exit 1; \
	done
	@for impl in lut lut_async; do \
		echo "=== tb_fifo_fwft G_IMPL=$$impl ==="; \
		$(GHDL) --elab-run $(GHDL_FLAGS) tb_fifo_fwft $(RUN_FLAGS) -gG_IMPL=$$impl || exit 1; \
	done

wave: analyze
	$(GHDL) --elab-run $(GHDL_FLAGS) $(TB) $(RUN_FLAGS) --wave=$(WORKDIR)/$(TB).ghw
	@echo ""
	@echo "waveform written to: $(WORKDIR)/$(TB).ghw"
	@echo "open with:           gtkwave $(TB).ghw"

synth: analyze
	$(GHDL) synth $(GHDL_FLAGS) --out=none mr_fft_stage_synth
	@echo "stage synthesizability check OK"

synth-chain: analyze
	$(GHDL) synth $(GHDL_FLAGS) --out=none mr_fft_chain
	@echo "chain synthesizability check OK"

clean:
	rm -rf $(WORKDIR)
