# vibe_PCIe6 top-level Makefile. Run from WSL / Linux.
#   make setup     install the toolchain (scripts/setup_oss_tools.sh)
#   make gen       regenerate code from defs/ (gen-check: fail if out of date)
#   make coverage  tests with coverage, compared with the goals (long: some hours one after the other)
#   make phy-report  plots and tables of the PHY models, into build/phy/
#   make reqs      extract spec requirements into dv/reqs/ (needs the local spec text)
#   make lint      Verilator lint + Verible lint
#   make test      all cocotb/pytest tests      (TEST=dv/test/smoke to pick a folder, WAVES=1, SEED=n)
#   make test-netlist  block tests on the gate netlist of Yosys, one after the other (TEST=..., NETLIST=x: random X)
#   make formal    all SymbiYosys jobs (formal-ref: CRC/FEC vs. the spec's reference RTL, local only)
#   make syn       Yosys synthesis of each unit (area report)
#   make format    format all SystemVerilog with Verible
#   make clean     remove build/

SHELL := /bin/bash
.SHELLFLAGS := -eu -o pipefail -c
ROOT := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))

P6_TOOLS ?= $(HOME)/.vibe_pcie6_tools
OSS      := $(P6_TOOLS)/oss-cad-suite
export PATH := $(P6_TOOLS)/verible/bin:$(OSS)/bin:$(PATH)
PY       := $(OSS)/py3bin/python3
BUILD    := $(ROOT)/build

# ---------------------------------------------------------------------------
# Units: <top module>:<filelist>. Each unit is linted and synthesized.
# Add new RTL blocks here as they are written.
UNITS := \
  smoke_counter:dv/test/smoke/smoke.f \
  p6_sync_2ff:rtl/ctrl/common/common.f \
  p6_rst_sync:rtl/ctrl/common/common.f \
  p6_fifo_sync:rtl/ctrl/common/common.f \
  p6_fifo_async:rtl/ctrl/common/common.f \
  p6_enc_8b10b:rtl/ctrl/mac/mac.f \
  p6_dec_8b10b:rtl/ctrl/mac/mac.f \
  p6_scrambler:rtl/ctrl/mac/mac.f \
  p6_flit_crc:rtl/ctrl/flit/flit.f \
  p6_fec_enc:rtl/ctrl/flit/flit.f \
  p6_fec_dec:rtl/ctrl/flit/flit.f \
  p6_tx64:rtl/ctrl/mac/p6_mac.f \
  p6_rx64_lane:rtl/ctrl/mac/p6_mac.f \
  p6_rx_skp_drop:rtl/ctrl/mac/p6_mac.f \
  p6_tx32:dv/test/mac_blocks/tx32.f \
  p6_rx32_lane:dv/test/mac_blocks/rx32.f \
  p6_rx_hs:dv/test/mac_blocks/rx_hs.f \
  p6_msgbus:dv/test/mac_blocks/msgbus.f \
  p6_eq:dv/test/mac_blocks/eq.f \
  p6_ts_map:dv/test/mac_blocks/ts_map.f \
  p6_mac:rtl/ctrl/mac/p6_mac.f \
  p6_link:rtl/ctrl/top/p6_link.f \
  p6_cfg:rtl/ctrl/cfg/cfg.f \
  p6_err:rtl/ctrl/err/err.f \
  p6_flit_log:rtl/ctrl/err/err.f \
  p6_intr:rtl/ctrl/intr/intr.f \
  p6_pm:rtl/ctrl/pm/pm.f \
  p6_tl_cpl_track:rtl/ctrl/tl/tl.f \
  p6_tl_tx:rtl/ctrl/tl/tl.f \
  p6_tl_rx:rtl/ctrl/tl/tl.f \
  p6_core:rtl/ctrl/top/p6_core.f \
  p6_phy_tx:phy/rtl/phy_tx.f \
  p6_phy_rx:phy/rtl/phy_rx.f \
  p6_phy_lane_csr:phy/rtl/phy_csr.f \
  p6_phy_pipe_regs:phy/rtl/phy_pipe.f \
  p6_phy_ctrl:phy/rtl/phy_ctrl.f \
  p6_phy:phy/rtl/phy.f

# Units synthesized module by module. read_slang flattens by default, and mapping the sums of products of the PHY
# receiver in one piece takes far too long (module by module: half a minute).
HIER_UNITS := p6_phy_rx p6_phy

# Synthesis in parts (PART = blocks, link or core), for the parallel CI jobs. Without PART: every unit.
SYN_LINK := $(filter p6_link:%,$(UNITS))
SYN_CORE := $(filter p6_core:%,$(UNITS))
SYN_blocks := $(filter-out $(SYN_LINK) $(SYN_CORE),$(UNITS))
SYN_link := $(SYN_LINK)
SYN_core := $(SYN_CORE)
SYN_UNITS = $(if $(PART),$(or $(SYN_$(PART)),$(error unknown PART $(PART))),$(UNITS))

# Testbench-only modules: linted, not synthesized.
TB_UNITS := \
  p6_fields_xcheck:dv/test/fields/fields.f \
  tb_8b10b:dv/test/enc8b10b/tb.f \
  tb_flit_ecc:dv/test/flit/tb.f \
  tb_vip_pipe:dv/test/vip/tb.f \
  tb_err:dv/test/err/tb.f \
  tb_rx_eios:dv/test/mac_blocks/rx_eios.f \
  tb_rx_l0p:dv/test/mac_blocks/rx_l0p.f \
  tb_phy_lane:dv/phy/tb_phy_lane.f \
  tb_phy_rx_lane:dv/phy/tb_phy_rx_lane.f \
  tb_phy_ctrl:dv/phy/tb_phy_ctrl.f \
  tb_phy_pair:dv/phy/tb_phy_pair.f \
  tb_full_link:dv/phy/tb_full_link.f

# SymbiYosys jobs (.sby files).
FORMAL_JOBS := \
  dv/test/smoke/smoke_counter.sby \
  dv/formal/p6_fifo_sync.sby \
  dv/formal/p6_fifo_async.sby \
  dv/formal/p6_rx_symalign.sby \
  dv/formal/p6_rx_flit_pos.sby \
  dv/formal/p6_skp_disp.sby \
  dv/formal/p6_mac_loss.sby \
  dv/formal/p6_rx_skp_drop.sby \
  dv/formal/p6_rx_hs_lanes.sby \
  dv/formal/p6_rx_deskew.sby \
  dv/formal/p6_mac_ctrl.sby \
  dv/formal/p6_ltssm.sby \
  dv/formal/p6_msgbus.sby \
  dv/formal/p6_eq.sby \
  dv/formal/p6_pm.sby \
  dv/formal/p6_l0p.sby \
  dv/formal/p6_tx64.sby \
  dv/formal/p6_tx32.sby \
  dv/formal/p6_dll.sby \
  dv/formal/p6_flit_link.sby \
  dv/formal/p6_link_fc_timeout.sby \
  dv/formal/p6_flit_rx_buf.sby \
  dv/formal/p6_tl_arb.sby \
  dv/formal/p6_tl_fc_tx.sby \
  dv/formal/p6_tl_fc_rx.sby \
  dv/formal/p6_tl_ring.sby \
  dv/formal/p6_tl_rx_accept.sby \
  dv/formal/p6_tl_order.sby \
  dv/formal/p6_tl_cpl_track.sby \
  dv/formal/p6_intr.sby \
  dv/formal/p6_err.sby \
  dv/formal/p6_flit_log.sby \
  dv/formal/p6_phy_tx_unpack.sby \
  dv/formal/p6_phy_tx_gearbox.sby \
  dv/formal/p6_phy_rx_gearbox.sby \
  dv/formal/p6_phy_snapshot.sby \
  dv/formal/p6_phy_ctrl.sby \
  dv/formal/p6_phy_cmd_path.sby \
  dv/formal/p6_phy_fom_path.sby \
  dv/formal/p6_phy_train_stale.sby \
  dv/formal/p6_phy_rx_cmd.sby \
  dv/formal/p6_phy_rx_busy.sby \
  dv/formal/p6_phy_pipe_regs.sby \
  dv/formal/p6_phy_ack.sby \
  dv/formal/p6_phy_agc.sby \
  dv/formal/p6_phy_adapt.sby \
  dv/formal/p6_phy_eye_mon.sby \
  dv/formal/p6_phy_cdr.sby

# All SystemVerilog files checked by Verible (generated register blocks excepted).
SV_FILES = $(shell find rtl phy dv \( -name '*.sv' -o -name '*.svh' \) -not -path '*/cfg/gen/*' -not -path '*/csr/gen/*' 2>/dev/null)

# Configuration space and PHY Lane registers: SystemRDL -> PeakRDL-regblock
RDL_GEN = peakrdl regblock $(ROOT)/defs/regs/p6_cfg.rdl --cpuif passthrough --default-reset arst_n --addr-width 12 --hwif-report
PHY_HDR_GEN = peakrdl c-header $(ROOT)/defs/regs/phy_csr.rdl
PHY_RDL_GEN = peakrdl regblock $(ROOT)/defs/regs/phy_csr.rdl --cpuif passthrough --default-reset arst_n --hwif-report

unit_top  = $(word 1,$(subst :, ,$(1)))
unit_list = $(word 2,$(subst :, ,$(1)))

.PHONY: phy-report help setup gen gen-check reqs reqs-summary formal-ref lint lint-verilator lint-verible test test-netlist coverage formal syn format clean

help:
	@sed -n '2,13p' $(ROOT)/Makefile | sed 's/^# //'

setup:
	bash $(ROOT)/scripts/setup_oss_tools.sh

gen:
	$(PY) $(ROOT)/scripts/gen_fields.py
	$(RDL_GEN) -o $(ROOT)/rtl/ctrl/cfg/gen
	$(PHY_RDL_GEN) -o $(ROOT)/phy/rtl/csr/gen
	$(PHY_HDR_GEN) -o $(ROOT)/fw/hal/gen/phy_csr.h

gen-check:
	$(PY) $(ROOT)/scripts/gen_fields.py --check
	@rm -rf $(BUILD)/gen_check $(BUILD)/gen_check_phy && mkdir -p $(BUILD)/gen_check $(BUILD)/gen_check_phy
	@$(RDL_GEN) -o $(BUILD)/gen_check
	@diff -r $(BUILD)/gen_check $(ROOT)/rtl/ctrl/cfg/gen > /dev/null || \
	  { echo "rtl/ctrl/cfg/gen is out of date: run make gen"; exit 1; }
	@$(PHY_RDL_GEN) -o $(BUILD)/gen_check_phy
	@diff -r $(BUILD)/gen_check_phy $(ROOT)/phy/rtl/csr/gen > /dev/null || \
	  { echo "phy/rtl/csr/gen is out of date: run make gen"; exit 1; }
	@mkdir -p $(BUILD)/gen_check_fw && $(PHY_HDR_GEN) -o $(BUILD)/gen_check_fw/phy_csr.h
	@cmp -s $(BUILD)/gen_check_fw/phy_csr.h $(ROOT)/fw/hal/gen/phy_csr.h || \
	  { echo "fw/hal/gen/phy_csr.h is out of date: run make gen"; exit 1; }
	@echo "[gen-check] register blocks up to date"
	$(PY) $(ROOT)/scripts/extract_reqs.py --check

reqs:
	$(PY) $(ROOT)/scripts/extract_reqs.py

phy-report:
	$(PY) $(ROOT)/scripts/phy_report.py

reqs-summary:
	$(PY) $(ROOT)/scripts/extract_reqs.py --summary

# Equivalence of flit CRC / FEC RTL with the PCI-SIG reference RTL (needs the local spec attachments).
formal-ref:
	PY=$(PY) bash $(ROOT)/scripts/formal_ref.sh

lint: lint-verilator lint-verible

lint-verilator:
	@for u in $(UNITS) $(TB_UNITS); do \
	  top=$${u%%:*}; fl=$${u#*:}; \
	  echo "[lint] verilator $$top"; \
	  verilator --lint-only -Wall --timing $(ROOT)/rtl/lint_waivers.vlt --top-module $$top -f $$fl; \
	done

lint-verible:
	@echo "[lint] verible ($(words $(SV_FILES)) files)"
	@verible-verilog-lint --rules_config=$(ROOT)/.verible_lint.rules $(SV_FILES)

test:
	$(PY) -m pytest $(if $(TEST),$(TEST),)

# Block tests on gates (docs/FLOW.md): data paths and index logic, at the full width of the build. Any test that uses only
# the ports of its block (and its own flops) can be given with TEST.
NETLIST_TESTS := \
  "dv/test/mac_blocks/test_tx64.py::test_tx64[x4]" \
  "dv/test/mac_blocks/test_tx32.py::test_tx32[x4]" \
  "dv/test/mac_blocks/test_rx64.py::test_rx64[x4_precode]" \
  "dv/test/mac_blocks/test_rx32.py::test_rx32[x16-37]" \
  dv/test/mac_blocks/test_rx_back.py \
  dv/test/mac_blocks/test_rx_front.py::test_rx_align \
  dv/test/mac_blocks/test_eq_bus.py \
  dv/test/symalign \
  dv/test/flit \
  "dv/test/tl/test_tl_rx.py::test_tl_rx[0]" \
  "dv/test/tl/test_tl_tx.py::test_tl_tx[1]" \
  dv/test/tl/test_tl_overtake.py \
  "dv/test/intr/test_intr.py::test_intr[32]" \
  dv/test/phy/test_phy_csr.py \
  dv/test/phy/test_phy_tx.py

test-netlist:
	NETLIST=$(if $(NETLIST),$(NETLIST),1) $(PY) -m pytest $(if $(TEST),$(TEST),$(NETLIST_TESTS))

# Goals: line 95 %, toggle 90 %, state machines 100 %, protocol cases 95 % (docs/FLOW.md §5)
coverage:
	rm -rf $(BUILD)/cov
	COV=1 $(MAKE) test
	$(PY) $(ROOT)/scripts/coverage.py --missing $(BUILD)/cov/missing.txt --report $(ROOT)/docs/gen/coverage.md --goal

formal:
	@for job in $(FORMAL_JOBS); do \
	  name=$$(basename $$job .sby); \
	  echo "[formal] $$name"; \
	  ( cd $$(dirname $$job) && sby -f --prefix $(BUILD)/formal/$$name $$(basename $$job) ) > $(BUILD)/formal_$$name.log 2>&1 \
	    || { tail -30 $(BUILD)/formal_$$name.log; exit 1; }; \
	  grep -E "DONE \((PASS|FAIL|ERROR|UNKNOWN)" $(BUILD)/formal_$$name.log; \
	done

syn:
	@mkdir -p $(BUILD)/syn
	@for u in $(SYN_UNITS); do \
	  top=$${u%%:*}; fl=$${u#*:}; \
	  echo "[syn] yosys $$top"; \
	  case " $(HIER_UNITS) " in *" $$top "*) h=--keep-hierarchy;; *) h=;; esac; \
	  yosys -q -l $(BUILD)/syn/$$top.log -p "plugin -i slang; read_slang $$h --max-constexpr-steps 200000000 -f $$fl --top $$top; synth -top $$top; tee -o $(BUILD)/syn/$$top.stat stat; check -assert"; \
	  grep -E "cells$$|Chip area" $(BUILD)/syn/$$top.stat | tail -n 3; \
	done

format:
	verible-verilog-format --inplace $(SV_FILES)

clean:
	rm -rf $(BUILD)

$(BUILD):
	mkdir -p $@

formal: | $(BUILD)
