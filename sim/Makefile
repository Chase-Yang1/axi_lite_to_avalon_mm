#--------------------------------------------------------------------
# Makefile: axi_lite_to_avalon_mm simulation
#--------------------------------------------------------------------
# Simulator : VCS 2018 + Verdi 2018
#--------------------------------------------------------------------

PROJECT     = axi_lite_to_avalon_mm
TB_TOP      = tb_axi_lite_to_avalon_mm

RTL_DIR     = ../rtl
TB_DIR      = ../tb
LOG_DIR     = log

RTL_FILES   = $(RTL_DIR)/axi_lite_to_avalon_mm.v
TB_FILES    = $(TB_DIR)/tb_axi_lite_to_avalon_mm.sv
FILELIST    = filelist.f

VCS_FLAGS   = -full64 -sverilog -debug_access+all -fsdb \
              +define+DUMP_FSDB +v2k \
              -timescale=1ns/1ps \
              -LDFLAGS "-Wl,--no-as-needed" \
              -l $(LOG_DIR)/compile.log

SIMV        = simv
FSDB        = wave.fsdb

.PHONY: all compile run verdi clean help

all: compile run

#--------------------------------------------------------------------
# Create filelist
#--------------------------------------------------------------------
$(FILELIST):
	@echo "$(RTL_FILES)"  >  $(FILELIST)
	@echo "$(TB_FILES)"   >> $(FILELIST)
	@echo "[INFO] Filelist generated: $(FILELIST)"

#--------------------------------------------------------------------
# Compile RTL + TB
#--------------------------------------------------------------------
compile: $(FILELIST)
	@mkdir -p $(LOG_DIR)
	@echo "[INFO] Compiling $(PROJECT) ..."
	vcs $(VCS_FLAGS) -f $(FILELIST) -top $(TB_TOP) -o $(SIMV)
	@echo "[INFO] Compilation done: ./$(SIMV)"

#--------------------------------------------------------------------
# Run simulation
#--------------------------------------------------------------------
run:
	@mkdir -p $(LOG_DIR)
	@echo "[INFO] Running simulation ..."
	./$(SIMV) -l $(LOG_DIR)/run.log
	@echo "[INFO] Simulation finished. Log: $(LOG_DIR)/run.log"

#--------------------------------------------------------------------
# Open Verdi with FSDB waveform
#--------------------------------------------------------------------
verdi:
	@if [ -f $(FSDB) ]; then \
		echo "[INFO] Opening Verdi with $(FSDB) ..."; \
		verdi -ssf $(FSDB) -f $(FILELIST) -top $(TB_TOP) & \
	else \
		echo "[ERROR] No $(FSDB) found. Run 'make run' first."; \
		exit 1; \
	fi

#--------------------------------------------------------------------
# Clean simulation artifacts
#--------------------------------------------------------------------
clean:
	@echo "[INFO] Cleaning simulation files ..."
	rm -rf $(SIMV) $(SIMV).daidir csrc DVEfiles *.fsdb *.log
	rm -rf $(LOG_DIR) $(FILELIST)
	rm -rf ucli.key vc_hdrs.h *.vpd *.vcd
	rm -rf novas.* verdiLog
	@echo "[INFO] Clean done."

#--------------------------------------------------------------------
# Help
#--------------------------------------------------------------------
help:
	@echo "=============================================="
	@echo "  $(PROJECT) Simulation Makefile"
	@echo "=============================================="
	@echo ""
	@echo "  make compile  - Compile RTL + TB (VCS)"
	@echo "  make run      - Run simulation"
	@echo "  make verdi    - Open Verdi waveform"
	@echo "  make clean    - Clean artifacts"
	@echo "  make all      - Compile + Run (default)"
	@echo "  make help     - Show this help"
	@echo ""
