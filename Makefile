.DEFAULT_GOAL := menu
.PHONY: menu
menu:
ifeq ($(OS),Windows_NT)
	pwsh -NoProfile -File "$(USERPROFILE)/bin/make-menu.ps1"
else
	make-menu
endif
# Convenience and build targets. Works with GNU make (winget install ezwinports.make) and Linux/macOS.
# Usage: make        (builds out-of-date docs, compiles, and runs selfcheck)
#        make help   (lists all available targets)
PYTHON ?= uv run python

README_DEPS := make_readme.py cli.py $(wildcard configs/*.toml configs/test/*.toml)

.PHONY: help all docs readme diagrams design compile selfcheck view clean-logs

help:
	@echo Targets:
	@echo   make            - default: run all (docs, compile, selfcheck)
	@echo   make all        - regenerate out-of-date docs, compile, and run selfcheck
	@echo   make docs       - regenerate README.md and drawio diagrams if out of date
	@echo   make readme     - regenerate README.md if script, cli.py, or configs changed
	@echo   make diagrams   - regenerate docs/architecture.drawio and docs/hitch_forces.drawio
	@echo   make design     - regenerate docs/design.html from design.xml (fails if the XML does not parse)
	@echo   make compile    - byte-compile every .py file to catch syntax errors
	@echo   make selfcheck  - run selfcheck.py
	@echo   make view       - open the manual sandbox (uv run main.py VariableDrawbarController --view)
	@echo   make clean-logs - delete sim_log.csv (sim_test_log.csv is kept)
	@echo Override Python interpreter with: make PYTHON=py all

all: docs compile selfcheck

docs: README.md docs/architecture.drawio docs/hitch_forces.drawio docs/design.html

# Phony shortcuts that delegate to the real file targets
readme: README.md
diagrams: docs/architecture.drawio docs/hitch_forces.drawio
design: docs/design.html

# Real file targets (only run when inputs are newer than the output)
README.md: $(README_DEPS)
	$(PYTHON) make_readme.py

docs/architecture.drawio docs/hitch_forces.drawio: make_diagram.py
	$(PYTHON) make_diagram.py

docs/design.html: design.xml make_design_html.py
	$(PYTHON) make_design_html.py

# Phony validation & convenience targets
compile:
	$(PYTHON) -m compileall -q .

selfcheck:
	$(PYTHON) selfcheck.py

view: compile selfcheck
	$(PYTHON) main.py VariableDrawbarController --view

clean-logs:
	$(PYTHON) -c "import os; os.path.exists('sim_log.csv') and os.remove('sim_log.csv')"

git:
	git pull
	git push
	git status


animate:
MJDIR := Subdesigns/mujoco_freecad
MJMODEL := $(MJDIR)/mjmodel.xml
FREECAD := C:\Program Files\FreeCAD 1.1\bin\freecad.exe
SIM_SCRIPT := .\Subdesigns\mujoco_freecad\animate.py
SENDER_SCRIPT := .\Subdesigns\mujoco_freecad\mujoco_sender.py
ANIMATE_PS1 := .\Subdesigns\mujoco_freecad\animate.ps1
ANIMATE_SCRIPT := .\Subdesigns\mujoco_freecad\animate.py

FREECADCMD := C:\Program Files\FreeCAD 1.1\bin\FreeCADCmd.exe
BOM_SCRIPT := .\Subdesigns\mujoco_freecad\freecad_export_bom.fcmacro
PARTS_SCRIPT := .\Subdesigns\mujoco_freecad\freecad_build_parts.fcmacro

.PHONY: animate parts bom drive

# MuJoCo model regenerated whenever the shared spec or the generator changes
$(MJMODEL): $(MJDIR)/train_spec.py $(MJDIR)/gen_mjcf.py
	$(PYTHON) $(MJDIR)/gen_mjcf.py -o $(MJMODEL)

# the sender sends STOP when it ends (window closed or Ctrl-C), which closes FreeCAD
animate: $(MJMODEL)
	powershell -NoProfile -ExecutionPolicy Bypass -File "$(ANIMATE_PS1)" \
		-FreeCadPath "$(FREECAD)" \
		-AnimateScript "$(ANIMATE_SCRIPT)" \
		-SenderScript "$(SENDER_SCRIPT)"

# _binary is a junction to the OneDrive mirror folder, so make sees the binaries by relative paths
BINLINK := $(MJDIR)/_binary
PARTS_STAMP := $(BINLINK)/parts/README.md
PARTS_DEPS := $(MJDIR)/train_spec.py $(MJDIR)/fc_shapes.py $(MJDIR)/agv_paths.py $(MJDIR)/freecad_build_parts.fcmacro

$(BINLINK):
	$(PYTHON) $(MJDIR)/agv_paths.py --link

# all part and sub-assembly .FCStd files are rebuilt together; the README is written last and is the marker.
# To force: make -B parts   (an existing file is kept as .FCStd.old).  Deleting the parts folder or README.md also rebuilds.
parts: $(PARTS_STAMP)

$(PARTS_STAMP): $(PARTS_DEPS) | $(BINLINK)
	"$(FREECADCMD)" "$(PARTS_SCRIPT)"
	$(PYTHON) -c "import sys; sys.path.insert(0, r'$(MJDIR)'); import train_spec; open(r'$(MJDIR)/PARTS.md','w',newline='\n').write(train_spec.parts_markdown())"

# drive layout (4080 frame, motor plates, jack screws, chain, axles) as one FreeCAD document in the OneDrive mirror
DRIVE_SCRIPT := .\Subdesigns\mujoco_freecad\freecad_build_drive.fcmacro
DRIVE_STAMP := $(BINLINK)/drive/DRIVE_layout.FCStd
DRIVE_DEPS := $(MJDIR)/drive_spec.py $(MJDIR)/fc_shapes.py $(MJDIR)/agv_paths.py $(MJDIR)/freecad_build_drive.fcmacro

drive: $(DRIVE_STAMP)

$(DRIVE_STAMP): $(DRIVE_DEPS) | $(BINLINK)
	$(PYTHON) $(MJDIR)/test_drive_spec.py
	"$(FREECADCMD)" "$(DRIVE_SCRIPT)"

# BOM, manufacture and purchase lists counted from the FreeCAD train document (written to the OneDrive mirror)
bom:
	"$(FREECADCMD)" "$(BOM_SCRIPT)"
	$(PYTHON) $(MJDIR)/bom.py
