.DEFAULT_GOAL := menu

# Per-machine settings (FreeCAD path, menu script, PYTHON ...) live in one file outside the repo, managed by chezmoi:
#   <home>/bin/include/AGV_rover.mk      (home = %USERPROFILE% on Windows, $HOME elsewhere)
# It is optional: every value below has a default, set with ?= so the file (or the command line) wins.
HOME_DIR := $(or $(USERPROFILE),$(HOME))
-include $(HOME_DIR)/bin/include/AGV_rover.mk

FREECADCMD  ?= C:\Program Files\FreeCAD 1.1\bin\FreeCADCmd.exe
MENU_SCRIPT ?= $(HOME_DIR)/bin/make-menu.ps1

.PHONY: menu
menu:  ## pick a goal from a menu (make-menu script if present, otherwise print the goals)
ifneq ($(wildcard $(MENU_SCRIPT)),)
	pwsh -NoProfile -File "$(MENU_SCRIPT)"
else ifneq ($(shell which make-menu 2>/dev/null),)
	make-menu
else
	@python3 make_help.py Makefile || python make_help.py Makefile
endif
PYTHON     ?= uv run python
CONTROLLER ?= A2 #? A1, A2
TRACE      ?=                           #? , trace_calls.py
PJ         ?= 				            #? , --plotjuggler
FCAD       ?= --freecad                 #? --freecad,
# Might only apply to view
LEADFIX    ?= free                 #?  free, fixed

FC_GOALS := view run_timed_test run_normal run_step_response
MJDIR := Subdesigns
# Binaries (.FCStd) live in the OneDrive mirror of Subdesigns, computed from the clone path by agv_paths.py (no junctions or links:
# they upset git and OneDrive).  Only asked for when a goal needs it.
# every goal that reaches parts/train/bom, directly or through another goal (files, all), needs it
BIN_GOALS := parts train bom meshes files all $(FC_GOALS)
ifneq ($(filter $(BIN_GOALS),$(MAKECMDGOALS)),)
BINDIR := $(shell $(PYTHON) $(MJDIR)/agv_paths.py --dir)
N_CHASSIS := $(shell $(PYTHON) $(MJDIR)/train_spec.py --n)
endif
PARTS_DIR := $(BINDIR)/parts
PARTS_STAMP := $(PARTS_DIR)/README.md
FC_DEP := $(if $(strip $(FCAD)),$(PARTS_STAMP))   # the part files must exist when FreeCAD is animated
README_DEPS := make_readme.py cli.py $(wildcard configs/*.toml configs/test/*.toml)

.PHONY:  all docs compile selfcheck view clean-logs

all: docs compile selfcheck files dims ## regenerate docs, byte-compile, selfcheck, build parts/train/BOM, check the dimension links (selfcheck and dims stop the make on a failure)

docs: README.md docs/architecture.drawio docs/hitch_forces.drawio docs/design.html  ## regenerate README.md and drawio diagrams if out of date

# Real file targets (only run when inputs are newer than the output)
README.md: $(README_DEPS)
	$(PYTHON) make_readme.py

docs/architecture.drawio docs/hitch_forces.drawio: make_diagram.py
	$(PYTHON) make_diagram.py

docs/design.html: design.xml make_design_html.py
	$(PYTHON) make_design_html.py

# compile and selfcheck only run when a .py file (or, for selfcheck, a config) is newer than their marker file.  make -B compile selfcheck forces them.
PY_FILES := $(wildcard *.py Subdesigns/*.py electronics/*/*/*.py)
.PHONY: files
files: train parts bom meshes cad

compile: .compile.stamp  ## byte-compile every .py file to catch syntax errors (only if a .py changed)

.compile.stamp: $(PY_FILES)
	$(PYTHON) -m compileall -q $(PY_FILES)
	$(PYTHON) -c "open('.compile.stamp', 'w').close()"

.venv: pyproject.toml uv.lock
	uv sync

# The real check is main.py --selfcheck (short open-loop manoeuvres in MuJoCo, exit status 1 on any FAIL, which stops the make: no stamp is written, so
# the next make runs it again).  selfcheck.py itself is only a library.  The stamp is not tied to CONTROLLER: make -B selfcheck, or run_sign_check, to force it.
SELFCHECK_CMD = $(PYTHON) $(TRACE) main.py $(CONTROLLER) --selfcheck --tests 1-t_real_layout,t_w35_p03

selfcheck: .selfcheck.stamp dims ## run the sign-convention self-check (only if code or configs changed) and the dimension links

# own marker, not sim_test_log.csv: test runs also rewrite that file, and git pull touches it.  .compile.stamp, not the phony compile: a phony would make this always stale
.selfcheck.stamp: .compile.stamp $(PY_FILES) $(wildcard configs/*.toml)
	$(SELFCHECK_CMD)
	$(PYTHON) -c "open('.selfcheck.stamp', 'w').close()"

.PHONY: rest
rest: 
	dir bin
	$(PYTHON) bin/Set-WindowLayout.py restore agv-mujoco 10000



view: compile selfcheck $(FC_DEP)  ## open the manual sandbox 
	$(PYTHON) bin\Set-WindowLayout.py restore agv-mujoco 10000
	$(PYTHON) bin\Set-WindowLayout.py restore agv-mujoco 15000
	$(PYTHON) bin\Set-WindowLayout.py restore agv-mujoco 20000
	$(PYTHON) $(TRACE) main.py $(CONTROLLER) --view $(PJ) $(FCAD) --base $(LEADFIX)

.PHONY: cycle
cycle: abandon_csv patch git

run_timed_test: compile selfcheck $(FC_DEP)  ## run a test 
	$(PYTHON) $(TRACE) main.py $(CONTROLLER) --tests 30-t_real_layout,t_w35_p03,t_wide_uturn,t_ideal_sensors $(PJ) $(FCAD)

run_normal: compile selfcheck $(FC_DEP)  ## open the manual sandbox 
	$(PYTHON) $(TRACE) main.py $(CONTROLLER) $(PJ) $(FCAD)

run_step_response: compile selfcheck $(FC_DEP)  ## open loop test
	$(PYTHON) $(TRACE) main.py $(CONTROLLER) --tests 15-t_real_layout,t_w35_p03,t_two_trailers,t_ideal_sensors --drive 0:3:1.0:0,3:3.5:1.0:0.25,3.5:15:1.0:0

.PHONY: run_sign_check
run_sign_check: compile  ## Sign-convention self-check, always run (selfcheck does it only when something changed)
	$(SELFCHECK_CMD)

.PHONY: dims
dims:  ## list the dimensions that must match between the part spec and the simulation config (fails on a mismatch)
	$(PYTHON) dimension_links.py --md

clean-logs:  ## delete sim_log.csv (sim_test_log.csv is kept)
	$(PYTHON) -c "import os; os.path.exists('sim_log.csv') and os.remove('sim_log.csv')"

# how_to_trace
# $env:TRACE = "trace_calls.py"
# make view
# Remove-Item Env:TRACE   # turn it back off
gitpull:
	git pull
	git push origin main:refs/heads/main
	git push github main:refs/heads/main
	git status

git:
	git add .
	git diff --cached --quiet || git commit
	git pull
	git push origin main:refs/heads/main
	git push github main:refs/heads/main
	git status


PART_SCRIPT := .\Subdesigns\freecad_build_part.fcmacro
BOM_SCRIPT := .\Subdesigns\freecad_export_bom.fcmacro
STL_SCRIPT := .\Subdesigns\freecad_export_stl.fcmacro
.PHONY: train bom meshes

TRAIN_SCRIPT := .\Subdesigns\freecad_build_train.fcmacro

# One FreeCAD file per part and per sub-assembly, each a real target.  parts.d (written by make_deps.py from train_spec.py, rebuilt when the
# spec changes) says what each file depends on: every file on the spec, shape code and macro, every sub-assembly also on the files it links to.
# The one pattern rule below builds any of them: the macro takes the part id from AGV_PART.  README.md in the parts folder is the "all done" marker.
$(MJDIR)/parts.d: $(MJDIR)/train_spec.py $(MJDIR)/make_deps.py
	$(PYTHON) $(MJDIR)/make_deps.py -o $@
-include $(MJDIR)/parts.d

# regenerate PARTS.md and run the spec tests before any part is built (order-only: a fresh stamp does not rebuild parts by itself)
SPEC_STAMP := .spec.stamp
$(SPEC_STAMP): $(MJDIR)/train_spec.py $(MJDIR)/test_spec.py $(MJDIR)/gen_mjcf.py $(MJDIR)/masses.py $(MJDIR)/bom.py
	$(PYTHON) $(MJDIR)/train_spec.py --parts
	$(PYTHON) $(MJDIR)/test_spec.py
	$(PYTHON) -c "open('$(SPEC_STAMP)', 'w').close()"

$(PARTS_DIR)/%.FCStd: export AGV_PART = $(firstword $(subst _, ,$*))
$(PARTS_DIR)/%.FCStd: | $(SPEC_STAMP)
	"$(FREECADCMD)" "$(PART_SCRIPT)"

.PHONY: parts
parts: $(PARTS_STAMP)  ## build every part and sub-assembly .FCStd that is out of date (make -B parts rebuilds all; old copies kept as .old)

$(PARTS_STAMP): $(PART_FILES) $(MJDIR)/train_spec.py
	$(PYTHON) $(MJDIR)/train_spec.py --readme "$@"

# the train document: links to the sub-assembly files (updated in place, hand-made work survives).  A real file, rebuilt when the
# part files, its macro or the spec change.
TRAIN_FC := $(BINDIR)/train$(N_CHASSIS).FCStd
$(TRAIN_FC): $(PARTS_STAMP) $(MJDIR)/freecad_build_train.fcmacro $(MJDIR)/train_spec.py
	"$(FREECADCMD)" "$(TRAIN_SCRIPT)"

# BOM, manufacture and purchase lists.  Two outputs, both real files:
#   <mirror>/BOM.csv and BOM.md  counted from the FreeCAD train document (rebuilt when the train file is saved or the BOM code changes)
#   Subdesigns/BOM.csv and BOM.md  counted from the spec alone (tracked in git)
BOM_FC := $(BINDIR)/BOM.csv
$(BOM_FC): $(TRAIN_FC) $(MJDIR)/bom.py $(MJDIR)/masses.py $(MJDIR)/freecad_export_bom.fcmacro
	"$(FREECADCMD)" "$(BOM_SCRIPT)"

$(MJDIR)/BOM.csv $(MJDIR)/BOM.md: $(MJDIR)/bom.py $(MJDIR)/masses.py $(MJDIR)/train_spec.py
	$(PYTHON) $(MJDIR)/bom.py

train: $(TRAIN_FC)  ## build or update the FreeCAD train document from the part files
bom: $(BOM_FC) $(MJDIR)/BOM.csv  ## BOM and manufacture lists: from FreeCAD (OneDrive mirror) and from the spec (Subdesigns)

# CAD meshes for the viewer: one STL per MuJoCo body, exported from the train document (set [viewer] meshes = true to draw them).
# c1.stl is the marker; the macro writes all of them to <mirror>/meshes.
MESH_C1 := $(BINDIR)/meshes/c1.stl
$(MESH_C1): $(TRAIN_FC) $(MJDIR)/freecad_export_stl.fcmacro $(MJDIR)/train_spec.py
	"$(FREECADCMD)" "$(STL_SCRIPT)"

meshes: $(MESH_C1)  ## export the train's STL meshes for the viewer (<mirror>/meshes, one per body)

.PHONY: patch
patch:
	@pwsh -NoProfile -Command '\
		New-Item -ItemType Directory -Force -Path "patches/applied" | Out-Null; \
		$$files = Get-ChildItem -Path "patches" -File -ErrorAction SilentlyContinue; \
		if (-not $$files) { Write-Host "No patches found in patches/"; exit 0 } \
		foreach ($$f in $$files) { \
			Write-Host "Checking $$($$f.Name)..."; \
			$$out = (git am --quiet "$$($$f.FullName)" 2>&1) | Out-String; \
			if ($$LASTEXITCODE -eq 0 -and [string]::IsNullOrWhiteSpace($$out)) { \
				Move-Item -Path "$$($$f.FullName)" -Destination "patches/applied/" -Force; \
				Write-Host "Applied and moved $$($$f.Name)"; \
			} else { \
				Write-Error "Stopped on $$($$f.Name) (exit $$LASTEXITCODE):`n$$out"; \
				exit 1; \
			} \
		}'
.PHONY: abandon_csv
abandon_csv:
	git checkout HEAD -- sim_view_log.csv
	git checkout HEAD -- sim_test_log.csv
#	git checkout HEAD -- sim_log.csv
	git restore sim_log.csv
	git restore sim_test_log.csv

# --- FreeCAD part models built from the per-part macros ------------------------------------------------------------------
# Each Subdesigns/<part>/<part>.fcmacro saves OneDrive/Subdesigns/<part>/<part>.FCStd (same folder and name as the macro, so make can
# tell when the file is out of date).  OneDrive\ in the clone is a junction to the OneDrive mirror, created once by mklnk.ps1 and
# ignored by git.  The older all-parts goals above (parts, train, bom, animate) find the same mirror through Subdesigns/agv_paths.py.
FCMACROS := $(wildcard Subdesigns/*/*.fcmacro)
FCSTDS := $(patsubst Subdesigns/%.fcmacro,OneDrive/Subdesigns/%.FCStd,$(FCMACROS))

.PHONY: cad
cad: $(FCSTDS)  ## build every part's .FCStd whose macro changed (needs the OneDrive junction: run mklnk.ps1 once)

ifneq ($(filter cad,$(MAKECMDGOALS)),)
ifeq ($(wildcard OneDrive),)
$(error The OneDrive junction is missing: run mklnk.ps1 once (it points OneDrive\ at the OneDrive mirror of this folder))
endif
endif

OneDrive/Subdesigns/%.FCStd: Subdesigns/%.fcmacro
	"$(FREECADCMD)" "$<"
