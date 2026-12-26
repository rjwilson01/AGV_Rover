
git pull
uv run main.py A4 --selfcheck --tests 1-
make stamps/git/.sim_test_log.csv.stamp
REM uv run main.py A4 --selfcheck --tests 1- --set bars.yaw_kp=4000 --set bars.yaw_kv=80
REM make stamps/git/.sim_test_log.csv.stamp

REM ===== 2026-12-26: pull, then re-check A2 / A4 and try A3 for the first time =====
git pull

REM A2 selfcheck: hinge signs, chain turns left and right, hitch geometry. A2 now runs on its real 0.15 m wheels (the 0.35 m overlays are gone), so confirm it still passes
uv run main.py A2 --selfcheck --tests 1-
make stamps/git/.sim_test_log.csv.stamp

REM A4 selfcheck: must still pass with yaw_kp 1500 / yaw_kv 40 (left +23, right -24 deg expected). Regression only
uv run main.py A4 --selfcheck --tests 1-
make stamps/git/.sim_test_log.csv.stamp

REM A3 selfcheck, FIRST RUN (brace bar: no cables, rigid tip, pitch servo, roll-free front bar). Never run in MuJoCo. Watch: does the train stay upright (pitch held by the brace), do both chain turns pass, do the hinge tests give the right IR yaw sign
uv run main.py A3 --selfcheck --tests 1-
make stamps/git/.sim_test_log.csv.stamp

REM A3 selfcheck with a stiffer brace: if the chassis tips or rocks in the run above, this shows whether brace stiffness is the lever (default 8000 N*m/rad)
uv run main.py A3 --selfcheck --tests 1- --set bars.brace_pitch_kp=20000 --set bars.brace_pitch_kv=1000
make stamps/git/.sim_test_log.csv.stamp

REM A3 selfcheck with stiffer tube yaw servos: A4 needed this to hold the tube angle against the load; same trial for A3 if the right-turn heading is short
uv run main.py A3 --selfcheck --tests 1- --set bars.yaw_kp=1500 --set bars.yaw_kv=40
make stamps/git/.sim_test_log.csv.stamp

REM A3 timed test: the scripted turns and U-turn on A3, with the Forces (F2) and Levels (F6) windows. Look for pitch or roll of the chassis, the pitch brace torque and the tubes hitting their stops
make run_timed_test CONTROLLER=A3
make stamps/git/.sim_test_log.csv.stamp

REM A2 timed test on its own physics (no overlays): the baseline to compare the A3 run with
make run_timed_test CONTROLLER=A2

REM Headless unit tests added this week: direct actuator mappings, bar range, and the Actuators window build (no MuJoCo needed)
uv run python test_direct.py
uv run python test_bar_range.py

REM View run on A2: open the control window and tick Actuators. Check Direct on chassis 1 wheels (joystick drives it), the combined bar length and yaw, and the cable combine modes (top/bottom/yaw and port/starboard/pitch; pitch must move top and bottom cables in opposite directions). Left/right wheel sign needs confirming
REM  make view CONTROLLER=A2   OK display but doesnt respond correctly

REM Same view run on A3: the Actuators column shows the pitch brace slider instead of cables. Move it and check the follower chassis pitches
rem make view CONTROLLER=A3

REM Parameters window: click a group heading to fold it, Collapse all / Expand all, and check the filter still shows matches inside a folded group (use the view run above)

REM Tablet page (tablet_runner/controller.html), needs the Make-menu server to pass the new "direct" key through to UDP 9999: open the page, set Chassis to the train's chassis count, check the plate sliders reach 2.0 m, the right-stick target cycles through every plate, and the Actuators page drives wheels, bars and cables as in the Tk Actuators window
rem make view CONTROLLER=A2

REM Tablet panel layout: headless tests (config copy matches panels.json, tabletmap applies pads and sliders, no MuJoCo needed)
uv run python test_tablet.py
REM Then on the tablet: four touch areas, each dropdown picks from the common list (drive, plate tilt, wheels, hitch yaw/length); the slider panel's dropdowns pick plate heights, bar length, yaw, brace, cable combos. Edit tablet_runner/panels.json to change the layout. Check Laws back on returns wheels and hitches to the controller

REM Slack-cable check on A2 (view): turn every algorithm off, Actuators window: Direct on hitch 1, bars shortest, cables +150 mm. The window now shows each cable's tension and slack (mm). Expect 0 N and slack > 0 on all four. If a cable shows tension, note which and the slack, then shrink one by 10 mm and see whether any tension appears
rem make view CONTROLLER=A2
