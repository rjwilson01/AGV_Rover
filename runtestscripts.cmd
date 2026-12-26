
git pull
uv run main.py A4 --selfcheck --tests 1-
make stamps/git/.sim_test_log.csv.stamp
REM All done
rem --- A5 (fixed bar, brace at both ends, passive yaw): first runs, untested in MuJoCo
rem   Does the A5 train stand and follow the lead on the common A2 chassis (braces held level, yaw passive)?
rem make view CONTROLLER=A5
rem   Brace slider in the Actuators window moves both braces; roll joint at the centre should stay free
rem make runtestscripts.log CONTROLLER=A5
