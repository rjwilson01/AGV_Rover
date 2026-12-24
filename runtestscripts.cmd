
git pull
uv run main.py A4 --selfcheck --tests 1-
make stamps/git/.sim_test_log.csv.stamp
REM uv run main.py A4 --selfcheck --tests 1- --set bars.yaw_kp=4000 --set bars.yaw_kv=80
REM make stamps/git/.sim_test_log.csv.stamp
