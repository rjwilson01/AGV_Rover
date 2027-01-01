"""PlotJuggler and FreeCAD are closed by the simulator. Stand-in processes, so neither program is needed."""
import socket
import subprocess
import sys
import tempfile
import types
from pathlib import Path

import pj_launcher as PJ
from freecad_link import FreeCadLink
from telemetry import TelemetryManager

HERE = Path(__file__).resolve().parent
SLEEP = "import time; time.sleep(60)"
OBEY = "import socket,sys; s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); s.bind(('127.0.0.1',int(sys.argv[1]))); print(1,flush=True)\nwhile s.recv(99)!=b'STOP': pass"


def free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def check_plotjuggler_ended() -> None:
    tm = TelemetryManager(HERE, launch_pj=False)
    tm.pj_proc = subprocess.Popen([sys.executable, "-c", SLEEP])
    tm.close()
    assert tm.pj_proc.poll() is not None, "PlotJuggler stand-in still running"
    tm.close()                                  # a second close (atexit) must be harmless


def check_plotjuggler_kept_and_reused() -> None:
    """keep-open: left running, reused while the layout is the same, restarted when it changes, started when it is gone."""
    started, ended, up = [], [], {"pj": False}

    class Fake:
        def __init__(self, *a, **kw):
            self.pid = 1000 + len(started)
            started.append(self.pid)
            up["pj"] = True

        def poll(self):
            return None

    def end(pid):
        ended.append(pid)
        up["pj"] = False

    real = (PJ.subprocess, PJ.pj_running, PJ._end_pid, PJ._automate_pj4_startup, PJ.threading.Thread)

    class Now:                                  # run the start-up thread at once
        def __init__(self, target, args, daemon):
            self.run = lambda: target(*args)

        def start(self):
            self.run()

    PJ.subprocess = types.SimpleNamespace(Popen=Fake, STDOUT=subprocess.STDOUT)      # only the launcher's view of it
    PJ.pj_running, PJ._end_pid = lambda pid=None: up["pj"], end
    PJ._automate_pj4_startup, PJ.threading.Thread = (lambda pid, layout: True), Now
    try:
        with tempfile.TemporaryDirectory() as d:
            base = Path(d)
            run = lambda **kw: PJ.launch_plotjuggler(base, num_joints=2, keep_open=True, **kw)
            assert run() is not None and started == [1000], "not started the first time"
            assert run() is None and started == [1000] and not ended, "same layout: should reuse the open one"
            assert run(bar_yaw=True) is not None and ended == [1000], "changed layout: should restart"
            up["pj"] = False                    # the user closed it
            assert run(bar_yaw=True) is not None and len(started) == 3, "closed by hand: should start again"

            layout = base / "pj_auto_layout.pj4.xml"
            for joints in (1, 3):
                PJ.build_plotjuggler_layout(layout, num_joints=joints)
                text = layout.read_text(encoding="utf-8")
                assert f'tab_name="Joint {joints}"' in text and f'tab_name="Joint {joints + 1}"' not in text, "tabs do not follow the chassis"

            tm = TelemetryManager(base, launch_pj=False, keep_pj=True)
            tm.pj_proc = subprocess.Popen([sys.executable, "-c", SLEEP])
            tm.close()
            left = tm.pj_proc.poll() is None
            tm.pj_proc.kill()
            tm.pj_proc.wait()
            assert left, "keep-open closed PlotJuggler anyway"
    finally:
        PJ.subprocess, PJ.pj_running, PJ._end_pid, PJ._automate_pj4_startup, PJ.threading.Thread = real


def check_freecad_obeys_stop() -> None:
    port = free_port()
    link = FreeCadLink(port=port)
    link.proc = subprocess.Popen([sys.executable, "-c", OBEY, str(port)], stdout=subprocess.PIPE)
    link.proc.stdout.readline()                 # listening
    link.close(wait_s=5)
    assert link.proc.returncode == 0, f"should have left on STOP, exit code {link.proc.returncode}"
    link.proc.stdout.close()


def check_freecad_deaf_is_ended() -> None:
    link = FreeCadLink(port=free_port())
    link.proc = subprocess.Popen([sys.executable, "-c", SLEEP])
    link.close(wait_s=0.5)
    assert link.proc.poll() is not None, "FreeCAD stand-in still running"
    link.close()


def check_closed_on_error_exit() -> None:
    with tempfile.TemporaryDirectory() as d:
        pidfile = Path(d) / "code"
        child = (f"import sys,subprocess; sys.path.insert(0,{str(HERE)!r})\n"
                 "from freecad_link import FreeCadLink\n"
                 f"link=FreeCadLink(port={free_port()})\n"
                 f"link.proc=subprocess.Popen([sys.executable,'-c',{SLEEP!r}])\n"
                 "import procs, freecad_link\n"
                 "real=procs.end_process\n"
                 "def spy(p,n,w=0):\n"
                 "    real(p,n,0.1)\n"
                 f"    open({str(pidfile)!r},'w').write(str(p.poll() is not None))\n"
                 "freecad_link.end_process=spy\n"
                 "raise RuntimeError('boom')\n")
        subprocess.run([sys.executable, "-c", child], capture_output=True, timeout=60)
        assert pidfile.exists() and pidfile.read_text() == "True", "an error exit left FreeCAD open"


def main() -> int:
    failed = 0
    for check in (check_plotjuggler_ended, check_plotjuggler_kept_and_reused, check_freecad_obeys_stop, check_freecad_deaf_is_ended, check_closed_on_error_exit):
        try:
            check()
            print("PASS", check.__name__)
        except Exception as exc:
            failed += 1
            print(f"FAIL {check.__name__}: {type(exc).__name__}: {exc}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
