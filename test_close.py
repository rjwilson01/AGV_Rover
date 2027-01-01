"""PlotJuggler and FreeCAD are closed by the simulator. Stand-in processes, so neither program is needed."""
import socket
import subprocess
import sys
import tempfile
from pathlib import Path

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
    for check in (check_plotjuggler_ended, check_freecad_obeys_stop, check_freecad_deaf_is_ended, check_closed_on_error_exit):
        try:
            check()
            print("PASS", check.__name__)
        except Exception as exc:
            failed += 1
            print(f"FAIL {check.__name__}: {type(exc).__name__}: {exc}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
