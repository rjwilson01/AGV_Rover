import os
import subprocess
import sys

AHK_EXE = r"C:\Program Files\AutoHotkey\v2.0.31\AutoHotkey64.exe"
LAYOUT_SCRIPT = os.path.expanduser(r"~\LocalDocuments\AutoHotkey\LayoutManager.ahk")


def trigger_layout(
    action: str = "restore",
    target: str = "agv-mujoco",
    delay_ms: int = 0,
    wait: bool = False,
) -> None:
    """
    Trigger LayoutManager.ahk from Python.

    Args:
        action:   "restore" or "save"
        target:   "agv-mujoco", "freecad", "all", or full display name
        delay_ms: Optional delay in milliseconds before applying layout
        wait:     If True, block until AHK finishes; if False, run in background
    """
    if sys.platform != "win32":
        return

    if not os.path.exists(AHK_EXE) or not os.path.exists(LAYOUT_SCRIPT):
        print(f"[window_layout] Missing AHK or script: {LAYOUT_SCRIPT}")
        return

    cmd = [AHK_EXE, LAYOUT_SCRIPT, action, target]
    if delay_ms > 0:
        cmd.append(str(delay_ms))

    if wait:
        subprocess.run(cmd, check=False)
    else:
        subprocess.Popen(
            cmd,
            creationflags=subprocess.DETACHED_PROCESS | subprocess.CREATE_NO_WINDOW,
        )


# Example usage in your common caller:
if __name__ == "__main__":
    # Spawn non-blocking restore 1.5 seconds after launching Tkinter/MuJoCo windows
    trigger_layout("restore", "agv-mujoco", delay_ms=1500)
