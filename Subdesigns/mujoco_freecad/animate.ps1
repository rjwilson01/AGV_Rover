param(
    [string]$FreeCadPath = "C:\Program Files\FreeCAD 1.1\bin\freecad.exe",
    [string]$AnimateScript = ".\Subdesigns\mujoco_freecad\animate.py",
    [string]$SenderScript = ".\Subdesigns\mujoco_freecad\mujoco_sender.py",
    [int]$StartupDelaySeconds = 4
)

$ErrorActionPreference = "Stop"

# Launch FreeCAD in the background and capture its process object
$fc = Start-Process -FilePath $FreeCadPath -ArgumentList "`"$AnimateScript`"" -PassThru

try {
    # Wait for FreeCAD to load the assembly and bind the UDP socket
    Start-Sleep -Seconds $StartupDelaySeconds

    # Run the MuJoCo UDP sender (blocks here until finished or Ctrl+C)
    uv run $SenderScript   --passive
}
finally {
    # Clean up FreeCAD if it didn't already exit via a UDP STOP packet
    if ($null -ne $fc -and -not $fc.HasExited) {
        Stop-Process -Id $fc.Id -Force
    }
}
