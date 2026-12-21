function Set-WindowLayout {
    param(
        [Parameter(Position = 0)]
        [ValidateSet("restore", "save")]
        [string]$Action = "restore",

        [Parameter(Position = 1)]
        [string]$Target = "agv-mujoco",

        [Parameter(Position = 2)]
        [int]$DelayMs = 0,

        [switch]$Wait
    )

    $AhkExe = "C:\Program Files\AutoHotkey\v2.0.31\AutoHotkey64.exe"
    $Script = Join-Path $HOME "LocalDocuments\AutoHotkey\LayoutManager.ahk"

    if (-not (Test-Path $AhkExe) -or -not (Test-Path $Script)) {
        Write-Warning "AutoHotkey or LayoutManager.ahk not found at $Script"
        return
    }

    $ArgsList = @("`"$Script`"", $Action, "`"$Target`"")
    if ($DelayMs -gt 0) {
        $ArgsList += $DelayMs.ToString()
    }

    Start-Process -FilePath $AhkExe -ArgumentList $ArgsList -NoNewWindow -Wait:$Wait
}

# Allow direct CLI execution if invoked as a script: .\Set-WindowLayout.ps1 restore agv-mujoco 1500
if ($MyInvocation.InvocationName -ne '.') {
    Set-WindowLayout @args
}
