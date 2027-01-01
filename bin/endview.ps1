# Close MuJoCo cleanly (for the Sunshine Undo Command), force-killing after 2 s.
Get-Process | Where-Object { $_.MainWindowTitle -like 'MuJoCo :*' } | ForEach-Object {
    $null = $_.CloseMainWindow()
    if (-not $_.WaitForExit(2000)) {
        $_.Kill()
        $_.WaitForExit()
    }
}
