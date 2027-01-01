# Apply every patch in patches/ with git am; applied ones move to patches/applied/. Stops at the first that fails or warns.
New-Item -ItemType Directory -Force -Path "patches/applied" | Out-Null
$files = Get-ChildItem -Path "patches" -File -ErrorAction SilentlyContinue
if (-not $files) { Write-Host "No patches found in patches/"; exit 0 }
foreach ($f in $files) {
    Write-Host "Checking $($f.Name)..."
    $out = (git am --quiet "$($f.FullName)" 2>&1) | Out-String
    if ($LASTEXITCODE -eq 0 -and [string]::IsNullOrWhiteSpace($out)) {
        Move-Item -Path "$($f.FullName)" -Destination "patches/applied/" -Force
        Write-Host "Applied and moved $($f.Name)"
    } else {
        Write-Error "Stopped on $($f.Name) (exit $LASTEXITCODE):`n$out"
        exit 1
    }
}
