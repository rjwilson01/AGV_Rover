# Make the OneDrive junction in this clone, pointing at the OneDrive mirror of the clone (where the .FCStd files are written).
# Same rule as Subdesigns/agv_paths.py: <OneDrive>\Documents\GitProjects\<this folder's name>.
# Overrides: -Target <folder>, or the environment variable AGV_BIN_HEAD (replaces <OneDrive>\Documents).
param([string]$Target)
$repo = $PSScriptRoot
if (-not $Target) {
    $head = if ($env:AGV_BIN_HEAD) { $env:AGV_BIN_HEAD } else { Join-Path $env:OneDrive "Documents" }
    $Target = Join-Path $head (Join-Path "GitProjects" (Split-Path $repo -Leaf))
}
New-Item -ItemType Directory -Force -Path $Target | Out-Null
New-Item -ItemType Junction -Path (Join-Path $repo "OneDrive") -Target $Target
