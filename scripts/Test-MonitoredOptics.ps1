param(
 [Parameter(Mandatory)][ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Scenario,
 [Parameter(Mandatory)][ValidateSet('texture','ir')][string]$Mode
)
# One active pulse only. Operator present, clear matte target and confirmed cooling required.
$ErrorActionPreference='Stop'
. "$PSScriptRoot/Assert-DepthLabLink.ps1"
Assert-DepthLabLink
$d=Join-Path $PSScriptRoot '../target/release/depthlab.exe'
$dir=Join-Path $PSScriptRoot '../local'
New-Item -ItemType Directory -Force $dir | Out-Null
$path=Join-Path $dir "optics-$Scenario-$Mode.txt"
New-Item -ItemType File -Path $path | Out-Null
"$(Get-Date -Format s) $Mode" | Tee-Object -FilePath $path -Append
try {
    $ErrorActionPreference='Continue'
    & $d usb --optics-test $Mode --monitor-fan 2>&1 | Tee-Object -FilePath $path -Append
    $result=$LASTEXITCODE
} finally {
    $ErrorActionPreference='Stop'
}
if($result){throw "Optical test failed. Check shutdown and cooling before continuing."}
