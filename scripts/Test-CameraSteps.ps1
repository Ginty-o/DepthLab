param(
 [Parameter(Mandatory)][ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Scenario,
 [Parameter(Mandatory)][ValidateSet('texture-gain','auto-exposure','wb-restart','wb-trial','wb-stages','white-balance','pre','inherit','mono','gain','color','reset','fast','short','split','split-reset')][string]$Plan
)
$ErrorActionPreference='Stop'
. "$PSScriptRoot/Assert-DepthLabLink.ps1"
Assert-DepthLabLink
$d=Join-Path $PSScriptRoot '../target/release/depthlab.exe'
$dir=Join-Path $PSScriptRoot '../local'
New-Item -ItemType Directory -Force $dir | Out-Null
$path=Join-Path $dir "steps-$Scenario-$Plan.txt"
New-Item -ItemType File -Path $path | Out-Null
try {
    $ErrorActionPreference='Continue'
    & $d usb --camera-steps $Plan --monitor-fan 2>&1 | Tee-Object -FilePath $path -Append | Where-Object {$_ -notmatch '^frame,|^active_ms='}
    $result=$LASTEXITCODE
} finally {
    $ErrorActionPreference='Stop'
}
if($result){throw "Check camera, timing and cooling before continuing."}
