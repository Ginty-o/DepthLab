param(
    [Parameter(Mandatory)][ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Scenario,
    [ValidateSet('reference','mono650','mono4000','gain0','gain1200','color1000','load1','load3','load8','stream15','stream30','stream60','keys60','lighting30','lighting80','stream300','stream900','stream1800','stream3600')][string[]]$Profiles=@('reference')
)
$ErrorActionPreference='Stop'
. "$PSScriptRoot/Assert-DepthLabLink.ps1"
$d=Join-Path $PSScriptRoot '../target/release/depthlab.exe'
$dir=Join-Path $PSScriptRoot '../local'
New-Item -ItemType Directory -Force $dir | Out-Null
$path=Join-Path $dir "camera-$Scenario.txt"
New-Item -ItemType File -Path $path | Out-Null
foreach($profile in $Profiles){
    Assert-DepthLabLink
    "$(Get-Date -Format s) $profile" | Tee-Object -FilePath $path -Append
    try {
        $ErrorActionPreference="Continue"
        & $d usb --camera-test $profile --monitor-fan 2>&1 | Tee-Object -FilePath $path -Append
        $result=$LASTEXITCODE
    } finally {
        $ErrorActionPreference="Stop"
    }
    if($result){throw "Check camera and cooling before continuing"}
}
