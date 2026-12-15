param([Parameter(Mandatory)][ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Scenario)
$ErrorActionPreference='Stop'
. "$PSScriptRoot/Assert-DepthLabLink.ps1"
$d=Join-Path $PSScriptRoot '../target/release/depthlab.exe'
$path=Join-Path $PSScriptRoot "../local/$Scenario"
$Host.UI.RawUI.WindowTitle='DepthLab motion reference'
try{
 Assert-DepthLabLink
 New-Item -ItemType File -Path "$path.txt"|Out-Null
 Write-Host 'Start sliding the chart horizontally back and forth now.'
 $ErrorActionPreference='Continue'
 & $d usb --chart motion-chart --monitor-fan $path 2>&1|Tee-Object "$path.txt" -Append |ForEach-Object {
 if($_ -match '^before '){Write-Host 'Keep moving until STOP.'}
 if($_ -match '^active_ms=(\d+)' -and [int]$Matches[1] -lt 300){Write-Host 'MOVE now' -ForegroundColor Cyan}
 if($_ -match '^stopped '){Write-Host 'STOP. Leave the chart still.'}
 }
 if($LASTEXITCODE){throw 'Check capture log.'}
 Write-Host 'Done.'
}catch{Write-Host "Stopped. $_"}
Start-Sleep -Seconds 4
