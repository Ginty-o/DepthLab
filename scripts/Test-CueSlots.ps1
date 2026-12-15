param([Parameter(Mandatory)][ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Scenario)
$ErrorActionPreference='Stop'
. "$PSScriptRoot/Assert-DepthLabLink.ps1"
$d=Join-Path $PSScriptRoot '../target/release/depthlab.exe'
$log=Join-Path $PSScriptRoot "../local/$Scenario.txt"
New-Item -ItemType File -Path $log |Out-Null
try {
 Assert-DepthLabLink
 $Host.UI.RawUI.WindowTitle='DepthLab listening test'
 $slots=@('calibration','failure','silent')*2 | Get-Random -Count 6
 Write-Host 'Starting in 6 seconds. Note select, boop, other or silent for each slot.'
 Start-Sleep -Seconds 6
 for($i=0;$i -lt 6;$i++){
  $state=& $d usb --status
  if($LASTEXITCODE -or $state -notmatch 'Channel 0, connection state 0'){throw "USB busy before slot $($i+1)"}
  Write-Host "  SLOT $($i+1) / 6     Listen now" -ForegroundColor Cyan
  Start-Sleep -Milliseconds 650
  $cue=$slots[$i]
  $result='control'
  if($cue -ne 'silent'){
   $result=& $d usb --audible-cue $cue
   if($LASTEXITCODE -or $result -ne 'sound_request_acknowledged=true'){throw 'Missing ACK'}
  }
  "$(Get-Date -Format o) $($i+1) $cue $result"|Add-Content $log
  Start-Sleep -Seconds 8
 }
 Write-Host 'Done. Report the six slots in order in chat.'
 'complete'|Add-Content $log
} catch {
 "Stopped $_"|Add-Content $log
 Write-Host 'Stopped. Check chat.'
}
Start-Sleep -Seconds 5
