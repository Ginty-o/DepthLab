param([Parameter(Mandatory)][ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Label)
$ErrorActionPreference='Stop'
. "$PSScriptRoot/Assert-DepthLabLink.ps1"
$d=Join-Path $PSScriptRoot '../target/release/depthlab.exe'
$p=Join-Path $PSScriptRoot "../local/$Label"
$Host.UI.RawUI.WindowTitle='DepthLab   |   Marker motion   |   Ambient'
try {
 Assert-DepthLabLink
 if((Test-Path "$p.log") -or (Test-Path "$p.dlfr")){throw 'Use a fresh label.'}
 if ((& $d usb --status) -notmatch 'Channel 0, connection state 0'){throw 'USB busy.'}
 $prompts=@('HOLD STILL','Slide RIGHT slowly 1 inch','Return to START slowly','HOLD STILL','Roll gently clockwise about 8 degrees','Return UPRIGHT slowly','HOLD STILL','Pan gently to put some dots out of view','Return to START slowly','HOLD STILL')
 $times=@(0,2000,5000,8000,10000,13000,16000,18000,21000,24000)
 $next=0
 Write-Host 'Preparing   /   Hold still. Keep markers in view.' -ForegroundColor Cyan
 $ErrorActionPreference='Continue'
 & $d record-sensors usb 26 --monitor-fan "$p.dlfr" 2>&1 | Tee-Object -FilePath "$p.log" | ForEach-Object {
  if("$_" -match '^active_ms=(\d+)' -and $next -lt $times.Count -and [int]$Matches[1] -ge $times[$next]){
   Write-Host ("  {0,2} s     {1}" -f ($times[$next]/1000),$prompts[$next]) -ForegroundColor Cyan
   $next++
  }
 }
 $ok=$LASTEXITCODE
 Write-Host 'STOP   /   Set the scanner down.' -ForegroundColor Yellow
 $state=& $d usb --status
 Write-Host $state
 $quiet=& $d usb --listen 1
 Write-Host ($quiet -join [Environment]::NewLine)
 if ($state -notmatch 'Channel 0, connection state 0' -or @($quiet | Where-Object {$_ -match '^0x8[34]: 0 completions, 0 bytes, 0 additional bytes'}).Count -ne 2){throw 'USB idle unconfirmed. Check device before continuing.'}
 if($ok){throw 'Capture failed, check shutdown log.'}
 Write-Host 'Capture complete.' -ForegroundColor Green
} catch {Write-Host "Stopped. $_" -ForegroundColor Yellow}
Start-Sleep -Seconds 4
