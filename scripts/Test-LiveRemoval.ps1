param([Parameter(Mandatory)][ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Scenario)
$ErrorActionPreference='Stop'
$Host.UI.RawUI.WindowTitle='DepthLab supervised USB removal'
$log=Join-Path $PSScriptRoot "../local/removal-$Scenario.txt"
New-Item -ItemType File -Path $log |Out-Null
$timer=[Diagnostics.Stopwatch]::StartNew()
function Write-TrialNote([string]$Message){
 "$($timer.ElapsedMilliseconds) $Message"|Add-Content $log
 Write-Host $Message -ForegroundColor Cyan
}
Write-TrialNote 'Wait for the USB prompt. Keep the vents clear.'
$requested=$false
try{
 & "$PSScriptRoot/Test-Camera.ps1" -Scenario $Scenario -Profiles stream30 | ForEach-Object {
   if($_ -match '^progress_ms=(\d+)' -and [long]$Matches[1] -ge 3000 -and !$requested){
    $requested=$true
    Write-TrialNote 'Unplug USB now. Then power the scanner OFF. Leave it off.'
   }
 }
 Write-TrialNote 'Stream completed without a removal. Return to chat.'
}catch{
 Write-TrialNote "Stream stopped. $_"
 if($requested){Write-TrialNote 'Confirm scanner power OFF. Leave it off and return to chat.'}
}
Start-Sleep -Seconds 8
