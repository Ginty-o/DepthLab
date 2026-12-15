param([Parameter(Mandatory)][ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Scenario)
$ErrorActionPreference='Stop'
. "$PSScriptRoot/Assert-DepthLabLink.ps1"
$d=Join-Path $PSScriptRoot '../target/release/depthlab.exe'
$log=Join-Path $PSScriptRoot "../local/$Scenario.txt"
New-Item -ItemType File -Path $log |Out-Null
$Host.UI.RawUI.WindowTitle='DepthLab LED observation'
try{
 Assert-DepthLabLink
 Write-Host 'Look at the scanner LEDs. Note color and pattern before, during and after each change.'
 Write-Host 'No buttons. Starting in 6 seconds. Watch for about 35 seconds.'
 Start-Sleep -Seconds 6
 & $d usb --indicator-test |Tee-Object -FilePath $log -Append|Out-Null
 if($LASTEXITCODE){throw 'Check indicator log'}
 Write-Host 'Finished. Return to chat.'
}catch{Write-Host "Stopped $_";"$_"|Add-Content $log}
Start-Sleep -Seconds 5
