param([Parameter(Mandatory)][ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Scenario,[switch]$Repeat)
$ErrorActionPreference='Stop'
$Host.UI.RawUI.WindowTitle='DepthLab overhead light'
Write-Host 'Begin with the room light aimed AT the chart. Follow each new line.'
$profile=if($Repeat){'lighting30'}else{'lighting80'}
Write-Host 'Keep chart and scanner stationary.'
try{
 & "$PSScriptRoot/Test-Camera.ps1" -Scenario $Scenario -Profiles $profile|ForEach-Object {
 if($_ -match '^light_ms=\d+  (.*)'){Write-Host "  $($Matches[1])" -ForegroundColor Cyan}
 if($_ -match '^stopped'){Write-Host 'Leave light AT chart. Camera stopping.'}
 }
 Write-Host 'Complete. Return to chat.'
}catch{Write-Host "Stopped. $_"}
Start-Sleep -Seconds 5
