param([Parameter(Mandatory)][ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Scenario)
$ErrorActionPreference='Stop'
$Host.UI.RawUI.WindowTitle='DepthLab ambient camera and keys'
Write-Host 'Leave the vents clear. Wait for the prompts. No power button.'
Write-Host 'Two rounds of 30 seconds. Camera startup can take several seconds.'
try {
 & "$PSScriptRoot/Test-Camera.ps1" -Scenario $Scenario -Profiles keys60 | ForEach-Object {
   if($_ -match '^prompt_ms=\d+  (.*)'){Write-Host "  $($Matches[1])" -ForegroundColor Cyan}
   elseif($_ -match '^key_counts='){Write-Host 'Release buttons. Shutting down cameras.'}
 }
 Write-Host 'Camera check complete. Return to chat.'
} catch {Write-Host "Stopped. $_" -ForegroundColor Yellow}
Start-Sleep -Seconds 5
