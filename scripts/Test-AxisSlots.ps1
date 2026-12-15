param([Parameter(Mandatory)][ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Scenario,[switch]$Sides)
$ErrorActionPreference='Stop'
. "$PSScriptRoot/Assert-DepthLabLink.ps1"
Assert-DepthLabLink
$d=Join-Path $PSScriptRoot '../target/release/depthlab.exe'
$dir=Join-Path $PSScriptRoot "../local/$Scenario"
New-Item -ItemType Directory -Path $dir|Out-Null
$Host.UI.RawUI.WindowTitle='DepthLab motion sensor'
Write-Host 'Cameras off. Hold by hand. Keep cable slack and vents clear.'
Write-Host 'Start with lenses forward, normal upright. Wait for each direction.'
Start-Sleep -Seconds 5
$timer=[Diagnostics.Stopwatch]::StartNew()
$reader=Start-Process -FilePath $d -ArgumentList 'usb','--imu-motion',"`"$dir/motion.bin`"" -WindowStyle Hidden -RedirectStandardOutput "$dir/log.txt" -RedirectStandardError "$dir/error.txt" -PassThru
$poses='Normal upright, lenses forward','Point lenses at CEILING','Point lenses at FLOOR','Return to normal upright','Turn like a steering wheel until your LEFT edge is UP','Turn until your RIGHT edge is UP','Upside down, lenses forward','Return to normal upright','Turn lenses to your LEFT 90 degrees while upright','Return to normal upright'
$delay=7
if($Sides){
 $delay=10
 $poses='Normal upright, lenses forward','Raise LEFT edge straight UP. Freeze sideways.','Back to upright','Raise RIGHT edge straight UP. Freeze sideways.','Back to upright','Raise LEFT edge straight UP again. Freeze sideways.','Back to upright'
}
foreach($pose in $poses){
 if($reader.HasExited){Write-Host 'Stopped. Return to chat.';break}
 "$($timer.ElapsedMilliseconds) $pose"|Add-Content "$dir/prompts.txt"
 Write-Host "  $pose" -ForegroundColor Cyan
 Start-Sleep -Seconds $delay
}
Write-Host 'Stay still. Finishing.'
$reader.WaitForExit()
Get-Content "$dir/log.txt"
Write-Host 'Return to chat.'
Start-Sleep -Seconds 4
