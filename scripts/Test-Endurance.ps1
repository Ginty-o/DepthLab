param([Parameter(Mandatory)][ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Scenario,
[ValidateSet('stream15','stream900','stream1800','stream3600')][string]$Profile='stream15')
$ErrorActionPreference='Stop'
$base=Join-Path $PSScriptRoot "../local/$Scenario"
$stop="$base.stop"
if(Test-Path -LiteralPath $stop){throw 'Use fresh label'}
if([Console]::IsInputRedirected){throw "Run in an interactive console for Q cancellation"}
$previous=$env:DEPTHLAB_STOP_FILE
$env:DEPTHLAB_STOP_FILE=$stop
$Host.UI.RawUI.WindowTitle='DepthLab supervised ambient endurance'
try{
 New-Item -ItemType File -Path "$base-memory.csv" |Out-Null
 'ms,working_set,private,handles'|Add-Content "$base-memory.csv"
 Write-Host 'Cameras only. Keep vents clear. Press Q in this window to stop cleanly.'
 $next=0
 & "$PSScriptRoot/Test-Camera.ps1" -Scenario $Scenario -Profiles $Profile|ForEach-Object {
  if($_ -match '^progress_ms=(\d+)' -and [int]$Matches[1] -ge $next){
   $ms=[int]$Matches[1]
   $p=Get-Process -Name depthlab -ErrorAction SilentlyContinue|Select-Object -First 1
   if($p){"$ms,$($p.WorkingSet64),$($p.PrivateMemorySize64),$($p.HandleCount)" |Add-Content "$base-memory.csv"}
   Write-Host "$_"
   $next=$ms+9500
  }
  if($_ -match '^active_ms=' -and [Console]::KeyAvailable -and [Console]::ReadKey($true).Key -eq 'Q'){
   'stop'|Set-Content $stop
   Write-Host 'Stopping. Wait for idle verification.'
  }
  if($_ -match '^profile|^after|Error:'){Write-Host "$_"}
 }
} catch {throw "Stopped. Check log. $_"}
finally{$env:DEPTHLAB_STOP_FILE=$previous}
Start-Sleep -Seconds 5
