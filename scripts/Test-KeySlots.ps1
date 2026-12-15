param([Parameter(Mandatory)][ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Scenario,[switch]$PairRetest)
$ErrorActionPreference='Stop'
. "$PSScriptRoot/Assert-DepthLabLink.ps1"
$d=Join-Path $PSScriptRoot '../target/release/depthlab.exe'
$dir=Join-Path $PSScriptRoot "../local/$Scenario"
New-Item -ItemType Directory -Path $dir|Out-Null
$Host.UI.RawUI.WindowTitle='DepthLab button test'
function Show-Instruction([string]$Label,[int]$Seconds) {
 if($reader.HasExited){throw 'Reader exited'}
 "$($timer.ElapsedMilliseconds) $Label"|Add-Content "$dir/prompts$round.txt"
 Write-Host "  $Label" -ForegroundColor Cyan
 Start-Sleep -Seconds $Seconds
}
try{
 Assert-DepthLabLink
 Write-Host 'Follow each NEW line. Never press Power. Starting in 6 seconds.'
 Start-Sleep -Seconds 6
 $rounds=if($PairRetest){3}else{1,2}
 foreach($round in $rounds){
  $timer=[Diagnostics.Stopwatch]::StartNew()
  $reader=Start-Process -FilePath $d -ArgumentList 'usb','--watch-keys' -WindowStyle Hidden -RedirectStandardOutput "$dir/keys$round.txt" -RedirectStandardError "$dir/errors$round.txt" -PassThru
  Show-Instruction "Round $round. Leave buttons released" 3
  if($PairRetest){
   foreach($pair in 'PLUS and MINUS','SCAN and MINUS','SCAN and PLUS','SCAN and PLUS','SCAN and MINUS','PLUS and MINUS'){
    Show-Instruction "Hold $pair together until RELEASE" 5
    Show-Instruction 'RELEASE' 4
   }
  }elseif($round -eq 1){
   foreach($k in 'SCAN','PLUS','MINUS'){
    Show-Instruction "Tap $k once" 4
    Show-Instruction "Double tap $k quickly" 4
    Show-Instruction "Hold $k until RELEASE" 2
    Show-Instruction 'RELEASE' 4
   }
   foreach($pair in 'SCAN and PLUS','SCAN and MINUS','PLUS and MINUS'){Show-Instruction "Tap $pair together" 5}
  }else{
   foreach($k in 'MINUS','PLUS','SCAN'){
    Show-Instruction "Hold $k until RELEASE" 5
    Show-Instruction 'RELEASE' 4
   }
   foreach($pair in 'PLUS and MINUS','SCAN and MINUS','SCAN and PLUS'){
    Show-Instruction "Hold $pair together until RELEASE" 2
    Show-Instruction 'RELEASE' 4
   }
  }
  Write-Host 'Rest. Waiting for reader to finish.'
  $reader.WaitForExit()
  if($reader.ExitCode){throw 'Reader failed'}
 }
 Write-Host 'Done. Return to chat.'
}catch{Write-Host "Stopped $_";"$_"|Add-Content "$dir/error.txt"}
Start-Sleep -Seconds 5
