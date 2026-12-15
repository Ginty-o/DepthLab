param([Parameter(Mandatory)][ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Scenario)
$ErrorActionPreference="Stop"
. "$PSScriptRoot/Assert-DepthLabLink.ps1"
$d=Join-Path $PSScriptRoot '../target/release/depthlab.exe'
$log=Join-Path $PSScriptRoot "../local/$Scenario.txt"
New-Item -ItemType File -Path $log|Out-Null
Assert-DepthLabLink
$start=Get-Date
$Host.UI.RawUI.WindowTitle='DepthLab sleep observation'
Write-Host 'Use Windows Sleep now. Wake after 20 seconds. Leave USB connected.'
$last=$start
for($k=0;$k -lt 90;$k++){
 $now=Get-Date
 $gap=($now-$last).TotalSeconds
 if($gap -gt 9){
   "gap=$gap"|Add-Content $log
   break
 }
 $last=$now
 $v=& $d usb --status 2>&1
 "$($now.ToString('o')) $v"|Add-Content $log
 Start-Sleep -Seconds 2
}
Start-Sleep -Seconds 7
& $d usb |Where-Object {$_ -match 'speed:|No USB'}|Add-Content $log
$events=Get-WinEvent -FilterHashtable @{LogName='System';ProviderName='Microsoft-Windows-Kernel-Power';Id=42,107;StartTime=$start} -ErrorAction SilentlyContinue
foreach($e in $events){"kernel=$($e.Id) time=$($e.TimeCreated.ToString('o'))"|Add-Content $log}
'finished'|Add-Content $log
Write-Host 'Return to chat.'
Start-Sleep -Seconds 4
