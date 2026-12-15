param([Parameter(Mandatory)][ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Scenario,
[ValidateRange(30,600)][int]$Seconds=240)
$ErrorActionPreference='Stop'
$path=Join-Path $PSScriptRoot "../local/$Scenario.csv"
New-Item -ItemType File -Path $path|Out-Null
'elapsed_s,associated,signal_pct,receive_mbps,send_mbps,service_connections'|Add-Content $path
$timer=[Diagnostics.Stopwatch]::StartNew()
$Host.UI.RawUI.WindowTitle='DepthLab wireless walk'
Write-Host 'Keep scanner ON, no preview. Take it to the planned location, pause there, then return.'
while($timer.Elapsed.TotalSeconds -lt $Seconds){
 $info=netsh wlan show interfaces
 $ok=[int][bool]($info -match '^\s+SSID\s+:\s*Einstar2_\w+\s*$')
 $r=$null;$s=$null;$v=$null;$links=0
 if($ok){
  foreach($line in $info){
   if($line -match '^\s+Signal\s+:\s*(\d+)'){$v=$Matches[1]}
   if($line -match '^\s+Receive rate .*:\s*([\d.]+)'){$r=$Matches[1]}
   if($line -match '^\s+Transmit rate .*:\s*([\d.]+)'){$s=$Matches[1]}
  }
  $ip=(Get-NetIPAddress -InterfaceAlias Wi-Fi -AddressFamily IPv4 -ErrorAction SilentlyContinue).IPAddress
  $sync=(Get-Process SnSyncService -ErrorAction SilentlyContinue).Id
  if($ip -and $sync){$links=@(Get-NetTCPConnection -OwningProcess $sync -State Established -ErrorAction SilentlyContinue|Where-Object LocalAddress -in $ip).Count}
 }
 $sec=[math]::Round($timer.Elapsed.TotalSeconds,1)
 "$sec,$ok,$v,$r,$s,$links"|Add-Content $path
 Write-Host "$sec s  Signal $v %  Link $r / $s Mbps  Hub connections $links"
 if(Test-Path "$path.stop"){break}
 Start-Sleep -Seconds 2
}
Write-Host 'Finished'
