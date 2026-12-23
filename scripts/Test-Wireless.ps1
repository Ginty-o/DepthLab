param([Parameter(Mandatory)][ValidateSet("laser-status","laser-dark","laser-wall","identity","cues","led","sensors","check","idle","poll","ambient","combined","white","infrared","compare","motion")][string]$Trial,[ValidatePattern("^[a-zA-Z0-9_-]+$")][string]$Scenario,[ValidateRange(2,30)][int]$Seconds=3)
$ErrorActionPreference='Stop'
$d=Join-Path $PSScriptRoot '../target/release/depthlab.exe'
$rx='shining3d|shining 3d|einscan|einstar|exstar|scanhub|scanservice|SnSyncService|Sn3DprocessManager|^depthlab'
if(Get-CimInstance Win32_Process |Where-Object {$_.Name -match $rx -or $_.ExecutablePath -match $rx}){throw "Stop other client first"}
if(Get-CimInstance Win32_Service|Where-Object {$_.State -eq 'Running' -and ($_.Name -match $rx -or $_.PathName -match $rx)}){throw "Vendor service active"}
if(!((& $d usb) -match 'No USB 2207:2001') -or $LASTEXITCODE){throw "Check USB absence"}
$w=netsh wlan show interfaces
if(!($w -match '^\s+SSID\s+:\s*Einstar2_\w+\s*$')){throw "Scanner Wi-Fi required"}
if(!(Get-NetIPAddress -InterfaceAlias Wi-Fi -AddressFamily IPv4|Where-Object {$_.IPAddress -like '192.168.42.*' -and $_.AddressState -eq 'Preferred'})){throw 'Wrong interface'}
if(Get-NetTCPConnection -RemoteAddress '192.168.42.3' -State Established -ErrorAction SilentlyContinue){throw 'Scanner link busy'}
if($Trial -eq 'sensors'){
 if(!$Scenario){throw 'Fresh scenario label required'}
 & $d record-sensors wifi $Seconds --monitor-fan (Join-Path $PSScriptRoot "../local/$Scenario.dlfr")
}elseif($Trial -in @("compare" ,"motion")){
 if(!$Scenario){throw "USB comparison directory or fresh IMU label required"}
 $suffix=if($Trial -eq "motion"){".bin"}else{""}
 & $d wireless $Trial (Join-Path $PSScriptRoot "../local/$Scenario$suffix")
}elseif($Trial -in @("ambient","combined","white","infrared","laser-dark","laser-wall")){
 if(!$Scenario){throw 'Fresh scenario label required'}
 & $d wireless $Trial --monitor-fan (Join-Path $PSScriptRoot "../local/$Scenario.bin")
}else{& $d wireless $Trial}
if($LASTEXITCODE){throw 'Wireless test did not pass'}
