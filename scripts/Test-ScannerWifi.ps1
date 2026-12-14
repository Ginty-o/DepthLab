# Requires an already saved profile. Never display the SSID or change profile settings.
$ErrorActionPreference='Stop'

$profile=@(netsh wlan show profiles interface="Wi-Fi"|ForEach-Object{if($_ -match ':\s*(Einstar2_\w+)\s*$'){$Matches[1]}})
if($profile.Count -ne 1 -or (Get-NetAdapter -Name Wi-Fi).Status -ne 'Disconnected'){throw 'Need unique saved scanner profile and idle adapter'}
1..2|ForEach-Object{
try{
netsh wlan connect name="$($profile[0])" interface="Wi-Fi"|Out-Null
Start-Sleep -Seconds 5
$info=netsh wlan show interfaces
if(!($info -match ('^\s+SSID\s+: '+[regex]::Escape($profile[0])+'\s*$'))){throw 'No scanner association'}
$info|Where-Object{$_ -match 'State|Channel|Signal|Radio type|rate \('}
Get-NetIPAddress -InterfaceAlias Wi-Fi -AddressFamily IPv4|Select-Object AddressState,PrefixLength|Format-Table

}finally{if((netsh wlan show interfaces) -match ('^\s+SSID\s+: '+[regex]::Escape($profile[0])+'\s*$')){netsh wlan disconnect interface="Wi-Fi"|Out-Null}; Start-Sleep -Seconds 2}
}
(Get-NetAdapter -Name Wi-Fi).Status
