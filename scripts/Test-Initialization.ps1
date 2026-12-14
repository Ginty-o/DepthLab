param([Parameter(Mandatory)][string]$Scenario,[switch]$EarlyStop,[switch]$FromQuery,[switch]$ReturnFromWifi)
$ErrorActionPreference='Stop'
$d='.\target\release\depthlab.exe'
if($Scenario -notmatch '^[a-zA-Z0-9_-]+$'){throw "Use a unique short scenario name"}
$path="local/init-$Scenario.txt"
New-Item -ItemType Directory -Force local|Out-Null
New-Item -ItemType File -Path $path -ErrorAction Stop|Out-Null
function Assert-DepthLabLink {

    $rx='shining3d|shining 3d|einscan|einstar|exstar|scanhub|scanservice|SnSyncService|Sn3DprocessManager'
    $p=Get-CimInstance Win32_Process | Where-Object { $_.Name -match $rx -or $_.ExecutablePath -match $rx }
    $s=Get-CimInstance Win32_Service | Where-Object { $_.State -eq 'Running' -and ($_.Name -match $rx -or $_.DisplayName -match $rx -or $_.PathName -match $rx) }
    if($p -or $s){throw "Close EXStar before testing"}
    if(!((& $d usb) -match 'speed: Super')){throw "No SuperSpeed scanner"}
}
Assert-DepthLabLink
if($ReturnFromWifi){
    if((Get-NetAdapter -Name Wi-Fi).Status -ne 'Disconnected'){throw "Disconnect scanner Wi-Fi first"}
    & $d usb --select-usb | Tee-Object -FilePath $path -Append
    if($LASTEXITCODE){throw "Wired selection failed"}
    Assert-DepthLabLink
}
if($FromQuery){
    & $d usb --health | Out-Null
    if($LASTEXITCODE){throw "Health query failed"}
}
$steps=@('--init-check')
if($EarlyStop){$steps+='--early-stop'}
$steps+='--init-check'
foreach($step in $steps){
    Assert-DepthLabLink
    $msg=& $d usb $step 2>&1
    $code=$LASTEXITCODE
    "$(Get-Date -Format s) $Scenario $step $msg"|Tee-Object -FilePath $path -Append
    if($code){throw "Initialization check failed"}
}
