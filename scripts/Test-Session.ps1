$ErrorActionPreference='Stop'
$d='.\target\release\depthlab.exe'
function Assert-DepthIdle {
    $rx='shining3d|shining 3d|einscan|einstar|exstar|scanhub|scanservice|SnSyncService|Sn3DprocessManager'
    $p=Get-CimInstance Win32_Process | Where-Object { $_.Name -match $rx -or $_.ExecutablePath -match $rx }
    $s=Get-CimInstance Win32_Service | Where-Object { $_.State -eq 'Running' -and ($_.Name -match $rx -or $_.DisplayName -match $rx -or $_.PathName -match $rx) }
    if($p -or $s){throw "Close EXStar before testing"}
    if(!((& $d usb) -match 'speed: Super')){throw "No SuperSpeed scanner"}
    if((& $d usb --status) -notmatch 'Channel 0, connection state 0'){throw "Scanner busy"}
}
foreach($q in '--keys','--modes','--health','--camera-limits','--ranges'){
foreach($trial in 1,2){
Assert-DepthIdle
& $d usb $q|Out-Null
if($LASTEXITCODE){throw "Read failed"}
$t=[Diagnostics.Stopwatch]::StartNew()
$states=@()
do{
$state=& $d usb --status
if($LASTEXITCODE -or $state -notmatch 'connection state (\d+)'){throw 'Bad response'}
$states+="$($t.ElapsedMilliseconds)/$($Matches[1])"
if($Matches[1] -eq '0'){break}
Start-Sleep -Milliseconds 500
}while($t.ElapsedMilliseconds -lt 10000)
"$q,$trial,$($states -join ' ')"
if($Matches[1] -ne "0"){throw "Did not settle"}
}
}
