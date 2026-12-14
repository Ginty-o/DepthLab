param([string]$Run)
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
function Confirm-DepthStop {
    Start-Sleep -Seconds 7
    Assert-DepthIdle
    $r=& $d usb --listen 1
    if(($r -match '0 completions, 0 bytes, 0 additional').Count -ne 2){throw "Residual transfers $r"}
    "Verified idle and quiet"
}
if($Run -notmatch '^[a-zA-Z0-9_-]+$'){throw "Choose a unique run name"}
$root="local/$Run"
New-Item -ItemType Directory $root|Out-Null
foreach($test in 'ambient','texture-light-test','ir-test','ambient-end'){
 Assert-DepthIdle
 $dir="$root/$test"
 $arg=if($test -eq "ambient-end"){"--ambient"}else{"--$test"}
 "Starting $test"
 $lines=& $d usb $arg $dir
 if($LASTEXITCODE){throw "Stop series. Verify hardware."}
 $lines|Set-Content "$dir/control.txt"
 $lines[0]
 Confirm-DepthStop
 $stats=& $d inspect "$dir/ep83.bin" "$dir/images"
 if($LASTEXITCODE){throw 'Invalid frame layout'}
 $stats|Set-Content "$dir/frames.csv"
 $rows=$stats|ConvertFrom-Csv
 foreach($c in 'mono0','mono16','luma'){
 $samples=@($rows|Where-Object channel -eq $c)
 if($samples.Count -lt 4){throw "Insufficient $c frames"}
 $settled=$samples|Select-Object -Last 4
 "$c n=$($samples.Count) mean=$(($settled|Measure-Object mean -Average).Average) p99=$($settled.p99 -join ',')"
 }
}
