param(
 [Parameter(Mandatory)][ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Scenario,
 [ValidateRange(3,120)][int]$Seconds=60,
 [switch]$Resume,
 [switch]$UntilDone,
 [switch]$WhiteCheck,
 [switch]$SteadyWhite,
 [string]$Profile=(Join-Path $PSScriptRoot '../local/e49/after/FAST')
)
$ErrorActionPreference='Stop'
. "$PSScriptRoot/Assert-DepthLabLink.ps1"
if($SteadyWhite -and $WhiteCheck){throw 'Choose only one lighting mode'}
Assert-DepthLabLink
if(Get-Process depthlab,depthlab-guide -ErrorAction SilentlyContinue){throw 'A client is running'}
$d=Join-Path $PSScriptRoot '../target/release/depthlab.exe'
$g=Join-Path $PSScriptRoot '../target/release/depthlab-guide.exe'
$out=Join-Path $PSScriptRoot "../local/$Scenario"
$mode='live'
$log="$out.log"
if($Resume){
    $mode='resume'
    $log="$out-resume-$([guid]::NewGuid()).log"
    & $g validate-session $Profile $out
    if($LASTEXITCODE){throw 'Session cannot resume'}
} elseif((Test-Path $out) -or (Test-Path "$out.log")){throw 'Choose a fresh session label'}
if(!((& $d usb --status) -match 'Channel 0, connection state 0')){throw 'USB must be idle'}
$duration=if($UntilDone){'until-done'}else{"$Seconds"}
$options=@()
if($WhiteCheck){$options+='--white-check'}
if($SteadyWhite){$options+='--steady-white'}
& $g $mode $Profile $out $duration --monitor-fan @options | Tee-Object $log
if($LASTEXITCODE){throw 'Guide failed. Check scanner status.'}
& $d usb --status
& $d usb --listen 1
