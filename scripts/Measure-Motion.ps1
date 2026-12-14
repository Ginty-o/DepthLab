param([Parameter(Mandatory)][string]$Path)
$ErrorActionPreference='Stop'
$rows=@(& .\target\release\depthlab.exe imu-csv $Path|ConvertFrom-Csv)
if($LASTEXITCODE -or !$rows.Count){throw "Bad capture"}
$min=1e20
$max=0.0
$peak=0.0
$prev=$null
$gap=0
$seconds=@{}
foreach($r in $rows){
    $tick=[long]$r.word0*65536+[long]$r.word1
    if($null -ne $prev -and ($tick-$prev) -notin 12,13){$gap++}
    $prev=$tick
    $acc=[Math]::Sqrt([double]$r.ax*$r.ax+[double]$r.ay*$r.ay+[double]$r.az*$r.az)
    $gyro=[Math]::Sqrt([double]$r.gx*$r.gx+[double]$r.gy*$r.gy+[double]$r.gz*$r.gz)
    $sec=[int][Math]::Floor([double]$r.packet_us/1000000)
    if(!$seconds.ContainsKey($sec)){$seconds[$sec]=0.0}
    $seconds[$sec]=[Math]::Max($seconds[$sec],$gyro)
    $min=[Math]::Min($min,$acc)
    $max=[Math]::Max($max,$acc)
    $peak=[Math]::Max($peak,$gyro)
}
"Samples $($rows.Count) elapsed_us $($rows[-1].packet_us) accel_norm $min..$max gyro_peak $peak other_tick_steps $gap"
$seconds.GetEnumerator()|Sort-Object Value -Descending|Select-Object -First 6
