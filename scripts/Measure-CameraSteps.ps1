param([Parameter(Mandatory)][string]$Path)
# Offline. Report every frame including failed strict timing trials.
$ErrorActionPreference='Stop'
$lines=Get-Content -LiteralPath $Path
$frames=$lines | Where-Object {$_ -like 'frame,*'} |
    ConvertFrom-Csv -Header tag,offset,channel,id,tick,mean,spatial_sd
$left=@($frames | Where-Object channel -eq 'mono0')
if(!$left.Count){throw 'No mono reference'}
$commands=foreach($line in $lines){
    if($line -match '^change ms=(\d+) offset=(\d+) op=(\d+) selector=(\d+) value=(\d+)'){
        [pscustomobject]@{ms=$Matches[1];offset=[long]$Matches[2];value=$Matches[5]}
    }
}
$previous=@{}
foreach($f in $frames){
    $delta=$null
    $gap=$null
    if($previous.ContainsKey($f.channel)){
        $prior=$previous[$f.channel]
        $delta=([long]$f.tick-[long]$prior.tick) -band 4294967295L
        $gap=([long]$f.id-[long]$prior.id) -band 4294967295L
    }
    $previous[$f.channel]=$f
    $phase=$null
    foreach($m in $left){
        $d=(([long]$f.tick-[long]$m.tick+2147483648L) -band 4294967295L)-2147483648L
        if($null -eq $phase -or [math]::Abs($d) -lt [math]::Abs($phase)){$phase=$d}
    }
    $last=$null
    foreach($cmd in $commands){
        if($cmd.offset -le [long]$f.offset){$last=$cmd}
    }
    [pscustomobject]@{
        test=[IO.Path]::GetFileNameWithoutExtension($Path)
        channel=$f.channel;id=$f.id;tick=$f.tick;offset=$f.offset
        mean=$f.mean;spatial_sd=$f.spatial_sd;interval=$delta;id_step=$gap
        nearest_mono_delta=$phase;last_write_ms=$last.ms;last_write_value=$last.value
    }
}
