param([Parameter(Mandatory)][string]$Root)
$ErrorActionPreference = 'Stop'
foreach ($trial in 'ambient','texture-light-test','ir-test','ambient-end') {
    $rows = Import-Csv -LiteralPath (Join-Path $Root "$trial/frames.csv")
    foreach ($channel in 'mono0','mono16','luma') {
        $samples = @($rows | Where-Object channel -eq $channel)
        if ($samples.Count -lt 4) { throw "Insufficient samples for $channel in $trial" }
        $gaps = 0
        $counter = 0
        for ($i=1; $i -lt $samples.Count; $i++) {
            if ([long]$samples[$i].id - [long]$samples[$i-1].id -ne 1) { $gaps++ }
            if (([long]$samples[$i].counter - [long]$samples[$i-1].counter) -notin 499,500,501) { $counter++ }
        }
        $settled = $samples | Select-Object -Last 4
        [pscustomobject]@{
            Trial = $trial
            Channel = $channel
            Complete = $samples.Count
            Mean = [math]::Round(($settled | Measure-Object mean -Average).Average,3)
            Peak = ($settled | Measure-Object peak -Maximum).Maximum
            Black = @($samples | Where-Object nonzero -eq 0).Count
            IdBreaks = $gaps
            OtherSteps = $counter
        }
    }
}
