param(
    [Parameter(Mandatory)][string]$Before,
    [Parameter(Mandatory)][string]$After
)
# Compare private EXStar calibration trees offline. Never print file contents or full paths.
$ErrorActionPreference='Stop'
function Get-CalibrationInventory([string]$Root) {
    $folder=Get-Item -LiteralPath $Root
    if (!$folder.PSIsContainer) { throw 'Expected a calibration directory' }
    $inventory=@{}
    foreach ($file in Get-ChildItem -LiteralPath $folder.FullName -Recurse -File) {
        $relative=$file.FullName.Substring($folder.FullName.TrimEnd('\','/').Length+1)
        $inventory[$relative]=@{
            Digest=(Get-FileHash -LiteralPath $file.FullName -Algorithm SHA256).Hash
            Stamp=$file.LastWriteTimeUtc.Ticks
        }
    }
    return $inventory
}
$left=Get-CalibrationInventory $Before
$right=Get-CalibrationInventory $After
foreach ($name in @($left.Keys)+@($right.Keys) | Sort-Object -Unique) {
    $change=if (!$left.ContainsKey($name)) {'Added'}
        elseif (!$right.ContainsKey($name)) {'Removed'}
        elseif ($left[$name].Digest -ne $right[$name].Digest) {'Changed'}
        elseif ($left[$name].Stamp -ne $right[$name].Stamp) {'TimestampOnly'}
        else {'Same'}
    [pscustomobject]@{File=$name;Change=$change}
}
