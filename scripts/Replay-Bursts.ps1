$d=Join-Path $PSScriptRoot '../target/release/depthlab.exe'
$base=Join-Path $PSScriptRoot '../local'
Get-ChildItem $base -Filter ep83.bin -Recurse -File | ForEach-Object {
 $msg = & $d verify-burst $_.FullName 2>&1
 [pscustomobject]@{Capture=[IO.Path]::GetRelativePath($base,$_.Directory.FullName);Pass=($LASTEXITCODE -eq 0);Result=($msg -join ' ')}
}
