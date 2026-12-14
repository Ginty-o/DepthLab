function Assert-DepthLabLink {
    $d = Join-Path $PSScriptRoot "../target/release/depthlab.exe"

    $rx='shining3d|shining 3d|einscan|einstar|exstar|scanhub|scanservice|SnSyncService|Sn3DprocessManager'
    $p=Get-CimInstance Win32_Process | Where-Object { $_.Name -match $rx -or $_.ExecutablePath -match $rx }
    $s=Get-CimInstance Win32_Service | Where-Object { $_.State -eq 'Running' -and ($_.Name -match $rx -or $_.DisplayName -match $rx -or $_.PathName -match $rx) }
    if($p -or $s){throw "Close EXStar before testing"}
    if(!((& $d usb) -match 'speed: Super')){throw "No SuperSpeed scanner"}
}
