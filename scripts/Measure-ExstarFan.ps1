param([Parameter(Mandatory)][string]$LogDirectory)
$ErrorActionPreference='Stop'
# Only aggregate TX2 command counts. Never copy raw log content.
foreach($file in Get-ChildItem -LiteralPath $LogDirectory -Filter 'SnSyncService*.txt'){
    $inside=$false
    $row=[ordered]@{Session=$file.BaseName.Split('_')[-3];Starts=0;Ends=0;Frames=0;Usb=0;Tcp=0;During=0;CameraWrites=0;FanReads=0;FanWrites=0;FanWritesDuring=0}
    foreach($line in [IO.File]::ReadLines($file.FullName)){
        if($line -match 'CaptureThread::beginScan .*enter'){$inside=$true;$row.Starts++}
        if($line -match 'CaptureThread::endScan .*end\.'){ $inside=$false;$row.Ends++ }
        if($line.Contains('pkt_type=') -and $line.Contains('m_triggerMode=')){$row.Frames++}
        if($line -match 'TX2ScanPlugin:: (HID Senddata "30|(?:concurrentCtrlIO)?TCP Send CMD Success,CMD= "(?:fa)?)03([a-f0-9]{2})([a-f0-9]{2})'){
            if($Matches[1].StartsWith('HID')){$row.Usb++}else{$row.Tcp++}
            if($inside){$row.During++}
            $write=$Matches[2] -eq '10'
            $id=$Matches[3]
            if($write -and $id -in '11','12','13'){$row.CameraWrites++}
            if($id -in '50','51'){
                if($write){$row.FanWrites++;if($inside){$row.FanWritesDuring++}}
                elseif($Matches[2] -eq '03'){$row.FanReads++}
            }
        }
    }
    [pscustomobject]$row
}
