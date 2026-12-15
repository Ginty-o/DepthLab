# EXStar calibration observation

DepthLab stays off USB while the owner operates EXStar. The vendor controls the scanner and its cooling. Use the matching board and normal prompts. A vendor calibration can update stored parameters. A local snapshot records host evidence only. It is not a device backup.

## Compare local calibration trees

Use the calibrationFilePath reported for this installation. Before opening EXStar, copy that directory to a fresh private directory under local. After completion use another fresh destination. Avoid overwriting the vendor tree. Keep the captures, device identifiers and logs out of Git.

~~~powershell
./scripts/Compare-Calibration.ps1 -Before local/run-before -After local/run-after |
    Where-Object Change -ne 'Same'
~~~

The offline script compares SHA-256 and last-write times by relative file name. Compare on stable copies. EXStar may update a timestamp without changing the data. Review UI, scanservice and SnSyncService logs by wall-clock time. Distinguish settings read during connection from calculation, save, device transfer and post-calibration reload. A log of a successful send alone cannot establish retention after reboot.

## Interpreting camera files

The E49 cache includes readable LeftCCF, RightCCF and TexCCF text with fc, cc, alpha, kc, T, R and error. For an internal consistency check, reshape each R row-major and compute the distance between the two centers given by minus transpose(R) times T. Compare against the scalar in BaseLine.txt. This does not establish the sensor-to-packet mapping, units, physical accuracy or suitability of a particular calibration for a given capture mode. Keep the native frame orientation and skipped header row in mind.

## E49 observations

The 184-byte LeftCCF_bin.txt, RightCCF_bin.txt and TexCCF_bin.txt files contain 23 little-endian doubles. Observed zero-based slots 0–1 focal lengths, 2–3 principal point, 4 alpha, 5–9 distortion, 10–12 translation, 13–21 row-major rotation and 22 an apparent fit statistic. Do not apply this layout to 256-byte ROI files. The normal text CCF copies did not track the updated geometry. E82 correction — the updated BaseLine.txt Origin scalar matches the pre-run pair and the No All scalar matches the post-run binary pair. See [board validation](board.md). Keep both snapshots, do not mix generations. No claim about which file firmware uses.

Observed white balance exchange in hex, with transport padding omitted. These are offline log observations. DepthLab did not send these operations.

- Read 30 03 03 81 06 10 9d
- First reply 03 03 81 0a 00 10 73 80 69 fd
- Second reply 03 03 81 0a 00 10 71 80 69 fb

The vendor logged RGB bytes 115/128/105 then 113/128/105, consistent with R and B divided by 64 for readback. Both green gains stayed at 1 with byte 128. Independent green control, exact rounding rules and persistence remain untested. The float file and quantized live readback are distinct. A separate vendor save reported success.

## E51 · Stored and live gains

DepthLab can read the previously saved four floats independently over USB while idle. The E49 device read returned a fixed 24-byte Base64 field containing 16 bytes, four positive finite little-endian floats. The live camera uses three quantized bytes. Neither the observed registers nor the host file is a substitute for the other. The E51 live write trials use only this unit's observed values. No persistent writer is implemented.

For a future recalibration follow the matching EINSTAR 2 Hub sequence observed in E49. Use the matching factory board, reflective-dot recognition and guided poses first, then the separate calibrated white reference card step. Preserve snapshots and compare both saved and live results. The printed chart is for response tests only. No recalibration was needed for E51.
