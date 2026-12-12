[CmdletBinding()]
param(
    [string]$Port,
    [switch]$ListPorts,
    [string]$InputFile,
    [string]$LogPath
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

function Test-TofInteger($Value, [double]$Minimum, [double]$Maximum) {
    if ($null -eq $Value -or $Value -is [bool] -or $Value -is [string]) { return $false }
    if ($Value -isnot [ValueType]) { return $false }
    $number = [double]$Value
    return $number -ge $Minimum -and $number -le $Maximum -and [math]::Floor($number) -eq $number
}

function ConvertFrom-TofLine([string]$Line) {
    try { $frame = ConvertFrom-Json -InputObject $Line -ErrorAction Stop } catch { return }
    if ($null -eq $frame -or !$frame.PSObject.Properties['v'] -or !(Test-TofInteger $frame.v 1 1) -or
        !$frame.PSObject.Properties['ms'] -or !(Test-TofInteger $frame.ms 0 4294967295)) { return }
    $live = $null -ne $frame.PSObject.Properties['vl_live']
    if ($live) { $ranges = $frame.vl_live; $width = 6; $source = 'vl_live' }
    elseif ($frame.PSObject.Properties['vl']) { $ranges = $frame.vl; $width = 5; $source = 'vl' }
    else { return } # PID/route/trace packets are not new ToF readings.
    if ($ranges -isnot [array] -or $ranges.Count -ne 4) { return }
    foreach ($r in $ranges) {
        if ($r -isnot [array] -or $r.Count -ne $width) { return }
        if (!(Test-TofInteger $r[0] 0 1) -or !(Test-TofInteger $r[1] 0 $r[0]) -or
            !(Test-TofInteger $r[2] 0 65535)) { return }
        if ($live) {
            if (!(Test-TofInteger $r[3] 0 255) -or !(Test-TofInteger $r[4] 0 65535) -or
                !(Test-TofInteger $r[5] 0 4294967295)) { return }
        } elseif (!(Test-TofInteger $r[3] -2147483648 2147483647) -or
                  !(Test-TofInteger $r[4] 0 255)) { return }
    }
    $rows = for ($i = 0; $i -lt 4; $i++) {
        $r = $ranges[$i]
        $status = if ($live) { $r[3] } else { $r[4] }
        $valid = $r[0] -eq 1 -and $r[1] -eq 1 -and $status -eq 0
        if ($live -and $r[5] -eq 0) { $valid = $false }
        $state = if (!$r[0]) { 'NOT_READY' } elseif ($valid) { 'OK' } else {
            switch ($status) {
                0 { 'INVALID (no current measurement)' }
                1 { 'SigmaFail (uncertainty)' }
                2 { 'SignalFail (signal threshold)' }
                3 { 'MinRangeFail (too close)' }
                4 { 'PhaseFail' }
                5 { 'HardwareFail' }
                255 { 'No sample / API error' }
                default { 'Invalid range' }
            }
        }
        if ($live -and $r[5] -eq 0 -and $r[0]) { $state = 'NO_SAMPLE' }
        if ($live -and $valid -and $r[4] -gt 2000) { $state = 'STALE (last valid sample)' }
        [pscustomobject]@{
            Sensor = 'J' + ($i + 4)
            Distance = if ($valid) { [string]$r[2] } else { '--' }
            State = $state
            Range = $status
            Init = if ($live) { '?' } else { [string]$r[3] }
            Age = if ($live) { [string]$r[4] } else { '?' }
            Samples = if ($live) { [string]$r[5] } else { '?' }
        }
    }
    [pscustomobject]@{ Milliseconds = $frame.ms; Source = $source; Rows = $rows }
}

function Write-TofFrame($Frame) {
    Write-Output ("MCU={0} ms | {1}" -f $Frame.Milliseconds, $Frame.Source)
    Write-Output 'Sensor   mm     range  init  age_ms  samples  state'
    foreach ($r in $Frame.Rows) {
        Write-Output ('{0,-6} {1,6} {2,6} {3,5} {4,7} {5,8}  {6}' -f
            $r.Sensor, $r.Distance, $r.Range, $r.Init, $r.Age, $r.Samples, $r.State)
    }
    Write-Output ''
}

if (($ListPorts -and ($Port -or $InputFile)) -or ($InputFile -and ($Port -or $LogPath))) {
    throw 'Choose -ListPorts, -InputFile, or -Port (with optional -LogPath).'
}

# Offline replay returns before constructing or opening any serial port.
if ($InputFile) {
    $count = 0
    foreach ($line in [IO.File]::ReadLines((Resolve-Path -LiteralPath $InputFile).Path)) {
        $frame = ConvertFrom-TofLine $line
        if ($null -ne $frame) { Write-TofFrame $frame; $count++ }
    }
    if (!$count) { throw 'No valid vl / vl_live telemetry frames in this file.' }
    return
}

$ports = @([IO.Ports.SerialPort]::GetPortNames() | Sort-Object)
if ($ListPorts) { $ports; return }
if (!$Port) {
    Write-Host ('Available ports: ' + ($ports -join ', '))
    $Port = Read-Host 'Bluetooth outgoing COM port (example COM7)'
}
$Port = $Port.Trim().ToUpperInvariant()
if ($Port -notmatch '^COM[1-9][0-9]*$') { throw 'Use a Windows port name such as COM7.' }
if (!$LogPath) {
    $repo = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
    $LogPath = Join-Path $repo ('build\tof-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff') + '.jsonl')
}
$logFile = [IO.Path]::GetFullPath($LogPath)
$null = [IO.Directory]::CreateDirectory([IO.Path]::GetDirectoryName($logFile))
if (Test-Path -LiteralPath $logFile) { throw 'Log file already exists; choose another -LogPath.' }
$serial = [IO.Ports.SerialPort]::new($Port, 9600, [IO.Ports.Parity]::None, 8, [IO.Ports.StopBits]::One)
$serial.Handshake = [IO.Ports.Handshake]::None
$serial.DtrEnable = $false
$serial.RtsEnable = $false
$writer = $null
try {
    try { $serial.Open() } catch {
        throw "Cannot open $Port. Disconnect the web Serial connection and other terminals; check the Bluetooth outgoing port. $($_.Exception.Message)"
    }
    $writer = [IO.StreamWriter]::new($logFile, $false, [Text.UTF8Encoding]::new($false))
    $writer.AutoFlush = $true
    Write-Host "READ ONLY: $Port, 9600 8N1. No commands sent. Ctrl+C to close."
    Write-Host 'At rest in manual mode, expect one ToF frame about every 3 seconds.'
    Write-Host 'mm=-- means invalid; ? means the field is absent from this packet.'
    Write-Host "Raw ToF JSONL log: $logFile"
    $buffer = ''
    $watch = [Diagnostics.Stopwatch]::StartNew()
    $lastFrame = 0L
    while ($true) {
        $buffer += $serial.ReadExisting()
        $end = $buffer.IndexOf("`n")
        while ($end -ge 0) {
            $line = $buffer.Substring(0, $end).Trim()
            $buffer = $buffer.Substring($end + 1)
            $frame = ConvertFrom-TofLine $line
            if ($null -ne $frame) {
                $writer.WriteLine($line)
                Write-TofFrame $frame
                $lastFrame = $watch.ElapsedMilliseconds
            }
            $end = $buffer.IndexOf("`n")
        }
        if ($buffer.Length -gt 16384) { $buffer = ''; Write-Warning 'Oversized/incomplete serial line discarded.' }
        if ($watch.ElapsedMilliseconds - $lastFrame -ge 8000) {
            Write-Warning 'No ToF frame for 8 seconds. Keep the car stopped in manual mode; check the selected COM port and firmware.'
            $lastFrame = $watch.ElapsedMilliseconds
        }
        Start-Sleep -Milliseconds 50
    }
} finally {
    if ($null -ne $writer) { $writer.Dispose() }
    if ($serial.IsOpen) { $serial.Close() }
    $serial.Dispose()
}
