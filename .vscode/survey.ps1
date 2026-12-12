# Reads the survey run's block check from flash over ST-LINK (HOTPLUG: no reset).
param([string]$CubeIdePluginsPath = 'C:\ST', [string]$File)
$ErrorActionPreference = 'Stop'
$length = 108 # magic, hash, 5 blocks of 20 bytes (App/Control/survey_check.h)
if (-not $File) {
    $programmer = Get-ChildItem $CubeIdePluginsPath -Recurse -Filter STM32_Programmer_CLI.exe | Select-Object -First 1
    if (-not $programmer) { throw 'STM32_Programmer_CLI.exe not found' }
    $File = Join-Path ([IO.Path]::GetTempPath()) 'robot_survey_check.bin'
    & $programmer.FullName -c port=SWD mode=HOTPLUG -u 0x08004800 $length $File
    if ($LASTEXITCODE -ne 0) { throw "Read failed ($LASTEXITCODE)" }
}
$data = [IO.File]::ReadAllBytes($File)
if ($data.Length -lt $length -or [BitConverter]::ToUInt32($data, 0) -ne 0x4B430101) {
    throw 'No block check in flash: run the survey to the finish first.'
}
[uint64]$hash = 2166136261
for ($i = 8; $i -lt $length; $i++) { $hash = (($hash -bxor $data[$i]) * 16777619) % 4294967296 }
if ($hash -ne [BitConverter]::ToUInt32($data, 4)) { throw 'Block check is damaged (hash mismatch).' }
$blocks = '(85,100)', '(125,85)', '(145,45)', '(145,15)', '(175,25)'
for ($i = 0; $i -lt 5; $i++) {
    $at = 8 + 20 * $i
    $row = [ordered]@{ block = $blocks[$i] }
    foreach ($axis in 0, 1) {
        $name = @('x', 'y')[$axis]
        $n = [BitConverter]::ToUInt16($data, $at + 16 + 2 * $axis)
        $mean = '-'; $range = '-'
        if ($n) {
            $mean = [math]::Round([BitConverter]::ToInt32($data, $at + 4 * $axis) / $n, 1)
            $range = '{0}..{1}' -f [BitConverter]::ToInt16($data, $at + 8 + 2 * $axis), [BitConverter]::ToInt16($data, $at + 12 + 2 * $axis)
        }
        $row["d${name}_mm"] = $mean
        $row["${name}_range"] = $range
        $row["${name}_n"] = $n
    }
    [pscustomobject]$row
}
