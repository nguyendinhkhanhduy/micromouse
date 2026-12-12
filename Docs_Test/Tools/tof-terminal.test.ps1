$ErrorActionPreference = 'Stop'
$monitor = Join-Path $PSScriptRoot 'tof-terminal.ps1'
$fixture = Join-Path ([IO.Path]::GetTempPath()) ([IO.Path]::GetRandomFileName() + '.jsonl')
function Assert-Tof($Condition, [string]$Message) { if (!$Condition) { throw $Message } }
function Json-Tof($Frame) { ConvertTo-Json -InputObject $Frame -Depth 8 -Compress }
try {
    $lines = @(
        'broken JSON',
        (Json-Tof @{v=1;ms=1;pid=@(0,0,0)}),
        (Json-Tof @{v=1;ms=1000;vl=@(@(1,1,240,0,0),@(1,0,999,0,2),@(0,0,0,-7,255),@(1,1,320,0,0))}),
        (Json-Tof @{v=1;ms=4000;vl=@(@(1,1,241,0,0),@(1,1,260,0,0),@(1,1,300,0,0),@(1,1,321,0,0))}),
        (Json-Tof @{v=1;ms=4500;vl_live=@(@(1,1,240,0,0,5),@(1,1,260,0,2400,6),@(1,1,300,0,0,0),@(1,1,321,4,0,5))}),
        (Json-Tof @{v=1;ms=5000;vl=@(@(1,1,111.5,0,0),@(1,1,260,0,0),@(1,1,300,0,0),@(1,1,321,0,0))}),
        (Json-Tof @{v=1;ms=5100;vl=@(@(0,1,111,0,0),@(1,1,260,0,0),@(1,1,300,0,0),@(1,1,321,0,0))}),
        (Json-Tof @{v=1;ms=5200;vl=@(@(1,1,'111',0,0),@(1,1,260,0,0),@(1,1,300,0,0),@(1,1,321,0,0))}),
        (Json-Tof @{v=1;ms=5300;vl_live=@(@(1,1,111,0,-1,8),@(1,1,260,0,0,8),@(1,1,300,0,0,8),@(1,1,321,0,0,8))}),
        (Json-Tof @{v=2;ms=5400;vl=@(@(1,1,111,0,0),@(1,1,260,0,0),@(1,1,300,0,0),@(1,1,321,0,0))})
    )
    [IO.File]::WriteAllLines($fixture, [string[]]$lines, [Text.UTF8Encoding]::new($false))
    $output = (& $monitor -InputFile $fixture) -join "`n"
    Assert-Tof (([regex]::Matches($output,'MCU=')).Count -eq 3) 'Expected exactly three valid ToF packets.'
    Assert-Tof ($output -match '(?m)^J5\s+--\s+2\s+0\s+\?\s+\?\s+SignalFail') 'J5 must hide retained 999 mm on an invalid read.'
    Assert-Tof ($output -notmatch '\b999\b') 'Invalid retained distance leaked into output.'
    Assert-Tof ($output -match '(?m)^J6\s+--\s+255\s+-7\s+\?\s+\?\s+NOT_READY') 'Init failure must remain visible.'
    Assert-Tof ($output -match '(?m)^J5\s+260\s+0\s+0\s+\?\s+\?\s+OK') 'J5 recovery must replace the failed measurement.'
    Assert-Tof ($output -match '(?m)^J5\s+260\s+0\s+\?\s+2400\s+6\s+STALE') 'A stale sample must be identified.'
    Assert-Tof ($output -match '(?m)^J6\s+--\s+0\s+\?\s+0\s+0\s+NO_SAMPLE') 'Zero samples cannot produce a live measurement.'
    Assert-Tof ($output -match '(?m)^J7\s+--\s+4\s+\?\s+0\s+5\s+PhaseFail') 'Nonzero range status cannot be reported OK.'
    [IO.File]::WriteAllText($fixture, '{"v":1,"ms":1,"pid":[]}', [Text.UTF8Encoding]::new($false))
    $rejected = $false
    try { & $monitor -InputFile $fixture | Out-Null } catch { $rejected = $_.Exception.Message -like 'No valid vl*' }
    Assert-Tof $rejected 'A file without ToF data must be rejected without opening a serial port.'
    $tasksPath = Join-Path (Split-Path -Parent (Split-Path -Parent $PSScriptRoot)) '.vscode\tasks.json'
    $tasks = Get-Content -LiteralPath $tasksPath -Raw | ConvertFrom-Json
    Assert-Tof (@($tasks.tasks | Where-Object label -eq 'ToF: Xem J4-J7 tren terminal').Count -eq 1) 'VS Code task is missing.'
    Write-Output 'PASS: offline ToF parsing, J5 failure/recovery, stale/no-sample data, invalid schema rejection, and VS Code task. No COM opened.'
} finally {
    if (Test-Path -LiteralPath $fixture) { Remove-Item -LiteralPath $fixture }
}
