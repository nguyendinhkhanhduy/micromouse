[CmdletBinding()]
param(
    [ValidateSet('Build', 'Flash', 'Probe')][string]$Mode = 'Build',
    [string]$CubeIdePluginsPath = 'C:\ST\STM32CubeIDE_2.2.0\STM32CubeIDE\plugins',
    [string]$StLinkSerial = ''
)
$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest
$projectRoot = Split-Path -Parent $PSScriptRoot
$buildRoot = Join-Path $projectRoot 'build\vscode'
function Find-CubeTool([string]$PackagePattern, [string]$RelativeExecutable) {
    $packages = Get-ChildItem -LiteralPath $CubeIdePluginsPath -Directory |
        Where-Object { $_.Name -like $PackagePattern } | Sort-Object Name -Descending
    foreach ($package in $packages) {
        $candidate = Join-Path $package.FullName $RelativeExecutable
        if (Test-Path -LiteralPath $candidate) { return $candidate }
    }
    throw "Missing $RelativeExecutable in $CubeIdePluginsPath"
}
function Invoke-CubeTool([string]$Executable, [string[]]$NativeArguments) {
    & $Executable @NativeArguments
    if ($LASTEXITCODE -ne 0) { throw "Tool failed ($LASTEXITCODE): $Executable" }
}
if ($Mode -eq 'Probe') {
    $programmer = Find-CubeTool '*cubeprogrammer.win32_*' 'tools\bin\STM32_Programmer_CLI.exe'
    Invoke-CubeTool $programmer @('-l', 'st-link')
    exit 0
}
$compiler = Find-CubeTool '*gnu-tools-for-stm32.*.win32_*' 'tools\bin\arm-none-eabi-gcc.exe'
$toolBin = Split-Path -Parent $compiler
New-Item -ItemType Directory -Force -Path $buildRoot | Out-Null
# Same HAL modules as CubeIDE; discover new application sources automatically.
$halModules = @('', '_cortex', '_dma', '_dma_ex', '_exti', '_flash', '_flash_ex',
    '_flash_ramfunc', '_gpio', '_i2c', '_i2c_ex', '_pwr', '_pwr_ex', '_rcc',
    '_rcc_ex', '_tim', '_tim_ex', '_uart')
$sourceFiles = @(Get-ChildItem -LiteralPath (Join-Path $projectRoot 'Core\Src') -Filter '*.c' -File |
    Sort-Object Name | ForEach-Object { $_.FullName })
$sourceFiles += @(Get-ChildItem -LiteralPath (Join-Path $projectRoot 'App') -Recurse -Filter '*.c' -File |
    Sort-Object FullName | ForEach-Object { $_.FullName })
$sourceFiles += @(Get-ChildItem -LiteralPath (Join-Path $projectRoot 'Core\Startup') -Filter '*.s' -File |
    ForEach-Object { $_.FullName })
foreach ($module in $halModules) {
    $sourceFiles += Join-Path $projectRoot "Drivers\STM32F4xx_HAL_Driver\Src\stm32f4xx_hal$module.c"
}
$architecture = @('-mcpu=cortex-m4', '-mfpu=fpv4-sp-d16', '-mfloat-abi=hard', '-mthumb')
$cFlags = @('-std=gnu11', '-g3', '-DDEBUG', '-DUSE_HAL_DRIVER', '-DSTM32F401xC',
    '-O0', '-ffunction-sections', '-fdata-sections', '-Wall', '--specs=nano.specs')
$includes = @('Core\Inc', 'App/Config', 'App/Drivers', 'App/Algorithms', 'App/Control', 'App/Diagnostics', 'App/Vendor/VL53L0X',
    'Drivers\STM32F4xx_HAL_Driver\Inc',
    'Drivers\STM32F4xx_HAL_Driver\Inc\Legacy', 'Drivers\CMSIS\Device\ST\STM32F4xx\Include',
    'Drivers\CMSIS\Include') | ForEach-Object { '-I' + (Join-Path $projectRoot $_) }
$objectFiles = @()
Write-Host "Building $($sourceFiles.Count) sources for STM32F401RCT6..."
foreach ($sourceFile in $sourceFiles) {
    if (!(Test-Path -LiteralPath $sourceFile)) { throw "Missing source: $sourceFile" }
    $relative = $sourceFile.Substring($projectRoot.Length + 1)
    $objectFile = Join-Path $buildRoot ([IO.Path]::ChangeExtension($relative, '.o'))
    New-Item -ItemType Directory -Force -Path (Split-Path -Parent $objectFile) | Out-Null
    if ([IO.Path]::GetExtension($sourceFile) -eq '.s') {
        $compileArguments = $architecture + @('-g3', '-x', 'assembler-with-cpp', '-c', $sourceFile, '-o', $objectFile)
    } else {
        $compileArguments = $architecture + $cFlags + $includes + @('-c', $sourceFile, '-o', $objectFile)
    }
    Invoke-CubeTool $compiler $compileArguments
    $objectFiles += $objectFile
}
$elfFile = Join-Path $buildRoot 'Robot_Xe.elf'
$mapFile = Join-Path $buildRoot 'Robot_Xe.map'
$linkArguments = $objectFiles + @('-o', $elfFile) + $architecture + @(
    ('-T' + (Join-Path $projectRoot 'STM32F401RCTX_FLASH.ld')), '--specs=nosys.specs',
    '--specs=nano.specs', ('-Wl,-Map=' + $mapFile), '-Wl,--gc-sections', '-static',
    '-Wl,--start-group', '-lc', '-lm', '-Wl,--end-group')
Invoke-CubeTool $compiler $linkArguments
Invoke-CubeTool (Join-Path $toolBin 'arm-none-eabi-size.exe') @($elfFile)
Write-Host "BUILD OK: $elfFile"
if ($Mode -eq 'Flash') {
    $programmer = Find-CubeTool '*cubeprogrammer.win32_*' 'tools\bin\STM32_Programmer_CLI.exe'
    $flashArguments = @('-c', 'port=SWD', 'freq=4000')
    if ($StLinkSerial) { $flashArguments += "sn=$StLinkSerial" }
    $flashArguments += @('-d', $elfFile, '-v', '-rst')
    Write-Host 'Programming via ST-LINK, verifying flash, then resetting MCU...'
    Invoke-CubeTool $programmer $flashArguments
    Write-Host 'FLASH OK: MCU reset. Manual control remains stopped until commanded.'
}
