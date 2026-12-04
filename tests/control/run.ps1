param(
    [string]$Compiler = 'gcc',
    [Parameter(Mandatory)] [string]$BuildDir,
    [string[]]$Case,
    [switch]$BuildOnly
)

$ErrorActionPreference = 'Stop'
$compilerPath = (Get-Command $Compiler -CommandType Application).Source
$build = (New-Item -ItemType Directory -Path $BuildDir -Force).FullName
$root = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..\..')).Path
$firmwareObject = Join-Path $build 'firmware-main.o'
$executable = Join-Path $build 'control-tests.exe'
$options = @(
    '-std=c11', '-O2', '-Wall', '-Wextra',
    '-Wno-int-to-pointer-cast', '-Wno-pointer-to-int-cast',
    '-DSTM32F103xB', '-DUSE_HAL_DRIVER',
    '-Itests/control', '-ICore/Inc', '-IDrivers/STM32F1xx_HAL_Driver/Inc',
    '-IDrivers/CMSIS/Device/ST/STM32F1xx/Include', '-IDrivers/CMSIS/Include'
)
$production = @('road', 'Irtracking', 'Servo', 'Key', 'motor', 'stm32f1xx_it',
    'stm32f1xx_hal_msp', 'Sonic', 'PWM1', 'PWM2', 'Vision') |
    ForEach-Object { "Core/Src/$_.c" }

Push-Location -LiteralPath $root
try {
    & $compilerPath @options '-Dmain=FirmwareMain' '-c' 'Core/Src/main.c' '-o' $firmwareObject
    if ($LASTEXITCODE -ne 0) { throw 'Unable to compile the firmware entry point for the host.' }
    & $compilerPath @options @production 'tests/control/sim.c' 'tests/control/control.c' `
        $firmwareObject '-o' $executable
    if ($LASTEXITCODE -ne 0) { throw 'Unable to build the host control test executable.' }
} finally {
    Pop-Location
}

if ($BuildOnly) { exit 0 }
if (!$Case) {
    $Case = @(
        'timers-keys', 'start-held', 'start-pa10', 'stage1-tick-wrap', 'stop-track', 'stop-wait',
        'stop-pickup', 'stop-release', 'stop-turn',
        'stop-sonic-wait', 'stop-pa10', 'finish', 'fault-hard', 'fault-bus', 'fault-usage',
        'fault-mem', 'fault-nmi', 'fault-error', 'tracking', 'line-persistent', 'line-repeated',
        'pickup', 'pickup-timeout', 'placement-timeout', 'placement-invalid', 'placement-expired',
        'place-0', 'place-1', 'place-2',
        'place-3', 'place-4', 'place-5', 'place-6', 'sonic-measurement', 'sonic-near',
        'sonic-far', 'sonic-no-echo', 'sonic-requires-valid', 'realign', 'realign-timeout', 'course'
    )
}

$failed = 0
foreach ($name in $Case) {
    $stdout = Join-Path $build 'case-output.txt'
    $stderr = Join-Path $build 'case-error.txt'
    $process = Start-Process -FilePath $executable -ArgumentList $name -WindowStyle Hidden `
        -PassThru -RedirectStandardOutput $stdout -RedirectStandardError $stderr
    if (!$process.WaitForExit(5000)) {
        $process.Kill()
        $process.WaitForExit()
        Write-Output "FAIL $name (simulation timed out)"
        $failed++
    } elseif ($process.ExitCode -ne 0) {
        Write-Output "FAIL $name (exit $($process.ExitCode))"
        Get-Content -LiteralPath $stderr
        $failed++
    } else {
        Get-Content -LiteralPath $stdout
    }
}

Write-Output ("Control simulation: {0} PASS / {1} FAIL" -f ($Case.Count - $failed), $failed)
if ($failed) { exit 1 }
