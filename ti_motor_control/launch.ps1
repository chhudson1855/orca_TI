[CmdletBinding()]
param(
    [ValidateSet('menu', 'check', 'boot', 'operate', 'easy', 'oscillate-both', 'stop')]
    [string]$Action = 'menu',
    [ValidateSet('M1', 'M2')]
    [string]$Motor = 'M1',
    [switch]$M2MovedFromM1,
    [switch]$M1SpeedControl
)

$ErrorActionPreference = 'Stop'
$packageRoot = $PSScriptRoot
$settings = Get-Content -LiteralPath (Join-Path $packageRoot 'settings.json') -Raw | ConvertFrom-Json
$ccsRoot = [string]$settings.CcsRoot
$port = [int]$settings.Port
if ($port -lt 1024 -or $port -gt 65534) { throw 'Port must be between 1024 and 65534.' }
$serverScript = Join-Path $packageRoot 'scripts\superomegatests\start_ti_server.ps1'
$benchScript = Join-Path $packageRoot 'scripts\superomegatests\ram_test\bench_ram.py'
$oscillateScript = Join-Path $packageRoot 'oscillate_motor.py'
$imageCheck = Join-Path $packageRoot 'scripts\superomegatests\ram_test\check_images.py'
$ccxml = Join-Path $packageRoot 'build\ti-bringup\target-cjtag.ccxml'
$ramDirectory = Join-Path $packageRoot 'build\ti-ram'
$runtimeIdentity = $packageRoot
if ($M1SpeedControl) {
    if ($M2MovedFromM1 -or $Motor -eq 'M2') { throw 'The speed-control bench profile requires the standard M1 assembly.' }
    $ramDirectory = Join-Path $packageRoot 'build\ti-ram-m1-speed'
    $runtimeIdentity = "$packageRoot|m1-speed-control"
}
if ($M2MovedFromM1) {
    $Motor = 'M2'
    $ramDirectory = Join-Path $packageRoot 'build\ti-ram-m2-moved'
    $runtimeIdentity = "$packageRoot|m2-moved-from-m1"
}
$pathHash = [System.Security.Cryptography.SHA256]::Create()
try {
    $hashBytes = $pathHash.ComputeHash([System.Text.Encoding]::UTF8.GetBytes($runtimeIdentity.ToLowerInvariant()))
    $runtimeKey = ([System.BitConverter]::ToString($hashBytes)).Replace('-', '').Substring(0, 12)
} finally { $pathHash.Dispose() }
$runtime = Join-Path $env:TEMP ('orca-ti-control-' + $runtimeKey)
$pythonCommand = $null
$pythonArgs = @()

function Find-Python {
    if ($script:pythonCommand) { return }
    if ($settings.PythonExe) {
        $candidates = Get-Command -Name ([string]$settings.PythonExe) -ErrorAction Stop
    } else {
        $pythonNames = @('py.exe', 'python.exe', 'python3.exe', 'python3.*.exe')
        $candidates = Get-Command -Name $pythonNames -All -CommandType Application -ErrorAction SilentlyContinue
    }
    foreach ($candidate in $candidates) {
        $candidateArgs = @()
        if ($candidate.Name -eq 'py.exe') { $candidateArgs = @('-3') }
        try {
            $version = & $candidate.Source @candidateArgs -c 'import sys; print(sys.version); sys.exit(0 if sys.version_info >= (3,10) else 1)' 2>$null
        } catch {
            continue
        }
        if ($LASTEXITCODE -eq 0) {
            $script:pythonCommand = $candidate.Source
            $script:pythonArgs = $candidateArgs
            Write-Host $version
            return
        }
    }
    throw 'Python 3.10+ is required. Set PythonExe in settings.json to the installed executable.'
}

function Test-Setup {
    Find-Python
    $dss = Join-Path $ccsRoot 'ccs_base\scripting\bin\dss.bat'
    if (-not (Test-Path -LiteralPath $dss -PathType Leaf)) {
        throw "DSS was not found at $dss. Update CcsRoot in settings.json."
    }
    if ($M2MovedFromM1) { Write-Host 'RAM profile: original M1 motor and encoder on M2 (1 Hz initial target).' }
    if ($M1SpeedControl) { Write-Host 'RAM profile: M1 speed-control bench build (1 Hz initial target, 5 Hz target limit).' }
    & $script:pythonCommand @script:pythonArgs -u $imageCheck $ramDirectory
    if ($LASTEXITCODE -ne 0) { throw 'RAM image validation failed.' }
    & $serverScript -Ccxml $ccxml -CcsRoot $ccsRoot -Port $port -RuntimeDirectory $runtime -PrepareOnly
    Write-Host "Runtime logs: $runtime"
    Write-Host 'Files, Python, CCS, and the target configuration are ready.'
}

function Stop-Server {
    & $serverScript -Stop -RuntimeDirectory $runtime
}

function Start-ControlSession([string]$Mode, [string]$SelectedMotor) {
    Find-Python
    Write-Host 'Initialization briefly enables PWM on all six channels for current-offset calibration.'
    Write-Host "Use the documented Leadshine setup and 0.3 A $SelectedMotor profile."
    try {
        & $script:pythonCommand @script:pythonArgs -u $benchScript $Mode --port $port --motor $SelectedMotor --directory $ramDirectory
        if ($LASTEXITCODE -ne 0) {
            throw 'Control session failed. If communication was lost, switch off motor supply power and follow README.md.'
        }
    } finally {
        Stop-Server
    }
    Write-Host 'Control session ended. Use Boot RAM again for the next session.'
}

function Invoke-Operation([string]$SelectedAction) {
    switch ($SelectedAction) {
        'check' { Test-Setup }
        'boot' {
            Test-Setup
            Write-Host 'Boot requires an idle board with logic power and XDS110 connected.'
            Write-Host 'CPU1 will run to its RAM staging gate. Both cores finish halted.'
            & $serverScript -Ccxml $ccxml -CcsRoot $ccsRoot -Port $port -RuntimeDirectory $runtime
            try {
                & $script:pythonCommand @script:pythonArgs -u $benchScript stage --port $port --directory $ramDirectory
                if ($LASTEXITCODE -ne 0) { throw 'RAM staging failed. See the runtime logs and README.md.' }
            } catch {
                Stop-Server
                throw
            }
            Write-Host "RAM staging passed. Choose 6 for Easy Controls or 3 for the $Motor command prompt."
        }
        'operate' { Start-ControlSession 'controls' $Motor }
        'easy' { Start-ControlSession 'easy' $Motor }
        'oscillate-both' {
            if ($M2MovedFromM1 -or $M1SpeedControl) { throw 'Use motor_control.bat with the standard M1 and M2 calibrations.' }
            Find-Python
            try {
                & $script:pythonCommand @script:pythonArgs -u $oscillateScript --staged --motor both --port $port --directory $ramDirectory
                if ($LASTEXITCODE -ne 0) { throw 'M1 and M2 oscillation failed. See the messages above.' }
            } finally {
                Stop-Server
            }
            Write-Host 'Control session ended. Use Boot RAM again for the next session.'
        }
        'stop' {
            Write-Host 'Finish motor control with exit before stopping the server. Use the bench supply stop if communication is lost.'
            Stop-Server
        }
    }
}

try {
    if ($Action -ne 'menu') {
        Invoke-Operation $Action
        exit 0
    }
    while ($true) {
        Write-Host ''
        Write-Host "TI motor control (Selected motor: $Motor)"
        Write-Host '1  Check files and software'
        Write-Host '2  Boot RAM and verify both cores'
        Write-Host "3  Operate $Motor"
        Write-Host '4  Stop the server'
        Write-Host '5  Show operating instructions'
        Write-Host "6  Easy Controls for $Motor"
        if (!$M2MovedFromM1 -and !$M1SpeedControl) {
            Write-Host '7  Select motor (M1 / M2)'
            Write-Host '8  Oscillate M1 and M2 (one cycle at 5 Hz)'
        }
        Write-Host 'Q  Quit'
        $selection = Read-Host 'Select'
        if ($selection -eq 'q') {
            Stop-Server
            break
        }
        try {
            switch ($selection) {
                '1' {
                    Clear-Host
                    Invoke-Operation 'check'
                }
                '2' { Invoke-Operation 'boot' }
                '3' { Invoke-Operation 'operate' }
                '4' { Invoke-Operation 'stop' }
                '5' { Get-Content -LiteralPath (Join-Path $packageRoot 'README.md') | Out-Host -Paging }
                '6' { Invoke-Operation 'easy' }
                '8' { Invoke-Operation 'oscillate-both' }
                '7' {
                    if ($M1SpeedControl) {
                        Write-Host 'This speed-control bench profile selects M1.'
                        break
                    }
                    if ($M2MovedFromM1) {
                        Write-Host 'This launcher selects M2 for the moved assembly. Use motor_control.bat to choose either motor.'
                        break
                    }
                    $choice = (Read-Host 'Select motor [1 = M1, 2 = M2]').Trim().ToUpperInvariant()
                    if ($choice -in @('1', 'M1')) { $Motor = 'M1' }
                    elseif ($choice -in @('2', 'M2')) { $Motor = 'M2' }
                    else { Write-Host 'Enter 1 (M1) or 2 (M2).' }
                }
                default { Write-Host 'Select a listed option or Q.' }
            }
        } catch {
            Write-Host $_.Exception.Message -ForegroundColor Red
            Write-Host "Runtime logs: $runtime"
        }
    }
    Write-Host 'Launcher closed.'
} catch {
    Write-Error $_ -ErrorAction Continue
    exit 1
}
