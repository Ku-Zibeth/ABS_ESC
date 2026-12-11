[CmdletBinding()]
param(
    [string] $OutputRoot,
    [ValidateRange(1, 4)] [int] $MaxWorkers = 2,
    [ValidateSet('baseline', 'repair_feedback_handover', 'full_speed')] [string] $Experiment = 'baseline',
    [ValidateSet(50, 60, 70)] [int] $Speed_kmh = 50,
    [string] $EntryScreenFile,
    [switch] $BrakeYawAdaptive
)

$ErrorActionPreference = 'Stop'
$project = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
$matlab = (Get-Command matlab.exe -ErrorAction Stop).Source
$fullSpeed = $Experiment -eq 'full_speed'
$highSpeed = $Speed_kmh -ne 50
if ($highSpeed -and -not $fullSpeed) { throw 'Use the full_speed experiment for the high-speed comparison.' }
if ($BrakeYawAdaptive -and -not $fullSpeed) {
    throw 'The adaptive brake yaw grid requires the full_speed experiment.'
}
$staggerStartup = $highSpeed -or $BrakeYawAdaptive
$reserveMiB = 1536
$workerMiB = 1700
$modeDirectory = 'NMPC_wheel_corridor_triggered'
$defaultRoot = 'results/carsim_mu_grid_v50'
if ($fullSpeed) {
    $modeDirectory = 'NMPC_full_speed_wheel_corridor_triggered_repair_feedback_handover_reserve0.075_guard340_grip_guardstart34'
    $defaultRoot += '_full_speed'
    if ($highSpeed) { $defaultRoot = 'results/carsim_mu_grid_v60_v70_full_speed/v{0:000}' -f $Speed_kmh }
    if ($BrakeYawAdaptive) {
        $modeDirectory += '_slipw12_yawadaptive'
        $defaultRoot = if ($highSpeed) {
            'results/carsim_mu_grid_v60_v70_yaw_adaptive/v{0:000}' -f $Speed_kmh
        } else {
            'results/carsim_mu_grid_v50_yaw_adaptive'
        }
    }
    if (-not $PSBoundParameters.ContainsKey('MaxWorkers')) {
        $freeMiB = (Get-CimInstance Win32_OperatingSystem).FreePhysicalMemory / 1KB
        $memoryWorkers = [Math]::Floor(($freeMiB - $reserveMiB) / $workerMiB)
        $MaxWorkers = [Math]::Max(1, [Math]::Min(4, [Math]::Min($memoryWorkers, [Environment]::ProcessorCount)))
    }
} elseif ($Experiment -ne 'baseline') {
    $modeDirectory += "_$Experiment"
    $defaultRoot += '_expert'
}
if (-not $OutputRoot) { $OutputRoot = Join-Path $PSScriptRoot $defaultRoot }
$OutputRoot = [IO.Path]::GetFullPath($OutputRoot)
$logRoot = Join-Path $OutputRoot 'logs'
New-Item -ItemType Directory -Path $logRoot -Force | Out-Null

$allCases = @(foreach ($left in 2..10) {
    foreach ($right in 2..10) {
        'muL_{0:000}_muR_{1:000}_v_{2:000}' -f ($left*10), ($right*10), $Speed_kmh
    }
})
$speedTag = '{0:000}' -f $Speed_kmh
$pilot = @('muL_020_muR_020','muL_100_muR_020','muL_020_muR_100',
    'muL_100_muR_100','muL_090_muR_080' | ForEach-Object { "${_}_v_$speedTag" })
$excluded = @{}
if ($highSpeed) {
    if (-not $EntryScreenFile) {
        $screenRoot = if ($BrakeYawAdaptive) {
            Join-Path $PSScriptRoot 'results/carsim_mu_grid_v60_v70_full_speed'
        } else {
            Split-Path $OutputRoot -Parent
        }
        $EntryScreenFile = Join-Path $screenRoot "eclassEntryFeasibility_$speedTag.csv"
    }
    $EntryScreenFile = (Resolve-Path -LiteralPath $EntryScreenFile).Path
    $screen = @(Import-Csv -LiteralPath $EntryScreenFile -Encoding utf8)
    if ($screen.Count -ne $allCases.Count -or @($screen.Case | Select-Object -Unique).Count -ne $allCases.Count) {
        throw 'The entry screen must contain one row per friction combination.'
    }
    foreach ($entry in $screen) {
        if ($entry.Case -notin $allCases -or $entry.ScreenStatus -notin @('EntryPassed','LateralForceLimit','PreBrakeCondition')) {
            throw "Invalid entry screen row $($entry.Case)."
        }
        if ($entry.ScreenStatus -ne 'EntryPassed') { $excluded[$entry.Case] = $entry.ScreenStatus }
    }
}
$eligible = @($allCases | Where-Object { -not $excluded.ContainsKey($_) })
$pilot = @($pilot | Where-Object { $_ -in $eligible })
$failures = @{}
$workers = [Collections.Generic.List[object]]::new()
$matlabRoot = $OutputRoot.Replace("'", "''")
$matlabScreen = ([string]$EntryScreenFile).Replace("'", "''")
$adaptiveArg = if ($BrakeYawAdaptive) { 'true' } else { 'false' }
$adaptiveOptions = if ($BrakeYawAdaptive) { ",'SlipCostWeight',12,'BrakeYawAdaptive',true" } else { '' }
$gridLock = [IO.File]::Open((Join-Path $OutputRoot 'grid.lock'), 'OpenOrCreate', 'ReadWrite', 'None')

function Get-CaseResultPath([string] $CaseId) {
    Join-Path $OutputRoot "$CaseId/$modeDirectory/eclassCarSimResult.mat"
}

function Write-GridProgress([string] $Phase) {
    $finished = @($eligible | Where-Object { Test-Path -LiteralPath (Get-CaseResultPath $_) -PathType Leaf })
    $state = [ordered]@{
        phase = $Phase
        experiment = $Experiment
        brakeYawAdaptive = [bool]$BrakeYawAdaptive
        updated = [DateTimeOffset]::Now.ToString('o')
        total = $allCases.Count
        eligible = $eligible.Count
        speed_kmh = $Speed_kmh
        completed = $finished.Count
        maxWorkers = $MaxWorkers
        runnerPid = $PID
        activeCases = @($workers | ForEach-Object { $_.CaseId })
        activeWorkerPids = @($workers | ForEach-Object { $_.Process.Id })
        failed = $failures
        excluded = $excluded
    }
    $temp = Join-Path $OutputRoot 'gridProgress.pending.json'
    $state | ConvertTo-Json -Depth 4 | Set-Content -LiteralPath $temp -Encoding utf8NoBOM
    [IO.File]::Move($temp, (Join-Path $OutputRoot 'gridProgress.json'), $true)
}

function Start-Case([string] $CaseId, [int] $Attempt) {
    $stdout = Join-Path $logRoot "$CaseId.attempt$Attempt.stdout.log"
    $stderr = Join-Path $logRoot "$CaseId.attempt$Attempt.stderr.log"
    $matlabFlags = @('-wait')
    if ($fullSpeed) {
        $matlabFlags += '-singleCompThread'
        $command = "addpath(fullfile(pwd,'nmpc')); runEclassCarSim('$CaseId','NMPC','$matlabRoot',0,true,NaN,'wheel_corridor_triggered',NaN,0.075,NaN,'repair_feedback_handover','','plain','LowSpeedGuardSlip',0.34,'ScaleGuardWithGrip',true,'LowSpeedGuardStart_kmh',34$adaptiveOptions);"
    } else {
        $command = "addpath(fullfile(pwd,'nmpc')); runEclassCarSim('$CaseId','NMPC','$matlabRoot',NaN,true,NaN,'wheel_corridor_triggered',NaN,NaN,NaN,'$Experiment');"
    }
    $matlabFlags += @('-batch', ('"{0}"' -f $command))
    $process = Start-Process -FilePath $matlab -ArgumentList $matlabFlags `
        -WorkingDirectory $project -RedirectStandardOutput $stdout -RedirectStandardError $stderr `
        -WindowStyle Hidden -PassThru
    $echoFile = Join-Path $OutputRoot "$CaseId/$modeDirectory/carsim_echo.par"
    [pscustomobject]@{ CaseId = $CaseId; Attempt = $Attempt; Process = $process; Stdout = $stdout; Stderr = $stderr; Echo = $echoFile }
}

function Test-CaseInitialized($Job) {
    $echoFile = Get-Item -LiteralPath $Job.Echo -ErrorAction SilentlyContinue
    $echoFile -and $echoFile.LastWriteTimeUtc -ge $Job.Process.StartTime.ToUniversalTime().AddSeconds(-1)
}

function Invoke-CaseQueue([string[]] $CaseIds, [string] $Phase) {
    $queue = [Collections.Generic.Queue[string]]::new()
    foreach ($id in $CaseIds) {
        if (-not (Test-Path -LiteralPath (Get-CaseResultPath $id) -PathType Leaf)) {
            $queue.Enqueue($id)
        }
    }
    Write-GridProgress $Phase
    while ($queue.Count -gt 0 -or $workers.Count -gt 0) {
        foreach ($job in @($workers.ToArray())) {
            if ($staggerStartup -and -not $job.Process.HasExited -and -not (Test-CaseInitialized $job) -and
                ((Get-Date) - $job.Process.StartTime).TotalSeconds -gt 120) {
                Get-CimInstance Win32_Process -Filter "ParentProcessId=$($job.Process.Id) AND Name='MATLAB.exe'" |
                    ForEach-Object { Stop-Process -Id $_.ProcessId -ErrorAction SilentlyContinue }
                Stop-Process -Id $job.Process.Id -ErrorAction SilentlyContinue
            }
            if (-not $job.Process.HasExited) { continue }
            $job.Process.WaitForExit()
            [void] $workers.Remove($job)
            $id = $job.CaseId
            if ($job.Process.ExitCode -eq 0 -and (Test-Path -LiteralPath (Get-CaseResultPath $id) -PathType Leaf)) {
                Write-Output ("Finished {0} at {1}" -f $id, [DateTimeOffset]::Now.ToString('o'))
            } else {
                $invalidPreBrake = Select-String -LiteralPath $job.Stdout, $job.Stderr `
                    -SimpleMatch 'Pre-brake condition differs from nominal' -Quiet
                if ($job.Attempt -eq 1 -and -not ($invalidPreBrake -contains $true)) {
                    $workers.Add((Start-Case $id 2))
                } else {
                    $failures[$id] = if ($invalidPreBrake -contains $true) { 'PreBrakeCondition' } else { 'SimulationError' }
                    Write-Output "Failed $id ($($failures[$id])). See $($job.Stderr)."
                }
            }
        }
        while ($queue.Count -gt 0 -and $workers.Count -lt $MaxWorkers) {
            if ($staggerStartup -and @($workers | Where-Object { -not (Test-CaseInitialized $_) }).Count) { break }
            if ($BrakeYawAdaptive -and $MaxWorkers -gt 2 -and $workers.Count -gt 0) {
                $freeMiB = (Get-CimInstance Win32_OperatingSystem).FreePhysicalMemory / 1KB
                if ($freeMiB -lt ($reserveMiB + $workerMiB)) { break }
            }
            $workers.Add((Start-Case ($queue.Dequeue()) 1))
        }
        Write-GridProgress $Phase
        if ($workers.Count -gt 0) { Start-Sleep -Seconds 5 }
    }
}

function Invoke-GridSummary([string] $Finalize, [string] $Label) {
    $command = "addpath(fullfile(pwd,'nmpc')); summarizeEclassMuGrid('$matlabRoot',$Finalize,'$Experiment',$Speed_kmh,'$matlabScreen',$adaptiveArg);"
    $process = Start-Process -FilePath $matlab -ArgumentList @('-wait', '-batch', ('"{0}"' -f $command)) `
        -WorkingDirectory $project -RedirectStandardOutput (Join-Path $logRoot "$Label.stdout.log") `
        -RedirectStandardError (Join-Path $logRoot "$Label.stderr.log") -WindowStyle Hidden -PassThru -Wait
    if ($process.ExitCode -ne 0) { throw "Grid summary failed. See $logRoot/$Label.stderr.log." }
}

try {
    if ($fullSpeed) {
        Write-Output "Running $($eligible.Count)/$($allCases.Count) eligible cases at $Speed_kmh km/h with up to $MaxWorkers one-thread MATLAB workers."
        Invoke-CaseQueue (@($pilot) + @($eligible | Where-Object { $_ -notin $pilot })) 'grid'
    } else {
        Invoke-CaseQueue $pilot 'pilot'
        if ($failures.Count -gt 0) { throw 'A pilot failed. Resolve its logged error before expanding the grid.' }
        Invoke-GridSummary 'false' 'pilot-summary'
        Invoke-CaseQueue $allCases 'grid'
    }
    Write-GridProgress 'summarizing'
    Invoke-GridSummary 'true' 'grid-summary'
    if ($failures.Count -gt 0) { Write-GridProgress 'completed_with_errors' } else { Write-GridProgress 'completed' }
} catch {
    Write-GridProgress 'failed'
    throw
} finally {
    $gridLock.Dispose()
}
