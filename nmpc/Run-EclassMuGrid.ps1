[CmdletBinding()]
param(
    [string] $OutputRoot,
    [ValidateRange(1, 2)] [int] $MaxWorkers = 2,
    [ValidateSet('baseline', 'repair_feedback_handover')] [string] $Experiment = 'baseline'
)

$ErrorActionPreference = 'Stop'
$project = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
$matlab = (Get-Command matlab.exe -ErrorAction Stop).Source
$modeDirectory = 'NMPC_wheel_corridor_triggered'
$defaultRoot = 'results/carsim_mu_grid_v50'
if ($Experiment -ne 'baseline') {
    $modeDirectory += "_$Experiment"
    $defaultRoot += '_expert'
}
if (-not $OutputRoot) { $OutputRoot = Join-Path $PSScriptRoot $defaultRoot }
$OutputRoot = [IO.Path]::GetFullPath($OutputRoot)
$logRoot = Join-Path $OutputRoot 'logs'
New-Item -ItemType Directory -Path $logRoot -Force | Out-Null
$gridLock = [IO.File]::Open((Join-Path $OutputRoot 'grid.lock'), 'OpenOrCreate', 'ReadWrite', 'None')

$allCases = @(foreach ($left in 2..10) {
    foreach ($right in 2..10) {
        'muL_{0:000}_muR_{1:000}_v_050' -f ($left*10), ($right*10)
    }
})
$pilot = @('muL_020_muR_020_v_050', 'muL_100_muR_020_v_050', 'muL_020_muR_100_v_050',
    'muL_100_muR_100_v_050', 'muL_090_muR_080_v_050')
$failures = @{}
$workers = [Collections.Generic.List[object]]::new()
$matlabRoot = $OutputRoot.Replace("'", "''")

function Get-CaseResultPath([string] $CaseId) {
    Join-Path $OutputRoot "$CaseId/$modeDirectory/eclassCarSimResult.mat"
}

function Write-GridProgress([string] $Phase) {
    $finished = @($allCases | Where-Object { Test-Path -LiteralPath (Get-CaseResultPath $_) -PathType Leaf })
    $state = [ordered]@{
        phase = $Phase
        experiment = $Experiment
        updated = [DateTimeOffset]::Now.ToString('o')
        total = $allCases.Count
        completed = $finished.Count
        activeCases = @($workers | ForEach-Object { $_.CaseId })
        failed = $failures
    }
    $temp = Join-Path $OutputRoot 'gridProgress.pending.json'
    $state | ConvertTo-Json -Depth 4 | Set-Content -LiteralPath $temp -Encoding utf8NoBOM
    [IO.File]::Move($temp, (Join-Path $OutputRoot 'gridProgress.json'), $true)
}

function Start-Case([string] $CaseId, [int] $Attempt) {
    $stdout = Join-Path $logRoot "$CaseId.attempt$Attempt.stdout.log"
    $stderr = Join-Path $logRoot "$CaseId.attempt$Attempt.stderr.log"
    $command = "addpath(fullfile(pwd,'nmpc')); runEclassCarSim('$CaseId','NMPC','$matlabRoot',NaN,true,NaN,'wheel_corridor_triggered',NaN,NaN,NaN,'$Experiment');"
    $process = Start-Process -FilePath $matlab -ArgumentList @('-wait', '-batch', ('"{0}"' -f $command)) `
        -WorkingDirectory $project -RedirectStandardOutput $stdout -RedirectStandardError $stderr `
        -WindowStyle Hidden -PassThru
    [pscustomobject]@{ CaseId = $CaseId; Attempt = $Attempt; Process = $process; Stdout = $stdout; Stderr = $stderr }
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
            $workers.Add((Start-Case ($queue.Dequeue()) 1))
        }
        Write-GridProgress $Phase
        if ($workers.Count -gt 0) { Start-Sleep -Seconds 5 }
    }
}

function Invoke-GridSummary([string] $Finalize, [string] $Label) {
    $command = "addpath(fullfile(pwd,'nmpc')); summarizeEclassMuGrid('$matlabRoot',$Finalize,'$Experiment');"
    $process = Start-Process -FilePath $matlab -ArgumentList @('-wait', '-batch', ('"{0}"' -f $command)) `
        -WorkingDirectory $project -RedirectStandardOutput (Join-Path $logRoot "$Label.stdout.log") `
        -RedirectStandardError (Join-Path $logRoot "$Label.stderr.log") -WindowStyle Hidden -PassThru -Wait
    if ($process.ExitCode -ne 0) { throw "Grid summary failed. See $logRoot/$Label.stderr.log." }
}

try {
    Invoke-CaseQueue $pilot 'pilot'
    if ($failures.Count -gt 0) { throw 'A pilot failed. Resolve its logged error before expanding the grid.' }
    Invoke-GridSummary 'false' 'pilot-summary'
    Invoke-CaseQueue $allCases 'grid'
    Write-GridProgress 'summarizing'
    Invoke-GridSummary 'true' 'grid-summary'
    if ($failures.Count -gt 0) { Write-GridProgress 'completed_with_errors' } else { Write-GridProgress 'completed' }
} catch {
    Write-GridProgress 'failed'
    throw
} finally {
    $gridLock.Dispose()
}
