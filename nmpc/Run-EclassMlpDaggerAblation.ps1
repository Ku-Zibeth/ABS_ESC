[CmdletBinding()]
param(
    [Parameter(Mandatory)] [ValidateSet('Collect', 'S2', 'S3')] [string] $Phase,
    [string] $OutputRoot = (Join-Path $PSScriptRoot 'results/carsim_mlp_v50_dagger_ablation'),
    [ValidateRange(1, 4)] [int] $MaxWorkers,
    [ValidateRange(1, 8)] [int] $TrainingThreads = 1
)

$ErrorActionPreference = 'Stop'
$project = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
$matlab = (Get-Command matlab.exe -ErrorAction Stop).Source
$results = Join-Path $PSScriptRoot 'results'
if (-not $PSBoundParameters.ContainsKey('MaxWorkers')) {
    $freeMiB = (Get-CimInstance Win32_OperatingSystem).FreePhysicalMemory / 1KB
    # Size the pool from measured per-process memory and leave working space for Windows.
    $memoryWorkers = [int][Math]::Floor(($freeMiB - 1536) / 1700)
    $MaxWorkers = [Math]::Max(1, [Math]::Min(4, [Math]::Min($memoryWorkers, [Environment]::ProcessorCount)))
}
Write-Output "$Phase with up to $MaxWorkers one-thread CarSim workers and $TrainingThreads training threads."
$OutputRoot = [IO.Path]::GetFullPath($OutputRoot)
$logRoot = Join-Path $OutputRoot "logs/$Phase"
New-Item -ItemType Directory -Path $logRoot -Force | Out-Null
$phaseLock = [IO.File]::Open((Join-Path $logRoot 'runner.lock'), 'OpenOrCreate', 'ReadWrite', 'None')

function Start-Matlab([string] $Command, [string] $LogName, [int] $Threads = 1) {
    $prefix = "addpath(fullfile(pwd,'nmpc')); "
    $flags = @('-wait')
    if ($Threads -eq 1) { $flags += '-singleCompThread' }
    else { $prefix += "maxNumCompThreads($Threads); " }
    $flags += @('-batch', ('"{0}"' -f ($prefix + $Command)))
    Start-Process -FilePath $matlab -ArgumentList $flags `
        -WorkingDirectory $project -RedirectStandardOutput (Join-Path $logRoot "$LogName.stdout.log") `
        -RedirectStandardError (Join-Path $logRoot "$LogName.stderr.log") -WindowStyle Hidden -PassThru
}

try {
    if ($Phase -eq 'Collect') {
        $modelFile = Join-Path $results 'carsim_mlp_v50/eclassMlpModel.mat'
        $runRoot = Join-Path $OutputRoot 'collection_unassisted'
        $experiment = 'collect_unassisted'
        $reference = (Join-Path $results 'carsim_mlp_v50_dagger').Replace("'", "''")
        $plan = "C=eclassMlpDaggerCases(); C=C(C.Split=='Collect',{'Case'}); A=eclassMlpUnassistedRollouts('$reference',D.model.id); C.Reusable=ismember(C.Case,A.Case);"
    } else {
        $modelFile = Join-Path $OutputRoot "$Phase/eclassMlpModel.mat"
        $runRoot = Join-Path $OutputRoot $Phase
        $experiment = 'plain'
        if (-not (Test-Path -LiteralPath $modelFile -PathType Leaf)) {
            $grid = (Join-Path $results 'carsim_mu_grid_v50_expert').Replace("'", "''")
            $reference = (Join-Path $results 'carsim_mlp_v50_dagger').Replace("'", "''")
            $runArg = $runRoot.Replace("'", "''")
            $collect = "'$reference/collection'"
            $unassisted = 'false'
            if ($Phase -eq 'S3') {
                $collect = "'" + (Join-Path $OutputRoot 'collection_unassisted').Replace("'", "''") + "'"
                $unassisted = 'true'
            }
            $train = Start-Matlab "trainEclassMlp('$grid','$runArg',$collect,'StratifiedReferenceRoot','$reference','Unassisted',$unassisted);" 'train' $TrainingThreads
            $train.WaitForExit()
            if ($train.ExitCode -ne 0) { throw "Training failed. See $logRoot/train.stderr.log." }
        }
        $baselineFile = (Join-Path $results 'carsim_mlp_v50_dagger/eclassMlpDaggerClosedLoop.csv').Replace("'", "''")
        $plan = "T=readtable('$baselineFile','TextType','string'); C=T(T.Policy=='MLP1',{'Case'});"
    }
    if (-not (Test-Path -LiteralPath $modelFile -PathType Leaf)) { throw "Missing model $modelFile" }
    $modelArg = $modelFile.Replace("'", "''")
    $runArg = $runRoot.Replace("'", "''")
    $planFile = Join-Path $logRoot 'plan.csv'
    $planArg = $planFile.Replace("'", "''")
    $modeName = if ($Phase -eq 'Collect') { "+'_collect_unassisted'" } else { '' }
    $prepare = Start-Matlab "D=load('$modelArg','model'); $plan C.Mode=repmat('MLP_'+D.model.id$modeName,height(C),1); writetable(C,'$planArg');" 'plan'
    $prepare.WaitForExit()
    if ($prepare.ExitCode -ne 0) { throw "Could not prepare the cases. See $logRoot/plan.stderr.log." }
    $jobs = @(Import-Csv -LiteralPath $planFile -Encoding utf8)
    $expected = if ($Phase -eq 'Collect') { 30 } else { 32 }
    if ($jobs.Count -ne $expected -or @($jobs.Case | Select-Object -Unique).Count -ne $expected) {
        throw "Expected $expected distinct cases for $Phase."
    }
    $active = [Collections.Generic.List[object]]::new()
    $failed = [Collections.Generic.List[string]]::new()
    $next = 0
    $complete = 0
    $reused = 0
    while ($next -lt $jobs.Count -or $active.Count -gt 0) {
        foreach ($task in $active.ToArray()) {
            if (-not $task.Process.HasExited) { continue }
            $task.Process.WaitForExit()
            [void] $active.Remove($task)
            if ($task.Process.ExitCode -eq 0 -and (Test-Path -LiteralPath $task.Result -PathType Leaf)) {
                $complete++
                Write-Output "$Phase $complete/$expected $($task.Case)"
            } else {
                $failed.Add($task.Case)
                Write-Output "$Phase failed for $($task.Case). See $logRoot."
            }
        }
        while ($next -lt $jobs.Count -and $active.Count -lt $MaxWorkers) {
            $job = $jobs[$next++]
            $id = $job.Case
            if ($id -notmatch '^muL_[0-9]{3}_muR_[0-9]{3}_v_050$') { throw "Unexpected case $id" }
            $result = Join-Path $runRoot "$id/$($job.Mode)/eclassCarSimResult.mat"
            if (Test-Path -LiteralPath $result -PathType Leaf) { $complete++; continue }
            if ($job.Reusable -eq '1') { $complete++; $reused++; continue }
            $variant = if ($Phase -eq 'Collect') { "'wheel_corridor_triggered',NaN,NaN,NaN,'repair_feedback_handover'" } `
                else { "'legacy',NaN,NaN,NaN,'baseline'" }
            $command = "runEclassCarSim('$id','MLP','$runArg',NaN,false,NaN,$variant,'$modelArg','$experiment');"
            $process = Start-Matlab $command $id
            $active.Add([pscustomobject]@{ Case = $id; Result = $result; Process = $process })
        }
        if ($active.Count -gt 0) { Start-Sleep -Seconds 1 }
    }
    if ($failed.Count -gt 0) { throw "$Phase completed $complete/$expected. Failed cases $($failed -join ', ')." }
    Write-Output "$Phase complete $complete/$expected with $reused equivalent archive runs."
} finally {
    $phaseLock.Dispose()
}
