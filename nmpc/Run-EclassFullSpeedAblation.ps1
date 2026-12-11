[CmdletBinding()]
param(
    [string[]] $Cases = @('muL_080_muR_080_v_050', 'muL_020_muR_100_v_050'),
    [ValidateRange(0, 24)] [int[]] $Substeps = @(6, 10),
    [ValidateRange(2, 49)] [int] $Threshold_kmh = 16,
    [ValidateRange(0, 0.399)] [double[]] $GuardSlipLimits = @(0),
    [ValidateRange(7, 49)] [int] $LowSpeedGuardStart_kmh = 12,
    [double[]] $CorridorReserves_m = @([double]::NaN),
    [double] $CorridorTrigger_m = [double]::NaN,
    [switch] $ScaleGuardWithGrip,
    [switch] $ExactCorridorGeometry,
    [ValidateRange(0.01, 1)] [double] $LowSpeedBrakeRiseScale = 1,
    [double[]] $SlipCostWeights = @([double]::NaN),
    [switch] $DualStart,
    [switch] $CorridorRecovery,
    [switch] $BrakeYawBalance,
    [switch] $BrakeYawAdaptive,
    [ValidateRange(1, 4)] [int] $MaxWorkers,
    [string] $OutputRoot = (Join-Path $PSScriptRoot 'results/carsim_nmpc_full_speed_low_speed')
)

$ErrorActionPreference = 'Stop'
$project = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
$matlab = (Get-Command matlab.exe).Source
$OutputRoot = [IO.Path]::GetFullPath($OutputRoot)
$logs = Join-Path $OutputRoot 'logs'
New-Item -Path $logs -ItemType Directory -Force | Out-Null
if (-not $PSBoundParameters.ContainsKey('MaxWorkers')) {
    $freeMiB = (Get-CimInstance Win32_OperatingSystem).FreePhysicalMemory / 1KB
    $MaxWorkers = [Math]::Max(1, [Math]::Min(4, [int][Math]::Floor(($freeMiB - 1536) / 1700)))
}
$queue = [Collections.Generic.Queue[object]]::new()
$invariant = [Globalization.CultureInfo]::InvariantCulture
$riseArg = $LowSpeedBrakeRiseScale.ToString($invariant)
$exactArg = if ($ExactCorridorGeometry -or $CorridorRecovery) { 'true' } else { 'false' }
$dualArg = if ($DualStart) { 'true' } else { 'false' }
$recoveryArg = if ($CorridorRecovery) { 'true' } else { 'false' }
$yawBalanceArg = if ($BrakeYawBalance) { 'true' } else { 'false' }
$yawAdaptiveArg = if ($BrakeYawAdaptive) { 'true' } else { 'false' }
if ($BrakeYawBalance -and $BrakeYawAdaptive) {
    throw 'Select either the fixed or adaptive brake yaw limit.'
}
if ($LowSpeedGuardStart_kmh -ne 12 -and ($GuardSlipLimits -contains 0)) {
    throw 'A custom guard start requires a positive guard threshold.'
}
$triggerArg = $CorridorTrigger_m.ToString($invariant)
if (-not [double]::IsNaN($CorridorTrigger_m) -and (-not [double]::IsFinite($CorridorTrigger_m) -or $CorridorTrigger_m -lt 0)) {
    throw 'The corridor trigger must be nonnegative and finite, or NaN for the default.'
}
$triggerTag = if ([double]::IsNaN($CorridorTrigger_m)) { '' } else { "_trigger$triggerArg" }
foreach ($weight in $SlipCostWeights) {
    if (-not [double]::IsNaN($weight) -and (-not [double]::IsFinite($weight) -or $weight -lt 0)) {
        throw 'Slip cost weights must be nonnegative finite values or NaN for the default.'
    }
}
foreach ($reserve in ($CorridorReserves_m | Select-Object -Unique)) {
    if (-not [double]::IsNaN($reserve) -and (-not [double]::IsFinite($reserve) -or $reserve -lt 0)) {
        throw 'Corridor reserves must be nonnegative finite values or NaN for the default.'
    }
    $reserveArg = $reserve.ToString($invariant)
    $reserveTag = if ([double]::IsNaN($reserve)) { '' } else { "_reserve$reserveArg" }
    foreach ($steps in ($Substeps | Select-Object -Unique)) {
        foreach ($guard in ($GuardSlipLimits | Select-Object -Unique)) {
            $tag = $reserveTag
            if ($steps) { $tag += "_lowpred${steps}_v$Threshold_kmh" }
            if ($guard) { $tag += '_guard{0:000}' -f ([Math]::Round(1000*$guard)) }
            if ($guard -and $ScaleGuardWithGrip) { $tag += '_grip' }
            if ($LowSpeedGuardStart_kmh -ne 12) { $tag += "_guardstart$LowSpeedGuardStart_kmh" }
            $tag += $triggerTag
            if ($ExactCorridorGeometry -or $CorridorRecovery) { $tag += '_rect' }
            if ($LowSpeedBrakeRiseScale -lt 1) { $tag += "_rise$riseArg" }
            foreach ($caseId in ($Cases | Select-Object -Unique)) {
                if ($caseId -notmatch '^muL_[0-9]{3}_muR_[0-9]{3}_v_(050|060|070)$') { throw "Invalid friction-grid case $caseId" }
                foreach ($weight in ($SlipCostWeights | Select-Object -Unique)) {
                    $weightArg = $weight.ToString($invariant)
                    $runTag = if ([double]::IsNaN($weight)) { $tag } else { "${tag}_slipw$weightArg" }
                    if ($DualStart) { $runTag += '_dualstart' }
                    if ($CorridorRecovery) { $runTag += '_recovery' }
                    if ($BrakeYawBalance) { $runTag += '_yawbalance' }
                    if ($BrakeYawAdaptive) { $runTag += '_yawadaptive' }
                    $variant = "NMPC_full_speed_wheel_corridor_triggered_repair_feedback_handover$runTag"
                    $result = Join-Path $OutputRoot "$caseId/$variant/eclassCarSimResult.mat"
                    if (-not (Test-Path -LiteralPath $result -PathType Leaf)) {
                        $queue.Enqueue([pscustomobject]@{Case=$caseId; Substeps=$steps; Guard=$guard; Reserve=$reserveArg; Weight=$weightArg; Tag=$runTag; Result=$result})
                    }
                }
            }
        }
    }
}
$lock = [IO.File]::Open((Join-Path $logs 'runner.lock'), 'OpenOrCreate', 'ReadWrite', 'None')
try {
    $active = [Collections.Generic.List[object]]::new()
    $failed = [Collections.Generic.List[string]]::new()
    $rootArg = $OutputRoot.Replace("'", "''")
    Write-Output "Launching $($queue.Count) cases with up to $MaxWorkers one-thread workers."
    while ($queue.Count -or $active.Count) {
        foreach ($job in $active.ToArray()) {
            if (-not $job.Process.HasExited) { continue }
            $job.Process.WaitForExit()
            [void]$active.Remove($job)
            if ($job.Process.ExitCode -ne 0 -or -not (Test-Path -LiteralPath $job.Result -PathType Leaf)) {
                $failed.Add($job.Name)
            } else {
                Write-Output "Completed $($job.Name)"
            }
        }
        while ($queue.Count -and $active.Count -lt $MaxWorkers) {
            $item = $queue.Dequeue()
            $name = "$($item.Case)$($item.Tag)"
            $guardArg = $item.Guard.ToString($invariant)
            $scaleArg = if ($item.Guard -and $ScaleGuardWithGrip) { 'true' } else { 'false' }
            $command = "addpath('nmpc'); runEclassCarSim('$($item.Case)','NMPC','$rootArg',0,true,NaN,'wheel_corridor_triggered',NaN,$($item.Reserve),$triggerArg,'repair_feedback_handover','','plain','LowSpeedPredictionSubsteps',$($item.Substeps),'LowSpeedPredictionThreshold_kmh',$Threshold_kmh,'LowSpeedGuardSlip',$guardArg,'LowSpeedGuardStart_kmh',$LowSpeedGuardStart_kmh,'ScaleGuardWithGrip',$scaleArg,'ExactCorridorGeometry',$exactArg,'LowSpeedBrakeRiseScale',$riseArg,'SlipCostWeight',$($item.Weight),'DualStart',$dualArg,'CorridorRecovery',$recoveryArg,'BrakeYawBalance',$yawBalanceArg,'BrakeYawAdaptive',$yawAdaptiveArg);"
            $process = Start-Process -FilePath $matlab -ArgumentList @('-wait','-singleCompThread','-batch', ('"{0}"' -f $command)) `
                -WorkingDirectory $project -RedirectStandardOutput (Join-Path $logs "$name.stdout.log") `
                -RedirectStandardError (Join-Path $logs "$name.stderr.log") -WindowStyle Hidden -PassThru
            $active.Add([pscustomobject]@{Process=$process; Result=$item.Result; Name=$name})
        }
        if ($active.Count) { Start-Sleep -Seconds 1 }
    }
    if ($failed.Count) { throw "Failed $($failed -join ', '). See $logs." }
} finally {
    $lock.Dispose()
}
