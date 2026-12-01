#Requires -Version 7.0
[CmdletBinding()]
param(
    [string]$ProgramDir = 'F:\CarSim\CarSim2024.1_Prog',
    [string]$DataDir = 'F:\CarSim\CarSim2024.1_Data',
    [string]$VehicleEcho = (Join-Path $PSScriptRoot 'EclassCarData.txt'),
    [string]$OutputCsv = (Join-Path $PSScriptRoot 'EclassTireSweep.csv'),
    [ValidateRange(1, 32)] [int]$ThrottleLimit = 6,
    [switch]$Pilot
)

$ErrorActionPreference = 'Stop'
$OutputEncoding = [Console]::InputEncoding = [Console]::OutputEncoding = [Text.UTF8Encoding]::new($false)
$program = (Resolve-Path -LiteralPath $ProgramDir).ProviderPath
$database = (Resolve-Path -LiteralPath $DataDir).ProviderPath
$output = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($OutputCsv)
$solver = Join-Path $program 'Programs\VS_SolverWrapper_CLI_64.exe'
$dll = Join-Path $program 'Programs\solvers\tire_64.dll'
if (!(Test-Path -LiteralPath $solver) -or !(Test-Path -LiteralPath $dll)) {
    throw "CarSim wrapper or Tire Tester DLL is missing under $program."
}
if (Test-Path -LiteralPath $output) { throw "Output already exists at $output." }

# Recover the exact tire definition from the expanded input for the exported vehicle.
$vehicleRun = Select-String -LiteralPath $VehicleEcho -Pattern '^! Echo: (Results\\.+)\\LastRun_echo\.par$' |
    Select-Object -First 1
if (!$vehicleRun) { throw "No CarSim Results path was found in $VehicleEcho." }
$source = Join-Path $database "$($vehicleRun.Matches[0].Groups[1].Value)\LastRun_all.par"
$content = Get-Content -LiteralPath $source -Raw
$blocks = [regex]::Matches($content, '(?ms)^ENTER_PARSFILE (Tires\\Tire\\[^\r\n]+)\r?\n.*?^EXIT_PARSFILE \1\r?$')
if ($blocks.Count -ne 4 -or @($blocks.Value | Select-Object -Unique).Count -ne 1) {
    throw 'Expected four identical wheel tire definitions in the selected E-Class run.'
}
$tire = $blocks[0].Value
if ($tire -notmatch '(?m)^OPT_TIRE_MODEL\s+1\s*$' -or $tire -notmatch '225/60 R18') {
    throw 'Expected the original 225/60 R18 tabular tire model.'
}

$loads = @(500, 1000, 1500, 2000, 3000, 4000, 4500, 5000, 5500, 6000, 7000, 8000, 9000, 10000)
$angles = @(-15, -12, -10, -8, -6, -4, -3, -2, -1, -0.5, 0, 0.5, 1, 2, 3, 4, 6, 8, 10, 12, 15)
$frictions = @(0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.85, 0.9, 1.0)
if ($Pilot) {
    $loads = @(5000)
    $angles = @(-6, 0, 6)
    $frictions = @(0.2, 0.4, 1.0)
}
$cases = @(
    foreach ($load in $loads) {
        foreach ($angle in $angles) {
            foreach ($friction in $frictions) {
                [pscustomobject]@{ Index = 0; Load = $load; Angle = $angle; Mu = $friction }
            }
        }
    }
)
for ($i = 0; $i -lt $cases.Count; $i++) { $cases[$i].Index = $i }

$scratch = Join-Path ([IO.Path]::GetTempPath()) ('absesc-tire-' + [Guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $scratch | Out-Null
$scratch = (Resolve-Path -LiteralPath $scratch).ProviderPath
Write-Host "Running $($cases.Count) sweeps with CarSim. Raw output directory is $scratch"
$common = @"
PARSFILE
PRODUCT_NAME CarSim
MODEL_LAYOUT tire
TSTEP 0.0005
IPRINT 1
OPT_ALL_WRITE 0
OPT_VS_FILETYPE 2
IUNIT 1
IAXLE 1
ISIDE 1
$tire
WRT_Alpha_L1
WRT_Fx_L1
WRT_Fy_L1
WRT_Fz_L1
WRT_Gamma_L1
WRT_Kappa_L1
OPT_TEST_MODE 2
KAPPA_LOWER -1
KAPPA_UPPER 0
KAPPA_STEP 0.01
GAMMA_TEST 0
SPEED_TEST 60
RR_SURF 1
TITLE E-Class 225/60 R18 steady-state tire test
"@

$results = $cases | ForEach-Object -ThrottleLimit $ThrottleLimit -Parallel {
    $ErrorActionPreference = 'Stop'
    $case = $_
    $directory = Join-Path $using:scratch ('{0:D4}' -f $case.Index)
    New-Item -ItemType Directory -Path $directory | Out-Null
    $par = Join-Path $directory 'test.par'
    $sim = Join-Path $directory 'test.sim'
    $base = Join-Path $directory 'result'
    $setup = $using:common
    Set-Content -LiteralPath $par -Encoding utf8NoBOM -Value @"
$setup
FZ_TEST $($case.Load)
ALPHA_TEST $($case.Angle)
MUX_TEST $($case.Mu)
MUY_TEST $($case.Mu)
END
"@
    Set-Content -LiteralPath $sim -Encoding utf8NoBOM -Value @"
SIMFILE
FILEBASE $base
INPUT $par
INPUTARCHIVE ${base}_all.par
ECHO ${base}_echo.par
FINAL ${base}_end.par
LOGFILE ${base}_log.txt
ERDFILE $base.vs
PROGDIR $using:program\
DATADIR $using:database\
PRODUCT_ID CarSim
PRODUCT_VER 2024.1
VEHICLE_CODE tire
DLLFILE $using:dll
END
"@
    Push-Location -LiteralPath $directory
    try {
        $console = & $using:solver -sim $sim 2>&1
        if ($LASTEXITCODE -ne 0 -or !(Test-Path -LiteralPath "$base.vsb")) {
            throw "Tire Tester failed at Fz=$($case.Load), alpha=$($case.Angle), mu=$($case.Mu): $console"
        }
    } finally { Pop-Location }

    $channels = (Get-Content -LiteralPath "$base.vs" -Raw | ConvertFrom-Json).VsChannelGroup.Channels
    $names = @($channels | ForEach-Object { $_.'Name Aliases'[0] })
    $expected = @('Alpha_L1', 'Fx_L1', 'Fy_L1', 'Fz_L1', 'Gamma_L1', 'Kappa_L1')
    if (($names -join ',') -cne ($expected -join ',')) { throw "Unexpected output channels in $base.vs." }
    $bytes = [IO.File]::ReadAllBytes("$base.vsb")
    # This VS format stores a 24-byte header and sample-major float32 values.
    $headerBytes = 24
    $rowBytes = 4 * $names.Count
    if ($bytes.Length -ne ($headerBytes + 101 * $rowBytes) -or
        [BitConverter]::ToInt32($bytes, 16) -ne 4 -or [BitConverter]::ToInt32($bytes, 20) -ne $names.Count) {
        throw "Unexpected sample count or binary format in $base.vsb."
    }
    $rows = @(
        # CarSim sweeps from lockup to free rolling. Write the braking-slip grid in ascending order.
        for ($j = 100; $j -ge 0; $j--) {
            $offset = $headerBytes + $rowBytes * $j
            $alpha = [BitConverter]::ToSingle($bytes, $offset)
            $fx = [BitConverter]::ToSingle($bytes, $offset + 4)
            $fy = [BitConverter]::ToSingle($bytes, $offset + 8)
            $fz = [BitConverter]::ToSingle($bytes, $offset + 12)
            $gamma = [BitConverter]::ToSingle($bytes, $offset + 16)
            $kappa = [BitConverter]::ToSingle($bytes, $offset + 20)
            $lambda = (100 - $j) / 100
            if ([Math]::Abs($kappa + $lambda) -gt 1e-6 -or $alpha -ne $case.Angle -or
                $fz -ne $case.Load -or $gamma -ne 0 -or ![single]::IsFinite($fx) -or ![single]::IsFinite($fy)) {
                throw "Unexpected Tire Tester output at sample $j in $base.vsb."
            }
            [string]::Format([Globalization.CultureInfo]::InvariantCulture, '{0:F2},{1},{2},{3},{4:R},{5:R}',
                $lambda, $alpha, $fz, $case.Mu, $fx, $fy)
        }
    )
    $warnings = @(Select-String -LiteralPath "${base}_log.txt" -Pattern 'extrapolated' | ForEach-Object { $_.Line })
    [pscustomobject]@{ Index = $case.Index; Rows = $rows; Warnings = $warnings; Case = $case }
}
if (@($results).Count -ne $cases.Count) { throw "Incomplete sweep. Inspect raw results in $scratch." }

$ordered = $results | Sort-Object Index
$tmpOutput = Join-Path (Split-Path -Parent $output) ('.' + [IO.Path]::GetRandomFileName())
$writer = [IO.StreamWriter]::new($tmpOutput, $false, [Text.UTF8Encoding]::new($false))
try {
    $writer.WriteLine('lambda_brake,alpha_carsim_deg,Fz_N,mu_road,Fx_carsim_N,Fy_carsim_N')
    foreach ($result in $ordered) {
        foreach ($row in $result.Rows) { $writer.WriteLine($row) }
    }
} finally { $writer.Dispose() }
[IO.File]::Move($tmpOutput, $output)
$warningsByFunction = @($ordered.Warnings | ForEach-Object { ($_ -split ' ')[1] } | Group-Object)
Write-Host "Wrote $($cases.Count * 101) samples to $output. Extrapolation notices grouped by CarSim function:"
$warningsByFunction | Select-Object Name, Count | Format-Table -AutoSize
