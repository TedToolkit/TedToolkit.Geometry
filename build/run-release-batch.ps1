#requires -Version 7.2
<#
.SYNOPSIS
Run a group of affected Geometry tests on a frozen Release build. Use -Integration
once on the cumulative candidate after the targeted receipt passes.
#>
[CmdletBinding(DefaultParameterSetName = 'Targeted')]
param(
    [Parameter(Mandatory)][string]$RunDirectory,
    [Parameter(Mandatory, ParameterSetName = 'Targeted')][ValidateNotNullOrEmpty()][string[]]$TestClass,
    [Parameter(ParameterSetName = 'Targeted')][string]$PreviousReceipt,
    [Parameter(Mandatory, ParameterSetName = 'Full')][switch]$Integration
)

$ErrorActionPreference = 'Stop'
$PSNativeCommandUseErrorActionPreference = $false
$run = (Resolve-Path -LiteralPath $RunDirectory).Path
$mode = if ($Integration) { 'unfiltered' } else { 'targeted' }
$results = Join-Path $run $mode
if (Test-Path -LiteralPath $results) { throw "Already attempted $mode on $run. Inspect its evidence." }

$folder = Join-Path $run 'candidate'
$manifest = Join-Path $run 'candidate-sha256.json'
$manifestHash = (Get-FileHash -LiteralPath $manifest).Hash
$entries = @(Get-Content -LiteralPath $manifest -Raw | ConvertFrom-Json)
$assembly = Join-Path $folder 'TedToolkit.Geometry.Tests.dll'
if (@($entries | Where-Object RelativePath -eq 'TedToolkit.Geometry.Tests.dll').Count -ne 1) {
    throw 'Expected one frozen Geometry test assembly.'
}

function Assert-Frozen {
    if ((Get-FileHash -LiteralPath $manifest).Hash -cne $manifestHash -or
        @(Get-ChildItem -LiteralPath $folder -File -Recurse).Count -ne $entries.Count) {
        throw 'Candidate manifest or file count changed.'
    }
    $paths = [Collections.Generic.HashSet[string]]::new([StringComparer]::OrdinalIgnoreCase)
    $base = $folder + [IO.Path]::DirectorySeparatorChar
    foreach ($file in $entries) {
        $full = [IO.Path]::GetFullPath($file.RelativePath, $folder)
        if (!$full.StartsWith($base, [StringComparison]::OrdinalIgnoreCase) -or !$paths.Add($full)) {
            throw "Invalid or duplicate candidate path: $($file.RelativePath)"
        }
        $hash = (Get-FileHash -LiteralPath $full).Hash
        if ($hash -cne $file.Hash) { throw "Candidate file changed: $($file.RelativePath)" }
    }
}

if ($Integration) { $PreviousReceipt = Join-Path $run 'batch-receipt.json' }
if ($PreviousReceipt) {
    if (Test-Path -LiteralPath $PreviousReceipt -PathType Container) {
        $PreviousReceipt = Join-Path $PreviousReceipt 'batch-receipt.json'
    }
    $receipt = Get-Content -LiteralPath $PreviousReceipt -Raw | ConvertFrom-Json
    if ($receipt.SchemaVersion -ne 1 -or $null -eq $receipt.PendingCount) { throw 'Invalid Release receipt.' }
}

if ($Integration) {
    $batch = $receipt.Batch
    if ($batch.Directory -ne $run -or $batch.Candidate.ManifestSha256 -cne $manifestHash -or
        $batch.Targeted.State -ne 'Passed' -or $batch.Targeted.EvidenceBinding -ne 'Sha256' -or
        $batch.Targeted.Counts.passed -lt 1 -or $batch.Full.State -ne 'NotRun' -or $receipt.PendingCount -ne 0) {
        throw 'Integration requires a passing targeted receipt on this candidate with no pending rechecks.'
    }
    foreach ($file in $batch.Targeted.Evidence.PSObject.Properties) {
        if ((Get-FileHash -LiteralPath $file.Name).Hash -cne $file.Value) { throw "Evidence changed: $($file.Name)" }
    }
}
else {
    if ($PreviousReceipt -and $receipt.PendingCount) {
        $pending = @(Get-Content -LiteralPath (Join-Path (Split-Path $PreviousReceipt) 'pending-rechecks.json') -Raw |
            ConvertFrom-Json)
        if ($pending.Count -ne $receipt.PendingCount) { throw 'Incomplete recheck list.' }
        # Include all argument rows of affected classes. The receipt resolves individual IDs.
        $TestClass += $pending.Class
    }
    foreach ($name in $TestClass) {
        if ($name -cnotmatch '^[a-zA-Z_]\w*$') { throw "Expected a test class name: $name" }
    }
    $names = ($TestClass | Sort-Object -Unique -CaseSensitive) -join '|'
    if (!$names) { throw 'A targeted group needs at least one test class.' }
    $filter = "/*/*/($names)/*"
}

Assert-Frozen
$null = New-Item -ItemType Directory -Path $results
$arguments = @('exec', $assembly, '--results-directory', $results)
$filterHash = '-'
if (!$Integration) {
    $path = Join-Path $results 'filter.txt'
    $filter | Set-Content -LiteralPath $path
    $filterHash = (Get-FileHash -LiteralPath $path).Hash
    $arguments += '--treenode-filter', $filter
}
$timer = [Diagnostics.Stopwatch]::StartNew()
dotnet @arguments *> (Join-Path $results 'tests.log')
$code = $LASTEXITCODE
$timing = Join-Path $results 'timing.log'
"$mode $($timer.Elapsed), exit $code." | Tee-Object -FilePath $timing
Get-Content -LiteralPath (Join-Path $results 'tests.log') -Tail 10
Assert-Frozen
$reports = @(Get-ChildItem -LiteralPath $results -File -Filter '*.tunit-report.json')
$reportHash = if ($reports.Count -eq 1) { (Get-FileHash -LiteralPath $reports[0].FullName).Hash } else { '-' }
@(
    "Verified $($entries.Count) frozen files after execution."
    "Mode: $mode"
    "Manifest SHA-256: $manifestHash"
    "Report SHA-256: $reportHash"
    "Timing SHA-256: $((Get-FileHash -LiteralPath $timing).Hash)"
    "Filter SHA-256: $filterHash"
) | Set-Content -LiteralPath (Join-Path $results 'manifest-verification.log')

$parameters = @{ RunDirectory = $run }
if ($PreviousReceipt) { $parameters.PreviousReceipt = $PreviousReceipt }
& (Join-Path $PSScriptRoot 'report-release-batch.ps1') @parameters
$updated = Get-Content -LiteralPath (Join-Path $run 'batch-receipt.json') -Raw | ConvertFrom-Json
$lane = if ($Integration) { $updated.Batch.Full } else { $updated.Batch.Targeted }
if ($code) { exit $code }
if ($lane.State -ne 'Passed' -or $lane.EvidenceBinding -ne 'Sha256' -or $lane.Counts.passed -lt 1) {
    throw "Check $mode receipt and TUnit output."
}
if ($updated.PendingCount) { Write-Warning "$($updated.PendingCount) cases still need rechecking." }
