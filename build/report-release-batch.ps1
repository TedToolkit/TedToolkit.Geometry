#requires -Version 7.2
<#
.SYNOPSIS
Write a Release batch receipt and carry open full-suite failures forward.
.DESCRIPTION
Pass frozen batch directories in oldest-first order, or continue from a previous
receipt followed by the new directories. Evidence comes from the existing
manifests, runner logs and TUnit JSON reports. No tests are started.
#>
[CmdletBinding()]
param(
    [Parameter(Mandatory)][string[]]$RunDirectory,
    [string]$PreviousReceipt,
    [string]$OutputDirectory
)

$ErrorActionPreference = 'Stop'

if (!('TedToolkit.Geometry.Build.PassedLane' -as [type])) {
    try { Add-Type -Path (Join-Path $PSScriptRoot 'PassedLane.cs') -ErrorAction Stop }
    catch { Write-Verbose "Using the standard TUnit reader: $_" }
}

function Read-OptionalText([string]$path) {
    if (Test-Path -LiteralPath $path -PathType Leaf) { ([string](Get-Content -LiteralPath $path -Raw)).Trim() }
}

function Get-EvidenceHash([string]$path) {
    (Get-FileHash -LiteralPath $path -Algorithm SHA256).Hash
}

function Read-Candidate([string]$path) {
    if (!(Test-Path -LiteralPath $path -PathType Leaf)) { return }
    $entries = @(Get-Content -LiteralPath $path -Raw | ConvertFrom-Json)
    $files = [System.Collections.Generic.Dictionary[string, string]]::new([StringComparer]::Ordinal)
    foreach ($entry in $entries) {
        if ($entry.RelativePath -isnot [string] -or !$entry.RelativePath -or $entry.Hash -notmatch '^[0-9a-f]{64}$') {
            throw "Invalid entry in frozen manifest $path"
        }
        $files.Add($entry.RelativePath.Replace('\', '/'), $entry.Hash.ToUpperInvariant())
    }
    $assembly = 'TedToolkit.Geometry.Tests.dll'
    if (!$files.ContainsKey($assembly)) { throw "Missing $assembly in frozen manifest $path" }
    # Archived output folders can carry test reports from earlier runs. They are frozen, but are not test inputs.
    $names = [string[]]@($files.Keys | Where-Object { !$_.StartsWith('TestResults/', [StringComparison]::OrdinalIgnoreCase) })
    [Array]::Sort($names, [StringComparer]::Ordinal)
    $lines = foreach ($name in $names) { "$($files[$name]) $name" }
    $bytes = [Text.Encoding]::UTF8.GetBytes(($lines -join "`n"))
    [ordered]@{
        Id = [Convert]::ToHexString([Security.Cryptography.SHA256]::HashData($bytes))
        TestAssemblySha256 = $files[$assembly]
        FileCount = $entries.Count
        InputFileCount = $names.Count
        Manifest = $path
        ManifestSha256 = Get-EvidenceHash $path
    }
}

function Read-TestLane([string]$run, [string]$mode, $candidate, [bool]$hasPending) {
    $folder = Join-Path $run $mode
    $cases = [System.Collections.Generic.Dictionary[string, object]]::new([StringComparer]::Ordinal)
    $lane = [ordered]@{
        Mode = $mode; State = 'NotRun'; ExitCode = $null; Counts = $null
        TimingLog = $null; TestLog = $null; Filter = $null; Report = $null; ManifestVerification = $null
        EvidenceBinding = $null; Evidence = $null
    }
    if (!(Test-Path -LiteralPath $folder -PathType Container)) { return @{ Lane = $lane; Cases = $cases } }
    $lane.State = 'Incomplete'
    foreach ($file in @{ TimingLog = 'timing.log'; TestLog = 'tests.log'; Filter = 'filter.txt'; ManifestVerification = 'manifest-verification.log' }.GetEnumerator()) {
        $path = Join-Path $folder $file.Value
        if (Test-Path -LiteralPath $path -PathType Leaf) { $lane[$file.Key] = $path }
    }
    $timing = Read-OptionalText (Join-Path $folder 'timing.log')
    if ($timing -notmatch "^$mode\b.*\bexit (?<code>-?\d+)\.$") { return @{ Lane = $lane; Cases = $cases } }
    $lane.ExitCode = [int]$Matches.code
    $lane.State = 'MissingEvidence'
    $reports = @(Get-ChildItem -LiteralPath $folder -Filter '*.tunit-report.json' -File)
    if ($reports.Count -eq 1) { $lane.Report = $reports[0].FullName }
    $marker = Read-OptionalText (Join-Path $folder 'manifest-verification.log')
    if (!$candidate -or !$lane.Report -or !$marker) { return @{ Lane = $lane; Cases = $cases } }

    try {
        $summaryLine = "Verified $($candidate.FileCount) frozen files after execution."
        $bytes = [IO.File]::ReadAllBytes($lane.Report)
        $reportHash = [Convert]::ToHexString([Security.Cryptography.SHA256]::HashData($bytes))
        $timingHash = Get-EvidenceHash $lane.TimingLog
        $filterHash = if ($lane.Filter) { Get-EvidenceHash $lane.Filter } else { '-' }
        $boundMarker = @($summaryLine, "Mode: $mode", "Manifest SHA-256: $($candidate.ManifestSha256)",
            "Report SHA-256: $reportHash", "Timing SHA-256: $timingHash", "Filter SHA-256: $filterHash") -join "`n"
        if ($marker -eq $summaryLine) {
            $lane.EvidenceBinding = 'LegacyFileCount'
        }
        elseif (($marker -split '\r?\n' -join "`n") -eq $boundMarker) {
            if ($mode -eq 'targeted' -and (!$lane.Filter -or !(Read-OptionalText $lane.Filter))) {
                throw 'A SHA-256-bound targeted report requires a nonempty filter file'
            }
            $lane.EvidenceBinding = 'Sha256'
        }
        else { throw 'Post-run verification does not match the candidate and test lane evidence' }
        if ($mode -eq 'unfiltered' -and $lane.Filter) { throw 'An unfiltered report has a filter file' }

        # Only an unfiltered failure opens a new recheck. With no pending IDs,
        # a verified all-pass lane cannot change the case ledger. Mixed lanes
        # still need the complete index, even for repeated cases in this batch.
        $summary = $null
        if (!$hasPending -and ('TedToolkit.Geometry.Build.PassedLane' -as [type])) {
            try { $summary = [TedToolkit.Geometry.Build.PassedLane]::ReadSummary($bytes, 'TedToolkit.Geometry.Tests') }
            catch { Write-Verbose "Using the standard TUnit reader for $($lane.Report): $_" }
        }
        if ($summary) {
            $lane.Counts = $summary | ConvertFrom-Json -AsHashtable
        }
        else {
            $reader = [IO.StreamReader]::new([IO.MemoryStream]::new($bytes))
            try { $report = $reader.ReadToEnd() | ConvertFrom-Json -AsHashtable }
            finally { $reader.Dispose() }
            if ($report.schemaVersion -ne 1 -or $report.assemblyName -ne 'TedToolkit.Geometry.Tests' -or !$report.summary) {
                throw 'Unexpected TUnit report schema or assembly'
            }
            $lane.Counts = $report.summary
            $total = 0
            $counts = @{ passed = 0; failed = 0; skipped = 0; cancelled = 0; timedOut = 0 }
            foreach ($group in $report.groups) {
                foreach ($case in $group.tests) {
                    $total++
                    if (!$group.namespace -or !$group.className -or !$case.methodName -or !$case.displayName -or !$case.status) {
                        throw 'Incomplete TUnit case identity or outcome'
                    }
                    $outcome = switch ($case.status) {
                        { $_ -in 'error', 'failed' } { 'failed'; break }
                        { $_ -in 'timeout', 'timedOut', 'timed out' } { 'timedOut'; break }
                        { $_ -in 'cancelled', 'canceled' } { 'cancelled'; break }
                        { $_ -in 'passed', 'skipped' } { $_; break }
                        default { throw "Unknown TUnit outcome: $($case.status)" }
                    }
                    $counts[$outcome]++
                    # TUnit node IDs include data source ordinals. Display names carry the data values across ordinal changes.
                    $signature = $case.methodName
                    if ($case.id -match '^.+?\.\d+\.\d+\.(?<signature>.+)\.\d+\.\d+\.\d+$') { $signature = $Matches.signature }
                    $parts = @($report.assemblyName, $group.namespace, $group.className, $signature, $case.displayName)
                    $key = ConvertTo-Json -InputObject $parts -Compress
                    $failed = $outcome -in 'failed', 'timedOut'
                    if ($cases.ContainsKey($key)) {
                        $cases[$key].Ambiguous = $true
                        if ($failed) { $cases[$key].Status = $case.status; $cases[$key].Failed = $true }
                        continue
                    }
                    $cases.Add($key, [ordered]@{
                        Id = $key; Namespace = $group.namespace; Class = $group.className; Method = $case.methodName
                        DisplayName = $case.displayName; Status = $case.status; Failed = $failed; Ambiguous = $false
                    })
                }
            }
            if ($total -eq 0 -or $report.summary.total -ne $total) { throw 'TUnit case total differs from the summary' }
            foreach ($status in $counts.Keys) {
                if ($status -eq 'cancelled' -and !$report.summary.Contains($status) -and $counts[$status] -eq 0) { continue }
                if ($report.summary[$status] -ne $counts[$status]) { throw "TUnit $status case count differs from the summary" }
            }
            if ($lane.ExitCode -eq 0 -and ($counts.failed -gt 0 -or $counts.timedOut -gt 0 -or $counts.cancelled -gt 0)) {
                throw 'TUnit report conflicts with the runner exit code'
            }
        }
        $lane.Evidence = [ordered]@{
            $candidate.Manifest = $candidate.ManifestSha256
            $lane.Report = $reportHash
            $lane.ManifestVerification = Get-EvidenceHash $lane.ManifestVerification
            $lane.TimingLog = $timingHash
        }
        if ($lane.Filter) { $lane.Evidence[$lane.Filter] = $filterHash }
        $lane.State = if ($lane.ExitCode -eq 0) { 'Passed' } else { 'Failed' }
    }
    catch {
        $cases.Clear()
        $lane.State = 'InvalidEvidence'
        $lane['EvidenceError'] = $_.Exception.Message
    }
    @{ Lane = $lane; Cases = $cases }
}

function Get-CaseEvidence($lane, $batch, [string]$status) {
    [ordered]@{
        Candidate = $batch.Candidate.Id; BatchDirectory = $batch.Directory; Mode = $lane.Mode
        Report = $lane.Report; ManifestVerification = $lane.ManifestVerification; EvidenceBinding = $lane.EvidenceBinding; Status = $status
    }
}

function Write-ReceiptFile([string]$path, [string]$content) {
    $temporary = "$path.$PID.tmp"
    [IO.File]::WriteAllText($temporary, $content + "`n")
    [IO.File]::Move($temporary, $path, $true)
}

$pending = [System.Collections.Generic.Dictionary[string, object]]::new([StringComparer]::Ordinal)
$candidateOrder = [System.Collections.Generic.Dictionary[string, int]]::new([StringComparer]::Ordinal)
$resolved = [System.Collections.Generic.List[object]]::new()
$batches = [System.Collections.Generic.List[object]]::new()
$reviewedEvidence = [ordered]@{}
$previousEvidence = [ordered]@{}
$legacyPending = @()
if ($PreviousReceipt) {
    if (Test-Path -LiteralPath $PreviousReceipt -PathType Container) {
        $PreviousReceipt = Join-Path $PreviousReceipt 'batch-receipt.json'
    }
    $previous = Get-Content -LiteralPath $PreviousReceipt -Raw | ConvertFrom-Json -AsHashtable
    if ($previous.SchemaVersion -ne 1 -or !$previous.ReviewedBatches) { throw "Invalid previous receipt $PreviousReceipt" }
    if ($previous.Contains('ReviewedEvidence')) {
        $previousEvidence = $previous.ReviewedEvidence
    }
    elseif ($previous.PendingCount -gt 0) {
        $pendingFile = Join-Path (Split-Path -Parent (Resolve-Path -LiteralPath $PreviousReceipt).Path) 'pending-rechecks.json'
        $legacyPending = @(Get-Content -LiteralPath $pendingFile -Raw | ConvertFrom-Json)
        if ($legacyPending.Count -ne $previous.PendingCount) { throw "Pending rechecks do not match previous receipt $PreviousReceipt" }
    }
    $RunDirectory = @($previous.ReviewedBatches) + $RunDirectory
}
$seen = [System.Collections.Generic.HashSet[string]]::new([StringComparer]::Ordinal)
foreach ($directory in $RunDirectory) {
    $run = (Resolve-Path -LiteralPath $directory).Path
    if (!$seen.Add($run)) { continue }
    $candidate = Read-Candidate (Join-Path $run 'candidate-sha256.json')
    $targeted = Read-TestLane $run targeted $candidate ($pending.Count -gt 0)
    $full = Read-TestLane $run unfiltered $candidate ($pending.Count -gt 0)
    foreach ($lane in @($targeted.Lane, $full.Lane)) {
        foreach ($path in $lane.Evidence.Keys) { $reviewedEvidence[$path] = $lane.Evidence[$path] }
    }
    $sources = Join-Path $run 'sources-sha256.json'
    $batch = [ordered]@{
        Directory = $run
        Baseline = Read-OptionalText (Join-Path $run 'commit.txt')
        SourceManifest = if (Test-Path -LiteralPath $sources -PathType Leaf) { $sources }
        BuildTiming = Read-OptionalText (Join-Path $run 'build-timing.log')
        Candidate = $candidate
        Targeted = $targeted.Lane
        Full = $full.Lane
    }
    $batches.Add($batch)
    if ($candidate) { [void]$candidateOrder.TryAdd($candidate.Id, $batches.Count) }

    foreach ($case in $full.Cases.Values) {
        if (!$case.Failed -or $pending.ContainsKey($case.Id)) { continue }
        $pending.Add($case.Id, [ordered]@{
            Id = $case.Id; Namespace = $case.Namespace; Class = $case.Class; Method = $case.Method; DisplayName = $case.DisplayName
            Ambiguous = $case.Ambiguous
            FirstFailure = Get-CaseEvidence $full.Lane $batch $case.Status
            LastFailure = $null; LastObservation = $null
        })
    }

    foreach ($id in @($pending.Keys)) {
        $item = $pending[$id]
        $observations = @(foreach ($result in @($full, $targeted)) {
            if ($result.Cases.ContainsKey($id)) { @{ Lane = $result.Lane; Case = $result.Cases[$id] } }
        })
        $failure = $observations | Where-Object { $_.Case.Failed } | Select-Object -First 1
        if ($failure) {
            $evidence = Get-CaseEvidence $failure.Lane $batch $failure.Case.Status
            if (!$item.LastFailure -or $candidateOrder[$candidate.Id] -ge $candidateOrder[$item.LastFailure.Candidate]) {
                $item.LastFailure = $evidence
            }
            $item.Ambiguous = $item.Ambiguous -or $failure.Case.Ambiguous
            $item.LastObservation = $evidence
            continue
        }
        $pass = $observations | Where-Object { $_.Case.Status -eq 'passed' -and !$_.Case.Ambiguous } | Select-Object -First 1
        if ($pass -and !$item.Ambiguous -and $candidateOrder[$candidate.Id] -gt $candidateOrder[$item.LastFailure.Candidate] -and
            !($observations | Where-Object { $_.Case.Ambiguous })) {
            $resolved.Add([ordered]@{ Id = $id; FirstFailure = $item.FirstFailure; Passed = Get-CaseEvidence $pass.Lane $batch 'passed' })
            [void]$pending.Remove($id)
            continue
        }
        if ($pass) {
            $item.LastObservation = Get-CaseEvidence $pass.Lane $batch 'UnconfirmedPass'
        }
        elseif ($observations.Count) {
            $observation = $observations[0]
            $item.LastObservation = Get-CaseEvidence $observation.Lane $batch $observation.Case.Status
        }
        else {
            $item.LastObservation = [ordered]@{
                Candidate = $candidate.Id; BatchDirectory = $run; Status = 'NoCaseEvidence'
                TargetedState = $targeted.Lane.State; FullState = $full.Lane.State
            }
        }
    }
}

foreach ($path in $previousEvidence.Keys) {
    if (!$reviewedEvidence.Contains($path) -or $reviewedEvidence[$path] -ne $previousEvidence[$path]) {
        throw "Previously reviewed Release evidence is missing, changed or could not be replayed: $path"
    }
}

foreach ($case in $legacyPending) {
    $origin = if ($pending.ContainsKey($case.Id)) { $pending[$case.Id].FirstFailure }
    if ($origin.Candidate -eq $case.FirstFailure.Candidate -and $origin.BatchDirectory -eq $case.FirstFailure.BatchDirectory) { continue }
    if ($resolved | Where-Object { $_.Id -ceq $case.Id -and $_.FirstFailure.Candidate -eq $case.FirstFailure.Candidate -and
            $_.FirstFailure.BatchDirectory -eq $case.FirstFailure.BatchDirectory } | Select-Object -First 1) { continue }
    throw "Previously pending case could not be replayed: $($case.DisplayName). Restore its original Release evidence."
}

$open = @($pending.Values | Sort-Object Namespace, Class, Method, DisplayName -CaseSensitive)
$filterable = @($open | Where-Object { $_.Class -match '^[a-zA-Z_]\w*$' -and $_.Method -match '^[a-zA-Z_]\w*$' })
$filter = ''
if ($filterable.Count) {
    $classes = ($filterable.Class | Sort-Object -Unique -CaseSensitive) -join '|'
    $methods = ($filterable.Method | Sort-Object -Unique -CaseSensitive) -join '|'
    $filter = "/*/*/($classes)/($methods)"
}
$receipt = [ordered]@{
    SchemaVersion = 1; Batch = $batches[$batches.Count - 1]; ReviewedBatches = @($batches | ForEach-Object Directory)
    ReviewedEvidence = $reviewedEvidence
    PendingCount = $open.Count; Resolved = @($resolved.ToArray()); TUnitFilter = $filter
}

$output = if ($OutputDirectory) { [IO.Path]::GetFullPath($OutputDirectory, (Get-Location).Path) } else { $receipt.Batch.Directory }
[void][IO.Directory]::CreateDirectory($output)
Write-ReceiptFile (Join-Path $output 'pending-rechecks.json') (ConvertTo-Json -InputObject $open -Depth 8)
Write-ReceiptFile (Join-Path $output 'pending-rechecks.filter.txt') $filter
Write-ReceiptFile (Join-Path $output 'batch-receipt.json') (ConvertTo-Json -InputObject $receipt -Depth 10)
"Release receipt written to $output. Pending rechecks: $($open.Count). Resolved: $($resolved.Count)."
