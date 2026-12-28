#requires -Version 7.2
# Compare two receipt writers using synthetic evidence only. Nothing is built or tested by the runner.
[CmdletBinding()]
param(
    [Parameter(Mandatory)][string]$ReferenceScript,
    [string]$CandidateScript = (Join-Path $PSScriptRoot 'report-release-batch.ps1')
)
$ErrorActionPreference = 'Stop'
foreach ($scriptFile in $ReferenceScript,$CandidateScript) {
    if (![IO.Path]::IsPathFullyQualified($scriptFile) -or !(Test-Path -LiteralPath $scriptFile -PathType Leaf)) {
        throw "Pass an absolute path to an existing script: $scriptFile"
    }
}
$scratch = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '../.reference/port-verification'))
$root = Join-Path $scratch ('check-' + [guid]::NewGuid().ToString('N'))
$null = New-Item -ItemType Directory -Path $root
$files = 'batch-receipt.json','pending-rechecks.json','pending-rechecks.filter.txt'
$checks = 0
function Write-Json([string]$path,$value) {
    [IO.File]::WriteAllText($path,(ConvertTo-Json -InputObject $value -Depth 9))
}
function New-Run([string]$name,[char]$source) {
    $path = Join-Path $root $name
    $null = New-Item -ItemType Directory -Path $path
    Write-Json "$path/candidate-sha256.json" @(@{RelativePath='TedToolkit.Geometry.Tests.dll'; Hash=([string]$source * 64)})
    $path
}
function New-Lane($run,$mode,[string[]]$statuses,[string]$fault='', [switch]$Legacy) {
    $folder = Join-Path $run $mode
    $null = New-Item -ItemType Directory -Path $folder
    $summary = [ordered]@{total=$statuses.Count;passed=0;failed=0;skipped=0;timedOut=0;cancelled=0}
    $ordinal = 0
    $cases = foreach ($status in $statuses) {
        $ordinal++
        $bucket = switch ($status) {
            'error' {'failed'}
            'timeout' {'timedOut'}
            'canceled' {'cancelled'}
            default {$status}
        }
        $summary[$bucket]++
        [ordered]@{
            id = "Test.Run.$ordinal.$($run.Length).Check(System.Int32).$ordinal.0.0"
            methodName = 'Check'; displayName = 'Check(42)'; status = $status
        }
    }
    $record = [ordered]@{
        schemaVersion = 1; assemblyName = 'TedToolkit.Geometry.Tests'; summary = $summary
        groups = @(@{className='ReplayTests';namespace='Geometry.Tests';tests=@($cases)})
    }
    $exitCode = [int]($summary.failed + $summary.timedOut + $summary.cancelled -gt 0)
    switch ($fault) {
        'missing' { $record.groups[0].tests[-1].Remove('methodName') }
        'unknown' { $record.groups[0].tests[-1].status = 'invalid' }
        'mismatch' { $summary.total++; $summary.passed++ }
        'wrongCounts' { $summary.skipped = 1 }
        'wrongExit' { $exitCode = 0 }
        'signature' { $record.groups[0].tests[-1].id = 'Test.Run.1.2.Check(System.String).0.1.2' }
        'caseOnly' { $record.groups[0].tests[-1].displayName = 'check(42)' }
        'otherValue' { $record.groups[0].tests[-1].displayName = 'Check(43)' }
        'oldSummary' { $summary.Remove('cancelled') }
        'assembly' { $record.assemblyName = 'Wrong' }
        'hiddenFailure' { $record.groups[0].tests[-1].status = 'failed' }
        'hiddenTimeout' { $record.groups[0].tests[-1].status = 'timedOut' }
        'missingNamespace' { $record.groups[0].Remove('namespace') }
        'missingName' { $record.groups[0].tests[-1].Remove('displayName') }
    }
    Write-Json "$folder/sample.tunit-report.json" $record
    Set-Content "$folder/timing.log" "$mode 00:00:01, exit $exitCode."
    $filter = '-'
    if ($mode -eq 'targeted') {
        $pattern = if ($fault -eq 'emptyFilter') { ' ' } else { '/*/*/ReplayTests/Check' }
        Set-Content "$folder/filter.txt" $pattern
        $filter = (Get-FileHash "$folder/filter.txt").Hash
    }
    $marker = @('Verified 1 frozen files after execution.')
    if (!$Legacy) {
        $marker += @("Mode: $mode",
            "Manifest SHA-256: $((Get-FileHash "$run/candidate-sha256.json").Hash)",
            "Report SHA-256: $((Get-FileHash "$folder/sample.tunit-report.json").Hash)",
            "Timing SHA-256: $((Get-FileHash "$folder/timing.log").Hash)",
            "Filter SHA-256: $filter")
    }
    Set-Content "$folder/manifest-verification.log" $marker
}
function Compare-Runs([string]$name,[string[]]$runs,[int]$pending=0,[int]$resolved=0,[string]$previous='', [string]$reject='', [string]$laneState='') {
    $control = Join-Path $root "$name-old"
    $trial = Join-Path $root "$name-new"
    $params = @{RunDirectory=$runs}
    if ($previous) { $params.PreviousReceipt = $previous }
    $diagnostics = @()
    foreach ($file in $ReferenceScript,$CandidateScript) {
        $destination = if ($diagnostics.Count) { $trial } else { $control }
        $message = ''
        try { $null = & $file @params -OutputDirectory $destination }
        catch { $message = $_.Exception.Message }
        $diagnostics += $message
    }
    if ($reject) {
        if (!$diagnostics[0].Contains($reject) -or $diagnostics[0] -cne $diagnostics[1]) { throw "$name refused: $diagnostics" }
    }
    else {
        if ($diagnostics[0] -or $diagnostics[1]) { throw "$name errored: $diagnostics" }
        foreach ($file in $files) {
            if ((Get-FileHash "$control/$file").Hash -ne (Get-FileHash "$trial/$file").Hash) {
                throw "Different output for $name, $file"
            }
        }
        $receipt = Get-Content "$trial/batch-receipt.json" -Raw | ConvertFrom-Json -AsHashtable
        if ($receipt.PendingCount -ne $pending -or $receipt.Resolved.Count -ne $resolved) { throw "Wrong observations for $name" }
        if ($laneState -and $receipt.Batch.Targeted.State -ne $laneState) { throw "Wrong targeted state for $name" }
    }
    $script:checks++
}
try {
    $original = New-Run 'original' 'a'
    New-Lane $original unfiltered failed
    New-Lane $original targeted passed
    Compare-Runs 'same-batch' @($original) 1
    $same = New-Run 'retry' 'a'
    New-Lane $same targeted passed
    Compare-Runs 'same-candidate' @($original,$same) 1

    $next = New-Run 'updated' 'b'
    New-Lane $next targeted passed
    Compare-Runs 'pass-on-new' @($original,$next) 0 1
    Compare-Runs 'carry' @($next) 0 1 -previous "$root/same-batch-old"
    Compare-Runs 'dedup' @($original,$original,$next) 0 1
    $legacy = New-Run 'legacy' 'f'
    New-Lane $legacy unfiltered passed oldSummary -Legacy
    Compare-Runs 'legacy-evidence' @($legacy)
    $amb = New-Run 'ambiguous' 'c'
    New-Lane $amb targeted @('passed','passed')
    Compare-Runs 'ambiguous-clear' @($original,$amb) 1
    $mixed = New-Run 'mixed' 'd'
    New-Lane $mixed targeted passed
    New-Lane $mixed unfiltered timeout
    Compare-Runs 'failure-wins' @($original,$mixed,$next) 0 1
    $i = 0
    foreach ($order in 'passed,error','failed,passed') {
        $i++
        $dupe = New-Run "dupe$i" 'e'
        New-Lane $dupe unfiltered ($order.Split(','))
        Compare-Runs "duplicate-$i" @($dupe,$next) 1
    }
    foreach ($fault in 'signature','caseOnly','otherValue') {
        $variation = New-Run $fault 'b'
        New-Lane $variation targeted passed $fault
        Compare-Runs "identity-$fault" @($original,$variation) 1
    }
    foreach ($fault in 'missing','unknown','mismatch','wrongCounts','emptyFilter','wrongExit','assembly','hiddenFailure','hiddenTimeout','missingNamespace','missingName') {
        $broken = New-Run $fault 'd'
        $state = if ($fault -eq 'wrongExit') { 'failed' } else { 'passed' }
        New-Lane $broken targeted @($state) $fault
        Compare-Runs "invalid-$fault" @($broken) -laneState InvalidEvidence
    }
    $skips = New-Run 'skips' 'c'
    New-Lane $skips targeted @('skipped','canceled')
    Compare-Runs 'not-passed' @($original,$skips) 1 -laneState Failed

    # An entirely passing lane must still contribute its complete counts and
    # evidence, even if there is no identity index to consult.
    $clean = New-Run 'no-history' '3'
    New-Lane $clean targeted @('passed','passed')
    New-Lane $clean unfiltered passed
    Compare-Runs 'clean-both-lanes' @($clean) -laneState Passed

    $before = Join-Path $root 'same-batch-old'
    $report = "$original/unfiltered/sample.tunit-report.json"
    $payload = [IO.File]::ReadAllText($report)
    [IO.File]::AppendAllText($report,' ')
    Compare-Runs 'report-changed' @($next) -previous $before -reject 'Previously reviewed'
    [IO.File]::WriteAllText($report,$payload)
    Add-Content "$original/targeted/filter.txt" 'changed'
    Compare-Runs 'filter-changed' @($next) -previous $before -reject 'Previously reviewed'
    "Passed: $checks replay comparisons, including pending cases and tampered inputs."
}
finally {
    if ([IO.Path]::GetDirectoryName($root) -eq $scratch -and (Split-Path $root -Leaf) -match '^check-[a-f0-9]{32}$') {
        Remove-Item -LiteralPath $root -Force -Recurse
    }
}
