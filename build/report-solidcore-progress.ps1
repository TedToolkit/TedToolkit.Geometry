<#
.SYNOPSIS
Count pinned geometry source units with verified managed evidence.
.DESCRIPTION
Includes evidence from historical comparisons. Use -Missing to list the uncredited units.
Set TEDTOOLKIT_SOLIDCRAFT to read the pinned tree from another checkout.
#>
param([switch]$Missing, [switch]$PassThru)
$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot -Parent
$tree = (Get-Content "$root\solidcore-pin.json" -Raw | ConvertFrom-Json).sourceTree
$crates = 'solidcore','solidcore-record','solidcore-convert','solidcore-ops','solidcore-tess','solidcore-step','solidcore-cadir','step-export','solidcore-ssi','ssi','nurbs-grid-mesh'
$paths = $crates | ForEach-Object { "crates/$_/src" }
$solidcraft = if ($env:TEDTOOLKIT_SOLIDCRAFT) { $env:TEDTOOLKIT_SOLIDCRAFT } else { "$root\externals\solidcraft" }
$entries = git -C $solidcraft ls-tree -r --name-only $tree -- @paths
if ($LASTEXITCODE -ne 0) { throw "Git could not read the pinned SolidCore source tree." }
$bad = 'bin','examples','benches','fixtures','tests','test_support'
$units = @($entries | Where-Object {
  $p = $_ -split '/'; $dirs = if ($p.Length -gt 4) { $p[3..($p.Length-2)] } else { @() }
  $stem = [IO.Path]::GetFileNameWithoutExtension($_)
  $_.EndsWith('.rs') -and -not ($dirs | Where-Object { $bad -contains $_ }) -and ($stem -notin 'tests','fixtures','test_support') -and -not ($stem -match '_(test|tests|fixture|fixtures)$')
} | Sort-Object)
if ($units.Count -eq 0) { throw "The pinned SolidCore source inventory is empty." }
$idx = @{}
foreach ($u in $units) { $p = $u -split '/'; for ($s = 0; $s -lt $p.Length; $s++) { $k = ($p[$s..($p.Length-1)] -join '/'); if (-not $idx[$k]) { $idx[$k] = [Collections.Generic.List[string]]::new() }; $idx[$k].Add($u) } }
$src = [regex]'(?<![\w./-])(?:[\w.-]+/)*(?:[\w.-]+|\{[\w., -]+\})\.rs'
$pin = [regex]'(?i)\b(?:Rust|SolidCore)\b|\.solidcore\.json\b'
$ev = @{}
foreach ($t in Get-Content "$root\docs\porting\solidcore.md" -Encoding utf8) {
  if (-not ($t.StartsWith('| ') -and $t.EndsWith(' |'))) { continue }
  $c = $t.Substring(2, $t.Length - 4) -split ' \| '
  if ($c.Count -ne 4) { continue }
  if (-not ($c[3].StartsWith('Verified ') -or $c[3].StartsWith('All source rows covered.')) -or -not $pin.IsMatch($c[2])) { continue }
  foreach ($m in $src.Matches($c[1])) {
    $r = $m.Value; $refs = @($r)
    if ($r -match '^(.*?)\{([^}]*)\}(.*)$') { $a = $Matches[1]; $b = $Matches[3]; $refs = $Matches[2].Split(',') | ForEach-Object { $a + $_.Trim() + $b } }
    foreach ($x in $refs) { $mm = $idx[$x]; if ($mm -and $mm.Count -eq 1) { $ev[$mm[0]] = 1 } }
  }
}
"SolidCore ledger evidence: $($ev.Count)/$($units.Count) source units (includes historical comparisons)"
if ($Missing) { $units | Where-Object { -not $ev[$_] } }
if ($PassThru) { [pscustomobject]@{ Units = $units; Evidence = $ev } }

