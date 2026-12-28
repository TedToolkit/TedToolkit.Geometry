# Geometry porting plan

## Migration goal

Port every in-scope geometry, topology, and mesh-producing capability of
SolidCore to TedToolkit.Geometry. The [SolidCore pin](../../solidcore-pin.json)
identifies the active mirror commit shared with SolidCraft Sketch.
The pinned SolidCraft subtree supplies the Rust algorithms and source
inventory for feature coverage. Live differential tests use the source
revision identified by their captured evidence. Deliver the port in five pure C#
modules named Kernel, Record, Convert, Ops, and Tess. Host applications own
viewers, rendering, and interaction.

Preserve the pinned SolidCore algorithms and observable behavior. Keep the
sequence of operations, branching, tolerances, numerical evaluation order,
topology and acceptance or refusal conditions. Adapt C# names and types while
retaining the same caller-visible contract. Record any reproducible discrepancy
as an open parity gap.

For each capability, port the applicable Rust regressions to TUnit, compare
against the pinned Rust implementation, and test independent invariants and
boundary cases. Link the upstream source and tests to the C# entry points and
TUnit cases in the [SolidCore port ledger](solidcore.md). Record the supported
inputs, verification results, and remaining gaps there as each batch lands.

The migration is complete when the ledger verifies algorithm and behavior
parity for every in-scope capability, all parity gaps are closed, and the
full Release suite passes against the
[pinned reference](../../solidcore-pin.json).

### Batch workflow

1. **Pick up from the ledger.** Check the current worktree and upstream pin.
   Pick one caller-visible capability and record its owning module, upstream
   symbols, public C# entry point, and prerequisites. Reuse verified Core
   geometry in Sketch. If a prerequisite is missing or unverified, defer
   that batch and continue work that can be verified independently.
   [Core ledger](solidcore.md) · [Sketch ledger](../sketch/porting.md)
2. **Prove the behavior.** Compare applicable cases against the pinned Rust
   implementation and check invariants independently in TUnit. Include the
   relevant tolerance, topology, identity, and failure behavior. After
   recapturing a fixture, verify which JSON TUnit reads and its source commit
   before giving it current-pin credit. Core tests accept a fixture-specific
   `TEDTOOLKIT_*_REFERENCE` override and otherwise read the bundled JSON.
   Keep capture and JSON output in UTF-8 to preserve text such as thread
   designations with a multiplication sign. Record the verified input range
   and any unresolved parity differences.
   [Core fixture loader](../../tests/TedToolkit.Geometry.Tests/SolidCoreReference.cs) ·
   [Core capture tool](../../build/Geometry.Reference/CurrentCapture.cs)
3. **Group Release verification.** Freeze one incremental build of the
   related changes. Run the affected public entries, shared solver and history
   controls and pending rechecks together. Repair a failure in the next
   targeted group. Keep expensive tail measurements separate from the
   ordinary group when they were already replayed on an identical kernel.
   Reserve one unfiltered run for the latest cumulative integration candidate
   after the targeted receipt passes. Record the build, test and receipt
   times separately. Hash the frozen managed assemblies and fixtures before
   and after each run.

4. **Leave a restart point.** Update the owning ledger with what callers
   can use and what remains open. Record the next actionable step and the
   latest test result or active run handle. Read the current evidence count
   from the repository when reporting progress.
   [Core progress script](../../build/report-solidcore-progress.ps1)

#### Release batch receipts

Use a fresh directory per frozen Release candidate. The runner expects
`candidate/` and `candidate-sha256.json` alongside the build evidence.
List the affected test classes. The runner includes classes with outstanding
rechecks from the previous receipt and verifies the manifest on both sides
of execution.

```powershell
$previous = '.reference/port-verification/batch-a'
$current = '.reference/port-verification/batch-b'
$classes = 'PairJetParityTests', 'DenseSplineCurveIntersectionTests', 'SplineTangentContactTests'
./build/run-release-batch.ps1 -RunDirectory $current -TestClass $classes -PreviousReceipt $previous
```

For the integration checkpoint, use the same frozen directory. Schedule
this once per cumulative release or explicit full-suite request. Finish the
performance replays first to avoid adding CPU load to the suite. The runner
checks that the targeted receipt passed on these exact files, the pending
queue is empty and this directory has no previous full attempt.

```powershell
./build/run-release-batch.ps1 -RunDirectory $current -Integration
```

For a failed full run, inspect the case IDs and carry them into the next
targeted group. Keep the original full result and its timing. Use the
[performance notes](release-performance.md) to compare runs.

Replay frozen runs in candidate order to write a receipt and pending rechecks
in the newest run directory. The receipt script requires PowerShell 7.2 or later
and existing frozen evidence directories. The paths below are examples for
local runs. Use the generated filter for the next targeted run.

```powershell
$previous = '.reference/port-verification/batch-a'
$current = '.reference/port-verification/batch-b'
./build/report-release-batch.ps1 -RunDirectory @($previous, $current)
$recheck = (Get-Content "$current/pending-rechecks.filter.txt" -Raw).Trim()
```

Pass a nonempty `$recheck` to the next TUnit `--treenode-filter` or grouped
runner `-Filter`. To continue, run `./build/report-release-batch.ps1 -RunDirectory
$next -PreviousReceipt "$current/batch-receipt.json"`. The local frozen runners
also accept `-PreviousReceipt` and refresh the receipt after the run. If you used
`-OutputDirectory`, pass that directory as `-PreviousReceipt`. Keep the referenced
evidence files available for replay. Changes to previously reviewed evidence
stop receipt generation.

Check `batch-receipt.json` for the separate targeted and full-suite results.
In `pending-rechecks.json`, `LastObservation` links to the report if the latest
batch contained the case, or records the lane states if the case was absent.
A full-suite failure stays pending until the same case passes on a later frozen
candidate with a completed TUnit JSON report and manifest verification. The
case outcomes must match the report summary. Current local runners record the
test mode and SHA-256 hashes for the manifest, report, timing log, and any
filter. A hash-bound targeted report requires a nonempty filter file.
Historical file-count markers are labeled `LegacyFileCount`. The generated
filter can include other data rows for the same method.
[Release receipt script](../../build/report-release-batch.ps1)

#### Rust reference build lifecycle

Keep the pinned SolidCraft submodule read-only. Reuse a verified Rust
capture when the source pin, toolchain, probe, and inputs agree. For a new
capture, build the probe once for the batch in a dedicated temporary Cargo
target directory outside the submodule. Save and verify the result JSON
and its provenance outside that directory. Once all runs using the target
have finished, delete the temporary target directory. Replay the saved JSON
in later managed comparisons.

Run `dotnet run --project build/Geometry.Reference -c Release -- inventory --check`
to verify the pinned Cargo workspace. The inventory follows the vendored Git tree.
The [archived unit plan](https://github.com/TedToolkit/TedToolkit.Geometry/blob/9e5b083fb6316b028cd4d999058aba15397edcc4/docs/porting/solidcore-units.tsv) records the previous baseline.
The experimental NURBS grid fixture retains its original capture because the
pinned workspace removed the prototype crate. Its managed regression replays that fixture.
The [probe catalogue](../../tests/Reference/SolidCraftCore/README.md) lists the other
historical probes and the baseline used to recapture them.

The regular [Release workflow](../../.github/workflows/build.yml) replays
the saved fixtures on Ubuntu. The [reference workflow](../../.github/workflows/solidcore-reference.yml)
recaptures the current fixtures listed in its capture table when the pin or
tooling changes.
The Hermite probe emits JSON directly. The reference tool also accepts
tabular output from existing probes as they migrate to JSON. Use the manual
historical input to regenerate the complete set previously run in regular CI.

#### Batch handoff template

```text
Capability and status — <what callers can use and whether it is verified, partial, or blocked>
Source and prerequisites — <pin, upstream symbols and fixtures, dependency evidence>
Implementation and proof — <C# entry point, capture, Release command, tested build and result or live run handle>
Differences and gaps — <input limits, reproduced discrepancies, or missing evidence>
Next step — <first actionable task and owning module>
```

For a worked example, the trimmed Sketch offset batch checks geometric error,
retained curve and endpoint addresses, and rollback after topology or
constraint conflicts. [Sketch batch 08l](../sketch/porting.md#batch-08l)

### SolidCore pin transition

The [active pin](../../solidcore-pin.json) maps SolidCraft
`da0f968e064166a80e6ba53c461213e4963ab47f` to SolidCore mirror
`0c742e1ddbe2546d805b7597785e6dfc66ba6c6d`. The shared subtree is
`4fb4c5b2a3be0fc4a89e8af0f9fb9c66c6b53c03`. The [active migration inventory](solidcore-0c742e1.md)
records the 388 upstream changes, dependency-aware migration scope and the
current comparison and separately tracked targeted and full-suite Release evidence.

The previous [39-behavior ledger](https://github.com/TedToolkit/TedToolkit.Geometry/blob/9e5b083fb6316b028cd4d999058aba15397edcc4/docs/porting/solidcore-374713f.md) records the completed
transition at mirror `374713f0`. It passed all 39 scoped behaviors,
17,947 Geometry tests and 260 Sketch tests with zero pending rechecks.
Its historical limits and earlier comparisons stay available in Git history.
The full-library evidence count includes comparisons from several revisions.

#### Historical reference harness assessment

The following observations describe the earlier 13a6beea2 and 374713f0
baselines. Their captured results retain those source revisions.

The preceding mirror commit had the same Git tree, `61967f24afbc4a30f2de219c84eb7c8329f210c1`,
as the SolidCore subtree of SolidCraft commit `13a6beea21ffc0b256c746c4d794a2e9fa572c89`.
The clean reference checkout verifies the mirror SHA and tree independently.
The shared checkout is `externals/solidcraft/solidcore`. The repository
initializes it through the SolidCraft Git submodule. The historical live
comparison job prepares `3a3183ea2553b5744f9a55b0b7fcf1de640c7f7a` in
`.reference/solidcore-legacy` using `dotnet run --project build/Geometry.Reference -c Release -- prepare-legacy`.
Five external assets copied by the managed test project have identical Git
blobs at both revisions. The test project reads them from SolidCraft's
vendored tree.

The historical capture was regenerated from that pinned cache for the
curve-through-point edit. Its 17 observation groups matched the bundled
snapshot, and all 14 corresponding Release TUnit cases passed.

An isolated switch of the native harness updated its paths and Cargo lock
and compile-checked every binary with all features using Rust 1.99.1.
The initial compile check failed for eighteen binary targets. Those targets served 79 of the
143 live CI captures. The affected probes include the default driver,
`geometric_queries`, `spline_chamfer`, and `planar_import`. Adapt the probes
to new API and record contracts, such as the new support record and station
options fields. The current blend station includes `equal_setback`, and the
procedural NURBS support record includes `revolution`. The former
`query::member_turn` operations now live in `query/edge_turn.rs` and
`solidcore-ops/src/measure.rs`. Clipping line families and deriving dot regions
now live in `solidcore-ops/src/profile.rs`. Thirteen groups have a [current
profile fixture](../../tests/Reference/profile_line_families.solidcore.json).
Run each migrated capture and its managed comparison
against the shared tree before retiring the historical capture job.

The migration inventory finds
1,328 production Rust files in the existing geometry crate set at the target
commit. Of the 956 files at the historical pin, 180 have the same path and blob,
756 have changed at the same path, and 20 paths have disappeared. The target
adds 392 paths in that set.

Of the 608 bundled snapshots, 406 record the current mirror commit and 202
record the historical commit. The current harness registers 280 binaries,
including a shared binary serving 103 fixture names.
The manual workflow dispatch retains all 143 historical CI mappings for
replay. Nineteen of those mappings now also run against the shared tree in regular
reference CI. Capture new evidence from the clean target checkout and verify
each affected TUnit comparison before giving it target-commit credit. The prior standalone
worktree's local edits are preserved in the ignored
`.reference/solidcore-retired-worktree` directory on the migration machine.

The current capture targets `step-exchange`, `classified-curve-contacts`,
`intersection-through-point`, and `three-surface-intersections` reuse the
historical observation definitions. The two upstream STEP files used by the
exchange probe have identical Git blobs at both pins. Rust Release replays
matched all 109 historical observation rows and 2,065 values exactly. The
four current-pin snapshots were promoted in place. The [frozen Release receipt](../../.reference/port-verification/current-pin-step-and-intersections-20261211/batch-receipt.json)
records 165 targeted C# tests, zero failures or skips, and 951 verified artifacts.

The next current-pin replay covers assembly placement, unlisted STEP entities,
STEP recovery, 3D vectors, polynomial roots, ordered point matching, planar and
periodic extents, axis placement, plane height, and the hollow cylinder. Its 116
observation rows and 1,031 values match the historical snapshots. The hollow
cylinder snapshot additionally records the direct primitive's refusal chain.
The [frozen Release receipt](../../.reference/port-verification/current-pin-hollow-step-numerics-20261211/batch-receipt.json)
records 88 targeted C# tests with zero failures or skips and 951 verified artifacts.

A broader candidate batch built 100 standalone historical probes against the
current pinned crates and replayed every executable. Seventy-nine probes
matched their historical observation schema and all 16,859 numbers across 981
rows, including the sign of zero. Their shared probe sources now have current
harness targets, and their bundled snapshots record the current pin.
Twenty-one probes retain their historical provenance, with seven compile
failures, two runtime failures, one changed schema, and eleven changed numeric
captures recorded in the [standalone replay audit](../../.reference/current-pin-baseline/standalone-cargo-audit/captures.json).
The [frozen Release receipt](../../.reference/port-verification/current-pin-standalone-replay-20261211/batch-receipt.json)
records 958 targeted passes across the 92 managed test classes linked to the
79 snapshots and 17,441 full-suite passes with no skips. Each bundled snapshot
hash matched the frozen input. The receipt closed seven earlier full-suite
failures and left no pending rechecks.

Eight additional standalone captures use current Rust numbers where the prior
values had drifted. Their existing managed comparisons passed under their
original tolerances. The point-set and DXF import captures retain their
historical numeric observations and add the current typed refusals. The
floating-point expansion capture verifies the pin's zero elimination and
accumulation order, including the exact terms in a nearly dependent
determinant. Historical replay retains the earlier layout for provenance.
The [frozen Release receipt](../../.reference/port-verification/current-pin-expansion-and-drift-20261211/batch-receipt.json)
records 310 targeted C# passes using the current layouts and measures.

For the historical shared driver, 122 numeric entry points were replayed
independently against the current pin. Sixty-eight matched 918 observation
rows and 37,041 values exactly, and their shared binary replays reproduced
each of the independent outputs. The [shared replay audit](../../.reference/current-pin-baseline/shared-driver-audit/captures.json)
records build, execution, schema, or numeric differences for the other 54
entries. The [frozen Release receipt](../../.reference/port-verification/current-pin-shared-fixture-replay-20261211/batch-receipt.json)
records 957 targeted passes for the managed comparisons. Regenerate one of
the verified captures from a clean checkout by selecting its original case name.

```sh
dotnet run --project build/Geometry.Reference -c Release -- current --fixture shared-fixtures --case analytic-curve-forms --profile release --output .reference/analytic_curve_forms.solidcore.json
```

The next round added 26 captures with 400 numeric rows and five refusal
records. Seventeen fixtures replayed small numeric changes through the existing
managed tolerances. The near-collapsed periodic surface case now compares the
managed reach with the zero reach reported by the pinned Rust evaluation.
All three round-station fixtures reproduced their historical rows exactly
with the current station defaults. Topology copy and closure, Hermite span
accuracy, spline chamfer, blend section extension, and revolution inversion
have separate current capture targets. The revolution capture preserves the
distinction between a point outside the sweep and a point off the surface.
[Native replay evidence](../../.reference/current-pin-baseline/native-adapter-promotion/promoted.json)

The current STEP file import capture reproduces 55 numeric observations and
two name records from the original fixture. The current WR-619 replay
records the positive results and the typed refusals of the public native
Boolean. In both the default and all-fixes configurations, the forward
union produces one valid solid with ten faces, 24 edges and 16 vertices.
Exchanging the inputs returns a merge failure with status 1001. The
[ordered-merge Release receipt](../../.reference/port-verification/wr619-ordered-merge-v2-20261212/batch-receipt.json)
records the managed public entry's matching outcomes.
[STEP file import reference](../../tests/Reference/step_file_import.solidcore.json)
[WR-619 reference](../../tests/Reference/coincident_line_preclassification.solidcore.json)

Fourteen additional captures preserve 204 numeric observations and 112
structured records. The pinned Rust replay changes the canonical B-rep
record version from 4 to 5 and reproduces the rest of their measured data.
The managed fixture reader accepts both versions, and all 400 comparisons in
the frozen targeted run passed with the newly captured inputs. The shared
capture tool reads these record keys from the original fixture catalog.
[Frozen v5 comparison](../../.reference/port-verification/current-pin-v5-fixture-reader-20261211/batch-receipt.json)

The spatial Sketch prerequisites cover `solidcore/src/eval/constraint.rs` and
`solidcore-ops/src/constraint.rs`. Kernel's `ConstraintGeometry3d` shares the
same formulas between `ConstraintReal` and `ConstraintDual`. Sketch assigns
its local unknowns to the 18 derivative columns and reuses the same column
wherever an unknown appears. `ConstraintOperations.WritePointOnCurveResiduals`
writes three rows for an infinite line or two for a circle. An invalid operand
count writes one `NaN` residual. A collapsed line can have zero residuals and
nonzero derivatives. Collinear circle operands yield nonfinite values.
`WritePlaneAngleResiduals` writes three cross-product components near a right
angle and one weighted angular residual elsewhere. The plane and arc adapters
use the existing `SketchPlaneRecord` and model-space point and vector types.

The [SolidCraft-native capture tool](../../build/Geometry.Reference/CurrentCapture.cs)
pins the SolidCraft commit, source tree and Rust compiler independently of the
historical runner. Its [spatial constraint observations](../../tests/Reference/spatial_constraints.solidcore.json)
cover 24 residual values, 432 Jacobian entries, and 26 construction cases.
It also captures the [Hermite minimum-width decisions](../../tests/Reference/hermite_fit.solidcore.json)
for natural and clipped fitting intervals. Both snapshots regenerated byte for
byte from the clean SolidCraft submodule. The grouped Release run passed all 96
tests across spatial constraints, curve fitting, and nearby geometry callers.

To regenerate the vendored observations with the matching Rust toolchain, run
`dotnet run --project build/Geometry.Reference -c Release -- current --fixture spatial-constraints --output .reference/spatial-constraints.solidcore.json`
or `dotnet run --project build/Geometry.Reference -c Release -- current --fixture hermite-fit --output .reference/hermite-fit.solidcore.json`.

The [body query snapshot](../../tests/Reference/body_queries.solidcore.json) records
32 soundness, whole-line and distance observations from the clean SolidCraft tree.
It exercises the manifold requirement for solid inputs and the faceless result
exception. It also covers ordered signed line hits and the nearest hit through
Record conversion. All 142 grouped Release tests passed, including the existing
volume, closure, ray and curve contact regressions in the filter.
Regenerate it with
`dotnet run --project build/Geometry.Reference -c Release -- current --fixture body-queries --output .reference/body-queries.solidcore.json`.

The [inward offset snapshot](../../tests/Reference/inward_offsets.solidcore.json)
records 32 observations from the pinned SolidCraft tree, including upstream
regression #2092. The kernel returns a canonical empty B-rep for the recorded
exhausted sphere and rectangular collapse cases. The portable solid operation
reports a consumed result as `BrepOffsetEmptyException`. Partial box crossings,
a positive sliver inside the modeling tolerance, and collapsed cylinders are
refused. The managed operation also refuses a remaining tiny sphere when it
cannot offer the closed solid promised by the API. Rust can publish a face in
those cases, whose soundness check then fails. The grouped Release run passed
all 356 tests for offsets, shelling, Booleans and their supporting queries.
Regenerate the snapshot with
`dotnet run --project build/Geometry.Reference -c Release -- current --fixture inward-offsets --output .reference/inward-offsets.solidcore.json`.

`Brep.CancelOppositePlanarPatches` accepts oriented offset sheets with a
source face ID per patch. It subtracts the common material from both current
remainders and leaves their outside regions, orientation and mass attributes
attached to the source. The same-source case leaves both patches intact. The
[planar cancellation snapshot](../../tests/Reference/planar_offset_cancellation.solidcore.json)
records nine cases from the pinned Rust planar Booleans used by the native
cancellation pass. The geometric comparison groups remainders by source, with
independent tests for the plane roundoff bounds and source identity rule.
All 323 grouped Release tests passed.
Regenerate the snapshot with
`dotnet run --project build/Geometry.Reference -c Release -- current --fixture planar-offset-cancellation --output .reference/planar-offset-cancellation.solidcore.json`.

The merged inward offset now uses planar cancellation before sewing a convex
base to its surviving planar bosses. Opposing exposed supports can certify
the loss of branch volume. For nearly opposite supports, expansion arithmetic
checks the summed signed halfspaces at the reconstructed vertices of a simple
convex support cell. The [planar branch inset snapshot](../../tests/Reference/planar_branch_insets.solidcore.json)
captures ten calls to the pinned Rust offset executive. Nine compare topology,
soundness, area and volume, or the refusal of a positive sliver. In one
spatially tilted crossing the native edge step refuses to proceed. TUnit
checks the C# result against the analytic displaced box, including all eight
corners. All 328 grouped Release tests passed. Interacting branches and the
general wall-sheet executive remain open. Regenerate the snapshot with
`dotnet run --project build/Geometry.Reference -c Release -- current --fixture planar-branch-insets --output .reference/planar-branch-insets.solidcore.json`.

The [shoulder-cut snapshot](../../tests/Reference/shell_shoulder_cuts.solidcore.json)
captures 22 shell cases from the pinned Rust executive, including the
chamfered and single-round ribs from SolidCore #2350 and the double-round
rib from #16983. The cases cover closed shells, an open bottom, adjacent
bottom and side openings, and a wall below the collapse threshold.
The cut removes a consumed rib from the private cavity stock after
checking the trimmed faces and the persistent wall. A surviving straight
prismatic outline is inset in its section chart, keeping a selected
support stationary.

TUnit compares topology, area, volume and copied round attributes. It
checks the analytic cavity volumes, exact radii, source edges on the
retained round faces, strict Record topology and identical records from
both Ops entry points. Planar results pass the managed soundness check.
The rounded cases include four non-axis-aligned rigid placements. Each
managed volume enclosure overlaps the pinned Rust enclosure and contains
the analytic volume. The calculation composes the intersecting surface
patches and rational UV trims with interval Bernstein arithmetic, including
bounded brackets around knot crossings. For a direction
inferred from the stored sweep, it bounds the residual face flux and the
frame determinant. Different knot partitions on the two sides of a common
edge interval share one subdivision for the closing strips. Two cases
insert knots along both surface axes while retaining the original trims.
TUnit also checks a half-circle sweep with unequal span speeds, a full
annular sweep with either orientation, large translations, a displaced
axial cap, and different trim knots on the same round edge. For full
soundness of the rotated shell records, it remeasures transformed entity
tolerances and verifies gaps below 1e-10 model units. All 420 grouped
Release tests passed with the pinned Rust data.
Regenerate the snapshot with
`dotnet run --project build/Geometry.Reference -c Release -- current --fixture shell-shoulder-cuts --output .reference/shell-shoulder-cuts.solidcore.json`.

The [rational flux snapshot](../../tests/Reference/volume_flux.solidcore.json)
records signed intervals for a box with a rational raised roof and a
circular frustum. The cases include rotation, boundary reversal, and
knot insertion in both axes of the roof. For general flux on supported
charts, the managed kernel encloses the midpoint remainder with
interval second derivatives and refines the widest trim sweep first.
It uses a pointwise bound where a sweep may cross a surface knot.
TUnit checks both analytic volumes and overlap with the pinned intervals.
The same snapshot records five requested-width results, including two
for an axially displaced cap. TUnit checks achieved width, nested
refinement of the same roof, and the certified closure floor. It
also checks that a budget or exhausted certificate returns an interval
that still contains the analytic volume. The managed strip allowance
uses Euclidean norms and can differ from the native bound.
All 433 related Release tests passed.
Regenerate with
`dotnet run --project build/Geometry.Reference -c Release -- current --fixture volume-flux --output tests/Reference/volume_flux.solidcore.json`.

The [certified area reference](../../tests/Reference/area_enclosure.solidcore.json)
covers seven cases including a closed box, repeated face selection under
a relative target, a disk sheet, a rotated frustum, and a sphere with
poles. TUnit verifies the requested width, analytic area and overlap with
the pinned interval. A managed annular cap also verifies hole subtraction.
Area and volume share the adaptive trim sweeps and retain signed midpoint
error bounds. All 483 related Release tests passed.
Regenerate with
`dotnet run --project build/Geometry.Reference -c Release -- current --fixture area-enclosure --output tests/Reference/area_enclosure.solidcore.json`.

The [volume moment reference](../../tests/Reference/volume_moments.solidcore.json)
records 17 cases covering every first and second coordinate moment,
translation, reversal, poles, and a weighted gap floor. The
[mass properties reference](../../tests/Reference/mass_enclosure.solidcore.json)
records five cases with the centroid, axial inertias, and signed products
at unit density. The displaced-cap test uses a 2% relative target in
Rust and 0.4% in C# to exercise the gap floor with each projection. The
analytic values and the overlap of the resulting intervals are checked
in TUnit. All 511 related Release tests passed.
Regenerate with
`dotnet run --project build/Geometry.Reference -c Release -- current --fixture volume-moments --output tests/Reference/volume_moments.solidcore.json`
and
`dotnet run --project build/Geometry.Reference -c Release -- current --fixture mass-enclosure --output tests/Reference/mass_enclosure.solidcore.json`.

The [high-degree measure reference](../../tests/Reference/high_degree_measures.solidcore.json)
records twelve certified intervals on quintic and degree-17 rational
supports and on unclamped quadratic supports. TUnit checks achieved
widths, known measures, and overlap with the pinned intervals. The
unclamped cases check the volume before and after knot insertion and
the area over the active interval. The managed cases also exercise
trim crossings in both axes, rigid placement, common weight scaling,
an elevated straight UV trim and a degree-17 rational disk trim.
Above degree three, the implementation bounds area, signed volume
and moments using homogeneous partials.

For a trim outside the active support, the entire face's trim hull
sets the extent of the continuation of the end spans. The kernel
subdivides an extended patch when its denominator needs a smaller
domain to prove positivity. A rational area fixture with a positive
denominator and mixed control weights on the initial continuation
compares against the same Rust surface and trims. Managed tests
check area, volume and a first moment across these subdivisions,
including a partition with a junction along one cell edge. They also
check rejection of an actual pole at an interior denominator minimum.
The integrand bounds on subdivided cubic or lower charts retain the
shared factors of the numerator and denominator. All 533 related
Release TUnit cases passed.

For the earlier continued-roof volumes and first moment, the pinned
intervals use geometrically equivalent full supports. Direct Rust
volume evaluation on the inset support did not finish during the
fixture run.
Regenerate with
`dotnet run --project build/Geometry.Reference -c Release -- current --fixture high-degree-measures --output tests/Reference/high_degree_measures.solidcore.json`.

The [face normal angle reference](../../tests/Reference/face_normal_angles.solidcore.json)
records 19 observations for oriented faces. A certified UV trim box
limits the subdivision of spline normal nets. A named analytic face
uses a proved spatial box and its normal cone, and a regular witness
decides the cone's orientation. The tests compare both sides of
trimmed polynomial and rational splines, swapped extrusions, cylinders,
cones, spheres, ring tori and a spherical ball patch. They also cover
refusals for a spline pole, an inconsistent ball label and whole radial
supports. The portable-body entry point selects the outward side.
All 214 grouped Release TUnit cases and 57 additional regressions of
face bounds, distance, and contact queries passed.

Regenerate with
`dotnet run --project build/Geometry.Reference -c Release -- current --fixture face-normal-angles --output tests/Reference/face_normal_angles.solidcore.json`.

### Fixed-pin release assessment

This assessment used SolidCraft `13a6beea2`. The
following comparisons exercise the managed public entry points. Each proof
is limited to the recorded inputs and outputs.

| Public entry point | Pinned behavior exercised |
| --- | --- |
| [Curve evaluation](../../tests/TedToolkit.Geometry.Tests/CurveEvaluationTests/EvaluateDerivativesTests.cs) | The stored perspective and rotation modes follow the native projection of derivative vectors. The perspective displacement uses the projected base point. |
| [STEP line point search](../../tests/TedToolkit.Geometry.Tests/LineSegment3dTests/BoundedLineQueryTests.cs) | Endpoint selection, tolerance tie order, unit-vector and scale operation order, and infinite distance after squaring overflow. |
| [NURBS grid](../../tests/TedToolkit.Geometry.Tests/TessTests/NurbsMeshGridLineParityTests.cs), [seed](../../tests/TedToolkit.Geometry.Tests/TessTests/NurbsSurfaceSeedParityTests.cs), and [mesh](../../tests/TedToolkit.Geometry.Tests/TessTests/NurbsMeshAreaParityTests.cs) | Native curvature and station formulas, window clipping at repeated boundary stations, first-minimum Greville seeding, and the raw spatial triangle-area threshold. |
| [STEP poles](../../tests/TedToolkit.Geometry.Tests/StepTests/StepPoleReaderTests.cs) and [faceted topology](../../tests/TedToolkit.Geometry.Tests/StepTests/StepFacetedReaderTests.cs) | The 0.001 mm default, retained point loops at a tight explicit tolerance, and the merged tolerance of an authored corner. |
| [Native intersection wire export](../../tests/TedToolkit.Geometry.Tests/BrepConverterTests/NativeIntersectionWireWriterTests.cs) | The current native v5 standalone plane/plane wire keeps the ordered support planes, polyline leader, interval, tolerance, and empty radial uses across write and readback. |

[Independent grid, seed, triangle, and STEP observations](../../.reference/audit-native-public-parity-v3-20261211/results.log) ·
[STEP cone vertex observations](../../.reference/audit-native-step-vertex-v2-20261211/results.log) ·
[Line arithmetic observations](../../.reference/audit-native-line-grid-20261211/results.log) ·
[Native wire capture](../../tests/Reference/native_intersection_wire_write.solidcore.json)

Regenerate the wire capture with `Geometry.Reference current --fixture
native-intersection-wire-write` using the [pinned build procedure](#rust-reference-build-lifecycle).
The updated frozen candidate passed the [1,114-test targeted Release group](../../.reference/port-verification/pinned-public-parity-v5-20261211/batch-receipt.json).
Its unfiltered runs passed 17,467 Geometry tests and 260 Sketch tests.
The solution Release build completed with zero warnings and errors and
reproduced the frozen Geometry assemblies. The [final Geometry receipt](../../.reference/port-verification/pinned-public-parity-v5-20261211/batch-receipt.json)
closes both full-suite rechecks. The [Sketch report](../../.reference/port-verification/pinned-public-parity-v5-20261211/sketch/verification.json)
records the shared kernel hash.

The preceding full run exposed two rounded-box roundtrips that read a
geometry-only STEP export with the 0.001 mm fallback. The roundtrip now writes
a part and reads the representation's declared 1e-6 mm uncertainty. The
[managed replay](../../.reference/audit-round-step-context-v2-20261211/managed-results.log)
retains the existing area and volume bounds for both cases. The
[fixed Rust replay](../../.reference/audit-round-step-context-v2-20261211/native-results.log)
refuses these authored B-spline trims through the exact-only STEP reader.
The [fixed provider replay](../../.reference/port-drafts/step-pcurve-oracle-20261212/observations.json)
uses the SolidCraft application's `SmlibImportTrims`. It accepts both files as
closed solids with clean native validation. The
[managed replay of the same archived files](../../.reference/port-verification/wr619-equivalence-candidate-v2-20261212/step-provider-exact-files/probe.log)
also accepts both and passes Full validation. The collar retains the working
vertex tolerance after endpoint projection. The opposite mitres recover four
single-span rational quartic pcurves through the WR-680 cylinder section before
the generic fitted trim. The original files and the four native weight rows
are identified in the [STEP comparison](../../.reference/port-drafts/step-round-pcurve-validation-20261212/verification.md).
The reader publishes the effective working STEP tolerance on the body,
edges and vertices while retaining larger measured allowances. The compact
open sheet and finer-read regressions compare that rule against the fixed
native output.
[Compact sheet replay](../../.reference/port-drafts/step-compact-open-sheet-20261212/native.log) ·
[Finer-read replay](../../.reference/port-drafts/step-initial-tolerance-20261212/finer-replay.log)

The [WR-619 Release group](../../.reference/port-verification/wr619-ordered-merge-v2-20261212/batch-receipt.json)
checks both operand orders. The forward order publishes one Full-valid solid.
Swapping the operands produces retained common edges whose merged radial
cycle fails validation, matching the [fixed Rust refusal](../../tests/Reference/coincident_line_preclassification.solidcore.json)
and [native merge replay](../../.reference/wr619-native-merge-order-v2-20261211/result.log).

The first unfiltered WR-619 batch passed 17,466 of 17,469 Geometry tests.
Three plane-separation rows read an older baseline. The same rows passed
on a later frozen candidate using [current-pin observations](../../tests/Reference/plane_gap_current.solidcore.json).
The [1,207-case cumulative Release group](../../.reference/port-verification/wr619-equivalence-candidate-v4-20261212/batch-receipt.json)
passed every targeted case and records zero pending rechecks. It covers
the cold and warm disk comparison, torus hole refusal and cursor rotation,
archived cylinder face sections, thin-sphere half-turn selection, planar
area-loop bisector roles, and the affected STEP paths. The later
[frozen cumulative Release](../../.reference/port-verification/wr619-equivalence-candidate-v5-20261212/batch-receipt.json)
passed all 17,501 Geometry cases and closed the three earlier failures.
[Sketch verification](../../.reference/port-verification/wr619-equivalence-candidate-v5-20261212/sketch/verification.json)
records 260 passes using the same Geometry assembly.
[Contact capture](../../tests/Reference/body_contact.solidcore.json) ·
[Torus loop capture](../../tests/Reference/face_loop_torus.solidcore.json)

The [1,220-case follow-up](../../.reference/port-verification/wr619-equivalence-candidate-v6-20261212/batch-receipt.json)
also passes the canonical coaxial peg brackets, the mixed-clock planar
bisector, typed UV and spatial curve classifications, and the Scale1
authored STEP iso seam. The [1,237-case follow-up](../../.reference/port-verification/wr619-equivalence-candidate-v7-20261212/batch-receipt.json)
also verifies the pinned triangular seam drop at tolerances `0.01` and
`0.003` through the public spline API. The accepted pair retains its
full interval, 13 cubic controls on each side and sampled normal metrics.

The Scale1.002 authored seam keeps the first leaf's nine additional
breaks and both 220-control cubic traces in the pinned edge clock. The
same-input comparison agrees to `1.8e-15` in UV and `3e-15 mm` in
allowance. The cumulative frozen run passed 17,503 Geometry cases and
260 Sketch cases. The receipt resolves three previous failures and has
zero pending rechecks.
[Release receipt](../../.reference/port-verification/wr619-equivalence-candidate-v9-20261212/batch-receipt.json) ·
[Sketch verification](../../.reference/port-verification/wr619-equivalence-candidate-v9-20261212/sketch/verification.json)

The Scale0.998 public STEP reader retains the native 196-control longest
clipped run on both seam uses. It aligns the two copies to opposite
boundaries after measuring their allowance on the original edge clock.
The native allowance is `0.003403080396102029 mm` and the managed
allowance is `0.0034030803960857173 mm`.
[Public STEP regression](../../tests/TedToolkit.Geometry.Tests/StepTests/StepTangentCoilWireTests.cs) ·
[Pinned capture hashes](../../.reference/port-drafts/step-seam-edge-tolerance-20261212/authored-seam-capture-sha256.json) ·
[Frozen Release group](../../.reference/port-verification/wr619-equivalence-candidate-v10-20261212/batch-receipt.json)

The Scale0.998, Scale1 and Scale1.002 STEP comparisons produce rim traces
with 49, 49, 79 and 130 controls, respectively, in their original edge
clocks. The expanded knot vectors and modeled surface domains match
the fixed Rust records. The long cut rim uses the native 101-point
recovery and 17-station gap check before a directional Hermite retrack.
The seam gauge uses the native 32-start projection and polynomial knot
insertion. The temporary provider retains its weighted derivative order
and the 35-iteration Minimize fallback.

Scale1's `1.62e-6` terminal U span amplifies a one-ULP change in the
starting V into a measured `1.24e-7` change in the first tangent handle.
The regression uses `4e-7` for that one U coordinate and checks nine 3D
sites within `1e-7 mm` of the fixed trim. The remaining tested control
coordinates retain their own bounds. The final-record comparison measures
the first-handle difference at `7.18e-8` UV units on the frozen Windows
build.
[Public rim regressions](../../tests/TedToolkit.Geometry.Tests/StepTests/StepNativeRawRimParityTests.cs) ·
[Final record comparison](../../.reference/port-drafts/step-seam-edge-tolerance-20261212/compare-final-seams-v15.log) ·
[Narrow-span sensitivity replay](../../.reference/port-drafts/step-seam-native-point-20261212/probe-rim3-first-handle-ulp-envelope.log)

The [1,348-test frozen Release group](../../.reference/port-verification/wr619-equivalence-candidate-v16-20261212/batch-receipt.json)
also verifies the current-pin healing decisions. The analysis keeps a
short displaced curve in the statistics when its topology vertices lie
outside its edge zone. The short-chain repair keeps the higher-tolerance
vertex at the midpoint, re-ends its neighbors, and stops at the terminal
refusal. The bare-line edge-limit case retains `0.010660000000000001 mm`
on the edge and both endpoints. The wide-angle box-edge tangency case
uses the native lower cross-product bound at a nonpositive dot product.
[Healing tolerance tests](../../tests/TedToolkit.Geometry.Tests/BrepHealingToleranceTests.cs) ·
[Short-chain repair tests](../../tests/TedToolkit.Geometry.Tests/BrepTests/RepairDegenerateEdgesTests.cs) ·
[Edge tangency tests](../../tests/TedToolkit.Geometry.Tests/EdgeTangencyTests.cs)

The [next frozen group](../../.reference/port-verification/wr619-equivalence-candidate-v17-20261212/batch-receipt.json)
passed 1,407 of 1,409 cases. Its first-face and all-face ray tests pass.
The first-face query retains the coplanar disk's boundary contact. The
same canonical record is reopened in Rust and C# before comparing the
box's edge and corner face order.
[Pinned first-face replay](../../.reference/port-drafts/first-face-hit-current-20261212/probe-record-order.log)

The [25-case frozen v20 Release group](../../.reference/port-verification/wr619-equivalence-candidate-v20-20261212/batch-receipt.json)
passes both v17 clipped spline projection failures. The low Scale0.998
chart reaches the native ordinary subdivision refusal. The high chart
certifies all 64 ordinary spans. The public projection at both tolerances
publishes four runs with `2, 2, 193, 97` controls. The fallback direction
is adjusted along the natural seam and clipped again, preserving the
native secondary endpoint and the measured gap and deviation.
The same group rechecks the loose box continuity snapshot against its
current-pin `Tangent` result.
[Public clipped projection tests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepNativeClippedProjectionParityTests.cs) ·
[Public projection replay](../../.reference/port-drafts/step-seam-native-clipped-20261212/replay-public-compiled-projection-v20.log) ·
[Current box continuity fixture](../../tests/Reference/seam_reports_current.solidcore.json)

The v16 full run records 17,508 passes and the one historical continuity
snapshot failure. The Sketch suite passes 260 cases. The chronological
v16-to-v20 receipts close the same loose box case on the later frozen
candidate, leaving zero pending rechecks from that run. The frozen v20
candidate also passes all 17,511 Geometry and 260 Sketch tests.
[v16 full receipt](../../.reference/port-verification/wr619-equivalence-candidate-v16-20261212/batch-receipt.json) ·
[v16 Sketch report binding](../../.reference/port-verification/wr619-equivalence-candidate-v16-20261212/sketch/verification.json) ·
[v20 rechecks](../../.reference/port-verification/wr619-equivalence-candidate-v20-20261212/batch-receipt.json)

The [1,483-case v21 Release group](../../.reference/port-verification/wr619-equivalence-candidate-v21-20261212/batch-receipt.json)
passes the fixed-portable loft and coaxial sphere–torus controls. The
pinned planar-side branch accepts the two closed coplanar squares and
publishes six planar faces, twelve edges, eight vertices and zero
volume. The pinned sphere–torus generator pairing excludes both
negative-radius candidates of the recorded spindle case.
[Planar loft observations](../../tests/Reference/planar_loft_current.solidcore.json) ·
[Fixed coaxial generator observations](../../tests/Reference/sphere_torus_coaxial_generators.solidcore.json)

The [222-case v24 Release group](../../.reference/port-verification/wr619-equivalence-candidate-v24-20261212/batch-receipt.json)
passes the pinned Bernstein degree limit of 128, the degree-129 refusal,
and the scalar and vector consumers. The two quadratic surface factors
in the ordered-product witness previously differed in five coefficients.
The port accumulates binomial-scaled terms and then divides each result
by its output-binomial product. The public regression compares every
coefficient bit for bit.
[Pinned Bernstein observations](../../tests/Reference/bernstein_surface.solidcore.json) ·
[Managed product](../../src/TedToolkit.Geometry/BernsteinSurfacePolynomial.cs) ·
[Predecessor calculation](../../.reference/port-drafts/current-pin-register-check-20261212/probe-managed-bernstein-order-v22.log)

The through-box sweep now retains the two complete outer side faces. Its
planar imprint keeps the lower-wall splits and upper-wall slits. The shared
source vertices have sectors on the incident wall faces. The coincident
full-height walls lack those sectors at the interior divider station. The
public test checks the original face and edge incidence on both sides, and
the strict replay uses the current 20-face, 46-edge, 26-vertex capture.
[Sweep topology regression](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/WholeBodySweepSourceSectorTests.cs) ·
[Pinned through-box observations](../../tests/Reference/whole_body_sweep_through_current.solidcore.json)

Four refreshed native tessellation fixtures pass 109 managed comparisons
on frozen v25, covering mesh sizing and refinement, partial tessellation,
and refusal diagnostics. The bundled copies also pass on frozen v29.
[Current tessellation replay](../../.reference/port-drafts/current-pin-register-check-20261212/managed-current-tessellation-v25.log)

The `0.001°` planar path sweep now retains both joined rim edges, the
lower split vertex, the two wall trims and their edge tolerances. The
v29 public regressions verify the native six edges and four vertices,
valid outward orientation and a volume of about `62.8318530717959` cubic
model units. The same [543-case v29 Release group](../../.reference/port-verification/wr619-equivalence-candidate-v29-20261212/batch-receipt.json)
passes the algebraic saddle length case and the import and rejection
controls for the fixed mixed-corner B2 record.
[Native planar sweep stages](../../.reference/port-drafts/planar-miter-shallow-topology-20261212/probe-stage.log) ·
[Public shallow rim regression](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/PlanarMiterLimitsTests.NativeSharedRim.cs) ·
[Mixed corner B2 import regressions](../../tests/TedToolkit.Geometry.Tests/BrepConverterTests/NativeMixedCornerRoundImportTests.cs)

The v24 Geometry full suite ran 17,519 cases with one algebraic saddle
length failure. The generated recheck filter selected eight cases on v31.
All passed, including the original failed case, leaving zero pending
rechecks. The v31 full Release run passed all 17,523 Geometry cases and
all 260 Sketch cases. The same v31 artifacts passed 106 cases with hardware
intrinsics disabled.
[v24 full-run receipt](../../.reference/port-verification/wr619-equivalence-candidate-v24-20261212/batch-receipt.json) ·
[v31 recheck receipt](../../.reference/port-verification/wr619-equivalence-candidate-v31-20261212/batch-receipt.json) ·
[v31 scalar evidence](../../.reference/port-verification/wr619-equivalence-candidate-v31-20261212/scalar-parity/verification.json)

The v38 grouped Release run passed all 235 cases. The three curved
whole-body sweeps pass Full validation and strict portable replay with the
native carrier spans, vertex zones, face order, and crowded edge copies.
The eight measured curve intersections and the 48 published vertex
positions match bitwise. The same frozen v38 candidate passed all 17,534
Geometry cases and all 260 Sketch cases in the unfiltered Release run.
The box and detached-wire cases reproduce the two native radial findings
on their raw bodies and pass strict validation of the compact record.
The v41 group passed all 237 cases. The through-box entry reproduces two
radial findings and ten UV trim ownership findings on the raw body. Its
strict compact record retains the pinned 20 faces, 71 edges and 26 vertices,
including the radial order, bounded carriers, plane charts and UV trims.
The v46 candidate passed 268 targeted Release cases and 143 targeted cases
with hardware intrinsics disabled. The twenty mixed-cusp rollover cases
through `TryRoundSelectedEdges` compare the pinned equal and unequal
selections in both edge orders. They check ten faces, 22 edges, 14 vertices,
Full and strict record validation, both transition edge tolerance zones,
and volume. The frozen candidate passed all 17,556 Geometry cases and all
260 Sketch cases in the unfiltered Release run. The batch receipt has zero
pending rechecks.
[v38 Release receipt](../../.reference/port-verification/wr619-equivalence-candidate-v38-20261212/batch-receipt.json) ·
[v38 Sketch evidence](../../.reference/port-verification/wr619-equivalence-candidate-v38-20261212/sketch/verification.json) ·
[v41 Release receipt](../../.reference/port-verification/wr619-equivalence-candidate-v41-20261212/batch-receipt.json) ·
[v46 Release receipt](../../.reference/port-verification/wr619-equivalence-candidate-v46-20261212/batch-receipt.json) ·
[v46 scalar evidence](../../.reference/port-verification/wr619-equivalence-candidate-v46-20261212/scalar-parity/verification.json) ·
[v46 Sketch evidence](../../.reference/port-verification/wr619-equivalence-candidate-v46-20261212/sketch/verification.json) ·
[Curved sweep regression](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/NativeCurvedWholeBodySweepPortableTests.cs) ·
[Box and detached-wire regression](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/WholeBodySweepBoxPortableTests.cs) ·
[Through-sheet trim ownership regression](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/WholeBodySweepUvTrimOwnershipTests.cs) ·
[Through-box raw radial regression](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/WholeBodySweepThroughRadialTests.cs) ·
[Through-box compact export regression](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/WholeBodySweepThroughPortableTests.cs) ·
[Mixed-cusp selected round regression](../../tests/TedToolkit.Geometry.Tests/BrepOperationsTests/MixedCornerTangentSideRolloverTests.cs) ·
[Current-pin fixture audit](../../.reference/port-drafts/current-pin-register-check-20261212/review-summary.md) ·
[Native whole-body sweep records](../../.reference/port-drafts/whole-body-sweep-current-20261212/probe-native-sweep-topology.jsonl)

The [118-case Release group](../../.reference/port-verification/wr619-seeded-plane-and-placed-native-v2-20261212/batch-receipt.json)
includes the fixed [seeded plane-section observations](../../tests/Reference/seeded_plane_section.solidcore.json)
and the [placed-revolution record](../../tests/Reference/native_placed_revolution_write.solidcore.json).
The plane section preserves the terminal UV contact and the pinned refusal
for the short cylinder route. The long route retains the measured curve.
Native v5 write and reopen preserve the capped placed revolution's geometry,
parameter domains and trims for the recorded input.

### Overall progress

Run `pwsh -File build/report-solidcore-progress.ps1` for the overall evidence count.
The denominator counts Rust source paths in the pinned library crates. The script
reads the pinned Git tree and excludes paths named for tests, fixtures, examples,
benchmarks, and binaries. Its path-based inventory can include files compiled
only for tests, such as thread oracles.

The numerator counts unique source files that a verified ledger row
unambiguously identifies in the vendored path inventory and for which
managed evidence cites a native comparison. The count includes historical
observations. A crate move can change the path count. Consult each ledger row
for its verified revision and scope.
Use the ledger's remaining gaps to decide when all behavior within a file and
across the library has been accepted. Pass `-Missing` to list paths without
credited evidence or `-PassThru` to inspect the inventory and evidence map.

The [five-module architecture](../architecture/geometry-kernel.md) is exercised by
the [hollow-cylinder regression](hollow-cylinder.md). One TUnit test covers record
exchange, measurements, and a shared-edge indexed mesh against SolidCore and
closed-form geometry.

### Boolean operation dependencies

The manifold path in `boolean/merge/p4.rs` builds on the operand tolerance
preflight in `boolean/operand_tolerances.rs`, cross-operand section discovery
in `boolean/topology_intersector/p2.rs`, and face and boundary imprinting in
`topology/proto_topology/p2.rs`. The managed Kernel prepares operand zones,
collects sections for both operands, and imprints transverse cycles with one
shared parameterization. The imprinted copies carry their source-to-descendant
face and edge relationships.

The managed classifier locates transverse fragments through common-edge
sectors and uses region queries for other connected patches. The union,
intersection and difference entry points retain and orient the selected
fragments, join the imprinted mates and populate nested material and void
shells. Empty results round-trip as a body with only the exterior region.

`Brep.MergePiecewise` and `BrepOperations.MergePiecewise` imprint B-rep
faces through a planar arrangement or paired spline sections.
The result keeps interfaces between retained regions, including a sheet
inside material. Coincident cells share one face. An isolated contact shares
the two imprinted vertices. Neighboring radial face sides form shells,
and containment places disconnected shells in the exterior or a bounded region.
The default mode keeps
material from either operand. With `mergeAsSheets: true`, the contributor
supplies its interfaces and a single-face solid such as a sphere also
carries its material. The operation also imprints free wires and isolated
shell vertices. Crossings split wires and place contact vertices on the
corresponding faces. Coincident wire spans are shared, and a wire lying on
an open face interior can form an attached slit. The receiver moves a wire
shell as a unit. The contributor classifies transferred spans by region.
A contributor without faces leaves its free topology in the separate
imprinted snapshot. [Pinned tests](../../tests/Reference/piecewise_merge.solidcore.json)
cover crossings, slits, overlapping sheets and disks, tangent contact,
interacting boxes, cylinders and spheres, and lower-dimensional region ownership.

Circular and elliptical wires use their authored angular intervals to place
contacts. Planar line intersections use the conic's support frame. Other
transverse intersections use an exact rational form and map the parameters
back to the source curve. Coincident arcs compare their covered angular runs,
including contact across a periodic seam. A bounded circular arc can exchange
through Record as a circle with an explicit edge interval.
Parabolic wires use a polynomial quadratic in the source parameters.
Hyperbolic wires use an exact rational quadratic for contact discovery and
recover the original parameter from the candidate's local transverse
coordinate. Record stores a free hyperbolic branch as a rational spline.

Selected translational and rotational sweeps expose piecewise assembly through
`BrepSweepJoin.Piecewise`. The temporary sheets supply interfaces. Existing
material is classified from the source, so a region that the sheets enclose can
remain void. Whole-body translation has a corresponding merge option.
Overlapping planar sweep walls are divided into common cells before shared
fragments are selected.
For a closed single-face sphere, the translated hemispheres and the ruled
wall share the sweep rims. Piecewise assembly sews that boundary and keeps
its enclosed region void.

Complete planar polygon contacts use the material-side rule in
`boolean/merge/p4.rs::coincident_keep`. Whole coincident boundaries retain
one copy for union and intersection and disappear for difference. A complete
opposed face on a separating plane disappears from union, leaves an empty
intersection, and leaves the first operand unchanged in difference. The
interface is joined by affine edge mates with their UV trims mapped to the
retained edge intervals. The union cleanup follows `boolean_post_process` in
`boolean/merge/p1.rs`. It merges the coplanar faces incident to declared
interface edges, rejoins eligible two-edge vertices, and reprojects trims onto
the retained affine chart. Angled ridges and incompatible mass attributes
preserve their boundaries.

For a pair of opposed polygon faces on a separating plane, the same rule also
applies when the faces overlap in part. The planar arrangement partitions
both faces and propagates new corner vertices to their neighboring trims. Union
discards the shared cells and sews only their paired perimeter edges. An inset
contact can leave an inner loop in the retained exterior face.

When affine planar bodies have both coplanar and transverse contacts, the
arrangement collects every trace before splitting the original faces. Each
fragment retains its source face and an interior classification point. The
selector uses declared coincident face pairs and their material normals for
boundary fragments, and region queries for the other fragments. The assembler
joins the exposed edges and cleans retained cuts on the original support.

For separately authored spline bodies with matching support charts and trims,
the full coincidence check compares oriented face and loop correspondences.
For opposed planar caps with curved spline rims, positive-weight control hulls
enclose each body on its own material side. A support touching the plane must
have its contacting rim covered by the cap boundary. Affine parameter
correspondence certifies each spline edge mate, including reversed rims. The
assembled union maps the UV trims to the retained spatial edge intervals.

At an erased cap, two periodic wall bands can merge when their rational rim
bases agree and their control columns continue along the same straight
rulings. The merged surface retains the primary chart axes and extends its
range. It replaces the two longitudinal seams with one spatial edge and two
oriented UV trims. A slope change keeps the intervening rim.

`TryMovePeriodicBandSeam` moves the seam of a complete periodic band, using
an exact spline restart and projecting the rim trims onto their planar caps.
For a Boolean join with different rim phases, the secondary band aligns to
the primary curve before sewing. When the wall merges, its far rim retains
a break at the former secondary seam. When the wall turns at a crease,
both meridians remain and the shared rim is split at both of their endpoints.

Full coaxial cylindrical or conical bands can coincide over only part of their
axial intervals. Where the end section correspondences certify matching radial
boundaries throughout the overlap, the cut stations divide the operands into
material spans. Exact surface restrictions supply the walls, and their end
isocurves supply the rims and planar cap trims. Difference can leave separate
material components on either side of the removed span.

For matching coaxial walls with different seam phases, the two cross sections
are compared after an axial rotation or an exact spline restart. Wall
continuation refines all four relevant end curves onto a common knot vector
and checks the replacement at the end and interface stations. Intersection
and difference retain a secondary seam break on each result cap supplied by
that operand. A fully coincident result retains the primary seam.

When complete coaxial cylinder or frustum walls with aligned seams have
different radii, the two axial profiles divide the meridian plane into
material cells. The selected cell borders revolve into exact spline walls
and planar caps. The shell assembly preserves separate material components
and assigns nested cavities to bounded voids.

General partial curved strips, varying radial overlap with different seam
phases, coincident surfaces on different charts, and multiple definitions of
a curved imprinted section still need coverage.
The wire and isolated vertex rules for
nonmanifold inputs are in `boolean/merge/p5.rs`.

`Brep.EvaluateBooleanForest` applies typed postfix tokens and returns the
expression results followed by unused operands. `Brep.FoldBoolean` applies
the same material operation from the last operand to the first. Both APIs
use snapshots and have portable equivalents on `BrepOperations`.

`Brep.BooleanPlanar` combines bounded polygonal sheets in a common plane.
The area operations keep holes as trim loops and use a face for each connected
area. `PlanarBooleanOperation.Merge` keeps the imprinted fragments and their
cuts. Fragments of the primary sheet can share a cut, and copied portions of
the secondary sheet keep their own boundary topology. The portable operation
accepts these results directly as subsequent inputs.

`Brep.SplitFaces` applies bounded tools in order and counts the additional
fragments for each selected face. It preserves shared edge splits on adjacent
faces and uses a single seam vertex for a closed cut inside a face.
`Brep.SplitBody` and `Brep.SplitBodyBySheet` return the negative and positive
parts in the cutter's chart orientation. Both parts carry a section face when
the cut separates material. A missed tool returns the input in both slots,
and a tool that meets the body without dividing it returns no parts.

`Brep.IntersectPlane` collects trimmed section curves across the body. Each
entry carries its contributing face and the UV trace on that face. A curve
fully covered by an earlier result retains the earlier source. Both the
spatial curve and face trace have portable forms in `BrepOperations`.

`Brep.IntersectBoundary` returns the spatial contacts between two selected
faces or between two bodies. Each curve and point carries its source face pair
and both UV witnesses. Portable curve inputs can also be queried against one
face or the whole body through `BrepOperations.IntersectCurve`.

`Brep.ProjectCurve` intersects the directional sweep of a bounded source
curve with the selected faces and clips each result to the face's trims.
The result includes receiving face UV and source spline parameters with
signed distance along the normalized direction. A supplied distance bounds
the sweep from the source. An omitted distance reaches both directions.

`Brep.ProjectAndTrim` partitions the faces along the projected curves and can
keep or remove the side of a reference point. A split keeps every resulting
fragment. A projected curve ending inside a face forms a slit with two
opposite uses of the same edge. The portable operation is available on
`BrepOperations`.

`BrepPrimitives.CreateTrimmedSurfaceSheet` builds a sheet on an existing
spline from a spatial outer loop and optional holes. It retains the support
chart and certifies each recovered UV trim against its spatial curve. At C0
crease knots it returns separate sheets, with one boundary edge on each
side of each occupied crease interval. The partition uses U creases when
present and V creases otherwise.

`Brep.SplitFaceByCurves` partitions one face and returns an interior point
for each result face. Straight networks can cross on an affine face. Open
and closed cutters with recoverable UV traces retain their spline geometry.
An open trace can cross an existing boundary or meet an earlier cut, and a
boundary split also updates the trims on neighboring faces. Several traces
can meet at interior endpoints to form an open path or a closed loop.
Each source span along the path remains a separate edge in its own parameter
interval. Contacts between different cutters can introduce vertices in the
interior of a span. Coincident spans share one edge. A single open cutter
with a transverse self-crossing retains its traversal on one edge, as in
the pinned kernel. A cut that produces no new region or leaves a hanging
edge returns null.
On cylindrical and conical walls, a circular cutter crossing the seam
uses one spatial vertex with a UV representative on each side of the chart.
The result uses the support's isocurve parameters and retains the cutter's
start and end sites, including an off-seam start of a full circle.
`Brep.RemoveFaces` can discard an unwanted region or open a solid. It
keeps authored radial neighbors of surviving shared edges in cyclic order.
Both edits return new snapshots and accept portable records in `BrepOperations`.
Result face IDs refer to the edited snapshot.

`SurfaceSeams.PlaceInWidestGap` measures the angular coverage of spatial
boundary loops and places the sweep seam at the midpoint of the uncovered
interval. For a full turn it keeps the existing seam or uses a supplied
seam point. The returned analytic surface covers the same points after its
angular origin moves. A torus also returns an independent tube seam measured
from its outer equator. The portable surface entry point is
`SurfaceOperations.PlaceSeamInWidestGap`.

For polynomial and positive-weight rational B-spline boundaries on cylinders,
cones, spheres, and ring tori, seam placement checks every active knot span.
It bounds angular derivative and quadrant-crossing roots in Bernstein form
and evaluates the remaining candidate sites. This captures excursions confined
to a short span. On the torus regression, the pinned Rust implementation
misses the tube peak on a single edge. The analytic peak and the pinned
replay with the same edge split at its knots both agree with the managed
result.

The shell queries distinguish topological exterior ownership from a proven
geometric enclosure.

`CurveBounds.TryGetTightBounds` encloses a finite curve interval with an
explicit error limit on each box face. Positive-weight Bézier spans use
the sign of the rational derivative to rule out internal extrema. Ambiguous
spans subdivide until their control hull fits between enclosing bounds and
observed points. A positional break contributes both one-sided limits.
An opt-in argument extends the end spans of Hermite and B-spline curves.
Rational continuations require a positive denominator from the active end
to the requested interval, including any intervening part.

`FindClosestPointToRay` measures closest approach to a forward ray on a
bounded source interval. It returns the source parameter and knot side,
the curve witness, the ray witness, and the distance. A ray pointing away
from the curve can reach its minimum at the ray origin. The B-rep edge
entry point uses the stored edge interval and tolerance.

`SampledCurveDeviations` reports the worst of evenly spaced point drops
to a curve or a bounded surface and returns the ordered source and target
pairs. Coincident-domain polynomial splines can also supply a certified
whole-curve upper bound. The offset query reports the largest sampled
error from a requested distance.

`ProjectOntoPlane` projects a spatial spline or a spline in one plane
frame into another plane's orthonormal chart. It preserves degree, knots,
weights, and parameters. A point or line image can also carry its full
extent, including extrema reached between knots. `SplitByControlBudget`
partitions a clamped spline at existing knots and preserves the original
parameter intervals. The Ops entry points also accept portable planar
spline records.

`TryProjectOntoPlane` clips exact spatial curves to a source interval and
can reverse their traversal, verify modeled endpoints, and require a
plane parallel to the target. A complete authored conic can also report
the axes of its projected ellipse. Partial arcs carry an exact rational
spline chart. `ProjectEdgesOntoPlane` preserves the result order of a
selection and reads portable curve and vertex records directly.

For an input spline, `CertifiedSourceArc` reports a circular portion when
every retained Bézier span lies on the inferred circle and follows one
angular direction. A validated conic label on a complete spline can also
provide an analytic ellipse image without changing the stored spline
parameters.

`PlanarSplineFits` interpolates planar samples with natural end conditions
or an exact periodic seam. It returns the defining chord-length Bézier
spans or clamped cubic pieces within a control budget. A compact form is
used when its Bézier coefficients agree with the interpolation to roundoff.
`ProjectFit` projects the fitted geometry and can report the complete
linear extent of a retracing image.

`PlanarHatching.Generate` clips continuous lines, dashes, and point
marks to a polygon with disjoint holes, a disk, or a concentric annulus.
Use `HatchOperations.Generate` for portable pattern and region records.
Provide a common coordinate unit for the region, spacing, and dash lengths.
Each polygon closes implicitly. Signed spacing and phase control traversal
and alignment across the whole region, including along lines that cross a hole.
Strokes retain clipped endpoints and dots require strict interior membership.
Expansion returns a complete mark sequence or throws for invalid geometry,
uncertain contact, or exhausted limits.

`Transform3d.CheckAffineRegularity` proves a lower scale-ratio bound before
`TryInvertRegularAffine` inverts a map. `TransformBounds` encloses the affine
image of a finite box with outward rounding. `PlanarSurface3d.TransformRigid`
preserves the UV scales and restores square axes while retaining authored
skew axes. `Quadrilateral3d` provides aspect-based parallelogram construction,
fractional evaluation, and offsets to both sides of its supporting plane.
`PointOperations.HasOrderedNearbyCorrespondence` checks proposed partners
in portable planar point sets with a bounded candidate budget.

`PlanarProfileLoop` retains line, arc, rational quadratic and polynomial
Bézier segments in traversal order. It evaluates points and exact homogeneous
spans, integrates signed area with a roundoff bound, and reports an undecided
result when a point's relation to the boundary cannot be resolved.
`PlanarProfileOperations` supports the same area and containment queries for
records and assigns clockwise holes to their innermost counterclockwise owners.
`PlanarProfileRecognition` recognizes one circular or elliptical turn from the
stored boundary. It also reads the directed ellipse arc of a rational quadratic
and the winding of points already admitted to a round wall.
`PlanarProfileLoop.GetPlacement` classifies line and arc loops as clear inside,
clear outside, coincident within tolerance, or crossing.
`PlanarExportOperations` produces portable line, circle, circular arc,
ellipse, spline and bulged polyline shapes for external geometry writers.
It checks the target scalar encoding while preserving the stored output values.
Bounds queries enclose full circular and elliptical supports, including the
supporting circles of bulged paths.
`PlanarProfileTopology` checks admission and splits boundaries at repeated
vertices for face construction. `PlanarProfilePlacement` lifts profiles to
exact spatial curves. Its topology entry point rephases a circular support
to the arc's starting ray and applies the construction zone to near-full
turns. `PlanarProfileOperations.ExtrudeRegion` sweeps one admitted region
with its holes along the frame normal and returns a capped B-rep record.
`Brep.ReadPlanarSheetProfiles` and `PlanarProfileOperations.ReadSheetProfiles`
read a planar sheet's spatial edge intervals into canonically ordered regions.
They retain lines, circular arcs, rational quadratics and polynomial Bézier
spans, recover clockwise holes, and report shared topological vertices across
faces. Faces on planes parallel to the profile frame may sit at different levels.
`Brep.ReadPlanarEdges` reads selected edge intervals in a planar frame. It
retains proved lines and arcs and otherwise preserves the projected clamped
spline controls, knots, and relative weights. `PlanarProfileFitting.FitLoop`
fits cyclic section samples using radial, turning, and chord tests for circles,
or joins the original straight runs into polygon sides.
`PlanarProfileOperations.Boolean` performs union, intersection, and difference
on portable planar regions using bounded pieces of the input curves.
`PlanarProfileOperations.ExtrudeRegions` normalizes their planar union before
sweeping, retains disjoint material components such as an island in a hole,
and refuses components that touch at a boundary.
`Brep.TryGetPrismSection` and `PlanarProfileOperations.GetPrismSection` verify
the two caps, spanning walls, and shared topology before returning a section
with cap levels and an enclosed volume. The proof covers convex straight or
circular outlines with separated circular holes. The prism equivalence
queries return an undecided result when they cannot prove a common axis.
`CellGridLattice` and `CellGridOperations` evaluate indexed centers and complete
openings for square, hexagonal, triangular, circular and regular polygon grids.
Centers are computed directly from signed indices in the anchored, rotated
lattice. Their `Plan` methods accept closed field loops in either winding,
with depth alternating between field and keep-out. `Whole` keeps complete
cells with optional clearance. `Free` trims openings to the field and keeps
its circular arcs. On tiling grids, `Snap` moves eligible straight boundaries
toward the material, uses lattice chords for partial openings, and selects
the largest fitting single-chord piece beside unsnapped edges. An inset
moves eligible outer edges by additional lattice lines. Field and keep-out
modes can be set independently. Circle and regular polygon grids use
whole clipping for snap settings.

`BSplineVolume` stores Cartesian control points and optional positive
weights with W varying fastest. The volume reports the outer-knot
parameter box and the multiplicity-derived continuity of the knot planes.
`PartitionParameterCurve` splits a UVW spline at the bounded knot planes
when the lattice reports an interior continuity break. The returned
intervals retain the source parameters, including any portions outside
the volume. Control bounds always enclose the full lattice. The inverse parameter
seed averages the expanded knots at the closest control. The pinned build
returns a failure for direct B-spline volume evaluation.

`TwistVolume`, `BendVolume`, and `UnbendVolume` provide analytic volume
maps in a chosen frame. They evaluate local parameters in model space,
map model-space points through the local frame, and provide Cartesian
partials through third total order. The bend inverse reports both signed
parameters at the primary period seam. Unbend queries distinguish its
branch cut from the radial singularity.

`VolumeMap3d.GetImageBounds` encloses a parameter box in world coordinates
and in an oriented box. A twist sweeps four transverse corners through
their angular intervals. A bend uses the annular sector extrema and
aligns its oriented enclosure to the middle of the sector. Unbend
includes an interior radial minimum and both limits of its angular cut.
An encoded unbounded end stays unbounded when the image direction
requires it. A composition propagates oriented enclosures through the
remaining maps. `BendVolume.TryTrimParameterBounds` clips the radial
range and folds the angular interval into its primary period.

`VolumeMap3d.Then` composes maps in order, converting each model-space
result into the next map's frame. `MapDerivatives` differentiates in the
model-space input coordinates. The inverse seed query walks the chain
backward and keeps distinct seam branches. `CurveInVolume3d` and
`SurfaceInVolume3d` apply the same chain rule in their source parameters.
Either may read its source positions as local parameters or model-space
points. The surface clamps to its supplied UV rectangle and supports
third-order partials when the source is a Cartesian or homogeneous spline.

`ContainsParameters` and `ContainsModelPoint` check the input to each
map in a composition. `UnbendVolume.ContainsParameterSegment` also checks
whether a local segment crosses the angular cut and whether its supporting
line passes within the radial singularity tolerance.

`GetInverseParameters` and `GetInverseModelPoints` return analytic inverse
candidates with their round-trip distances in model space. Parameter
queries can restrict the returned candidates to a source box and choose
the one nearest to a source point. A bend seam can supply both signed
parameters and an unreachable output can supply a nonzero residual.

`AffineVolume` uses the existing affine transform data type for direct
evaluation, derivatives, inverse seeds, and image bounds. The embedded
curve and surface wrappers can extract exact splines through affine maps,
constant-height twists, fixed-angle bends, and unbends along one radial
direction. They preserve the original parameterization through each
supported stage. The extraction checks every spline control against the
slice within evaluation roundoff.

`TryGetExactImage` also permits a change of chart. A bend generates a
directed circular arc from an ordered axial-height and radius slice, and
a cylindrical rectangle from a separable plane at fixed radius. An
unbend returns a line segment or rectangular plane for coaxial geometry
contained in one angular branch. `TryGetExactImagePieces` splits a coaxial
arc or cylindrical rectangle at the interior cut of a single unbend.
Each piece carries its source interval or rectangle, and both sides keep
their own limit at the cut. Surface images carry the new UV rectangle and
the inherited normal orientation.

`BrepMesh.EdgeFaces` retains each source edge's distinct incident faces in
radial order. `GetFaceEdges` and `TryGetTriangleVertices` query source
incidence and indexed vertex positions directly. The same periodic face
appears once at its seam even when it uses the edge twice.

[Planar fills and quality meshes](planar-mesh-fills.md) cover standalone
polygonal regions, overlapping or abutting unions, and a welded B-rep mesh
entry point for geometric analysis and export. The quality mesh specification
applies SolidCore's chord floor, default minimum angle, and model-space sizing
rules to the shared-edge planner.

`BrepTessellator.TryCreateCoarseMesh` applies a body-sized chord and facet
angle to the shared-edge planner and accepts the complete mesh within a
caller-owned triangle budget. The face count is the admission floor. The
actual triangle count is charged only after validating finite positions.

[Rigid mesh placement and NURBS grids](nurbs-mesh-grid.md) cover reusing an
indexed mesh at another proper rigid pose and preparing a curvature-driven
tensor grid on a spline surface. The NURBS path checks both diagonals and
the edge midpoints of every retained cell. It also fills trimmed faces from
authored boundary polylines and measures sampled facet deviations against
the exact support.

The [prism cut classifier](prism-cut-parts.md) uses cap levels and the
spatial curves and trim intervals of the section edges to classify a
fragment at a target face.

[Projected outline cleanup](projected-outlines.md) normalizes planar
pieces in edge stretches and silhouettes, snaps shared endpoints, merges
coincident geometry and measures point proximity. The directional edge
query selects intervals by incident-face orientation and projects them
onto a plane while preserving source edge indices.

### Sheet panel development

`SheetPanelChart` develops the outer boundary and holes of a single
planar, cylindrical or conical panel. The result identifies the source
segment of each flat segment. The chart also maps points and directions
to the neutral surface, recovers the authored parameters, and evaluates
the spatial panel at a signed material depth.

Cylindrical rolls use the mid-thickness radius. Their nonuniform
scaling preserves conics and Bézier curves. On a cone, constant-angle
lines remain straight and constant-distance lines become circular
arcs. Diagonal lines become cubic Hermite pieces with a fourth-derivative
error bound. Other cone boundaries use the native chord sampling rule.
Cone regions crossing the neutral apex and spirals exceeding the
piece budget produce typed refusals.

`SheetDevelopmentOperations.DevelopPanel` accepts portable chart and
profile records and returns the neutral region and segment references.
`SheetLayout.Develop` and its portable Ops entry point place panels
connected by seams and bends. The largest anchored or
unanchored panel starts each component. Unanchored components are packed
beside the fixed components. Additional joints report the displacement
and angle needed to close their loops.

A bend zone uses its neutral allowance and the setbacks from the
authored anchors. Per-panel trim regions describe material to remove
around the zone and the tails. Notches stop the tail at the tangent.
Slots cut back material beside the bend, with an unrelieved-end report
when a nonpositive slot width leaves material there. A torn end uses a
piecewise cubic fit that follows the tear plane through the folded
thickness. The fit uses SolidCore's sampled tolerance and returns a
typed refusal when the fit exceeds its span budget. Round and square
corner reliefs cut the flat layout where two bend centerlines cross.
Authored cuts move with their neutral panel charts.

`SheetLayout.Fold` and its portable Ops entry point take one spatial
root frame for each developed piece. They place authored charts through
seams and bends, and report the spatial residual of an additional
joint closing a loop. Panel coordinates map between the neutral
development and the spatial material. Bend coordinates also map back
from space to the flat sheet, returning the material depth and direction.

`SheetRipLap.GetCutbacks` and its portable Ops entry point compute
the two cutback distances from a miter gap or fixed setbacks.
`SheetConnection.Rip` cuts back the boundary on each panel's surface and
then carries the offset into the neutral chart. A uniform planar cutback
preserves an exact line or circular arc where possible. A sampled edge
uses a clamped cubic interpolant where its offset curves. The layout
follows separate stretches around notches, splices each replacement
into the outline, and identifies its joint in `RipJoints`. Connected
pieces follow seams and bends. The layout can also cut a panel along
its own seam. Fold roots continue to correspond to the resulting
connected pieces.

SolidCore returns the developed panels, bend zones, trims and cuts separately.
SolidCraft assembles them into a manufacturing blank in the document layer.
See [the pinned development result](../../externals/solidcraft/solidcore/crates/solidcore/src/develop/flat.rs)
and [the document-layer assembly](../../externals/solidcraft/crates/doc/src/sheet_surface.rs).

`HermiteCurveApproximation.GetSmoothSpans` and its portable Ops entry
point expose the derivative bounds and the separate position rounding
allowance for each span. Lines, circles, ellipses, polylines, and
positive-weight splines are supported within the admitted control-net
limits. Evaluate each span from its own side at a knot or corner.
`TryGetSubdivision` bisects any interval whose supplied bound exceeds
the tolerance. `GetCubicErrorBound` gives the interpolation remainder
for exact endpoint data. Include the applicable endpoint and map rounding
allowances when bounding a numerical approximation.

## What completes a capability

Record the exact SolidCore source and symbols, managed entry point, covered input domain,
and migrated TUnit regressions. Compare the managed implementation with observations from
the pinned Rust implementation. Assert closed-form results or geometric invariants
independently of native output. For numeric comparisons, document the units, scale, and tolerances.
Match discrete statuses, topology, and failure semantics using canonicalized observables
where ordering is unspecified. A known divergence needs its own narrow test and
explanation. Record the source commit for the observation and whether it is
current or historical. A historical replay proves regression coverage for
its recorded revision. Current-pin conformance requires the corresponding
managed comparison with current-pin evidence. Track capabilities whose input
domains, boundary cases, or failure behavior still need coverage in the
SolidCore ledger. The source unit count helps find gaps in the inventory.

Adapt useful SolidCore documentation with its owning batch. The initial
[geometry model](../geometry-model.md) introduces parametric geometry, oriented uses,
trimming, meshing, and tolerance contracts. Later guides cover solver tolerances, B-rep
validity, booleans, sweeps, blends, and model I/O as those contracts are implemented.

## Versioning

| Identifier | Meaning |
| --- | --- |
| Geometry NuGet version | Independent SemVer from the project file. The `0.x` preview line describes C# API evolution and delivery maturity. The curve and surface preview is `0.1.0-alpha.2`. |
| SolidCore algorithm baseline | The source commit and Rust toolchain in [solidcore-pin.json](../../solidcore-pin.json). The Rust probe also locks its Cargo dependencies. |
| Capability coverage | Each batch records its managed and reference evidence. Coverage follows that evidence independently of the package version. |

A SolidCore update changes its Git link, baseline manifest, and affected reference
results together. Package releases follow managed API compatibility and feature delivery.
