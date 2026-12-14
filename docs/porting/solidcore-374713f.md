# SolidCore feature parity at `374713f0`

This ledger tracks independently observable behaviors for [Geometry PR #6](https://github.com/TedToolkit/TedToolkit.Geometry/pull/6). The [active pin](../../solidcore-pin.json) identifies the Rust source used to settle numerical, topology and refusal differences. The [main SolidCore ledger](solidcore.md) retains detailed historical evidence.

**Current-pin progress: 15 of 37 identified behaviors verified.** The inventory covers the upstream delta mapped so far. Expand it as additional changes are traced to public behavior. Every verified row specifies the covered inputs or regressions.

| ID | Caller-visible behavior | Rust and managed entry | Status | Evidence or next case |
| --- | --- | --- | --- | --- |
| KERN-01 | Expansion arithmetic, sign and out-of-range refusal | `solidcore-kernel/src/geom/expansion.rs` and `FloatingPointExpansion` | Verified | `FloatingPointExpansionTests` with `floating-expansion`. Exact terms, estimate, signs and fallback on the recorded vectors. |
| KERN-02 | Conservative point reach of an axis-aligned bound | `extent3d.rs::may_reach_point`, `affine.rs::point_may_reach_box`, `Bounds3d.MayReachPoint` and `TransformOperations.PointMayReachBox` | Verified | [Bounds3dMayReachPointTests](../../tests/TedToolkit.Geometry.Tests/Bounds3dMayReachPointTests.cs) port the pinned near-boundary and conservative fallback cases through Kernel and Ops. |
| KERN-03 | Tangent curve contacts and signed contact intervals | `cad-geom` contact predicates and `BrepIntersections` | Queued | Select a new tangent case and audit interval ordering and endpoint tolerance. |
| KERN-04 | Bounded spline surface intersections | `solidcore-ssi`, `SurfaceIntersections` and `BrepOperations.IntersectBoundary` | Queued | Map the new seed and termination cases to managed public input ranges. |
| KERN-05 | Intersect an infinite line with a set of planes | `plane_height.rs::line_planes_meet`, `cap.rs::line_planes_points` and `Plane3d.IntersectLineWithPlanes` / `BrepOperations.IntersectLineWithPlanes` | Verified | [PlaneIntersectionParityTests](../../tests/TedToolkit.Geometry.Tests/PlaneIntersectionParityTests.cs) reproduce the native crossing and degenerate line, plus negative line parameters, unsigned distance, duplicate hits, input order and the inclusive near-parallel threshold. |
| KERN-06 | Compute the least unsigned turn between vectors | `vector3d.rs::least_turn_to`, `affine.rs::turn_between` and `Vector3d.TryGetLeastTurnTo` / `TransformOperations.TryGetTurnBetween` | Verified | [Vector3dLeastTurnTests](../../tests/TedToolkit.Geometry.Tests/Vector3dLeastTurnTests.cs) cover the native cross axis, fallback axis and refusals. Two pinned arithmetic witnesses compare exact bits in the regular and ratio-extreme `atan2` branches. |
| KERN-07 | Find an isolated point shared by three planes | `plane_height.rs::three_planes_meet`, `cap.rs::three_planes_point` and `Plane3d.IntersectThreePlanes` / `BrepOperations.IntersectThreePlanes` | Verified | [PlaneIntersectionParityTests](../../tests/TedToolkit.Geometry.Tests/PlaneIntersectionParityTests.cs) cover the native box corner and shared ridge, plus the 1e-9 determinant cutoff, invalid normals and a nonfinite point. |
| TOPO-01 | Trim loop roles, winding and parent assignment | `FaceProps::set_props_stage3_mut` and `Brep.TryClassifyFaceLoops` | Verified | `BrepFaceLoopContainmentTests` with `face-loop-containment`. Covers nested loops, disjoint clocks and a boundary-touch refusal. |
| TOPO-02 | Trimmed face curve intervals and isolated contacts | Native typed face-curve classification and `Brep.ClassifyFaceCurve` / `TryClassifyFaceCurve` | Verified | `ClassifyFaceCurveTests` and `TryClassifyFaceCurveTests` with `face-curve-classes`. Includes interval endpoints, hole crossings and vertex contacts. |
| TOPO-03 | Boolean union at a tube or counterbore rim | Native case `3194`, `Brep.Boolean` and `BrepOperations.Boolean` | Queued | Replay the shared rim and map the retained material, trims and topology. |
| TOPO-04 | Stitching and healing of close freeform edges | `solidcore-kernel/src/heal`, `solidcore-ops` stitch tests and `ProtoTopologyManager` | Queued | Select updated seam and gap cases and compare repair versus refusal. |
| DRAFT-01 | Draft support refuses a neutral plane past the cone apex | `offset/draft/definition.rs::cone_draft` and `Brep.TryDraftSurface` / `BrepOperations.TryDraftSurface` | Verified | [TryDraftSurfaceTests](../../tests/TedToolkit.Geometry.Tests/BrepTests/TryDraftSurfaceTests.cs) cover the 10→5 mm × 10 mm frustum. Neutral Z=21 and 25 mm now give `NeutralPlanePastApex`; Z=15 mm succeeds. The 6° cylinder still gives `ConeCloses`; 5° succeeds. The recorded native test excludes the exact apex at Z=20 mm. |
| DRAFT-02 | Draft a flat cylinder wall beyond its lower rim | Native case `3639`, `solidcore-ops/src/offset/tests.rs` and `Brep.DraftFaces` | Queued | Native `a_cylinder_flat_drafts_past_the_lower_rim` expects one manifold 5-face body, 45053.297035 mm³ ±0.001 at 20°, and 44113.655202 mm³ ±0.001 at 14.78°. Trace stock completion and the closed section through `move_draft_onto`, `draft_rim` and `apply_draft_rim`. |
| DRAFT-03 | Retain face and edge origins through that draft | Native case `3639` history and the managed draft Ops entry point | Queued | The neutral chord's selected plane must trace to the one original plane. The two top edges must each retain their tested single origin. Depends on the closed section for DRAFT-02. |
| OFFSET-01 | Shell a bore on or away from a spline seam | Native offset case `29686` and managed shell Ops | Queued | Compare both bore placements and the retained seam topology. |
| OFFSET-02 | Offset a wall past a rim notch | Native offset case `26099` and `BrepOperations.OffsetFacesWithHistory` | Queued | Replay the modified wall, unchanged neighbours and their history. |
| BLEND-01 | Construct an asymmetric chamfer through a notched lip | Native cases `25627` / `25628` and the managed edge-blend entry point | Queued | Map trim endpoints and the affected rim with the native side distances. |
| BLEND-02 | Carry a round across near-tangent line and arc supports | Native tangent-rollover regressions and `ExactRoundBuilder` | Queued | Compare the propagated chain, blend faces and refusal case. |
| SWEEP-01 | Transport a profile with controlled sweep framing | `solidcore-ops/tests/controlled_sweep.rs` and `BrepOperations` controlled sweep | Queued | Compare frame transport, wall ownership and cap orientation on changed cases. |
| SWEEP-02 | Loft across a long rim with matched rails | Native case `29124` and `BrepPrimitives` loft | Queued | Compare paired stations, section winding and loft end frames. |
| SWEEP-03 | Sweep a complete body along translational motion | `solidcore-ops/src/swept_volume.rs::swept_volume_along` | Queued | Map the public C# contract and compare the material envelope and refusal conditions. |
| QUERY-01 | Scan wall thickness and classify missing material | `solidcore-ops/src/wall_scan.rs::wall_scan` | Queued | Map the managed query contract, hit order and wall verdicts. |
| SHEET-01 | Separate developed sheet zones and cuts | `solidcore-develop/src/flat.rs` and managed sheet development Ops | Queued | Identify current native observations for zones, cut contours and orientation. |
| THREAD-01 | Build a rounded tilted thread without losing its end topology | Native offset case `31237` and `ThreadGrooveOperations` | Queued | Replay the thread-end and cap consistency case and compare the resulting body. |
| STEP-01 | Read ordered STEP bodies and keep independent import failures | `solidcore-step/src/topology.rs` and `StepGeometryReader` file import | Verified | `StepFileImportTests` with `step-file-import`. Existing body ordering, topology assertions, tolerance retry and failure isolation pass. |
| STEP-02 | Preserve STEP shell incidence and edge-use orientation | `solidcore-step-export/src/map.rs` and `StepGeometryReader` file topology | Verified | `StepFileTopologyTests` with `step-file-import`. Body graph, oriented uses, face names and dangling references. |
| STEP-03 | Apply STEP units and preserve signed parameter trims | `solidcore-step-export/src/map.rs` and `StepGeometryReader` file units | Verified | `StepFileUnitsAndParameterCurvesTests` with `step-file-import`. Unit contexts, signed trims and per-curve diagnostics. |
| STEP-04 | Map authored analytic and spline STEP geometry | `solidcore-step-export/src/map.rs` / `geom.rs` and `StepGeometryReader.ReadFileGeometry` | Verified | `StepFileMappedGeometryTests` with `step-file-import`. Signed conics, spline samples, polygon inference and face supports. |
| STEP-05 | Recover usable STEP geometry when a sibling body fails | `solidcore-step-export/src/map.rs` and `StepGeometryReader.ReadFileGeometry` | Verified | `StepFileGeometryFallbackTests` with `step-file-import`. Covers shared edges, structural fallback and diagnostic order. |
| STEP-06 | Read physical material names and link them to STEP targets | `solidcore-step/src/material.rs::read` and `StepGeometryReader.ReadMaterials` | Verified | [StepMaterialParityTests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepMaterialParityTests.cs) cover product definitions, shape aspects, first usable name, partial properties and skipped occurrence properties. |
| STEP-07 | Normalize STEP density to grams per cubic centimeter | `material.rs::grams_per_cm3`, `units.rs::{grams,length_mm}` and `StepStatedMaterial.DensityGramsPerCubicCentimeter` | Verified | [StepMaterialParityTests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepMaterialParityTests.cs) check exact steel/aluminum conversions, pound per cubic inch to `1e-12` relative tolerance, complex conversion factors and unreadable units. |
| STEP-08 | Reconstruct shallow STEP walls bounded by lines and arcs | `solidcore-step/src/assembly/walls.rs` and `StepGeometryReader` assembly import | Queued | Compare the repaired wall, winding and closed-body result. |
| STEP-09 | Keep doubled zero-volume faceted shells as open surfaces | `solidcore-step/src/assembly/exterior_voids.rs` and `StepGeometryReader` assembly import | Queued | Replay the zero-volume shell cases and check ownership and openness. |
| CADIR-01 | Write mixed solid and sheet data with per-region shells | `solidcore-cadir/src/write.rs` and `CadIrGeometryWriter` | Queued | Compare canonical material-region shell assignment and supported record types. |
| TESS-01 | Compact planar faces without disconnecting curved neighbours | `solidcore-tess::PlanarFaces::Compact` and `BrepTessellator` | Queued | Native cases cover box triangle count, a disk, shaped splines and shared boundary edges. |
| TESS-02 | Certify the first face hit against competing ray candidates | `solidcore-tess/src/ray.rs::Scene::front` and the managed first-face query path | Queued | Compare the visible owner, obstruction ordering and insufficient-certificate refusal. |
| TESS-03 | Subdivide UV regions while preserving trim loops | `solidcore-tess` lazy UV division and `PlanarTriangulation` | Queued | Map the changed subdivision and work-limit cases with trim-preserving mesh output. |

## Release evidence

| Candidate | Targeted | Full suite |
| --- | --- | --- |
| `9715ebd`, predecessor | 52 passed with four saved current-pin captures. | Passed. [Geometry verification](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/49198699948). |
| First C# integration candidate, manifest `069B6730…FCD72` | 92 passed, 0 failed, 0 skipped. Release build 53.56 s, targeted execution 1.37 s. Pending rechecks 0. | Release receipt records no local unfiltered run. |
| Second C# integration candidate, manifest `A2200642…47672` | 103 passed, 0 failed, 0 skipped. Release build 33.17 s, targeted execution 1.61 s. Pending rechecks 0. | Full Release verification runs on the pushed Draft PR. |

The [current SolidCore parity job](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/49198699820) passed on the predecessor. The feature table assigns credit to behaviors traced to specific assertions.

## Handoff

- The fixed Rust regressions live under the vendored `solidcore/crates` tree. The [SolidCore pin](../../solidcore-pin.json) records the exact submodule and source tree. Use the pinned numeric thresholds, discrete outcomes and topology identity as the acceptance contract. In particular, the apex witness uses the native test's two clear-side offsets.
- The four audited input snapshots are bundled under `tests/Reference`: `step_file_import`, `floating_expansion`, `face_loop_containment` and `face_curve_classes`. New bounds, draft and material regressions carry the corresponding source cases inline in TUnit. The predecessor draft probe observed `ConeCloses` at both 21 and 25 mm before the C# repair.
- Freeze the next candidate and carry any pending filter forward using the [Release batch receipt workflow](README.md#release-batch-receipts). Retain separate targeted and full results. The local evidence for this batch is under `.reference/solidcraft-update-audit-7fce0d9/proof/`; the checked-in tests and fixtures can replay the comparisons on another machine.
- For DRAFT-02, port stock completion and the closed section before matching IDs in DRAFT-03. The managed open-plane cut supplies section edges. The upstream operation also fills or heals the stock, seals the cut, and restores source attributes and ancestry. The fixed case files are named `3639-draft-split-cylinder-past-the-lower-rim` under `solidcore/crates/solidcore/tests/kernel_cases/booleans/`.

### Replay the new managed cases

From the Geometry root, run the pinned cases bundled with this change.

```powershell
$filter = '/*/*/(TryDraftSurfaceTests|Bounds3dMayReachPointTests|StepMaterialParityTests|PlaneIntersectionParityTests|Vector3dLeastTurnTests)/*'
dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter $filter
```

For least-turn audits, the input from `(1, 0, 0)` toward `(1, 0.015411376953125, 0)` yields angle bits `0x3F8F8F5C42EB1403`. The original platform call yielded `0x3F8F8F5C42EB1402` on Windows. The exact tests also cover the extreme negative-X quadrant's low-part correction.
