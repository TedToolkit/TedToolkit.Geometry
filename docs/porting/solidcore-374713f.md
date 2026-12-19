# SolidCore feature parity at `374713f0`

This ledger tracks independently observable behaviors for [Geometry PR #6](https://github.com/TedToolkit/TedToolkit.Geometry/pull/6). The [active pin](../../solidcore-pin.json) identifies the Rust source used to settle numerical, topology and refusal differences. The [main SolidCore ledger](solidcore.md) retains detailed historical evidence.

**39/39 identified behaviors verified (100%).** Each row specifies the covered inputs or regressions. The count covers the mapped PR delta. The [source inventory](solidcore.md) also tracks historical comparisons and is counted separately.

| ID | Caller-visible behavior | Rust and managed entry | Status | Evidence or next case |
| --- | --- | --- | --- | --- |
| KERN-01 | Expansion arithmetic, sign and out-of-range refusal | `solidcore-kernel/src/geom/expansion.rs` and `FloatingPointExpansion` | Verified | `FloatingPointExpansionTests` with `floating-expansion`. Exact terms, estimate, signs and fallback on the recorded vectors. |
| KERN-02 | Conservative point reach of an axis-aligned bound | `extent3d.rs::may_reach_point`, `affine.rs::point_may_reach_box`, `Bounds3d.MayReachPoint` and `TransformOperations.PointMayReachBox` | Verified | [Bounds3dMayReachPointTests](../../tests/TedToolkit.Geometry.Tests/Bounds3dMayReachPointTests.cs) port the pinned near-boundary and conservative fallback cases through Kernel and Ops. |
| KERN-03 | Tangent curve contacts and signed contact intervals | `solidcore-kernel/src/intersect/curve_class` and `BrepOperations.Boolean` | Verified | [Spatial and UV lenses](../../tests/TedToolkit.Geometry.Tests/BrepFaceCurveClassificationTests.cs) retain the pinned tangent and deeper intervals at equal stored tolerances. [Paired line and arc contacts](../../tests/TedToolkit.Geometry.Tests/ProtoTopologyManagerTests/PairedFaceContactTests.cs) cover the dimension tie and notch threshold in both directions. The radius-3.75 cut still removes the expected volume. |
| KERN-04 | Bounded spline surface intersections | `solidcore-ssi/src/lib.rs`, `SurfaceIntersections` and `BrepOperations.IntersectBoundary` | Verified | [Eleven spline regressions](../../tests/TedToolkit.Geometry.Tests/SurfaceIntersectionsTests/BoundedSplineParityTests.cs) add reversed wavy graphs, a swapped subpatch, an inexact extraction, pole and seam exits and a polar touch to the [fitted and translated sections](../../tests/TedToolkit.Geometry.Tests/SurfaceIntersectionsTests/PinnedSplineIntersectionTests.cs). |
| KERN-05 | Intersect an infinite line with a set of planes | `plane_height.rs::line_planes_meet`, `cap.rs::line_planes_points` and `Plane3d.IntersectLineWithPlanes` / `BrepOperations.IntersectLineWithPlanes` | Verified | [PlaneIntersectionParityTests](../../tests/TedToolkit.Geometry.Tests/PlaneIntersectionParityTests.cs) reproduce the native crossing and degenerate line, plus negative line parameters, unsigned distance, duplicate hits, input order and the inclusive near-parallel threshold. |
| KERN-06 | Compute the least unsigned turn between vectors | `vector3d.rs::least_turn_to`, `affine.rs::turn_between` and `Vector3d.TryGetLeastTurnTo` / `TransformOperations.TryGetTurnBetween` | Verified | [Vector3dLeastTurnTests](../../tests/TedToolkit.Geometry.Tests/Vector3dLeastTurnTests.cs) cover the native cross axis, fallback axis and refusals. Two pinned arithmetic witnesses compare exact bits in the regular and ratio-extreme `atan2` branches. |
| KERN-07 | Find an isolated point shared by three planes | `plane_height.rs::three_planes_meet`, `cap.rs::three_planes_point` and `Plane3d.IntersectThreePlanes` / `BrepOperations.IntersectThreePlanes` | Verified | [PlaneIntersectionParityTests](../../tests/TedToolkit.Geometry.Tests/PlaneIntersectionParityTests.cs) cover the native box corner and shared ridge, plus the 1e-9 determinant cutoff, invalid normals and a nonfinite point. |
| TOPO-01 | Trim loop roles, winding and parent assignment | `FaceProps::set_props_stage3_mut` and `Brep.TryClassifyFaceLoops` | Verified | `BrepFaceLoopContainmentTests` with `face-loop-containment`. Covers nested loops, disjoint clocks and a boundary-touch refusal. |
| TOPO-02 | Trimmed face curve intervals and isolated contacts | Native typed face-curve classification and `Brep.ClassifyFaceCurve` / `TryClassifyFaceCurve` | Verified | `ClassifyFaceCurveTests` and `TryClassifyFaceCurveTests` with `face-curve-classes`. Includes interval endpoints, hole crossings and vertex contacts. |
| TOPO-03 | Boolean union at a tube or counterbore rim | `solidcore-ops/tests/kernel_cases.rs::boolean_tagged`, `Brep.Boolean` and `BrepOperations.Boolean` | Verified | [TubeRimBooleanParityTests](../../tests/TedToolkit.Geometry.Tests/BrepOperationsTests/TubeRimBooleanParityTests.cs) replay the three pinned #3194 unions. Each produces one manifold solid with the native face/edge/vertex counts and volume within 0.001 mm³ after strict JSON Record exchange. The on-axis cap keeps its bore and outer circular edges while removing their internal coplanar seams. |
| TOPO-04 | Stitching and healing of close freeform edges | `solidcore-ops/src/stitch.rs`, `BrepOperations.Gather` and `Sew` | Verified | [Twelve curved strip cases](../../tests/TedToolkit.Geometry.Tests/OpsTests/FreeformStitchTests.cs) supplement the [split planar seams](#split-seams-and-sheet-outlines). They check both edge orders, different parameter intervals, portable trims, gap thresholds and the interior of each curve. |
| DRAFT-01 | Draft support refuses a neutral plane past the cone apex | `offset/draft/definition.rs::cone_draft` and `Brep.TryDraftSurface` / `BrepOperations.TryDraftSurface` | Verified | [TryDraftSurfaceTests](../../tests/TedToolkit.Geometry.Tests/BrepTests/TryDraftSurfaceTests.cs) cover the 10→5 mm × 10 mm frustum. Neutral Z=21 and 25 mm now give `NeutralPlanePastApex`; Z=15 mm succeeds. The 6° cylinder still gives `ConeCloses`; 5° succeeds. The recorded native test excludes the exact apex at Z=20 mm. |
| DRAFT-02 | Draft a flat cylinder wall beyond its lower rim | `solidcore-offset/src/offset/offset_faces.rs::{draft_rim,apply_draft_rim}` and `Brep.DraftFaces` | Verified | [CylinderRimDraftParityTests](../../tests/TedToolkit.Geometry.Tests/BrepTests/CylinderRimDraftParityTests.cs) use the pinned split cylinder at 14.78°, 14.7826°, 14.7829°, 14.79° and 20°. The closed result has one manifold solid and the Rust volume within 0.001 mm³. The 20° split retains five faces and the test checks kept and removed points. [OrdinaryCylinderRimDraftParityTests](../../tests/TedToolkit.Geometry.Tests/BrepTests/OrdinaryCylinderRimDraftParityTests.cs) extend coverage to all seven unbored cylinder-minus-box angles, including the near-tangent pair. Beyond 14.7826° the merged wall has exactly the two source wall origins. |
| DRAFT-03 | Retain face and edge origins through that draft | Native local-edit history for case `3639` and `BrepOperations.DraftFacesWithHistory` | Verified | [CylinderRimDraftParityTests](../../tests/TedToolkit.Geometry.Tests/BrepTests/CylinderRimDraftParityTests.cs) check five one-to-one face origins at 14.79° and 20°, including a two-ULP radius perturbation. The exact split keeps the neutral chord and arcs, resident seam and lower-arc origins. The extruded D keeps its native chord and arc witnesses. Matched trim parameters and planar draft definition survive the portable round trip. |
| DRAFT-04 | Draft a cylinder flat with a through-bore and refuse breakout | `solidcore-ops/src/offset/tests.rs::{a_cylinder_flat_drafts_past_the_lower_rim,extruded_d_with_bore_reports_opening_and_rolls_back}` and `Brep.DraftFaces` / `BrepOperations.DraftFacesWithHistory` | Verified | [CylinderRimDraftParityTests](../../tests/TedToolkit.Geometry.Tests/BrepTests/CylinderRimDraftParityTests.cs) cover the radius-2 mm bore at y=-6 mm at 14.78°, 14.7826°, 14.7829°, 14.79°, 15°, 18° and 20°. The bore remains open and keeps its face origin, the volume agrees with Rust within 0.001 mm³ after subtracting 144π mm³, and one wall merges the two outer origins beyond 14.7826°. At 20° the ordinary y=10.2 mm breakout and the separately pinned extruded-D through-bore refuse without changing the input record. The extruded-D refusal identifies the opening. |
| DRAFT-05 | Round a neutral rim edge after retaining its draft origin | `solidcore-ops/src/offset/tests.rs::a_drafted_cylinder_flat_keeps_the_top_edge_for_a_later_fillet` and `BrepOperations.{DraftFacesWithHistory,TryRoundSelectedEdgesWithRefusal}` | Verified | [Chord replay](../../tests/TedToolkit.Geometry.Tests/BrepTests/TrackedCylinderDraftChordRoundTests.cs) and [arc replay](../../tests/TedToolkit.Geometry.Tests/BrepTests/TrackedCylinderDraftArcRoundTests.cs) reproduce the separate 0.25 mm rounds after JSON reopen at 14.78°, 14.79°, and 20°. Both picks retain reciprocal edge origins. The arc includes its unpicked continuation and matches the native face/edge/vertex counts, volume within 0.001 mm³, and the retained seam geometry. |
| OFFSET-01 | Shell a blind bore breaking through a periodic spline | Native case `29686` and `BrepOperations.Shell` | Verified | [Both original charts](../../tests/TedToolkit.Geometry.Tests/OpsTests/PeriodicBoreShellTests.cs) pass for inward walls of 0.4 and 1.6 mm. The outer chart is unchanged. The closed cavity, all twelve point classes per body, volume, refusal and cancellation checks pass. |
| OFFSET-02 | Offset a wall past a rim notch | Native offset case `26099` and `BrepOperations.OffsetFacesWithHistory` | Verified | [Both saved notch cases](#cylindrical-wall-past-two-notches) match raw topology, area and volume. History is checked against the original face pairs and new rails. |
| BLEND-01 | Construct an asymmetric chamfer through a notched lip | `solidcore-ops/tests/blend_chamfer_corner.rs` #25628 and `BrepOperations.TryChamferSplineNotchRim` | Verified | [The original notched rim](../../tests/TedToolkit.Geometry.Tests/OpsTests/RoundedNotchChamferTests.cs) imports with certified rounded supports. The two seven-pick orders produce 16/35/21 topology and meet the independent volume budget after exchange. The #25627 measurement is a separate control. |
| BLEND-02 | Carry a round across near-tangent line and arc supports | `solidcore-ops/tests/blend.rs` #30357 and `BrepOperations.TryRoundSelectedEdgesWithRefusal` | Verified | [All 27 U-channel cuts](#a-round-along-the-inside-of-a-u-channel) match the pinned removed-volume and topology checks. The rotated record replay also passes. |
| SWEEP-01 | Transport a profile with controlled sweep framing | `solidcore-ops/tests/controlled_sweep.rs` and `BrepOperations.SweepControlled` / `Boolean` | Verified | [ControlledSweepParityTests](../../tests/TedToolkit.Geometry.Tests/BrepOperationsTests/ControlledSweepParityTests.cs) check scale, guide, shuffled wall IDs, cap orientation, opposite twists and refusals. Both the interior triangle and [touching arc](#axial-twists-against-a-cylinder) pass the four cylinder subtractions and pinned volume comparisons. |
| SWEEP-02 | Thicken an existing circle-to-rectangle loft sheet | Native case `29124` and `BrepOperations.ThickenSheet` | Verified | [The supplied four-face loft](../../tests/TedToolkit.Geometry.Tests/OpsTests/LoftRingThickenTests.cs) passes the one-sided 1 mm case with 20/40/20 topology, eight normal-offset distances below 1e-6 mm and relative volume error below 1e-3. |
| SWEEP-03 | Sweep a complete body along translational motion | `solidcore-ops/src/swept_volume.rs::{swept_volume,swept_volume_along}` | Verified | [The rounded corner](../../tests/TedToolkit.Geometry.Tests/BrepOperationsTests/SweptVolumePathTests.cs) leaves 52,629.69032070691 mm³ in both path senses. It extends the [single motions](../../tests/TedToolkit.Geometry.Tests/BrepOperationsTests/SweptVolumeParityTests.cs), [plate cuts](#plate-cuts-and-translation-precision) and [cylindrical slides](#transverse-cylindrical-slides). |
| QUERY-01 | Scan wall thickness and classify missing material | `solidcore-ops/src/wall_scan.rs::wall_scan` and [BrepOperations.ScanWall](../../src/TedToolkit.Geometry.Ops/BrepOperations.WallScan.cs) | Verified | [WallScanParityTests](../../tests/TedToolkit.Geometry.Tests/BrepOperationsTests/WallScanParityTests.cs) cover all 17 native query cases, including slope, root and corner radii, multiple faces, protrusions, openings, exit depth, refusal, independent lines and the channel and drilled-plate ray limits. |
| SHEET-01 | Separate developed sheet zones and cuts | SolidCraft `crates/feature-sheet-metal/src/flat/layout.rs` and `SheetDevelopmentOperations.Develop` | Verified | [Curved corner walks](../../tests/TedToolkit.Geometry.Tests/OpsTests/SheetOutlineEndTests.cs) extend [straight sides and holes](#split-seams-and-sheet-outlines). They check the developed curve against the folded path, retain unrelated curves and distinguish a return or tangent overlap from a failed fit. The comparison uses the fixed source and analytic checks. |
| THREAD-01 | Offset existing tilted thread faces with a fixed or moving cap | Native offset case `31237` and `BrepOperations.OffsetFaces` | Verified | [Five original selections](../../tests/TedToolkit.Geometry.Tests/OpsTests/ThreadLandOffsetTests.cs) preserve the shoulder at 155 mm, displaced crest and root, stationary or moving cap, original screw turns and the exact round on the moved cap. Full validation and the fixture volume intervals pass on reimport. |
| STEP-01 | Read ordered STEP bodies and keep independent import failures | `solidcore-step/src/topology.rs` and `StepGeometryReader` file import | Verified | `StepFileImportTests` with `step-file-import`. Existing body ordering, topology assertions, tolerance retry and failure isolation pass. |
| STEP-02 | Preserve STEP shell incidence and edge-use orientation | `solidcore-step-export/src/map.rs` and `StepGeometryReader` file topology | Verified | `StepFileTopologyTests` with `step-file-import`. Body graph, oriented uses, face names and dangling references. |
| STEP-03 | Apply STEP units and preserve signed parameter trims | `solidcore-step-export/src/map.rs` and `StepGeometryReader` file units | Verified | `StepFileUnitsAndParameterCurvesTests` with `step-file-import`. Unit contexts, signed trims and per-curve diagnostics. |
| STEP-04 | Map authored analytic and spline STEP geometry | `solidcore-step-export/src/map.rs` / `geom.rs` and `StepGeometryReader.ReadFileGeometry` | Verified | `StepFileMappedGeometryTests` with `step-file-import`. Signed conics, spline samples, polygon inference and face supports. |
| STEP-05 | Recover usable STEP geometry when a sibling body fails | `solidcore-step-export/src/map.rs` and `StepGeometryReader.ReadFileGeometry` | Verified | `StepFileGeometryFallbackTests` with `step-file-import`. Covers shared edges, structural fallback and diagnostic order. |
| STEP-06 | Read physical material names and link them to STEP targets | `solidcore-step/src/material.rs::read` and `StepGeometryReader.ReadMaterials` | Verified | [StepMaterialParityTests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepMaterialParityTests.cs) cover product definitions, shape aspects, first usable name, partial properties and skipped occurrence properties. |
| STEP-07 | Normalize STEP density to grams per cubic centimeter | `material.rs::grams_per_cm3`, `units.rs::{grams,length_mm}` and `StepStatedMaterial.DensityGramsPerCubicCentimeter` | Verified | [StepMaterialParityTests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepMaterialParityTests.cs) check exact steel/aluminum conversions, pound per cubic inch to `1e-12` relative tolerance, complex conversion factors and unreadable units. |
| STEP-08 | Reconstruct shallow STEP walls bounded by lines and arcs | `solidcore-step/src/assembly/walls.rs` and `StepGeometryReader.ReadSolid` / `ReadSolids` | Verified | [StepMissingWallTests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepMissingWallTests.cs) replay ten pinned Rust cases. The repaired solids retain outward wall topology and the expected volume for sharp or rounded pockets, flats cut on a cylinder, and round pockets. A 0.1 mm gap stays within edge tolerance and adds no wall. A 6 mm floor remains beyond the repair limit. Whole-file import reports the number and depth of recovered walls. |
| STEP-09 | Keep doubled zero-volume faceted shells as open surfaces | `solidcore-step/src/assembly/exterior_voids.rs` and `StepGeometryReader.ReadSolid` / `ReadSolids` | Verified | [StepExteriorVoidTests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepExteriorVoidTests.cs) replay all three pinned tetrahedron cases through direct and whole-file import. The resulting single exterior region owns 5 or 6 independent open shells, with 15 or 18 distinct edges and vertices. The cases preserve the exterior facet, omit a separate inner facet, and retain an inner-bounds facet connected by a complete edge. Surface area matches Rust within 1e-10 mm². |
| CADIR-01 | Write mixed solid and sheet data with per-region shells | `solidcore-cadir/src/write.rs` and `CadIrGeometryWriter` | Verified | [CADIR 11 mixed-body tests](../../tests/TedToolkit.Geometry.Tests/CadIrGeometryReaderTests.cs) match the pinned cavity-plus-sheet export and round-trip a cylinder plus sheet in both directions. A cylinder, second closed region and open sheet retain three owners with either named cylinder and rims or the exact degree-(2,1) rational wall. Shell order, inverse owners, endpoint links, trim intervals, topology and measured geometry have fixed Rust readback. |
| TESS-01 | Compact planar faces without disconnecting curved neighbours | `solidcore-tess::PlanarFaces::Compact`, `BrepMeshSpecification.CompactPlanarFaces` and `BrepTessellationOptions.CompactPlanarFaces` | Verified | [CompactPlanarFacesTests](../../tests/TedToolkit.Geometry.Tests/TessTests/BrepTessellatorTests/CompactPlanarFacesTests.cs) replay the four pinned Rust contracts. The box uses 12 triangles and 8 vertices, disk caps use shared rim samples and n−2 triangles, an authored flat spline still gets shaped, and the sunk-ball plate keeps the curved-face count and shared sample coordinates on a closed mesh. A fifth test confirms the explicit adaptive edge length cap still subdivides boundaries without inserting interior planar points. |
| TESS-02 | Certify the first face hit against competing ray candidates | `solidcore-tess/src/ray.rs::Scene::front` and `BrepRayScene<TOwner>` | Verified | [Unsorted ties](../../tests/TedToolkit.Geometry.Tests/TessTests/TessRayOrderingTests.cs) cover 33 through 65 candidates at the tested partition sizes. [Curved trim clocks](../../tests/TedToolkit.Geometry.Tests/TessTests/TessRayCurvedTrimTests.cs) cover endpoint drift, explicit conflicts and work limits alongside the [archived scenes](#finite-ray-scene-comparison). |
| TESS-03 | Subdivide UV regions while preserving trim loops | `solidcore-tess/src/mesher/uv.rs` and `SurfaceGridSubdivision.Divide` | Verified | [Trimmed grid comparisons](../../tests/TedToolkit.Geometry.Tests/TessTests/TrimmedGridParityTests.cs) exercise the 688-point clipped thread crest at two tolerances, twelve holes in a periodic wall and directional grid reuse. [Subdivision caps](#tied-ray-costs-and-structured-face-limits) remain covered. |

## Integration at the updated pin

The final cumulative Release group passed **1,410/1,410** with no skips, cancellations
or pending rechecks. It includes all eleven newly verified rows and the affected
existing regressions. All **260 Sketch tests** passed on the same solution build.
The [PR checks](https://github.com/TedToolkit/TedToolkit.Geometry/pull/6/checks)
track the separate full Geometry and SolidCore reference runs for the pushed revision.

| Local candidate | Release build | Targeted run | Result | Frozen manifest |
| --- | ---: | ---: | --- | --- |
| pr6-01 | 74.80 s | 75.78 s | 695 passed, one loft refusal | `6301C0B6…59CA5` |
| pr6-02 | 78.88 s | 128.50 s | 1,049 passed including the repaired loft, periodic bore and bounded spline traces | `21D81FC5…7242B` |
| pr6-03 | 77.27 s | 61.85 s | 154 passed including all seven thread comparisons | `D852D32D…ABF10` |
| pr6-04 | 74.53 s | 312.39 s | 1,410 passed including the three notch regressions | `ED7DDDAB…37FA0` |

The last build includes the whole solution. The groups overlap and differ in scope.
The local receipt under `.reference/port-verification/pr6-04/` binds the TUnit report,
filter and timing to 999 frozen files. The SHA-256 of the candidate manifest is
`ED7DDDAB9EFB72868EBACED914997BDB12DFFE2DD175E58891919EC422637FA0`.
Use the [Release batch receipt workflow](README.md#release-batch-receipts) to check
the targeted and unfiltered lanes separately. The test projects link to the
checked-in submodule for the input records.

To replay the eleven rows and then the full solution's test projects, run the
following from a checkout with the pinned submodule initialized.

```powershell
dotnet build TedToolkit.Geometry.slnx -c Release -warnaserror
$cases = @(
    'TryClassifyFaceCurveTests|ClassifyFaceCurveTests|PairedFaceContactTests|BoundedSplineParityTests'
    'FreeformStitchTests|PeriodicBoreShellTests|LoftRingThickenTests|SweptVolumePathTests'
    'SheetOutlineEndTests|ThreadLandOffsetTests|TessRayOrderingTests|TessRayCurvedTrimTests'
    'TrimmedGridParityTests|ThinCurvedStructuredStripTests|RoundedNotchChamferTests'
) -join '|'
dotnet run -c Release --project tests/TedToolkit.Geometry.Tests --no-build -- --treenode-filter "/*/*/($cases)/*"
dotnet run -c Release --project tests/TedToolkit.Geometry.Tests --no-build
dotnet run -c Release --project tests/TedToolkit.Geometry.Sketch.Tests --no-build
```

### Scope of the final eleven comparisons

The current table supersedes the open-case notes in the earlier batch reports below.
The new managed tests use the pinned inputs and Rust test assertions, saved outputs where
available, and independent geometric checks. No new local Rust executable or JSON
capture was produced for this batch. In particular, the curved sheet walks and
larger tied ray lists are source-derived comparisons.

- **KERN-03** uses the edge and source-point allowances on ordinary spatial line
  edges. The system tangency threshold is unchanged. In the paired V-notch
  comparison, half-widths of 0.000015 and 0.000025 give one and two intervals
  respectively. The paired arc check also verifies the partner's UV endpoints.
- **KERN-04** recognizes polynomial graphs of degrees two and three with an
  injective projection and up to 1,024 control points. It covers an affine
  reparameterization of the whole graph and an exact subpatch inside one knot
  cell. The rounded #4547 middle window has a positive gap bounded by 1e-9.
  Pole and seam tests verify the resulting curves in both parameter spaces.
- **TOPO-04** transfers the entire paired trim for the tested curved strips
  with affine edge clocks. The 0.02 window admits 0.019 and refuses 0.021.
  An interior control displacement invalidates the transfer even when both
  ends agree. Nonlinear reparameterizations remain outside this proof.
- **OFFSET-01** uses the original b7 and b17 bodies. The inner profile is
  checked span by span against the normal offset and cut at its two crossings
  of the enlarged bore. The retained outer spline keeps its knot vectors,
  control points and weights. Measured volumes were 3,072.997376 and
  11,501.435239 mm³ for inward walls of 0.4 and 1.6 mm. The largest absolute
  error against the pinned values was below 0.000025 mm³.
- **SWEEP-02** keeps the four long-to-short joins and their corner bridges.
  The measured volume was 822.074666 mm³, about 0.018% from 822.224628 mm³.
  For this loft and the periodic bore, the general volume enclosure can report
  `VolumeUnavailable`. The construction accepts that status only with a
  separate signed shell integral and full boundary validation. Other solid
  check failures remain refusals.
- **SWEEP-03** unions transverse sweeps in their common planar section.
  The tested end mill follows two lines and two quarter turns. A tilted axis,
  an unresolved inside turn or a complete revolution is refused.
- **SHEET-01** follows a circular, conic or quadratic Bézier side to the
  virtual sharp. Seventeen stations per fitted segment check the inverse map
  within 0.002 mm. A separate circular hole stays fixed. This covers the
  tested side curves and leaves arbitrary curved cutouts outside the proof.
- **THREAD-01** replays each #31237 pick list on the imported body. The
  supported screw has a linear profile and right-handed advance. The displaced
  lands stay on their original turns. The round at the moving cap reopens
  as a torus with major radius 8, minor radius 1.8 and center height 168 mm.
  The fixture volume checks use the supplied analytic intervals.
- **TESS-02** checks the Rust 1.99.1 x64 visit order at 33, 34, 63, 64 and
  65 records. An implicit trim range may drift by at most 1e-9 times the
  largest of one and the absolute endpoints. Explicit conflicts and larger
  drift remain unresolved.
- **TESS-03** keeps the oblique crest within twenty triangles per fixed
  vertex at both tested tolerances. The twelve-hole periodic wall has 1,056
  authored boundary vertices and 1,060 fixed vertices after edge sampling.
  The checks cover boundary preservation, mesh size and geometric error.
- **BLEND-01** crosses the two constant-radius transitions of the #25628
  vertical extrusion. Both seven-edge orders and the named-support request
  remove the same volume within 1e-6 mm³. The independent section calculation
  allows 1e-4 mm³. The two long cap rails require full-interval trim proofs
  within the original 0.00004 mm allowance. The separate #25627 measurement
  compares volume, area and translated centroid X at 1,000, 5,000 and 10,000 mm.
  It uses a power-of-two change of parameter units inside the existing
  certificate and preserves the authored spline domains and deviation bounds.

These examples bound the claims for the current inventory. Broader shapes,
different spline parameterizations and new native captures can be tracked
separately when more caller-visible differences are identified.

## Release evidence

| Candidate | Targeted | Full suite |
| --- | --- | --- |
| M2 · Parallel cap projection, manifest `44D1B069…D1991` | 229 passed, 0 failed, 0 skipped. Release build 94.22 s, targeted run 41.22 s. | 17,947 passed, 0 failed, 0 skipped in 1,898.41 s. [Final integration](#release-evidence-for-the-wall-and-sweep-changes). |
| M1 · Local trim integration, manifest `CEE8DCCD…F442A` | 227 passed, 2 failed, 0 skipped. Release build 36.19 s, targeted run 37.98 s. | Targeted only. Both angles passed on M2. |
| M · Unit-side trace lift, manifest `7E7715AB…F4FB0` | 228 passed, 1 failed, 0 skipped. Release build 96.28 s, targeted run 38.09 s. | Targeted only. Both angles passed on M2. |
| L1 · Cylinder flute differences, manifest `72848AC5…06F67` | 150 passed, 0 failed, 0 skipped. Release build 42.01 s, targeted run 24.60 s. | Targeted only. Included in M2. |
| K1 · Cylindrical slides, manifest `8C368CCF…AF659` | 117 passed, 0 failed, 0 skipped. Release build 93.43 s, targeted run 15.60 s. | Targeted only. Included in M2. |
| J · Channel round, split seams and sheet outlines, manifest `6C0F377F…302BD` | 653 passed, 0 failed, 0 skipped. Release build 128.26 s, targeted run 121.48 s. | Targeted only. Included in M2. |
| I · Wall offset, ray ties and face limits, manifest `D19DB8D8…55512` | 381 passed, 0 failed, 0 skipped. Release build 140.60 s, targeted run 21.73 s. | Targeted only. Included in M2. |
| Plane support import, manifest `47B41D46…8EEFE` | 982 passed, 0 failed, 0 skipped. Release build 121.96 s, targeted run 242.21 s. | 17,873 passed, 0 failed, 0 skipped in 2,567.57 s. See [integration evidence](#integration-evidence). |
| Plate cuts and translation precision, manifest `8217F22E…9CC2D` | 865 passed, 0 failed, 0 skipped. Release build 132.51 s, targeted run 87.42 s. | 17,860 passed, 0 failed, 0 skipped in 2,684.15 s. |
| Sewn tolerances, periodic rims and face layouts, manifest `C11EC83E…A6614` | 854 passed, 0 failed, 0 skipped. Release build 171.29 s, targeted run 124.60 s. | Targeted candidate. See the integration run separately. |
| Curved trims, UV sampling and cylinder round trip, manifest `867F1E76…7A692` | 609 passed, 0 failed, 0 skipped. Release build 84.74 s, targeted run 203.47 s. Includes the original boss-round regression. | Targeted candidate. See the integration run separately. |
| Translation, spline boundaries, edge zones and knot insertion, manifest `A9114EEF…1E9CC` | 534 passed, 0 failed, 0 skipped. Release build 56.84 s, targeted run 66.71 s. | 17,789 passed, 1 failed, 0 skipped in 2,763.32 s. E passed the same boss-round case. See [integration evidence](#integration-evidence). |
| Wall sections, interior cylinder cuts and portable ray bounds, manifest `97922134…1FF61` | 122 passed, 0 failed, 0 skipped. Release build 97.29 s, targeted run 12.46 s. | Targeted candidate. See the integration run separately. |
| Controlled sweep and wall scan, manifest `8EADF2AB…07925` | 70 passed, 0 failed, 0 skipped. Incremental Release build 22.89 s, targeted run 8.79 s. | No local unfiltered run on this candidate. |
| `0041981` with tangent fix `07b4676` | 46 passed on the frozen tangent candidate. | [Geometry](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/49261378760) and [SolidCore](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/49261378778) passed on `0041981`. |
| `9715ebd`, predecessor | 52 passed with four saved current-pin captures. | Passed. [Geometry verification](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/49198699948). |
| First C# integration candidate, manifest `069B6730…FCD72` | 92 passed, 0 failed, 0 skipped. Release build 53.56 s, targeted execution 1.37 s. Pending rechecks 0. | Release receipt records no local unfiltered run. |
| Second C# integration candidate, manifest `A2200642…47672` | 103 passed, 0 failed, 0 skipped. Release build 33.17 s, targeted execution 1.61 s. Pending rechecks 0. | Full Geometry Release and current Rust references passed on `6b28a08`. [Geometry](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/49201618484), [SolidCore](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/49201618488). |
| Cylinder rim candidate, manifest `7A900CEB…9FC00` | 99 passed, 0 failed, 0 skipped. Release build 56.23 s, targeted execution 26.09 s. Pending rechecks 0. | Full Geometry CI on `adbc8e2` passed five shards. Shard 1 had one failure in `Should_keep_the_native_extruded_d_chord_and_arc_origins` from a Windows-versus-Linux text fixture digest. Current Rust references passed. [Geometry](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/49204354207), [SolidCore](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/49204354175). |
| Through-bore candidate, manifest `ED8637F…94362` | 108 passed, 0 failed, 0 skipped, including the same CI failure case and 9 new cases. Release build 70.77 s, targeted execution 45.32 s. Pending local rechecks 0. | All six Linux Geometry Release shards, the merge of their test reports, Sketch Release, and current Rust references passed on `495e325`. The same extruded-D fixture test passed in shard 5. [Geometry](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/49208588374), [passing shard](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/49208588374/job/151383702329), [SolidCore](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/49208588367). |
| Ordinary unbored cylinder candidate, manifest `9B0AB3D…BABAF` | 115 passed, 0 failed, 0 skipped. Seven new public draft and history cases. Release build 329.63 s, targeted execution 45.24 s. Pending local rechecks 0. | Local unfiltered run pending. |
| Ordinary cylinder and compact planar mesh, manifest `1F073F6…DB6F4` | 141 passed, 0 failed, 0 skipped. Release build 36.68 s, targeted execution 43.65 s. Pending local rechecks 0. | All six Linux Geometry Release shards, aggregate, Sketch Release and current Rust references passed on `76c4911`. [Geometry](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/49211413325), [SolidCore](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/49211413338). |
| Tube-rim union candidate, manifest `3215605…DC9EF` | 85 passed, 0 failed, 0 skipped. Release build 64.13 s, targeted execution 39.79 s. Pending local rechecks 0. | Linux Geometry shards 2 and 5 on `5b200da` reported 21 distinct failing tangent-stock, rounded-slab and rail-history tests. The current Rust parity job passed. [Geometry](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/49214129783), [SolidCore](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/49214129774). |
| Scoped circular seam and STEP exterior facets, manifest `4DF9444788457716778CDA01A948A76FFE5E3B0F353939CE5497ED63F5484BF1` | 82 passed, 0 failed, 0 skipped. Release build 00:01:14.3692452, targeted 00:01:08.0735849. Includes all 21 named CI failures, the three #3194 unions, and three STEP cases. | All six Linux Release shards, aggregate, package and current Rust reference CI passed on `55ca195`. [Geometry](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/49217102319), [SolidCore](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/49217102458). |
| Drafted-cylinder chord, manifest `0CE4C3824ABCFF312CF3DC07199FF14EA35B1A8724FAA11878F4BF569EC0FC63` | 113 passed, 0 failed, 0 skipped. Release build 00:00:51.4571707, targeted 00:01:54.9773991. The three public chord angles pass. | New-head Linux full-suite outcome pending. |

The [current SolidCore parity job](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/49198699820) passed on the predecessor. The feature table assigns credit to behaviors traced to specific assertions.

### Through-bore comparison

- Rust 1.99.1 ran the two exact `solidcore-ops` unit tests named in DRAFT-04 on the vendored source tree from the pin. Both passed. A fresh Release build and both replays took 25 min 30 s. From `externals/solidcraft/solidcore`, run `cargo test --locked --release -p solidcore-ops --lib <exact test name> -- --exact` once for each `offset::tests::` name. Use one disposable `CARGO_TARGET_DIR` outside the submodule for both.
- The frozen C# test assembly is `FB386DA806FAEBF531FDC7C39C3AB8B4EB2D166B3139212B6A92CFA90EAF9C21`. The receipt verifies 967 artifacts and binds the TUnit report, filter, and timing by SHA-256. Replay the targeted group with `dotnet run -c Release --project tests/TedToolkit.Geometry.Tests -- --treenode-filter '/*/*/(CylinderRimDraftParityTests|DraftFacesTests|TryDraftSurfaceTests|OffAxisBlindBoreDraftTests|ConvertDraftedSurfaceTests|SplitBodyTests|BrepHistoryTests|OffsetHistoryTests)/*'`. Local evidence is in `proof/draft-bore-integrated-b/` and `proof/draft-bore-native-live.log` under the audit directory below.
- The CI fix verifies the uncompressed extruded-D fixture against the pinned Git blob after normalizing CRLF to LF. The compressed split-cylinder fixture keeps the byte-level hash check.

### Compact planar mesh comparison

The four pinned source assertions are in `solidcore-tess/src/mesher/mesh_tests.rs` under the compact planar cases for a box, cylinder disc, flat spline and sunk ball. Compact mode applies to authored planes. Planar spline patches still use shaped filling. Shared edges take the tighter applicable side length from a curved neighbor and still honor the local size callback. The adaptive API also keeps an explicitly provided maximum edge length. The first managed candidate passed four of five compact tests. Its cylinder factory authored affine spline caps, so the final regression explicitly retains their UV charts as planar caps, matching the Rust fixture.

Run `dotnet run -c Release --project tests/TedToolkit.Geometry.Tests -- --treenode-filter '/*/*/(CompactPlanarFacesTests|PrepareQualityMeshTests|SurfaceMeshSizingTests|FaceSizingControlNetPlanarityTests)/*'`. The combined SHA-256-bound receipt is `proof/ordinary-compact-integrated-b/batch-receipt.json` in the audit directory.

## Handoff

- The fixed Rust regressions live under the vendored `solidcore/crates` tree. The [SolidCore pin](../../solidcore-pin.json) records the exact submodule and source tree. Use the pinned numeric thresholds, discrete outcomes and topology identity as the acceptance contract. In particular, the apex witness uses the native test's two clear-side offsets.
- The four audited input snapshots are bundled under `tests/Reference`: `step_file_import`, `floating_expansion`, `face_loop_containment` and `face_curve_classes`. New bounds, draft and material regressions carry the corresponding source cases inline in TUnit. The predecessor draft probe observed `ConeCloses` at both 21 and 25 mm before the C# repair.
- Freeze the next candidate and carry any pending filter forward using the [Release batch receipt workflow](README.md#release-batch-receipts). Retain separate targeted and full results. The local evidence for this batch is under `.reference/solidcraft-update-audit-7fce0d9/proof/`; the checked-in tests and fixtures can replay the comparisons on another machine.
- The 3639 repair completes the cylinder with one or two stock panels, then takes the retained half of the closed planar slice. The source seam distinguishes the two cylindrical face origins. DRAFT-05 covers both the neutral chord `(0,11,36)` and the neutral arc `(12.3,-16.4,36)`, each on its own reopened body. The neighboring arc follows the seam continuation rules in `solidcore-blend/src/blend/seam_pieces.rs`. The round patch is an exact torus, whose intersection with the drafted flat changes azimuth monotonicity within the quarter section. The pinned capture confirms the unpicked witness near `(20,4.5,36)` is 0.25 mm from the new boundary. The split-wall and self-seam outcomes are recorded below.

### Tube-rim union comparison

The three `3194-*.bodies.json.gz` archives in `solidcore/crates/solidcore/tests/kernel_cases/booleans/` provide `b14` (tube) and `b17` (tab). The last `boolean_tagged` call is a union with those operands in order. The fixed native descriptors give these results:

| Case | Volume (mm³) | Faces/edges/vertices |
| --- | ---: | --- |
| Across a tube bore and rim | 17139.324208707487 | 14/36/24 |
| Across a counterbored tube rim | 17076.23338676334 | 10/21/14 |
| Tab side on the axis of a sketched tube | 17078.6516622011 | 10/20/13 |

`ProtoTopologyManager.ImprintFaceSections` now takes the existing same-vertex UV proof when a true coplanar tab edge meets an authored circular cylinder rim. The two rejected inserts had duplicate terminal UV stations spaced approximately 1.27e-13 and 1.67e-13 apart. The proof keeps the held trim clock. `Brep.RemovePlanarBooleanSeams` also certifies the whole circular internal edge against the retained plane, then uses bounded UV winding for the single-edge closed ring and curved rings in the face group that lost a certified circular seam. Ordinary planar merge groups retain their endpoint-chord area rule. That removes the extra top cap fragments while keeping the single-edge circular bore.

Run `dotnet run -c Release --project tests/TedToolkit.Geometry.Tests -- --treenode-filter '/*/*/TubeRimBooleanParityTests/*'`. The first passing tube-focused Release receipt is in `proof/tube-integrated-b/`. The corresponding direct Kernel probe is `proof/tube-integrated-b-public-probe.log` under the audit path. The failing candidate `proof/tube-chord-integrated-a/` retains the earlier two rim refusals and three chord refusals.

### Drafted-cylinder chord comparison

The fixed Rust regression selects the neutral chord and arc separately on portable records. The three managed chord rows reuse the native radius and angles. On the merged wall both round ends shorten opposite ends of the same inclined edge. The shared edge keeps the intersection of the two original clock intervals, and each end rib remains in the same loop.

The two neutral cylindrical trims use exact affine isoparametric lifts. The frozen correspondence check bounded all six held ends within 3.27e-13 mm. The round covers only certified floating-point residuals at its selected contact vertices. At 14.78° the split draft also restricts two circular carriers to their active interval after proving same-clock correspondence, because the original natural carrier includes an unused collapsed span. The Rust edge validator checks the complete natural carrier, so the C# validation rule remains in effect.

Replay `TrackedCylinderDraftChordRoundTests` and `OrdinaryCylinderRimDraftParityTests` in Release. The final receipt is `proof/draft-chord-integrated-e/batch-receipt.json`. Earlier receipts C and D retain the three initial refusals and the later split-only refusal. The saved assembly and carrier diagnostics are under `proof/draft-chord-integrated-c/`.

### STEP exterior doubled void comparison

The fixed Rust `solidcore-step/src/topology_tests.rs` cases beginning with `an_exterior_doubled_void_` build the same tetrahedron and authored void shells as the managed tests. The reader classifies after vertex joins, compares triangles by exact winding-independent coordinates, and propagates exterior selection only across complete shared edges between void shells. It emits one independent shell per surviving facet so a shared geometric edge cannot create false incidence. The recovered body has one exterior region and no material region. Each shell is open and owns both sides of its one face.

The initial managed replay matched the native table sizes but used the single-shell `Brep.IsSheet` predicate. The verified regression checks each shell directly and retains the pinned surface-area and vertex witnesses. The separate STEP receipt is `proof/step-exterior-integrated-b/batch-receipt.json` (88 passed). The final combined receipt is `proof/tube-step-final/batch-receipt.json`. The `proof/draft-chord-integrated-b/` receipt and held-rim probe logs retain the independent DRAFT-05 evidence.

### STEP missing wall comparison

The Rust fixtures in `solidcore-step/src/assembly_tests.rs` exercise a depressed planar floor still bounded by the original rim. The managed import plans each floor before changing topology. It keeps the authored rim for the adjacent face, projects the floor edge, and joins both with planar or cylindrical walls after checking the depth, adjacency and crease. Explicit circular rims keep their active angular intervals. Edges already within the native planar gap allowance keep their authored topology.

The frozen predecessor `proof/step-wall-predecessor-a/` passed only the deep-floor refusal. The repair passes all ten cases through the public STEP APIs. The final grouped Windows Release receipt is `proof/step-wall-isolated-c/batch-receipt.json`, candidate `5F7075E07026`, with 47 passed. The full Geometry and fixed Rust reference workflows passed on predecessor `b7776e7`. The CADIR mixed-region comparison is recorded below.

### Native tracked neutral arc benchmark

The Rust 1.99.1 probe uses the fixed pins above. It makes a radius-20.5 mm, height-36 mm cylinder, subtracts the box at `(-30,11,-5)` with sizes `(60,20,50)`, drafts the cut face about Z=36 mm, and reopens each record. It verifies the singleton ancestry through `(12.3,-16.4,36)` before calling `blend_ordered` with a single radius-0.25 mm round and `Corners::Filled`. The native run finished in 29 min 51.75 s including compilation. Its three manifold solid observations are:

| Angle | Faces / edges / vertices after | Round faces | Volume (mm³) | Distance to an edge from old +X seam point (mm) |
| --- | --- | ---: | ---: | ---: |
| 14.78° | 5 / 9 / 6 | 1 | 44112.48170773028 | 0.25 |
| 14.79° | 6 / 13 / 9 | 2 | 44114.89679254763 | 0.10355339059327 |
| 20° | 6 / 13 / 9 | 2 | 45052.12336345895 | 0.10355339059327 |

All three include the unpicked continuation. At 14.78° the two cylinder walls join into one and the axial split disappears. The other cases keep the +X cylinder self-seam and a quarter-circle rib between the two blend faces. The cap rail radius is 20.25 mm at Z=36 mm, and the wall rail radius is 20.5 mm at Z=35.75 mm. Rust records these as exact circular blends.

The C# predecessor refuses all three. The managed port reconstructs the exact circular rails, the two torus-plane section curves, and the original wall charts or seam-free merged wall. For generated contact vertices only, it certifies gaps from the incident endpoints and support feet before giving them a local vertex zone. The frozen diagnostic found no irregular knots or curve degeneracy. Its largest spatial endpoint residual was 8.5123e-15 mm. The portable managed replay reaches the native topology and measured volume for all three angles.

Windows Release receipt `proof/draft-arc-clean-integrated-i/batch-receipt.json` records 210 grouped passes, including all three arc and three chord replays. Candidate `2E621F388543`. The matching `6630a4a` full Windows run passed all 17,644 tests in 1 h 9 min 47.70 s, with zero failures, skips or pending rechecks. All 970 frozen artifacts verified before and after execution. The full manifest is `BEDD236DD6EADC60CB416C018D04A7426B019D650085B5354E5995B3737D3286` and the TUnit report hash is `6CA6D1508EFE5CBA3DE61C50A0D5626B506F56AF78B796918F54E7ABC86F6270`. The exact commit also passed [Linux Geometry verification](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/49229222789) and [fixed Rust reference verification](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/49229222804).

The observations SHA-256 is `5A7CCDBB69F781C46844855EA8261E4CECF2C811F0276172071592CCDE72B455`. The probe, paired before/after records and topology report are retained in `proof/draft-arc-native/` under the audit directory.

### CADIR mixed material and sheet comparison

The fixed Rust CADIR 11 writer emits separate material and sheet regions, owner references from region to body and face to shell, nested edge endpoints, and canonical ordinals. Its [hollow box and sheet fixture](../../tests/Reference/solidcore-cadir-v11-hollow-and-sheet.json) has SHA-256 `5B26B2DAC1EEABADFF772A30E930621C237C25325B1E23B7D2FDA1F9B57C4360`. The material region owns shell 1 followed by cavity shell 2 and retains a volume of 936 mm³. Sheet shell 0 has area 5 mm². The [cylinder and sheet fixture](../../tests/Reference/solidcore-cadir-v11-cylinder-and-sheet.json) has SHA-256 `22D001D3CEF992329A137873A6A2636D5C4595F4606E3DA140E112A7F72963E8` and retains one manifold radius-4, height-10 cylinder with volume 160π mm³. Both captures use Rust 1.99.1, the active SolidCore and SolidCraft pins, and cadmpeg-ir 0.7.3.

Managed CADIR 11 import preserves the two declared regions and strict record topology. The opt-in `WriteBodyV11` and `WriteBodiesV11` exports use the same managed body checks as CADIR 10. The fixed Rust parser and reader accept both managed exports and reproduce all tested solid and sheet measures and topology counts. For the single material cylinder region, both writers emit a named cylinder, two planes and two radius-4 circles at Z=0 and Z=10. The four cylinder-wall coedges have no parameter curves. Each rim uses the spatial interval 0–2π and the original cap pcurve retains its independent 0–8π interval with the appropriate traversal sense. Both files validate against the fixed CADIR 11 schema.

The Windows Release receipt `proof/cadir-v11-curved-integrated-c/batch-receipt.json` verifies 157 cases with zero pending rechecks. It covers CADIR 10 compatibility, native CADIR 11 import, strict and recovering paths, both writer entry points, and the planar and cylinder witnesses. The two Rust checks of the managed outputs took 0.13 s and 0.11 s and returned zero failures.

The named-carrier candidate is archived in `proof/cadir-v11-named-rims-d/batch-receipt.json`, manifest `B5661D29D730A9D5E93354F9E72C8053438E1FE4A6867E0CA0C28B5B671E8273`. Release build took 108.54 s and the targeted lane took 8.21 s, with 157 passing cases and no pending rechecks. The separate full-suite field is `NotRun` for this frozen candidate. Fixed Rust read the managed cavity and cylinder documents in 0.22 s and 0.16 s. The normalized native and managed cylinder wire observations are in `proof/cadir-v11-named-rims-d/cylinder-wire-comparison.json` (SHA-256 `727B58CFFCEA3CB4C374C54B0CEA0622AF09E03614495F87BC6EF2A4FFCEC25C`).

The compound regression adds a disjoint 2 × 3 × 4 mm box beside the cylinder and open sheet. CADIR 11 now certifies each eligible material cylinder independently and serializes the existing exact tensor net when the wall has no named label. Both exports use one general body with three ordered regions, shell owners 1, 2 and 0, cylinder and box volumes 160π and 24 mm³, and sheet area 5 mm². The pinned CADIR schema and fixed Rust accept both forms with matching topology. Native readback took 0.17 s for the named compound and 0.27 s for the rational wall.

The frozen compound receipt `proof/cadir-v11-compound-integrated-e/batch-receipt.json` has manifest `084C52E71210D615A3FAB1EB6D2CE20017800B261993D432D1F185851CA0C226`. Release build took 114.60 s and the targeted lane took 9.99 s, with 159 passes, zero failures or skips and zero pending rechecks. Its full lane is `NotRun`. Separate CADIR 11 interoperability work remains for carriers and topology outside these cases, including procedural wrappers and independent coedge curves.

### Finite ray scene comparison

The scene retains edited face owners and opaque context in caller order. It uses the original raw ray and depth before culling or proof, carries a possible obstruction for geometry that cannot be certified, and reports a closed depth enclosure only for an owned, foreign, or occluding material hit. The first supported proof covers authored affine planes with complete linear trims, including bounded ambiguous trim joints.

The [pinned Rust scene capture](../../tests/Reference/solidcore-tess-ray-scene.jsonl) records 56 observations from the exact box, placed box and capacity records in `solidcore-tess/tests/data`. The seven cold rays spend 742, 48, 736, 742, 1487, 830 and 830 units in declaration order. The warm rays spend the same amounts and the zero-work queries report work exhaustion. The managed public calls match the native outcomes, owner values, raw-depth endpoint bits, input refusals and remaining work for the recorded cases. Fixture SHA-256 is `65E9141CC06057E7250930EA11B6620552B81BC7A4152069652A85EAA5AE70FB` with LF line endings.

The [Rust probe source](../../tests/Reference/solidcore-tess-ray-scene.rs) builds as a temporary bin package with path dependencies on the pinned `solidcore-record` and `solidcore-tess` crates. The locked capture used Rust 1.99.1, `flate2` 1.1.11, `serde_json` 1.0.157 with `float_roundtrip`, and `spade` 2.15.1 with default features disabled and `std` enabled. Run the binary with the absolute `solidcore-tess/tests/data` directory as its only argument. The cold capture took 100.91 s including compilation, and the binary replay took 0.45 s. The bootstrap lock and timing are under `port-drafts/tess-02-ray-scene/native-capture/` in the workspace reference directory.

The targeted Windows Release receipt `proof/tess-ray-affine-integrated-a/batch-receipt.json` passed 32 tests with zero failures, skips or pending rechecks. Build took 65.27 s and targeted verification took 4.15 s. Freeze manifest SHA-256 is `AF1D108E8D85FCA997D2DB78B1C259915B2C687861C0AF4F811303200DBFF510`. The full lane for this candidate is `NotRun`. Use `/*/*/(TessRaySceneTests|FirstFaceHitTests|FindFirstFaceHitTests|MeshRayIndexTests|OrthographicAnalyticRayTests)/*` to replay the grouped coverage.

The extended scene checks preserve all 45 initial observations and add 11. A fresh and a warmed scene both spend 147 of 150 units before returning work exhaustion at the same point. Both exact clip endpoints and a ray in the plane of the wall stay unresolved. The isolated top face reports unresolved on the trim, hit just inside and miss just outside. C# matches the native remaining work and any returned endpoint bits. The incremental native capture took 29.08 s.

The extended frozen receipt `proof/tess-ray-affine-boundaries-b/batch-receipt.json` passed 35 targeted tests with zero failures, skips or pending rechecks. Build took 43.37 s and targeted verification took 3.62 s. Freeze manifest SHA-256 is `99C5EB53D962FEBC1AC38B509A5F4C41011D5C228D54BBDDAA74FAD421103CFB`. The targeted snapshot records the full lane as `NotRun`. The chronological handoff at `proof/tess-ray-affine-boundaries-b/with-arc-full-receipt/batch-receipt.json` includes the older 17,644-case pass and carries zero pending rechecks. The later unfiltered execution of this same frozen ray-boundary candidate passed 17,668 Windows Release TUnit cases with zero failures or skips in 2 h 05 min 38.48 s. The receipt verified all 976 frozen files and reported zero pending rechecks.

The [tensor comparison](#tensor-hits-and-obround-cuts) below extends the affine scene to the original rational net and linear trims. Large equal-lower-bound groups still need a native short-work ordering comparison.

### Rational cylinder bounds comparison

The [fixed rational cylinder observations](../../tests/Reference/solidcore-tess-ray-rational-cylinder.jsonl) use `cylinder_r10_h5.json.gz`, direction `(-2,0,0)` and raw depth `[0,8]`. The frozen predecessor reported `Unresolved` for both rays and used 131 work units in preparation. For the exterior ray from `(16,20,2.5)`, the managed port now uses exactly 363 units in preparation and returns `Miss` with 24 query units in both cold and warm runs, matching Rust. At this stage the wall ray from `(16,8,2.5)` still reported `Unresolved` in C#. Rust certifies owner 0 at raw t=5. The matching bounds cover the whole clamped homogeneous net. The converter associates the raw coefficient grid with its original validated import, so an edited or detached record gets its own qualification.

The [Rust probe](../../tests/Reference/solidcore-tess-ray-rational-cylinder.rs) linked against the exact pinned libraries recorded by the affine scene package. Link and launch preparation took 32.68 s, and the frozen C# differential took 2.98 s. The targeted receipt `proof/tess-ray-tensor-bounds-c/batch-receipt.json` verifies 107 cases with zero failures, skips or pending rechecks. Release build took 437.11 s and tests took 30.87 s. The 978-file manifest SHA-256 is `3F13042A3893D80A9E9C5D15F5C58552FF50B9EF56E999E01A1EA082BF899258`. Its full lane is `NotRun`. The targeted group includes native import and screw provenance regressions as well as the ray proofs.

### Tangent endpoint diagnosis

The radius-3.75 Boolean and the #26813 endpoint witness are separate paths. On the frozen managed boundary candidate, the unit-box witness places the quadratic seed at t=0.9987 and measures an 8.45e-9 mm gap. The public `TryClassifyFaceCurve` accepts one interior interval, publishes its end on edge 4 at t=1, and reports zero isolated stations. This agrees with the endpoint location in pinned Rust. The public output gives no trace of Rust's later injected-seed repair, range collapse or directed paired-station selection. The replay took 1.33 s and is retained in `port-drafts/kern-03-curve-contact/managed-small/affine-boundaries-b.public-probe.log`.

The fixed radius-3.75 cut uses the archived native stock and cutter records. Decompress the fixture and import those two JSON members with `BrepConverter.FromSolidCoreRecord`, then call `BrepOperations.Boolean(stock, cutter, Difference)` at the default tolerance. Fixed Rust returned a Full-valid `6/12/8` body and removed 65.56534406682476 mm³ in a 38 min 15.25 s capture including compilation. The frozen managed probe reached the public Difference call and raised `The section must lie in the open face between its endpoint vertices` after 2 min 38.07 s. The stack reaches `Brep.InsertFaceSection` through `ProtoTopologyManager.ImprintFaceSections` and `TryCombineMixedPlanarContacts`. The raw native capture SHA-256 is `3B53156FBB3E206B4587106B4B91EA84AAF5EF3BB596DA210FA8B75F11330CC7`. The frozen observations and stack are under `port-drafts/kern-03-curve-contact/managed-probe/`. The fitted stock cone face 3 trace identified a short leading span from raw t=0 to about 3.46e-8. Its two ends and the retained span share vertex 18, with an edge midpoint before the interior. The repair uses the same-vertex UV enclosure on fitted conical sections and certifies the entire spatial tail inside the vertex zone. The captured Boolean now returns an outward Full-valid 6/12/8 solid with the native removed volume within 1e-5 mm³. The native signed-contact range and paired-endpoint controls remain open.

The grouped Windows Release receipt `proof/kern-tangent-section-integrated-a/batch-receipt.json` passes 42 cases, including the archived tangent Boolean, with no failures, skips or pending rechecks. Build 00:00:54.8380708, targeted verification 00:01:37.8968412, frozen manifest SHA-256 `B9C3BB5FA6BEC88A3B1F76E2069F202844D7C3BD0FDFE3FD0FCBC9744A72AA1B`. The full lane is `NotRun` for this candidate.

### Directed tangent intervals

The frozen managed candidate for `d8eb739` was probed through `Brep.TryClassifyFaceCurve` with tolerance 4e-5 mm. Use the top of a 10 × 10 × 1 mm box and its front edge from (0, 0, 1) to (10, 0, 1). Project the radius-10 rational quadratic arc with center (5, 10 − h, 1) and endpoint angles a and b about the downward radial axis. Use endpoint weights 1, middle weight cos((b − a)/2), and place the middle control at radius 10/cos((b − a)/2) at the mean angle. The curve clock is [0, 1].

- At h=0, a=−0.001 and b=0.002, both parameter directions produce four intervals and one isolated station. Two tiny intervals next to the tangent at x=5 are reported outside the face.
- At h=2e-7 mm, use symmetric angles ±acos(1 − (h + 4e-5)/10). The public C# result retains two edge crossings at x≈4.998 and x≈5.002 and three intervals. The seven native secant controls with h from 5e-7 to 3.5e-5 mm also retain two crossings in C#.
- A straight path 3e-5 mm above the edge gives one interval. A path between x=2 and x=8 with heights −3e-5 and +3e-5 mm keeps a single transverse crossing.

The Rust p9 unit constructs an already paired tolerance interval. Its source assertions require one contact for the asymmetric tangent and the 2e-7 mm lens, while the deeper lenses keep both stations. In the C# path, `FaceUvRegion.FindCurveCuts` publishes the curve-side stations from trim intersections and separately adds chart-plane roots. Check both sources on the planar fixture, carry the matched edge station in the boundary path, and keep chart clips and genuine crossings. Case #30044 still needs a separate same-partner-end replay in both operand orders.

Using the same control points and 4e-5 mm tolerance, the pinned public Rust classifier returned two intervals meeting at x=5 for both asymmetric tangent directions. Both intervals classify to the edge. The parallel and oblique controls each returned one edge interval. Secants with heights 2e-7 through 1e-5 mm returned two face intervals meeting at one edge station at t≈0.5. At 2e-5 and 3.5e-5 mm the public classifier preserved both roots and returned three edge intervals. This first probe used a spatial source curve in both runs. The follow-up classified the same input controls as an authored UV curve. That route still produced two asymmetric tangent intervals and preserved two edge roots in the 2e-7 mm and 5e-7 mm lenses with either spatial-validation setting. Keep the source dimension explicit when comparing callers. The spatial result and the p9 assertions about already-paired intervals are separate observations.

Reproduce with a 10 × 10 × 1 Rust box at the origin and the public classifier in `query::face::p2`. Reuse the topology adapter in [the reference harness](../../tests/Reference/SolidCore/src/classified_curve_contacts.rs), project the rational homogeneous controls into the top face chart, and record interval endpoint and midpoint classifications plus the distinct raw contact parameters. The raw `native-public-probe.log` SHA-256 is `6D44D5FA0C570E0EB05F5C3E21D04BDC59200FB90A104BEBA47BCB096DBEA3A4`. The alternate input-dimension log `native-public-modes.log` has SHA-256 `B4DABC7D3A32FB068A52D3092DD2604DC74B0B8C23BD797CA39ACA68EA44AD9C`. Both logs and scratch sources are beside the managed probe.

The managed probe is under `proof/kern-native-signed-intervals`. The frozen Geometry assembly SHA-256 is `870F1A3A13A6AF76B56E6105540F95038B886BB688BF106AF20C886815C7F43A`.

The C# chart cut now uses the existing trim intersection when a straight contacted trim lies exactly on an unrestricted chart side and covers the curve's transverse hull. The full public call keeps one tangent contact station and two intervals in both parameter directions. The existing narrower-chart and positional-break checks pass. The later [spatial contact batch](#spatial-contacts-bend-tails-and-cancellation) extends this comparison to shallow lenses.

The frozen Release candidate in `proof/kern-chart-trim-contacts-a` passed 46 targeted tests, including both tangent directions, with 0 failures and 0 skips. Build wall time was 4 min 31.88 s, targeted wall time was 2.93 s, and all 984 files matched their pre-run hashes. The manifest SHA-256 is `C5C93A2FFBCFDEFD6FCD96C00131588EFC6BFBE90D8DCAE7E0C6BE08CA143861`. The targeted report and full-suite lane remain separate.

The two pinned Rust Release tests `p9::tests::a_tangential_touch_is_the_point_of_closest_approach` and `p3::tests::cleanup_degenerate_interval_keeps_matched_partner_end` passed in `proof/kern-native-signed-intervals/native.log`. The build and both replays took 3,699.33 s. The #30044 managed comparison still needs both operand orders and the matched partner's UV and entity identity.

### Controlled sweep and wall scan

The pinned Ops replay in `proof/ops-sweep-wall-native` passed 9/9 tests in `tests/controlled_sweep.rs` (391.18 s) and 17/17 in `src/wall_scan_tests.rs` (4.41 s). The standalone test drivers linked the cached Rust 1.99.1 Release libraries for this pin. The wall driver redirects crate imports and the fix preset to the exported Ops crate and the same native test helper. Assertions and geometry inputs are unchanged. Total wall time with driver preparation was 410.56 s.

- SWEEP-01 has 13 new managed cases. The quarter-turn test checks both ends of each source wall so a symmetric cap cannot mask a missed rotation. The triangle and radius-6 arc tools run at ±30° and ±343.8°. Both directions must give a Full-valid solid, the rotated inner corner and equal tool volumes. The native tests also subtract those tools from cylinders. The next batch below covers the triangular subtractions.
- QUERY-01 initially had six managed cases. Five replay the native taper threshold, invalid queries, hole, stiffener and two-hole scan with fewer than 900 rays. One adds an unrounded tube with a parallel-axis control. The next batch below extends coverage to all 17 native tests.
- The first Release candidate `ops-sweep-wall-a` passed 68/70. Two arc cases stopped before Ops because the record converter cannot write a `CircularArc3d` directly. The replay now uses its exact rational quadratic spline. Candidate `ops-sweep-wall-b` passed the same 70 cases including both arc inputs, with zero skips, zero pending rechecks and 979 frozen files verified. Manifest SHA-256 `8EADF2AB887C2C61367034EBE0B6CBC1D01C00F693BAE12466634A4658607925`. The local unfiltered lane was not run for this candidate.

```powershell
$filter = '/*/*/(ControlledSweepTests|ControlledSweepParityTests|WallScanParityTests|CylinderRimDraftParityTests|OrdinaryCylinderRimDraftParityTests|ClassifyFaceCurveTests|TryClassifyFaceCurveTests)/*'
dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter $filter
```

### Wall sections, cylinder cuts and rational ray bounds

This batch starts at `985e87d` and uses the pinned Rust replays above and the
[rational cylinder capture](../../tests/Reference/solidcore-tess-ray-rational-cylinder.jsonl).
The managed tests read the bundled files with no reference overrides. This
batch made no new native captures.

- QUERY-01 replays the assertions from all 17 functions in `solidcore-ops/src/wall_scan_tests.rs`.
  The 17 managed cases group three I-section flange queries together, split
  the 8% and 20% slopes, and retain the unrounded tube control. The I-section
  and channel use the equivalent line and circular-arc cross sections extruded
  along Y. This comparison covers scanning the resulting radii. It does not
  exercise the multi-edge blend that constructs them in Rust. The channel
  uses fewer than 1,900 rays and the two-hole plate fewer than 900. An open
  window on the first line leaves the second line's complete runs unchanged.
- SWEEP-01 replays `solidcore-ops/tests/controlled_sweep.rs::opposite_twist_cuts`
  through `SweepControlled` and `Boolean` with the cylinder first. For the
  triangle at ±30° and ±343.8° the cuts are manifold, pass Full validation
  and retain about 1125.97335529 mm³. Both signs agree within the native
  relative limit of 1e-7 at integration accuracy 1e-8. The sum of removed
  and retained material also matches the cylinder. The radius-six arc tools
  pass their separate sweep checks. On `985e87d`, the +30° and +343.8°
  subtractions stopped at an unresolved singular spline intersection cell
  after 27 min 35 s and 24 min 38 s respectively. The two negative
  directions were still in spline intersection when the diagnostic
  stopped at 55 min 58 s. Neither has a completed subtraction result.
- TESS-02 uses the raw `cylinder_r10_h5.json.gz` from `solidcore-tess/tests/data`,
  SHA-256 `0660AFA72B6E9CC14DE08F91CE0BE82D49EDF7362BA0C411B5EC5BC0C76A059D`.
  At `985e87d` a JSON round trip changed the exterior ray from `Miss` to
  `Unresolved`, spending 131 preparation units instead of 363.
  [BrepConverter.FromSolidCoreRecord](../../src/TedToolkit.Geometry.Convert/BrepConverter.SolidCore.cs)
  retains the authored homogeneous grid in `FaceRecord.NativeRationalForm`.
  [ReadTensorBounds](../../src/TedToolkit.Geometry.Tess/RayScene/BrepAffineRaySceneFaceSource.TensorBounds.cs)
  checks it against the current spline after bounding and charging the work.
  Two adjacent numerators divide to the same projected X and keep distinct
  bits through JSON. Missing or mismatched grids keep the possible blocker.
  Both cold and warm misses now cost 24 units after the same 363-unit
  preparation. The [subsequent batch](#tensor-hits-and-obround-cuts) adds the interior root and trim proof.

Run the grouped selection with the test project in Release. The local
`.reference/port-verification/pr6-1218-a` receipt verifies 978 files, 122
passes, zero skips and zero pending rechecks. Manifest SHA-256
`97922134ACB3E3A64BD35804EF6353DD7E2A729EC01EBFD08411E4951901FF61`.

```powershell
$filter = '/*/*/(WallScanParityTests|ControlledSweepParityTests|ControlledSweepTests|PlanarSkinWallTests|TessRaySceneTests|NativeGeometryImportTests|NativeCylinderLabelImportTests|NativeScrewSweepProvenanceTests)/*'
dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter $filter
```

### Spatial contacts, bend tails and cancellation

- KERN-03 uses the spatial circular arc and line predicate in
  `solidcore-kernel/src/curve/ellipse/p2.rs::intersect_with_line`,
  `geom/geom_utility/p1.rs` and `geom/tol.rs`. The
  [public classifier](../../src/TedToolkit.Geometry/Brep.FaceCurveAnalyticContacts.cs)
  retains the native distinction between spatial and authored UV input.
  The six spatial lenses from 2e-7 through 1e-5 mm in the earlier
  [Rust probe](#directed-tangent-intervals) changed from three intervals
  to two interior intervals meeting at one edge station at t=0.5.
  The two deeper lenses retain their two roots. Their managed midpoint
  locations remain interior, outside, interior, while Rust classifies all
  three on the edge. The asymmetric h=0 midpoint zones and #30044 also
  remain open. The new tests include a tilted control, a finite edge,
  asymmetric clocks, scaled zero and a separate UV route.
- SHEET-01 follows SolidCraft `7fce0d9`, `crates/feature-sheet-metal/src/flat/layout.rs::add_zone`
  and the bracket, torn end and corner tests in `flat/tests.rs`.
  The current `solidcore-develop/src/develop/flat.rs::certify_flat` covers
  curvature certification. It does not generate these bend bands.
  At the start of a 20–80 mm bend on a 100 × 60 mm blank, a slot of
  width 30 or 20 mm changes the band start from 20 to −96.61903789690601 mm.
  At 19.999999 mm it stays at 20 mm. The cut itself uses a separate
  strict comparison on each end. The tests keep the historical JSON
  comparison and check the new band separately. The new narrow-tail
  and orientation checks come from the pinned source, without a new
  native observation file.
- The controlled-sweep investigation also exposed a missing cancellation
  handoff into recursive spline-pair intersection. The preparation,
  trace and stationary paths now propagate the caller's token.
  [Regression tests](../../tests/TedToolkit.Geometry.Tests/SplinePairCancellationTests.cs)
  check cancellation identity, retry and independent use of a returned
  trim map. A separate diagnostic requested cancellation during the two
  positive arc cuts at 5 s. The predecessor kept searching past 407 s.
  The updated public Boolean calls raised `OperationCanceledException`
  at 5.15 and 5.42 s inside the spline trace. These are observations,
  not test time limits or successful subtractions.

The initial test build used an unavailable TUnit context property. After
switching to injected tokens, the incremental Release build took 54.69 s and
the targeted lane took 36.81 s. The local run
`.reference/port-verification/pr6-1218-b1` passed 225/225 with zero skips or
pending rechecks. All 978 frozen files matched manifest SHA-256
`0868ED124F55E1637E12DE9E1D7B19CD9A8150B5582E73CBA25BBA4854DBC1E6`.

```powershell
$filter = '/*/*/(SplinePairCancellationTests|IntersectFacePairTests|BrepFaceSurfaceIntersectionTests|BooleanIndependentSectionMateTests|FindSplineStationaryContactsTests|RegularSplineTraceIntersectionTests|IntersectSplinesTests|TryClassifyFaceCurveTests|ClassifyFaceCurveTests|IsCurveOnFaceTests|TangentCurveContactParityTests|SheetReliefTests|SheetLayoutTests|ControlledSweepParityTests)/*'
dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter $filter
```

### Tensor hits and obround cuts

The [rational cylinder test](../../tests/TedToolkit.Geometry.Tests/TessTests/TessRaySceneTests.cs)
replays all eight observations from the pinned [Rust capture](../../tests/Reference/solidcore-tess-ray-rational-cylinder.jsonl)
on the original import and again after portable JSON exchange. Each origin
gets a new scene and the same sequence of cold, warm and zero-work queries.
The wall has four quadratic-by-linear spans. The direction is (−2, 0, 0)
and the depth range is [0, 8]. Both engines spend 363 units preparing it.

| Origin | Cold and warm results | Work per query |
| --- | --- | ---: |
| (16, 8, 2.5) | Owner 0 at t=5 with endpoint bits `4013FFFFFFFFFFE7` and `401400000000001D` | 6328 |
| (16, 20, 2.5) | Miss | 24 |

The zero-work calls return `ProofWorkExhausted`. Additional managed tests
cover a partially affordable grid, the first tile debit, final arbitration,
overrunning a knot domain and clipping exactly at the root. Bilinear and
quartic square nets both certify the same depth. These additional cases
use source-derived expectations. They have no separate native capture.

[Tensor preparation](../../src/TedToolkit.Geometry.Tess/RayScene/BrepAffineRaySceneFaceSource.Tensor.cs)
uses the native U-fast order after transposition. The [proof](../../src/TedToolkit.Geometry.Tess/RayScene/BrepAffineRaySceneFaceSource.Tile.cs)
uses homogeneous intervals, ordered subdivision and a trim parity check.
At this stage the supported tensor domains had existing full-multiplicity boundaries
and exactly joined, complete linear trims. An unproved patch can still
block another candidate. The next batch covers knot insertion. Tensor
corner lifts and curved trim proofs remain open.

For SHEET-01, `SheetBendReliefRecord.Obround` and its kernel counterpart
carry the width and depth through the `obround` JSON tag. The rounded end
passes through the deepest point on the selected panel. A short cut keeps
its rectangular end. The recorded tangent joins the original two corners.
The [relief tests](../../tests/TedToolkit.Geometry.Tests/OpsTests/SheetReliefTests.cs)
also exercise `band_extent` in the pinned SolidCraft layout. Multiplying
before dividing during straight-edge clipping changes the two borderline
starts for widths 10.1000001 and 8.3000003 mm from (20, −80.4987562112089)
to (−80.4987562112089, 20) mm. These checks use the fixed source and
preserve the older fixtures.

The local Release run `.reference/port-verification/pr6-1218-c` built in
143.08 s. All 206 targeted cases passed in 5.95 s, with zero skips and
zero pending rechecks. The 978-file manifest SHA-256 is
`B3A61D6B3E3677F407EE4F710C4A3F485241D2BD18016A245D53A40D92E4535A`.

```powershell
$filter = '/*/*/(TessRaySceneTests|FirstFaceHitTests|FindFirstFaceHitTests|MeshRayIndexTests|OrthographicAnalyticRayTests|NativeGeometryImportTests|NativeCylinderLabelImportTests|NativeScrewSweepProvenanceTests|SheetReliefTests|SheetLayoutTests|SheetFoldTests|SheetPanelDevelopmentTests|SheetCornerTailTests|SheetOrientationTests|SheetFlatContactsTests|SheetRipTests|SheetRipLapTests)/*'
dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter $filter
```

### Translation, spline boundaries, edge zones and knot insertion

- SWEEP-03 follows `solidcore-ops/src/swept_volume.rs::{sort,assemble}`
  and the slide predicates in `solidcore-sweep/src/sweep/swept_volume.rs`.
  The earlier `TrySweepBody` returns a zero-volume, nonmanifold boundary for
  the 10 × 6 × 4 box translated by (8, 5, 0). Its separate topology
  contract is unchanged. [SweptVolume](../../src/TedToolkit.Geometry/Brep.SweptVolume.cs)
  retains back and along faces at the initial station, moves front faces,
  and connects each separating edge with a wall. Coplanar walls keep
  independent face identities. [Portable tests](../../tests/TedToolkit.Geometry.Tests/BrepOperationsTests/SweptVolumeParityTests.cs)
  replay the pinned `a_box_slid_aslant` and `a_box_slid_along_its_face`
  measurements after JSON exchange and Full validation.

  | Displacement | Faces | Volume | Surface area |
  | --- | ---: | ---: | ---: |
  | (8, 5, 3) | 12 | 812 | 542.6189318971692 |
  | (8, 5, 0) | 12 | 632 | 519.4718490564528 |

  The first input has a native 12-face assertion. The second face count
  follows from six original faces and six walls. A reverse slide, a
  triangular prism and the two near-tangent thresholds give additional
  controls. A separate local diagnostic repeated the box measurement
  for 26 sign and zero combinations of (8, 5, 3), in the original frame
  and a rotated, translated frame. All 52 JSON round trips retained a
  Full-valid, outward manifold solid. Maximum absolute errors were
  4.55e-13 mm³ and 1.14e-13 mm² against the projected-area formulas.
  The managed operation requires one convex polygonal solid,
  with up to 4096 edges to bound vertex and support comparisons.
  Multiple motions, turns and the nonconvex prism-union path remain open.
- KERN-04 replays `proved_curve_kind_survives_curve_fitting` and
  `translated_2_pow_50_small_square_preserves_rim_through_global_surface_intersect`
  in `solidcore-ssi/src/lib.rs`. The [five cases](../../tests/TedToolkit.Geometry.Tests/SurfaceIntersectionsTests/PinnedSplineIntersectionTests.cs)
  check the shallow crossing circle at radius 1000 and cut depth 1e-4,
  a genuine cylinder tangent and overlapping planes. A square of side
  2⁻²² at X=0 and X=2⁵⁰ retains all four sides. Rust emits four boundary
  curves. The managed API joins them in a single closed spline. Each
  span is checked against both parameter curves and the original rim.
  These are coverage additions for existing managed behavior. Other
  seed, termination and wavy-surface cases still need comparison.
- KERN-03 adds the bounded edge-run test from
  `solidcore-kernel/src/intersect/curve_class/p3.rs`. A free end needs
  two parallel tangents and a whole-piece bound. An interval already
  matched to the same straight edge at both ends can be subdivided,
  with at most 1024 splits. The actual edge tolerance contributes to the
  band. Changing only the body tolerance cannot widen it. The asymmetric
  tangent now classifies to the edge in both directions. The two deeper
  lenses keep both roots. At an explicit edge tolerance of 1e-5 mm the
  three intervals match the pinned Rust box. On the exact zero-tolerance
  edges of the managed box, only the middle interval qualifies. This
  difference in the primitive records remains visible. Authored UV roots
  and out-of-band controls retain the earlier classifications.
- TESS-02 now follows `Axis::spans` and `Grid::insert` in
  `solidcore-kernel/src/eval/ray_spline.rs`. The [grid](../../src/TedToolkit.Geometry.Tess/RayScene/BrepAffineRaySceneFaceSource.TensorGrid.cs)
  encloses both numerators and weights, including nonrepresentable ratios
  at the modeled endpoints. A biquadratic Greville square with two smooth
  interior knots previously returned `Unresolved` after 97 units. It now
  certifies the interior ray at t=2 using 2986 units. A root on a shared
  patch boundary remains unresolved. Additional tests check cold and
  warm short budgets, the 16,384-control limit and the raised control of
  a nonuniform rational net at Z=85/1024.

The new cases above use pinned test assertions, previously saved
observations and derived geometric checks. No Rust or Cargo build was run.

After correcting nullable edge IDs in the interval assertions, the
cumulative Release build took 56.84 s. All 534 targeted tests passed
in 66.71 s with zero skips. This group includes the earlier filters.
Do not add their pass counts to this one. The local directory is
`.reference/port-verification/pr6-1218-d1`. The 978-file freeze manifest
has SHA-256 `A9114EEF99D366BF72B4156B6172874D86EF61F17D1495A2D6402B22D6D1E9CC`.

```powershell
$filter = '/*/*/(WallScanParityTests|ControlledSweepParityTests|ControlledSweepTests|PlanarSkinWallTests|TessRaySceneTests|NativeGeometryImportTests|NativeCylinderLabelImportTests|NativeScrewSweepProvenanceTests|SplinePairCancellationTests|IntersectFacePairTests|BrepFaceSurfaceIntersectionTests|BooleanIndependentSectionMateTests|FindSplineStationaryContactsTests|RegularSplineTraceIntersectionTests|IntersectSplinesTests|TryClassifyFaceCurveTests|ClassifyFaceCurveTests|IsCurveOnFaceTests|TangentCurveContactParityTests|SheetReliefTests|SheetLayoutTests|FirstFaceHitTests|FindFirstFaceHitTests|MeshRayIndexTests|OrthographicAnalyticRayTests|SheetFoldTests|SheetPanelDevelopmentTests|SheetCornerTailTests|SheetOrientationTests|SheetFlatContactsTests|SheetRipTests|SheetRipLapTests|WholeBodySweepTests|WholeBodySweepBoxRepresentationTests|WholeBodySweepBoxPortableTests|WholeBodySweepUvTrimOwnershipTests|SweptVolumeParityTests|PinnedSplineIntersectionTests)/*'
dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter $filter
```

### Curved trims and UV sampling

- **TESS-02**. The [trim reader](../../src/TedToolkit.Geometry.Tess/RayScene/BrepAffineRaySceneFaceSource.Trims.cs)
  follows `trim_spline` in `solidcore-tess/src/ray/face.rs` and `trim_parity`
  in `solidcore-kernel/src/eval/ray_spline.rs`. Reversed loops reverse both
  span and control order. The managed path requires the portable trim
  interval to agree with the active interval on the spatial edge.
  The [join regressions](../../tests/TedToolkit.Geometry.Tests/TessTests/TessRayTensorJoinTests.cs)
  cover all four sides, corner tolerances and ambiguous crossings. A failed
  lift on a matched side falls through to the corner check. With an extreme
  finite weight, the test spends 375 units and returns `Unresolved`.
- All five [cap rays](../../tests/TedToolkit.Geometry.Tests/TessTests/TessRayCurvedTrimTests.cs)
  returned `Unresolved` on D1. On E the radius-10 cylinder gives t=3.5
  from (3, 4, 12) along (0, 0, −2) on the top and from (3, 4, −7)
  along (0, 0, 2) on the bottom. From above, the center hits, (8, 8)
  misses the disk inside its rectangular bounds and (6, 8) stays
  unresolved on its rim. Direct and JSON probes spent 1,531 units per
  hit, 4,163 for the miss and 18,167 at the rim. These are managed
  measurements on the saved cylinder. The new rays and joins have no
  captured Rust rows.
- **TESS-03**. [Grid tests](../../tests/TedToolkit.Geometry.Tests/TessTests/SurfaceGridSubdivisionTests.cs)
  follow `solidcore-tess/src/mesher/uv.rs::a_lines_points_are_evaluated_once`.
  At tolerance 0.01, the radius-3 cylinder retained the same 65 lines.
  D1 made 1,915 surface calls on division and 1,600 when all interior
  lines were supplied as anchors. E made 1,348 and 1,285. The managed
  limit reserves space for later anchors and hard-caps the returned lines.
  The native limit check can admit an extra line and skip the hold test.
  Exact limit behavior and end-to-end trimmed output remain open.

On D1 the original
[boss-round test](../../tests/TedToolkit.Geometry.Tests/BrepOperationsTests/CylindricalBossEndRoundTests.cs)
reported a missing `NativeRationalForm` on an unchanged face after the
kernel round trip. The converter now associates the matching homogeneous
grid with its immutable spline. Renumbering a face can retain the grid.
A different projection or a transformed spline cannot reuse it. The
original test and the [exchange regressions](../../tests/TedToolkit.Geometry.Tests/TessTests/TessRaySceneTests.cs)
passed on E. An isolated replay in D1's `reproduce-boss-round` directory
failed at the same JSON offset (1,747) after 20.03 s. Its manifest
matched the full run. The original assertion is unchanged.

The E incremental Release build took 84.74 s, with zero warnings.
All 609 targeted tests passed in 203.47 s with no skips, including
D1's filter, 13 cap and trim tests, 10 join tests and all 22 UV
subdivision tests. D1's full suite was running at the same time.
The local directory is `.reference/port-verification/pr6-1218-e`.
The 978-file manifest has SHA-256
`867F1E76B68DC2D8C6BAEDA16EF2E66469727EB94EC87EF1A10827532B77A692`.

```powershell
$filter = '/*/*/(WallScanParityTests|ControlledSweepParityTests|ControlledSweepTests|PlanarSkinWallTests|TessRaySceneTests|NativeGeometryImportTests|NativeCylinderLabelImportTests|NativeScrewSweepProvenanceTests|SplinePairCancellationTests|IntersectFacePairTests|BrepFaceSurfaceIntersectionTests|BooleanIndependentSectionMateTests|FindSplineStationaryContactsTests|RegularSplineTraceIntersectionTests|IntersectSplinesTests|TryClassifyFaceCurveTests|ClassifyFaceCurveTests|IsCurveOnFaceTests|TangentCurveContactParityTests|SheetReliefTests|SheetLayoutTests|FirstFaceHitTests|FindFirstFaceHitTests|MeshRayIndexTests|OrthographicAnalyticRayTests|SheetFoldTests|SheetPanelDevelopmentTests|SheetCornerTailTests|SheetOrientationTests|SheetFlatContactsTests|SheetRipTests|SheetRipLapTests|WholeBodySweepTests|WholeBodySweepBoxRepresentationTests|WholeBodySweepBoxPortableTests|WholeBodySweepUvTrimOwnershipTests|SweptVolumeParityTests|PinnedSplineIntersectionTests|CylindricalBossEndRoundTests|NativeCylinderNotchCrossSeamBlendTests|FlatSphereRimRoundTests|TessRayTensorJoinTests|TessRayCurvedTrimTests|SurfaceGridSubdivisionTests)/*'
dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter $filter
```

### Sewn tolerances, periodic rims and face layouts

**TOPO-04**. The public `BrepOperations.Sew` probe used the squares in
`solidcore-ops/tests/stitch.rs`. At stitch distance 0.02, two 2 × 2
squares separated by 0.019 shared one edge on E. Only its vertices
carried that gap. Raising the body tolerance alone still failed
`Check(body, BrepValidationLevel.Full, BrepToleranceScope.Stitched)`.

The [portable join](../../src/TedToolkit.Geometry/BrepStitcher.ClosureReport.cs)
now bounds the retained line against the incoming planar side separately
from the error used to order pairs. This comparison covers whole unit
intervals on straight segments and a complete side of an unweighted
affine patch. When the bound reaches the body limit, 33 samples gate
acceptance of the bound under the two-times-distance test. The proof
still uses the endpoint distance bound. It follows the joined-face
checks in `solidcore-kernel/src/heal/stitch/p1.rs` and
`solidcore-kernel/src/topology/edgeuse/p3.rs` for this subset.

After orientation, [the body tolerance](../../src/TedToolkit.Geometry/Brep.StitchedTolerance.cs)
follows `solidcore-kernel/src/topology/brep/p2.rs::cover_widest_tolerance`.
When the widest entity tolerance reaches 1,000 times the body's value,
the new floor is the widest value times 1.01 divided by 1,000.
A wholly exact managed sheet keeps its explicit zero tolerances.
`Gather` retains the tightest positive body tolerance for positive inputs,
keeping the individual entity tolerances. The [tests](../../tests/TedToolkit.Geometry.Tests/OpsTests/PortableStitchTests.cs)
include #31023, both operand orders, a repeat stitch and the two floating
point neighbours of the threshold. General freeform sides and coverage
inherited after further splits remain open.

| Gap | Stitch distance | Faces / edges / vertices | F body tolerance, rounded | Full, Stitched on E → F |
| ---: | ---: | --- | ---: | --- |
| 0.019 | 0.02 | 2 / 7 / 6 | 0.00001919 | Fail → Pass |
| 0.0475 | 0.05 | 2 / 7 / 6 | 0.000047975 | Fail → Pass |
| 0.095 | 0.1 | 2 / 7 / 6 | 0.00009595 | Fail → Pass |
| 0.5 | 0.1 | 2 / 8 / 8 | 0.00001 | Pass → Pass |
| 0.5 | 1 | 2 / 7 / 6 | 0.000505 | Fail → Pass |

**KERN-04**. On E, coincident periodic square tubes gave ten open pieces
including the two copies of the vertical seam. The [rim path](../../src/TedToolkit.Geometry/SurfaceIntersections.CoincidentPrismRims.cs)
uses exact matching full charts, a common translation and strictly convex
projection. On F the two end rims retain both one-sided UV endpoints and
the four overlap cells. This includes a seam whose last row has weights
[2, 2] and whose first row has weights [1, 1]. A nonzero gap of 2⁻⁴⁹
keeps both vertical edges. The [tests](../../tests/TedToolkit.Geometry.Tests/SurfaceIntersectionsTests/CoincidentSplineRimTests.cs)
also exercise both wave extrema and the two long sides of the 2⁻²⁵ strip.
The new path stops at 512 sides, with a quadratic convexity check. Narrow
raw knot spans and extreme weight ratios can make a lifted midpoint
unresolvable. A span one ULP wide and a last-row weight of 2⁻⁵⁴ retain
the previous general path, including its singular-cell refusal for the
extreme weight. Arbitrary projective charts and nonconvex tubes remain open.

A local check varied the polygon size from 3 to 512 sides, displacement
sign, weights and parameter axes. All 64 probes retained the expected
number of cells and both rims. At 33 intervals per span the largest
sampled deviation was 5.55e-12 mm or less. Every sample stayed within
its curve's reported bound. These measurements use the frozen F DLLs.

**TESS-03**. [FaceGridDivision](../../src/TedToolkit.Geometry.Tess/FaceGridDivision.cs)
uses the segment counts in `solidcore-tess/src/mesher/division.rs`.
It divides the predicted coarser axis first, reads the other on demand,
and shares the unanchored lines across candidate layouts. Above 18 lines
it checks both axes for thinning. The [layout tests](../../tests/TedToolkit.Geometry.Tests/TessTests/StructuredFaceGridTests.cs)
include the 18/19 transition and a 513 × 513 grid thinned to 387 × 387.
The managed quarter cylinder (radius 3, height 4, chord tolerance 0.01)
samples 16 segments per rim. The native layout unit test supplies 12.
The comparison below checks E against F using the public tessellator.
All shared edge chain lengths agreed and every triangle side had two
oppositely directed uses. No sample reached a refinement limit. The
planar control retained four vertices and
two triangles. Direct Coons direction counts, additional trimmed layouts
and the 8,192-line boundary still need native comparison.

| Maximum edge length | Vertices | Triangles | Interior vertices by face |
| --- | ---: | ---: | --- |
| 2 | 322 | 640 | 131, 15, 131, 1, 1 |
| 1 | 405 | 806 | 145, 45, 145, 6, 9 |
| Unset | 36 | 68 | 0, 0, 0, 0, 0 |

The cumulative Release build took 171.29 s. All 854 selected tests passed
in 124.60 s with no skips. This includes 10 coincident rim cases,
22 portable stitch cases and 30 structured grid cases. The local directory
is `.reference/port-verification/pr6-1218-f`. The 978-file manifest has
SHA-256 `C11EC83EA5B5BB91DA29A482919C14D67715F60468089790C6C08A4EEBAF6614`.
D1's unfiltered suite ran concurrently. These timings include different
groups and contention, so they cannot isolate an effect of parallel work.

```powershell
$filter = '/*/*/(WallScanParityTests|ControlledSweepParityTests|ControlledSweepTests|PlanarSkinWallTests|TessRaySceneTests|NativeGeometryImportTests|NativeCylinderLabelImportTests|NativeScrewSweepProvenanceTests|SplinePairCancellationTests|IntersectFacePairTests|BrepFaceSurfaceIntersectionTests|BooleanIndependentSectionMateTests|FindSplineStationaryContactsTests|RegularSplineTraceIntersectionTests|IntersectSplinesTests|TryClassifyFaceCurveTests|ClassifyFaceCurveTests|IsCurveOnFaceTests|TangentCurveContactParityTests|SheetReliefTests|SheetLayoutTests|FirstFaceHitTests|FindFirstFaceHitTests|MeshRayIndexTests|OrthographicAnalyticRayTests|SheetFoldTests|SheetPanelDevelopmentTests|SheetCornerTailTests|SheetOrientationTests|SheetFlatContactsTests|SheetRipTests|SheetRipLapTests|WholeBodySweepTests|WholeBodySweepBoxRepresentationTests|WholeBodySweepBoxPortableTests|WholeBodySweepUvTrimOwnershipTests|SweptVolumeParityTests|PinnedSplineIntersectionTests|CylindricalBossEndRoundTests|NativeCylinderNotchCrossSeamBlendTests|FlatSphereRimRoundTests|TessRayTensorJoinTests|TessRayCurvedTrimTests|SurfaceGridSubdivisionTests|CoincidentSplineRimTests|PrepareSplineIntersectionPatchTests|StructuredFaceGridTests|CoonsTransitionBudgetTests|CoonsFaceGridTests|FaceRefinementReportTests|StructuredMeshFacetDirectionTests|StructuredMeshSagTests|ThinCurvedStructuredStripTests|TrimmedFaceGridTests|ConeApexBoundaryGridTests|EdgeNodeBudgetTests|NurbsMeshGridLineParityTests|NurbsMeshGridTests|PortableStitchTests|BrepProvenanceTests|StitchAndOrientWithReportTests|FacePairStitchFailureTests|FaceSurfaceOffsetTests|FaceMergeTests|AngularFaceMergeTests|LinearPlanarSurfaceFilletTests|ClosedSegmentedSweepSewingTests|PlanarImprintEndpointTests|SeparatedShellUnionTests)/*'
dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter $filter
```

### Plate cuts and translation precision

The [plate regressions](../../tests/TedToolkit.Geometry.Tests/BrepOperationsTests/SweptVolumePlateTests.cs)
replay `a_tilted_box_pushed_aslant_through_a_plate` and
`a_bar_plunged_aslant_into_a_plate` in `solidcore-ops/tests/swept_volume.rs`.
The first transform has determinant −1. Its third basis image is supplied
explicitly, with the translation in the fourth row as in the Rust fixture.
The second tool starts as a diamond in the YZ plane at X=6 and ends at
X=14. Both calls subtract the swept solid from the plate. The public
operations preserve their inputs. The cutter and the result pass Full
validation after portable JSON exchange. Each result is one outward
manifold solid with no voids.

| Cut | Volume in mm³ | Area in mm² | Faces / edges / vertices |
| --- | ---: | ---: | --- |
| Tilted box | 3546.3703703703704 | 2309.917225658577 | 12 / 30 / 20 |
| Diamond bar | 764.86960763083 | 681.245048696171 | 15 / 33 / 21 |

The values above are managed measurements at 1e-10. Volume and area
agree with the pinned assertions within their relative tolerance of
1e-6. The counts are additional managed observations. No new native
capture was made.

The F displacement probe rejected two exact translations because the
offset helper included the travel distance in the support-plane scale.
The [slide](../../src/TedToolkit.Geometry/Brep.SweptVolume.cs) now tests
convexity at the original body's scale. When the size or travel requires
more precision than the usual tolerance budget, it checks exact sums,
affine charts and interval half-spaces. The same 10 × 6 × 4 box
translated by 2²⁴ along X now gives volume 402653424 at tolerance 1e-5.
A slide of 8 at tolerance 1e-12 gives volume 432. Both pass Full validation.
The tests also cover a reverse long slide, a 1/64 recess, a lost
displacement component at X=2¹⁶ and a nonrepresentable move. These are
managed precision controls. The offset solver is unchanged.

### Integration evidence

The local runs are under `.reference/port-verification/pr6-1218-` with
suffixes `a`, `b1`, `c`, `d1`, `e`, `f`, `g` and `h`, in candidate order.
The D1 unfiltered run failed only
`Should_round_the_straight_bar_edge_ending_on_a_periodic_boss`.
The receipt matches that case to its pass in E's targeted report and
leaves no pending case from D1. The [reproduction and correction](#curved-trims-and-uv-sampling)
use the same input and assertion. The cumulative targeted groups overlap.

G was built from `985e87dfaa9abd9c4b8ab9d9b8b41a25a4a623b1` plus the
managed changes listed in `sources-sha256.json` (SHA-256
`23F84F978D829531FB9A8CD5DEC79B69460EB572F5CFBC231CAE170C437F1B61`).
Its 978-file Geometry manifest has SHA-256
`8217F22EB7A79D9FDEBFDF31BB188D6EF4EB1F60AEE938B7E3B50F92DF79CC2D`.
The Release build took 132.51 s with zero warnings and the 865-case
selection passed in 87.42 s with no skips. The frozen Sketch run passed
260 tests with no skips in 2.12 s after a 7.29 s build. Its 176-file
manifest has SHA-256
`234E63F0A78A0D1F8FA146F17ABDD12DED910AB5772C0BE5087116A53EFA1480`.
Both used the same `TedToolkit.Geometry.dll` (SHA-256
`CEA3FE8C920FF29AFF83E0DA6D167EBF40636315B134F7BBD16B80A700946D56`). The
unfiltered Geometry run passed all 17,860 tests in 2,684.15 s with
no skips. The seven-batch receipt closed the D1 case with no pending
rechecks.

H adds the [plane support reader and its tests](#plane-supports-on-threaded-bodies).
Its 51 managed files are listed in `sources-sha256.json` (SHA-256
`ABC16E17C48C5BEF1FF4617E990AFE97EBF84785543ED4D1BE8382B4E7F65C6F`).
The 978-file Geometry manifest has SHA-256
`47B41D461C3B5D2CFF10F8A5910C8988B40FE579A825196F6B3D2943CFC8EEFE`.
The incremental Release build took 121.96 s with zero warnings. All 982
tests in the selection below passed in 242.21 s with no skips, including
the 13 placement cases and the original boss-round regression. The
Sketch build took 1.32 s. Its 176-file manifest and kernel hash matched
G. All 260 tests passed in 2.03 s with no skips.
The unfiltered Geometry run passed 17,873 tests in 2,567.57 s, including
the boss-round case and all 13 placement cases. All three runs had
zero failures, skips, cancellations and timeouts. The frozen manifests
matched before and after execution. The eight-batch `batch-receipt.json`
records one resolved failure and zero pending rechecks.

```powershell
$filter = '/*/*/(WallScanParityTests|ControlledSweepParityTests|ControlledSweepTests|PlanarSkinWallTests|TessRaySceneTests|NativeGeometryImportTests|NativeCylinderLabelImportTests|NativeScrewSweepProvenanceTests|SplinePairCancellationTests|IntersectFacePairTests|BrepFaceSurfaceIntersectionTests|BooleanIndependentSectionMateTests|FindSplineStationaryContactsTests|RegularSplineTraceIntersectionTests|IntersectSplinesTests|TryClassifyFaceCurveTests|ClassifyFaceCurveTests|IsCurveOnFaceTests|TangentCurveContactParityTests|SheetReliefTests|SheetLayoutTests|FirstFaceHitTests|FindFirstFaceHitTests|MeshRayIndexTests|OrthographicAnalyticRayTests|SheetFoldTests|SheetPanelDevelopmentTests|SheetCornerTailTests|SheetOrientationTests|SheetFlatContactsTests|SheetRipTests|SheetRipLapTests|WholeBodySweepTests|WholeBodySweepBoxRepresentationTests|WholeBodySweepBoxPortableTests|WholeBodySweepUvTrimOwnershipTests|SweptVolumeParityTests|PinnedSplineIntersectionTests|CylindricalBossEndRoundTests|NativeCylinderNotchCrossSeamBlendTests|FlatSphereRimRoundTests|TessRayTensorJoinTests|TessRayCurvedTrimTests|SurfaceGridSubdivisionTests|CoincidentSplineRimTests|PrepareSplineIntersectionPatchTests|StructuredFaceGridTests|CoonsTransitionBudgetTests|CoonsFaceGridTests|FaceRefinementReportTests|StructuredMeshFacetDirectionTests|StructuredMeshSagTests|ThinCurvedStructuredStripTests|TrimmedFaceGridTests|ConeApexBoundaryGridTests|EdgeNodeBudgetTests|NurbsMeshGridLineParityTests|NurbsMeshGridTests|PortableStitchTests|BrepProvenanceTests|StitchAndOrientWithReportTests|FacePairStitchFailureTests|FaceSurfaceOffsetTests|FaceMergeTests|AngularFaceMergeTests|LinearPlanarSurfaceFilletTests|ClosedSegmentedSweepSewingTests|PlanarImprintEndpointTests|SeparatedShellUnionTests|SweptVolumePlateTests|NativePlaneSupportImportTests|NativeMixedCornerRoundImportTests|BrepBlendFaceLogTests|RationalChamferTests|NativeConicLabelFallbackTests|ContinuedBlendFaceTests|CertifiedBlendFaceTests)/*'
dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter $filter
dotnet run --project tests/TedToolkit.Geometry.Tests -c Release --no-build
dotnet run --project tests/TedToolkit.Geometry.Sketch.Tests -c Release
```

### Notched rim predecessors

- **#25628**. G read the original `issue_25628_notched_spline_rim.record.json.gz`
  through `BrepConverter.FromSolidCoreRecord`. It threw `InvalidDataException`
  before either pick order reached `BrepOperations.PickEdges`. The spline
  form could not be certified against the procedural definition
  (`lip-picks.log`). Even after import, `TryChamferSplineNotchRim` accepts
  only three or five requests. The pinned
  `chamfers_of_a_notch_through_a_rounded_spline_rim_build_in_either_order`
  requires seven picks at reach 1e-3 in each of two orders, 0.4 on the
  +Z side and 0.198 on the other. Check validity, identical topology
  counts and a removed volume of 0.0837308794970088 within 1e-4. The
  orders must agree within 1e-6.
- **#25627**. The original `issue_25627_notched_rim_chamfer.record.json.gz`
  already contains the cut. The regression in `solidcore-ops/tests/measure.rs`
  checks a volume strictly between 74428.2 and 75292.8. Compare volume,
  area and the translated centroid X at offsets 1000, 5000 and 10000
  against the original at accuracy 1e-8. G imported 12 faces, 25 edges and
  15 vertices. `TryGetMassProperties` succeeded at all four positions
  (`lip.log`). The initial volume was 75011.65354965282 and area was
  9955.772168962725. The largest absolute volume, area and translated X
  errors were below 2e-9, 2e-10 and 2e-12 respectively. This comparison
  measures the saved result. It leaves the chamfer operation open.

### Near-tangent round predecessor

In `solidcore-ops/tests/blend.rs`,
`a_round_runs_through_lines_and_arcs_just_off_tangent` extrudes a U-channel
100 units along +Z. It selects the five straight and circular inner rim
edges on the upper cap. H reconstructed the profile with signed arcs and
used the same five nearest-edge picks. Each input had 14 faces, 36 edges
and 24 vertices. `BrepOperations.TryRoundSelectedEdgesWithRefusal` returned
false for every combination of R = 5, 12, 16 and kink = 0, ±0.01, ±0.0769,
±0.1, ±0.2 degrees (`arcgrid.log`). Start with the zero-angle control.
The Rust assertions require 19 faces, a valid body at all check levels
and the integrated removed volume within relative tolerance 1e-8.

### Plane supports on threaded bodies

The five `shell/31237-offset-tilted-*` cases in
`solidcore-ops/tests/kernel_cases.rs` offset selected faces of an existing
body. G read the two plain bodies. The three with a rounded end failed at
`BrepConverter.FromSolidCoreRecord` with an unknown field. The moved-cap
record carries `faces[4].surface.definition.exact_round.supports[1].Nurbs.plane`.
Removing just that placement in memory gave a manifold body in G
(`roundfields.log` and `plane-control.log`). The source records are unchanged.

H reads the optional placement defined by `SupportRecord::Nurbs` in
`solidcore-record/src/brep/blend.rs`. It follows `proved_plane` in
`solidcore-kernel/src/surface/procedural_blend/convert.rs` and the plane
checks in `surface/implicit.rs`. For a clamped Bézier patch with constant
weights, the reader checks the frame, nonzero signed scales, the plane
residual over the entire control net and the affine map at the Greville
abscissae. The portable support retains its NURBS form. It does not
serialize the optional plane placement. Multi-span proofs remain open.
[Import tests](../../tests/TedToolkit.Geometry.Tests/BrepConverterTests/NativePlaneSupportImportTests.cs)
use the bundled `rim-round-body` and `line-body` with constructed placements.
They cover signed scales, a quadratic homogeneous net, round-trip geometry,
invalid fields, inconsistent support types, weights, axes and maps.

H imported all five original `b1` records at 27 faces, 72 edges and
48 vertices (`offsetcases.log`). Using their saved picks, 23 faces with
a fixed cap or 24 with a moving cap, `BrepOperations.OffsetFaces` still
throws `NotSupportedException` in the planar path. The next comparison
is the thread separator in `solidcore-offset/src/offset/offset_geometry_creation/thread_separator.rs`.
After reimport, check the two radii 10 + d and 8.646835306586814 + d,
shoulder Z = 155, fixed cap Z = 170 or moved cap Z = 169.8 and the native
validation results. The rounded moving cap at d = −0.2 must retain its
circular exact round with torus center Z = 168 and radii 8 and 1.8 within
1e-5. The fixed rounded cap also has an outward case at d = +0.05.

### Shell and thickening predecessors

- **OFFSET-01**. In `solidcore-ops/src/offset/tests.rs`,
  `a_blind_bore_breaking_out_of_a_periodic_spline_shells_in_either_chart`
  loads `shell/29686-shell-bore-{at,off}-spline-seam`.
  The blind bore breaks out of a periodic spline wall. The two charts
  put the seam at different positions relative to the opening. G imported
  `b7` (6 faces, 11 edges, 7 vertices) and `b17` (6, 12, 8). The public
  `Shell` operation with no open faces reached `ReadPlanarFaceSupports`
  and threw `NotSupportedException` at −0.4 and −1.6 for both. The
  Rust test checks volumes 3072.997354 and 11501.435214 mm³, the
  preserved outer spline and point classifications. The earlier bore
  offset tests move planar caps of a through-bore prism. They exercise a
  different operation.
- **SWEEP-02**. The same source's
  `a_circle_to_long_rectangle_loft_sheet_thickens_into_a_solid` starts
  from `solidcore-ops/tests/data/issue_29124_circle_to_long_rectangle_loft.record.json`.
  The four rational faces already connect the circle and rectangle.
  G read the sheet with 4 faces, 12 edges and 8 vertices. Kernel
  conversion with topology validation succeeded.
  `BrepOperations.ThickenSheet(sheet, 1, symmetric: false)` then threw
  `ArgumentException` in `ThickenSheetCore`. The missing work is a
  one-sided offset, joining the four patches and closing their rims.
  Rust checks one manifold solid with 20 faces, 40 edges, 20 vertices,
  a volume near 822.2246276957 mm³ and eight witnesses within 1e-6
  of the offset faces.

### Wall offset predecessor

The two `26099-offset-face-wall-in-*-a-notch` cases in
`solidcore/tests/kernel_cases/shell` share the compressed body with SHA-256
`3C52CE44D3A67ABD0777D7223AF4CCBA59B430A68D9B59C8FE6E53ABCD386F1F`.
On D1, `BrepConverter.FromSolidCoreRecord` read `b17` with 10 faces,
22 edges and 14 vertices. Calling `BrepOperations.OffsetFacesWithHistory`
on face 0 at −0.08 and −0.5 reached `ReadPlanarFaceSupports`. Both calls
threw `NotSupportedException` for non-affine edges. The analytic volume
targets are 14061.333096705146 and 13500.294114485769 mm³ respectively.
The managed calls produced neither a body nor history.

### Cylindrical wall past two notches

[NotchWallOffsetTests](../../tests/TedToolkit.Geometry.Tests/OpsTests/NotchWallOffsetTests.cs)
load both native #26099 descriptors and the [shared input](#wall-offset-predecessor)
directly from the pin. H still reached the planar fallback. I recognizes the
paired triangular notches where a circular plug meets a socket of the same
radius. The check uses the actual cylinder axes, chords, arc traversals and
vertex tolerances. It specializes `level`, `edge_level_range`, `closes_at_level`
and `first_closing` in `solidcore-offset/src/offset/offset_faces.rs` and
`squeeze_edges_closed_at_points` in `offset/offset_executive/step_gaps.rs`.
The moved radius must clear both notch tips. Two new vertical rails then
join the exposed plug directly to the wall. Both cylinder seams survive.

| Face 0 move (mm) | Expected volume (mm³) | Rig area (mm²) | Raw faces / edges / vertices |
| --- | ---: | ---: | --- |
| −0.08 | 14061.333096705146 | 3942.996998351584 | 6 / 12 / 8 |
| −0.5 | 13500.294114485769 | 3821.5234406993477 | 6 / 12 / 8 |

The tests use the native relative tolerance of 1e−9 on volume and area
after a portable JSON round trip. They check one solid, no voids, full
validity and outward orientation. The rig separately simplifies to 5/9/6.
History checks use input adjacency and the two circle intersections.
Face 0 changes, faces 1, 2, 7, 8 and 9 survive, ten edges keep origins
and both new rails have no edge origin. There is no separate Rust history
capture. The additional −0.07 control crosses the closure near −0.0690793.
A −0.03 move still leaves the notches open and remains unsupported.
Cancellation is covered separately.

### Tied ray costs and structured face limits

[TessRayOrderingTests](../../tests/TedToolkit.Geometry.Tests/TessTests/TessRayOrderingTests.cs)
exercise `solidcore-tess/src/ray.rs` through `TryPrepare` and `TryFront`.
For the pinned Rust 1.99.1 x64 layout, a 32-byte `Candidate` takes the
order-preserving small sort through 32 entries. Longer nondecreasing
runs keep input order. The managed path preserves that order for equal
lower depths. The source checks use `library/core/src/slice/sort/unstable/{mod,quicksort}.rs`
and `shared/smallsort.rs`. H left 16 work units on a 17-face ray with
940 available because the second visit reached a plane before the
tensor chart. I leaves zero. With 18 candidates, budgets 954 and 957
leave 0 and 3 respectively. The tests check exhaustion, arbitration and
complete work twice on the same scene for selections from 16 to 65 faces.
These are source-derived work counts. Unsorted ties above 32 and trim
clocks that differ from their edge intervals still need comparison.

[SurfaceGridLimitParityTests](../../tests/TedToolkit.Geometry.Tests/TessTests/SurfaceGridLimitParityTests.cs)
exercise `solidcore-tess/src/mesher/{uv,division,mod}.rs`. Face refinement
reserves later anchors and stops probing at depth 20 or when the interval
budget is full. The historical `line-cap` row in
[surface_grid_subdivision.solidcore.json](../../tests/Reference/surface_grid_subdivision.solidcore.json)
gives 11 lines at 10 intervals. The torus has 8,193 lines on each axis
before thinning to 387 × 387. Public `SurfaceGridSubdivision.Divide`
continues to accept an endpoint-inclusive line limit. A face still
declines subdivision when a required midpoint cannot be represented.

On H, two single-ridge faces lost the interior row at the depth or
interval limit. Each returned four vertices, two triangles and no warning.
On I, `BrepTessellator.TessellateAll` retains 24 vertices and 42 triangles
at the depth limit and 8,195 vertices and 16,384 triangles at the interval
limit. Both retain two samples on each edge and report `PointBudget`
with measured residual sag. The assertions cover these straight-sided
layouts. More general trimmed layouts and fresh native captures remain open.

### A round along the inside of a U-channel

[ChannelRimRoundTests](../../tests/TedToolkit.Geometry.Tests/BrepOperationsTests/ChannelRimRoundTests.cs)
repeat the [previously refused grid](#near-tangent-round-predecessor) in
`solidcore-ops/tests/blend.rs::a_round_runs_through_lines_and_arcs_just_off_tangent`
(#30357). The input is a symmetric prism with twelve edges on each cap.
Five contiguous inner edges carry one radius. The two outer bends are
tangent quarter circles. The inner bends may depart from tangency by
up to 0.25° if there is clearance through the wall and at each joint.

The construction specializes `section_pair`, `meet`, `leaving` and
`section_mitre_curve` in `solidcore-blend/src/blend/blend_corner/section_mitre.rs`.
The straight and circular guides produce cylindrical and toroidal rolls.
At distance s across a section, the offset line meets the circle of
radius R+s. Let a and b be the tangential and inward components of the
original radial vector at the join. The branch through the corner shifts
along the line by `a (sqrt(1 + 2s / (R + b)) − 1)`. A tangent pair shares
an isocurve. For a kink, cubic interpolation uses both end derivatives
and 8 to 256 subintervals. The spatial rib and both lifted trims must
agree over the whole parameter interval within the smaller of one
quarter of the model tolerance and 1e−8 times the round radius.

J passes all 27 combinations of 0°, ±0.01°, ±0.0769°, ±0.1° and ±0.2°
with radii 5, 12 and 16 mm. Each cut gives 19 faces including five new
faces, passes full and outward checks and matches the removed volume
within 1e−8 relative to the pinned eight-panel, 16-point quadrature.
A rotated JSON replay reverses pick order. Radius 21 is refused for
the 20 mm wall. The tests also check cancellation. Asymmetric channels
and general line-arc chains lie outside this case.

### Split seams and sheet outlines

[SplitStitchTests](../../tests/TedToolkit.Geometry.Tests/OpsTests/SplitStitchTests.cs)
follow the split and joined-face checks in
`solidcore-kernel/src/heal/stitch/p1.rs` and
`solidcore-kernel/src/topology/edgeuse/p3.rs`. On H, splitting a straight
sheet side could lose its trim interval or leave a gap uncovered. J keeps
the original edge window and remaps the affine trim into the retained
edge interval. For two straight segments the endpoint bounds enclose
the separation along the entire span. The convergence check prevents
an overly loose upper bound from enlarging a tolerance on overlap.

Both orders of `Sew` and `Stitch` pass with one or two splits at gaps
0 and 0.019 for a 0.02 limit. A gap of 0.021 leaves eight open edges.
The three bilinear sheets from `cov_tjunc0_do_sf` in
`solidcore/fixtures/heal.stitch_p2/coverage.json` produce 3 faces,
10 edges, 8 vertices and 7 open edges through `Sew`. This reuses
the original input. The fixture's internal switches and native output
were not replayed. Arbitrary freeform trim correspondences remain open.

[SheetOutlineEndTests](../../tests/TedToolkit.Geometry.Tests/OpsTests/SheetOutlineEndTests.cs)
exercise `SheetDevelopmentOperations.Develop` with the new
`SheetBendReliefRecord.Outline` option. H rejected the `outline` JSON
discriminator. J follows `add_zone`, `outline_end`, `carried`, `walk_region`,
`follow`, `side_reach` and `straight_start` in SolidCraft
`crates/feature-sheet-metal/src/flat/layout.rs` at `7fce0d9`. Straight
sides use the fourth-derivative remainder and cubic construction from
`solidcore-develop/src/develop/hermite.rs`. The five comparisons in
`flat/tests.rs` cover the slanted end through the virtual sharp (under
0.002 mm deviation and a 9.2992° tangent change), a collinear split
on a hole, a square end and two distinct refusals. Turning back yields
`OutlineEnd`. A placement at 1e12 yields `OutlineFit`. Further controls
cover separate sharps, a detached endpoint, cancellation and a curve
that the end would have to follow. Curved walks and a fresh native
capture remain open.

### Transverse cylindrical slides

[SweptCylinderSlideTests](../../tests/TedToolkit.Geometry.Tests/BrepOperationsTests/SweptCylinderSlideTests.cs)
cover `a_drum_pushed_through_a_plate` and `an_end_mill_slid_across_a_block`
in `solidcore-ops/tests/swept_volume.rs`. J rejected both cylinders at
the affine-edge check. K1 checks the complete periodic cylinder and its
two planar ends before using the two silhouette rulings from
`solidcore-sweep/src/sweep/swept_volume.rs::slide_characteristic`.
The axial direction test uses 1e−12. The projected displacement and
world-coordinate precision must also fit the model tolerance.

The swept section has two straight sides and two semicircles. For
radius r and travel d, its area is πr² + 2rd and its perimeter is
2πr + 2d. The tests check the resulting volume, area and centroid,
including a (−6, −8, 0) slide. After JSON exchange, ordinary Boolean
difference leaves 672 mm³ and 672 mm² for the drum, 1,760 mm³ and
1,096 mm² for the mill. Both cuts pass the pinned relative limit of
1e−6, full checks and outward orientation. Oblique cylinder slides
are refused. Turns and multi-segment paths remain outside this route.

### Axial twists against a cylinder

The [controlled sweep tests](../../tests/TedToolkit.Geometry.Tests/BrepOperationsTests/ControlledSweepParityTests.cs)
now also cover `opposite_axial_twists_cut_a_profile_touching_the_cylinder`
in `solidcore-ops/tests/controlled_sweep.rs`. The symmetric flute starts
at radius 4 and ends on a radius-6 arc from −20° to 20°. The tool reaches
both ends of the 10 mm cylinder. Earlier runs spent more than 24 minutes
on each positive twist without resolving the coincident band in the
transverse surface intersector.

The two straight flanks and circular wall share the cubic station
parameter in `solidcore-ops/src/sweep/controlled.rs`. The difference
checks the two planar ends, full side trims, strictly advancing axial
controls and common section transforms. The lip trajectory must stay
within one eighth of the operation tolerance of the cylinder. Each
cubic span uses a degree-six Bernstein enclosure of the squared radial
distance with outward rounding and at most six subdivision levels.
The result reverses the two flanks and retains the complementary arc
on the same station law. Reusing both lip columns keeps the vertices
closed at their stored tolerance. The first assembly recomputed those
columns and failed loop closure in all four directions.

| Twist | Tool volume (mm³) | Remaining volume (mm³) |
| --- | ---: | ---: |
| +30° and −30° | 43.57887174226484 | 1087.3944834678857 |
| +343.8° | 43.57887173492573 | 1087.394483284758 |
| −343.8° | 43.578871734925734 | 1087.3944832847583 |

L1 passes the manifold, full validation, end-angle and mirror comparisons
through `SweepControlled` and `Boolean`. At integration accuracy 1e−8
each pair agrees within the pinned relative limit of 1e−7. The sums
also agree with 360π mm³ to that tolerance. The table records managed
measurements. Rust supplies the assertions, with no new native capture.
The shared-wall path requires the complete symmetrical section and
common end planes. It does not infer contact from a few sampled stations.

### Direction of the twisted solids

The additional `CheckOutwardSolid` check on L1 could not enclose the
volume of either high-twist tool or remainder. A full side of the
343.8° sweep traverses 342 cubic U spans. Repeatedly bisecting a
single unit trim to isolate all those knots can exhaust the bounded
lift. On M the lifted traces covered the whole edge, but the projected
volume interval of the positive tool was still [−6.0095, 102.1040] mm³.
On M1 both cut checks returned `UndecidedVolume` along the default X
direction. M1's positive tool now had a signed certificate.

For two parallel cardinal caps and complete cubic tensor side charts,
M2 tries the cap normal first for the sign proof. Large unit charts
can read a whole side directly from the boundary rows or columns of
successive Bézier cells. Trace intervals must cover [0,1] without
gaps or overlaps. A horizontal unit trim sweeps its clipped range in
each cell's local parameter. The clipping and signed Jacobian follow
the directional flux construction in `solidcore-kernel/src/mass/enclosure.rs`.
The ordinary projection is still available if the extra direction
does not prove a sign. The general mass integration path is unchanged.

On the M1 diagnostic for the positive 343.8° cut, projecting on Z gave
[982.19, 1192.60] mm³ before refinement. The same projection bounded
the tool strictly above zero in 1,912 bisections. M2 passes the outward
checks for all four tools and remainders. The
reversed high-twist remainder returns `NegativeVolume`.

### Release evidence for the wall and sweep changes

I through M2 start from `73a2e764a70b627242f131266fafbb83cc2531aa`.
Both [Geometry verification](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/50237572041)
and [SolidCore reference verification](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/50237572047)
passed on that parent commit.
These batches use the same SolidCraft and SolidCore pins as H and the existing
Release build cache. No native build or reference regeneration was
performed. The new fixture links point to the four original wall offset
files and the stitch coverage file in the pinned source checkout.
All five files match their pinned Git blobs. The frozen test copies also
match the SHA-256 hashes of the checked-out files.

The [batch table](#release-evidence) separates incremental builds,
targeted execution and unfiltered execution. The local directories
under `.reference/port-verification/pr6-1218-` continue with `i`, `j`,
`k1`, `l1`, `m`, `m1` and `m2`. K stopped at a C# local name conflict
after 29.64 s. L built in 95.73 s and the preflight found the open
lip joins. Neither ran TUnit. The targeted reports for M and M1 retain
the failed [direction checks](#direction-of-the-twisted-solids).
M2 repeats the same method and both argument values with the original
assertions. The filters overlap. Counts across the rows cannot be added.

M2 binds 38 managed paths in `sources-sha256.json` (SHA-256
`CECE1C3A94488083FE17E2A464130AC3708C963E64EFC7539091C24C3FABF603`).
The 983-file Geometry manifest has SHA-256
`44D1B069AD0186F458E2B420C5A9F9A3A94AA41D9F66962FEEAB0BFA638D1991`.
The Sketch Release build took 6.74 s and used the same kernel DLL
(SHA-256 `01725AC479A3D9ED9C47E8327463CC92EC5E54950EDE67F9F8C8933137B197C7`).
All 260 Sketch tests passed with no skips in 2.49 s. The 176-file Sketch
manifest has SHA-256
`6E79C4369E6D7CCC3CFCC935716831260847323A09F3568CC825ACED99C39287`.

The M2 Release build produced no warnings or errors. All 17,947 Geometry
tests passed in 1,898.41 s with no skips, cancellations or timeouts.
All 983 frozen file hashes matched before and after the run. Both
the 30° and 343.8° cases that failed on M1 passed under the same
case identities in the targeted and unfiltered M2 reports. The full
report has SHA-256
`A2D29840EACEF2038827A6F69A3B88328BB61466647D023A6A5B82659EAB5BB3`.

The chronological receipt for 15 batches from A through M2 retains
the [boss-round failure and its resolution](#integration-evidence).
There are no pending rechecks. The earlier targeted failures on M
and M1 are recorded separately in the table above.

To replay a targeted group from the repository root, choose the
corresponding class list below. M, M1 and M2 use the same selection.

```powershell
$i = 'NotchWallOffsetTests|OffsetHistoryTests|OffsetFacesTests|AnnularCylinderWallOffsetTests|' +
    'WholeSphericalFaceOffsetTests|FaceSurfaceOffsetTests|NonRingToroidalFaceOffsetTests|' +
    'FreeformFaceOffsetTests|ConicalFaceOffsetTests|TessRayOrderingTests|TessRaySceneTests|' +
    'TessRayCurvedTrimTests|TessRayTensorJoinTests|OrthographicAnalyticRayTests|FirstFaceHitTests|' +
    'SurfaceGridLimitParityTests|StructuredFaceGridTests|SurfaceGridSubdivisionTests|TrimmedFaceGridTests|' +
    'CoonsFaceGridTests|FaceRefinementReportTests|NurbsMeshGridTests|NurbsMeshGridLineParityTests|' +
    'ThinCurvedStructuredStripTests|StructuredMeshFacetDirectionTests|StructuredMeshSagTests|' +
    'CoonsTransitionBudgetTests|ConeApexBoundaryGridTests|EdgeNodeBudgetTests'
$j = $i + '|ChannelRimRoundTests|SelectedRoundResolutionTests|SelectedRoundClosedPocketWallLimitTests|' +
    'SelectedRoundLaminaRefusalTests|SelectedRoundBandOverlapTests|NotchedBoxOutlineRoundTests|' +
    'NativeWindowMitreRoundTests|TangentSeamPlanarEndsRoundTests|SplitStitchTests|PortableStitchTests|' +
    'BrepProvenanceTests|StitchAndOrientWithReportTests|FacePairStitchFailureTests|' +
    'ClosedSegmentedSweepSewingTests|SheetOutlineEndTests|SheetLayoutTests|SheetReliefTests|' +
    'SheetFoldTests|SheetPanelDevelopmentTests|SheetRipTests|SheetRipLapTests|SheetCornerTailTests|' +
    'SheetOrientationTests|SheetFlatContactsTests|SheetPanelGeometryTests'
$k1 = 'SweptCylinderSlideTests|SweptVolumePlateTests|SweptVolumeParityTests|ControlledSweepParityTests|' +
    'AnnularCylinderWallOffsetTests|NotchWallOffsetTests|ChannelRimRoundTests|SplitStitchTests|' +
    'SheetOutlineEndTests|SurfaceGridLimitParityTests|TessRayOrderingTests'
$l1 = $k1 + '|BooleanSolidResultValidationTests|BrepBooleanOperandToleranceTests|' +
    'BrepBooleanMaterialRetentionTests|BrepBooleanToleranceTests|BooleanCylinderBridgeSplinesTests|' +
    'TangentPocketCylinderBooleanTests|CrossDrilledCylinderBooleanTests|SweptBossRootRoundTests'
$m2 = $l1 + '|BrepSolidValidationTests|BrepVolumeEnclosureTests|ArchivedStripVolumeEnclosureTests|' +
    'BrepVolumeMomentEnclosureTests|BrepMassPropertiesEnclosureTests'
$filter = "/*/*/($m2)/*"
dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter $filter
```

### Replay the new managed cases

For the earlier cylinder draft and history cases, run this filter from
the Geometry root. The [wall and sweep filters](#release-evidence-for-the-wall-and-sweep-changes)
cover batches I through M2.

```powershell
$filter = '/*/*/(CylinderRimDraftParityTests|DraftFacesTests|TryDraftSurfaceTests|OffAxisBlindBoreDraftTests|ConvertDraftedSurfaceTests|SplitBodyTests|BrepHistoryTests|OffsetHistoryTests)/*'
dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter $filter
```

For least-turn audits, the input from `(1, 0, 0)` toward `(1, 0.015411376953125, 0)` yields angle bits `0x3F8F8F5C42EB1403`. The original platform call yielded `0x3F8F8F5C42EB1402` on Windows. The exact tests also cover the extreme negative-X quadrant's low-part correction.
