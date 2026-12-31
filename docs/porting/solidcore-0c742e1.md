# SolidCore migration scope at `0c742e1d`

**Active migration, 2026-12-21.** The [active pin](../../solidcore-pin.json) defines
the source baseline. Verified implementation groups cover N1, N2, T1, Q1, X3 and reusable placement, mesh and drawing geometry
behaviors. The pull request tracks the implementation and Release CI. Use the
[porting workflow](README.md#batch-workflow) and [main ledger](solidcore.md) when
implementing and verifying a batch.

## Fixed inputs and previous evidence

| | Previous | Target |
| --- | --- | --- |
| SolidCraft | [`7fce0d93e`](https://github.com/tangency-labs/solidcraft/commit/7fce0d93edac1abe7449310e31bebde8cce3a7df) | [`da0f968e`](https://github.com/tangency-labs/solidcraft/commit/da0f968e064166a80e6ba53c461213e4963ab47f) |
| SolidCore mirror | [`374713f0`](https://github.com/tangency-labs/solidcore/commit/374713f0db90d910aedfb1c2a0dd08a6499b13fd) | [`0c742e1d`](https://github.com/tangency-labs/solidcore/commit/0c742e1ddbe2546d805b7597785e6dfc66ba6c6d) |
| SolidCore tree | `f112485ab5d06b631dc2192e92a58d9bf4713992` | `4fb4c5b2a3be0fc4a89e8af0f9fb9c66c6b53c03` |
| Rust toolchain | 1.99.1 | 1.99.1 |

The target mirror's root tree and the vendored SolidCraft `solidcore/` tree
match exactly. The [previous migration](https://github.com/TedToolkit/TedToolkit.Geometry/pull/6)
closed 39/39 mapped behaviors. Its final frozen candidate M2 passed 17,947
Geometry and 260 Sketch tests with zero failures, zero skips and zero pending
rechecks. The [previous ledger](https://github.com/TedToolkit/TedToolkit.Geometry/blob/9e5b083fb6316b028cd4d999058aba15397edcc4/docs/porting/solidcore-374713f.md)
preserves the receipt, test scope and limitations. Carry forward its open
coverage of arbitrary curved trim correspondence, general swept-volume paths,
extreme rational charts, broader sheet end and tessellation limits, and CADIR
procedural carriers and independent coedges. Every old reference observation
carries its original provenance. The previous current pin is now a historical
fixture pin.

## Work remaining

The [mirror comparison](https://github.com/tangency-labs/solidcore/compare/374713f0db90d910aedfb1c2a0dd08a6499b13fd...0c742e1ddbe2546d805b7597785e6dfc66ba6c6d)
contains 388 first-parent commits. Each appears once below, assigned to its
primary review area using the upstream subject and changed paths. The
**303 behavior candidates** are the initial migration review queue.
Several upstream changes can share one managed behavior, and existing C# may
already meet some of them. Set an item to verified only after a public-entry
comparison on the target pin. The 72 audit items cover refactoring,
performance, retest, tooling and reference evidence. They need an appropriate
disposition or proof of unchanged behavior. The 13 host-boundary
items require a scope decision on their geometry-producing portions.

| Area | Behavior candidates | Audit | Host boundary | Total | Managed review focus |
| --- | ---: | ---: | ---: | ---: | --- |
| NURBS, surfaces, SSI and numerics | 36 | 11 | 0 | 47 | Kernel, Ops. Spline evaluation and domain certificates, analytic-to-NURBS conversion, freeform rebuild/extension and surface intersections. |
| Boolean, sew, topology and contact | 37 | 10 | 0 | 47 | Kernel, Ops. Coincident and near-tangent trims, sew tolerances, split/merge and material ownership, exact contact and rollback. |
| Blend, fillet and chamfer | 55 | 16 | 0 | 71 | Kernel, Record, Convert, Ops. Selected round/chamfer chains, variable radius, corner and overflow handling, history and typed refusals. |
| Offset, shell, thicken and draft | 77 | 8 | 0 | 85 | Kernel, Ops. Collapse and cavity handling, off-origin operations, exact wall limits, local face edits, shell/refusal diagnostics. |
| Sweep, loft, revolve and extrusion | 27 | 1 | 0 | 28 | Kernel, Record, Ops. End sections and rails, controlled and swept-volume operations, pole closure and self-intersection refusals. |
| STEP, CADIR and portable records | 16 | 7 | 1 | 24 | Record, Convert, Ops. STEP trim/seam and analytic recognition, units/material/metadata, shell ownership and record compatibility. |
| Measurement, queries and tolerances | 25 | 3 | 0 | 28 | Kernel, Ops. Point and ray classification, exact distances and volume bounds, orientation and numerical refusal limits. |
| Mesh, tessellation, HLR and drawing geometry | 9 | 0 | 7 | 16 | Kernel, Tess, Ops. Trimmed and periodic face meshing, silhouette/hidden geometry, and mesh validity. |
| Sheet, threads, welds and domain geometry | 12 | 4 | 1 | 17 | Kernel, Record, Convert, Ops. Develop/fold, thread geometry, weld strips and supported manufacturing geometry. |
| Sketch, profiles and planar pattern | 9 | 0 | 0 | 9 | Sketch, Kernel, Ops. Headless solver and profile contracts. Review operation-only geometry in the appropriate owning module. |
| Host and reference infrastructure | 0 | 12 | 4 | 16 | Reference tooling and boundary review. |
| **Total** | **303** | **72** | **13** | **388** | **72 current-pin items verified, 22 partially verified and 1 reviewed outside managed scope** |

### Source-size census

The two SolidCraft snapshots have 698 changed files under `solidcore/` using
Git rename detection, including source, tests, fixtures, docs and workspace
metadata. With rename detection disabled there are 711 path changes.
Using the same source-path exclusions as `build/report-solidcore-progress.ps1`,
the old inventory has 1,513 Rust source paths and the new inventory has
1,601. There are 527 changed source paths (102 added, 411 modified and 14
removed). The file counts include moves and inline tests. At the start of this migration the ledger credited 584/1,601 target paths (including historical comparisons), leaving 1,017 paths without credited evidence. At the previous pin the count was 595/1,513. The commit queue
above gives the review scope and does not establish the number of separate
C# edits.

| Rust crate | Added | Modified | Removed |
| --- | ---: | ---: | ---: |
| solidcore-kernel | 15 | 212 | 2 |
| solidcore-blend | 5 | 48 | 0 |
| solidcore-ops | 13 | 36 | 0 |
| cad-geom | 19 | 27 | 0 |
| solidcore-offset | 12 | 30 | 0 |
| solidcore-nurbs | 10 | 7 | 0 |
| solidcore-record | 0 | 4 | 12 |
| solidcore-sweep | 4 | 11 | 0 |
| cad-values | 12 | 2 | 0 |
| solidcore-forms | 8 | 4 | 0 |
| solidcore-step | 0 | 10 | 0 |
| solidcore-tess | 0 | 7 | 0 |
| solidcore-ssi | 2 | 4 | 0 |
| solidcore-faceted | 0 | 3 | 0 |
| solidcore-hlr | 0 | 3 | 0 |
| cad-mesh | 1 | 1 | 0 |
| solidcore-cadir | 0 | 1 | 0 |
| solidcore | 0 | 1 | 0 |
| solidcore-weld-values | 1 | 0 | 0 |
| **Total** | **102** | **411** | **14** |

Reproduce the census using the exact vendored commits. Pass `--no-renames`
for path counts and use the existing progress reporter to count historical
ledger evidence against the target tree.

```powershell
git -C externals/solidcraft diff --stat 7fce0d93e da0f968e -- solidcore
git -C externals/solidcraft diff --no-renames --name-status 7fce0d93e da0f968e -- solidcore
pwsh -File build/report-solidcore-progress.ps1
```

### SolidCraft geometry outside the mirror

The following scope review covers the headless feature crates used by
Geometry. These items may share work with mirror rows above. Match their
upstream behavior and existing managed entry points before assigning unique
implementation tasks.

| Area | Changed files in this interval | Behavior scope to review |
| --- | ---: | --- |
| Sketch (`crates/sketch`) | 20 Rust files (15 production, 5 test) | (1) Dimension line/arc offset outputs while holding offset distance. (2) Release versus rebuild of offset association. (3) Short-side offset continuation and refusal. (4) Identify the source spline/span in freeform offset refusal. (5) Saved circle partition and curve IDs. (6) 3D perpendicular and curve tangent to plane. (7) 3D line/arc/spline tangent to 2D/model/3D curves. (8) Preserve tangent pins through trim/split and corner fillet. |
| Sheet metal (`crates/feature-sheet-metal`) | 8 | Per-bend K-factor override with neutral-radius validation, and structured rip-against-outline refusal. |
| Cell grid (`crates/feature-cell-grid`) | 11 | Wave 2D10 covers hinge layout, plate readback, alternating rows, material clearance and slot outlines. Command creation, persistence and feature editing remain with the host. |
| Forms (`crates/feature-forms`) | 14 | Cage deletion and remaps, mirrored rings, circular repetition and partner controls, crease-aware smoothing. |
| Weld (`crates/feature-weld`) | 43 relocated paths plus 2 crate manifest/lib paths | 21 relocated paths have identical blobs. Review saddle/branch fillet end limits, throat/leg support and groove refusal, plus intermittent chain/stagger web fillets. |
| Shared geometry (`crates/geom`) | 24 | Separate moved spline/T-spline definitions from the matched-fill weighting, mesh-inside query and cancellable mesh comparison. |

Sketch's last documented verified pin remains `13a6beea2`.
The cumulative Sketch diff from that pin to the target covers 79 paths
(46 production Rust, 30 test Rust, 2 examples and 1 Cargo manifest).
Its previous unassessed changes include far-edge dimensions, compact freeform
offsets and trims, projected-edge identity, rigid/scalable constraint groups,
sparse solves, and 3D wire trim/split/extend. Track this catch-up independently
through the [Sketch ledger](../sketch/porting.md). [Wave 2K3](../sketch/porting.md#spatial-wire-contacts) covers plane and curve contacts. The eight latest behavior
groups are an initial assessment and are not a count of the cumulative
Sketch migration. Profile construction and linked helix geometry also require
a scope decision. Host UI, font/text shaping and solid document pattern
commands belong to the host unless a reusable geometry contract is identified.

## Dependency-aware migration batches

All 303 behavior candidates are assigned to 42 batches. The `Batch` column in
the mirror review queue below is the authoritative mapping from each upstream
commit to its intended delivery. Audit and host-boundary rows retain their own
review disposition. Start each batch by reproducing its upstream behavior at
the managed public entry point. Merge shared fixes into one verified managed
change while retaining the proof for every assigned row.

### Dependency map and implementation scope

The `Requires` column names completed contracts needed to verify the batch.
Together these supply stable numeric and spline behavior, trim/topology invariants,
support certificates, valid modeling operations and portable exchange. Independent
batches can proceed concurrently when their write paths do not overlap. The
coordinator owns common Record and topology edits and freezes one integrated
Release candidate for related batches.

| Batch | Candidate commits | Requires | Managed projects | Outcome and primary proof |
| --- | ---: | --- | --- | --- |
| **N1** Numeric and spline invariants | 12 | — | Kernel | Root ordering, polynomial bounds, degree elevation and derivatives, repeated points and near-apex/degenerate charts. Verify curve and surface evaluation, exact analytic and ULP-scale controls. |
| **Q1** Metric and analytic measurement | 9 | — | Kernel, Ops | Plane height/distance, curvature and exact corner/extent queries, bore axis and rotated thin-body volume. Verify analytic measurement and transformation-invariant values. |
| **X3** STEP metadata | 2 | — | Record, Convert | Transparency, part number/revision, unknown placeholders and STEP string escapes. Verify semantic metadata round-trip with legacy optional values and control characters. |
| **N2** Bounded trim and surface intersection | 7 | N1 | Kernel, Ops | Domain clipping, near-identical splines, interval bounds and translated/dropped UV proofs. Verify surfaceIntersections and trimmed curve queries, clipped domains and retained pcurves. |
| **N3** Surface extension and boundary refusals | 7 | N2 | Kernel, Record, Ops | Exact extensions, all-edge distance, boundary seams and self-fold refusals. Verify surface extension, edge correspondence and unsupported/invalid extension cases. |
| **N4** Spline rebuilding and face editing | 6 | N2 | Kernel, Record, Convert, Ops | Certified refit, exact analytic-to-NURBS conversion, live offset fields, Coons fold rejection. Verify record round-trip and exact shape/trim comparison for face edits. |
| **T1** Topology validity, sewing and contact | 11 | N2 | Kernel, Record, Convert, Ops | Face loops, shell crossing, sew tolerance, oriented UV and exact contact. Verify brep validation, Sew and classification, near-boundary refusals and open seams. |
| **N5** T-spline and Form control geometry | 4 | N4 | Kernel, Record, Ops | Refinement/coarsening, circular constraints, pull and smoothing, cage/control continuity. Verify form operations, surface tolerance, shared control identities and constraints. |
| **T2** Boolean and split on analytic/periodic surfaces | 16 | T1 | Kernel, Ops | Pole and seam intersections, tilted and screw cuts, split faces, keep intersector pcurves. Verify brepOperations.Boolean and split, volume, valid material, independent trim domains. |
| **T4** Transforms, edit rollback and session state | 4 | T1 | Kernel, Record, Ops | Transformed copies, mirrored torus, certification mode, stale/rolled-back edit state. Verify geometry/history identity and retry/rollback across public operation boundaries. |
| **Q2** Spatial selection, rays and contact | 10 | N2, T1, Q1 | Kernel, Record, Ops | Hit order, origin/ray refusals, torus and seam controls, rolling-ball and wall thickness, penetration and selection. Verify brep.RayFire, exact point/face queries and contact, finite bounds and refusal. |
| **Q4** Trim and edge-tolerance evidence | 3 | N2, T1 | Kernel, Ops | Support gap search, sampled certification mode and imported sharp support tolerance. Verify trim gap/certification boundary checks, reusable proof for blend and offset. |
| **SW1** Loft sections and exact boundary matching | 9 | N2, T1 | Kernel, Record, Ops | Small and off-centre ends, shared edges, mixed knots, reversed circles and 3D boundary curves. Verify profileLoft and section matching, exact ends, seam and vertex retention. |
| **T3** Boolean material and near-contact ownership | 6 | T2 | Kernel, Record, Ops | Acute sheet splits, attached thin walls, tangent contact and shared material. Verify manifold topology, volume, containment and unchanged inputs on refusal. |
| **B1** Blend support and station certificates | 13 | Q4, T1 | Kernel, Record, Convert, Ops | Exact supports, seam clocks, rail endpoints, near-void limits and typed refusal. Verify selected edge blends, certified radius/rails, independent tolerances and refusal diagnostics. |
| **O1** Offset support, cavity construction and limits | 15 | Q4, T1 | Kernel, Record, Ops | Winding and cavity labels, offset trim/support certificates, sharp/free edge closure and correct limit reporting. Verify offset surface and sheet contracts, requested thickness, boundary correspondence and fold refusals. |
| **SW2** Railed loft and Boolean consumers | 3 | SW1, T2 | Kernel, Ops | Single and multi-rail path correspondence and point-ended loft cuts. Verify guide matching and closed solid/Boolean regression. |
| **SW3** Revolve and extrusion boundaries | 7 | N2, T2 | Kernel, Record, Ops | Partial poles, whole-turn refusal, plane limits, precise tapered caps and corners. Verify revolve and extrude, volume and seam/closure invariants. |
| **M1** Faceted and mesh topology | 3 | T1, Q2 | Kernel, Tess | Zero area cleanup, narrow faces and closed periodic seam. Verify brepTessellator mesh manifold, triangle validity and shared-edge orientation. |
| **K1** Path pattern, cell grid and hinge | 3 | N1, T2 | Kernel, Record, Ops | Chord-distance placement, voxel bounds and living hinge slots. Verify cell grid and path geometry, anchored placement, clearance and clipped slots. |
| **B2** Variable and two-distance blends | 10 | B1 | Kernel, Record, Ops | Two-distance settings, signed offsets, knife edges, square-to-edge variable rounds and apex closures. Verify radius law/section checks and preserved record version semantics. |
| **B3** Blend chains, overflow and short edges | 19 | B1, T3 | Kernel, Ops | Tangent chains, rim and wall overflow, swallowed edges, adjacent prior blends. Verify native chain witnesses, volume/topology history and preserved material across interruptions. |
| **B5** Remove and resize existing blends | 4 | B1, T2 | Kernel, Record, Ops | Remove or resize rounds without feature history, extend supports and distinguish no geometric meeting. Verify remove/resize public modeling outcome, restored analytic surfaces and rollback. |
| **O2** Shell, prism and cavity preservation | 18 | O1, T2 | Kernel, Ops | Prism fast routes, narrow/collapsed bands, closed cavity, wall limits and off-origin shell. Verify shell, closed-form volume, seven-face thin chamfer and cavity orientation/refusal. |
| **O5A** Local analytic face edits | 11 | O1, T1 | Kernel, Record, Ops | Move/offset/replace planar and analytic walls, exact seams, closed cavity placement. Verify public local face edits, preserved unaffected faces and support/trim proof. |
| **SW4** Swept volume and sweep validity | 6 | SW3, T2 | Kernel, Ops | General CAM tool path, screw motion and convex spline controls, wall crossing refusal. Verify sweptVolume and controlled sweep, path direction, tool and remaining material. |
| **X1** STEP/CADIR orientation, seams and shells | 8 | T1, SW3 | Record, Convert | STEP void/shell direction, touching material, signed trimmed surfaces and revolve seams. Verify read/write round trips, void ownership, orientation, exact supported geometry. |
| **M2** HLR and reusable drawing geometry | 6 | Q1, Q2, M1 | Kernel, Tess, Ops | Section and hatching geometry, visibility, dash extents and silhouette transition. Verify exact occlusion and section curves, deterministic geometric results. |
| **D1** Thread and fastener geometry | 3 | Q2, SW3, T2 | Kernel, Record, Ops | Curved tapped wall and phase/placement invariant modeled thread geometry. Verify thread groove and hole geometry, rotated part checks. |
| **D2** Sheet-metal geometry | 3 | N3, SW3, O1 | Kernel, Record, Convert, Ops | Helical bend development, skew flange and boundary-reaching cuts. Verify sheet layout, unfold/fold roundtrip and bend trimming. |
| **D3** Weld and joint-plate geometry | 3 | Q2, B1, O1 | Kernel, Record, Convert, Ops | Plate contact/layout and stopped saddle tube fillet. Verify weld bead and plate geometry, retained support and typed refusals. |
| **D4** Emboss, lip and groove geometry | 3 | N3, O1, T2 | Kernel, Ops | Analytic face emboss, shallow rim and partial cylinder width. Verify supported region construction and precise refusals. |
| **K2** Planar offsets and projection identity | 3 | N2, O1 | Sketch, Kernel | Short-side offset and seam/curved-face link continuation. Verify sketch solve edits, identity, association and rollback. |
| **B4** Blend corners and mixed joins | 9 | B2, B3 | Kernel, Ops | Mixed convex/concave joins, crossing sections, saddle/setback/mitre, floor/corner limit. Verify multi-edge corner topology, exact radii, independent section bounds and valid refusal. |
| **O3** Offset past collapse and rounded thickening | 14 | O2, B1 | Kernel, Ops | Collapse/consumption of support, shell with blends or near-fold, inward neck fill and dome rim. Verify thickenSheet, rounded shell and offset, exact thickness and topology across collapse. |
| **O4** Draft and parting-plane draft | 5 | O1, O2, O5A, T2 | Kernel, Record, Ops | Narrow top cap, inner walls and solids, parting plane and swallowed chamfer. Verify draftFaces and history, side angle/cap checks, rollback/refusal. |
| **O5B** Multi-face edits and topology events | 10 | O5A, T2, N4 | Kernel, Record, Ops | Moving adjacent curved surfaces, opening/pocket breakout, split cone/torus, topology event prediction and live field. Verify offsetFacesWithHistory, event history, material validity and pre-edit/undo boundaries. |
| **O5C** Delete face and heal supports | 4 | O5A, B5, T2 | Kernel, Convert, Ops | Delete rounded grooves, extend continuous supports and preserve proven pcurves. Verify delete/heal public operations, matched neighbors and unchanged unrelated features. |
| **Q3** Volume enclosures from blend definitions | 3 | B2, Q1 | Kernel, Ops | Constant/linear radius and G2-G4 round definitions. Verify closed-form enclosure and transformation-invariant volume bounds. |
| **SW5** Cable and ribbon sweep geometry | 2 | SW4, N1 | Kernel, Record, Ops | Reusable rounded route and rectangular ribbon sweep with bends and twist. Verify sweep of rounded path profile, corner radius and section orientation. |
| **X2** STEP certification and recognition | 6 | X1, Q4 | Kernel, Record, Convert | Knot lines, support extension, cone/cylinder recognition and recorded pcurve tolerance. Verify file import with independent tolerances and usable body/refusal outcomes. |
| **K3** Spatial constraints and helix | 3 | N1, K2 | Sketch, Kernel, Ops | 3D DXF arc geometry, tangent/perpendicular constraints, helix and plane along path. Verify headless wire solve and analytic path placement, residuals and refusals. |
| **Total** | **303** | | | |

Suggested earliest dependency waves (parallel within a wave when write paths
are disjoint). Every batch can start as soon as its own prerequisites pass, even
while earlier unrelated batches are open.

| Wave | Ready batch IDs after their prerequisites pass |
| ---: | --- |
| 1 | N1, Q1, X3 |
| 2 | N2 |
| 3 | N3, N4, T1 |
| 4 | N5, T2, T4, Q2, Q4, SW1 |
| 5 | T3, B1, O1, SW2, SW3, M1, K1 |
| 6 | B2, B3, B5, O2, O5A, SW4, X1, M2, D1, D2, D3, D4, K2 |
| 7 | B4, O3, O4, O5B, O5C, Q3, SW5, X2, K3 |

Keep the strongest shared-contract work first. For example N1 → N2 → T1
establishes the predicates consumed by the Boolean and trim tolerance groups.
Q4 then supplies support-gap and tolerance proof to B1 and O1. The resulting
blend/offset batches unlock complex round corners, shell collapse, local edits,
sheet and weld geometry. X3 can start independently with portable metadata and
compatibility witnesses. T4's rollback and fast-mode regressions also re-run
when operations that consume them are integrated.

### Estimated workload

These are planning ranges in single-engineer equivalent person-days (one
person-day is eight working hours). They cover identifying existing parity,
coalescing changes, compiling the required managed implementation, capturing
native witnesses, constructing tests and focused Release verification. They
express effort and are independent of agent concurrency or elapsed CI time.
The implementation count and line ranges are estimates until baseline probes
distinguish missing behavior, existing parity and combined regressions.

Calibration uses the last completed SolidCraft migration, PR #6 (39 mapped
behaviors). Its squash diff (`db85841..9e5b083`) changed 14,286 production C#
lines and 8,344 managed TUnit C# lines (additions plus deletions, excluding
Rust probes, fixture data and documentation). The previous PR provides an
observed scale of code changes. It does not record comparable engineer-hours.
The low estimate below assumes substantial shared fixes and that multiple
upstream commits are satisfied by one existing or newly ported managed contract.
The high estimate allows new public contracts, procedural geometry, difficult
numeric proofs, complex topology edits, and expanded regression coverage.

| Batch | Estimated managed change groups | Production C# changed lines (k) | TUnit changed lines (k) | Implementation days | Native comparison, tests and focused verification days | Total person-days |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| N1 | 5–8 | 0.8–2.4 | 0.5–1.5 | 3–6 | 2–4 | 5–10 |
| Q1 | 4–6 | 0.8–1.9 | 0.8–1.5 | 3–7 | 2–3 | 5–10 |
| X3 | 1–2 | 0.3–0.8 | 0.25–0.65 | 1–3 | 1–2 | 2–5 |
| N2 | 4–6 | 1.2–3 | 0.8–1.8 | 3–7 | 2–4 | 5–11 |
| N3 | 3–5 | 1–2.5 | 0.6–1.5 | 3–5 | 2–3 | 5–8 |
| N4 | 3–5 | 1.8–4.5 | 1–2.5 | 4–8 | 2–4 | 6–12 |
| T1 | 5–8 | 1.3–3 | 0.8–2 | 3–6 | 2–4 | 5–10 |
| N5 | 2–4 | 1.8–4.2 | 0.8–2 | 4–8 | 2–4 | 6–12 |
| T2 | 7–11 | 2.5–5.5 | 1.6–3.4 | 5–10 | 3–6 | 8–16 |
| T4 | 2–4 | 0.6–1.8 | 0.4–1.2 | 2–4 | 1–3 | 3–7 |
| Q2 | 5–8 | 1.7–3.8 | 1–2 | 5–11 | 3–6 | 8–17 |
| Q4 | 2–3 | 0.5–1.4 | 0.3–0.8 | 2–5 | 1–3 | 3–8 |
| SW1 | 4–7 | 1.5–3.6 | 0.8–1.8 | 4–10 | 3–5 | 7–15 |
| T3 | 3–5 | 1.2–2.6 | 0.8–1.6 | 3–6 | 2–4 | 5–10 |
| B1 | 6–9 | 1.8–4.1 | 1–2.5 | 4–8 | 3–5 | 7–13 |
| O1 | 6–10 | 3–6.5 | 1.5–3.7 | 6–11 | 3–6 | 9–17 |
| SW2 | 2–3 | 0.8–2 | 0.5–1.1 | 3–6 | 1–3 | 4–9 |
| SW3 | 4–6 | 1.3–3 | 0.7–1.5 | 3–9 | 2–4 | 5–13 |
| M1 | 2–3 | 0.6–1.6 | 0.4–0.9 | 2–4 | 1–3 | 3–7 |
| K1 | 2–3 | 0.8–2.4 | 0.5–1.1 | 3–7 | 1–3 | 4–10 |
| B2 | 5–8 | 2.3–5.2 | 1.2–3 | 4–8 | 3–5 | 7–13 |
| B3 | 7–12 | 3.5–7 | 2–4.5 | 7–13 | 4–8 | 11–21 |
| B5 | 2–4 | 1.5–3.4 | 0.8–2.2 | 3–6 | 2–4 | 5–10 |
| O2 | 6–10 | 2.5–5.5 | 1.6–3.6 | 5–11 | 3–6 | 8–17 |
| O5A | 5–8 | 1.7–3.9 | 1–2.3 | 3–6 | 2–4 | 5–10 |
| SW4 | 3–5 | 2.3–6 | 1.2–3.3 | 6–16 | 4–8 | 10–24 |
| X1 | 4–7 | 1–2.5 | 0.8–1.8 | 3–9 | 2–4 | 5–13 |
| M2 | 3–5 | 1–2.8 | 0.6–1.4 | 3–9 | 2–4 | 5–13 |
| D1 | 2–3 | 0.6–1.5 | 0.4–0.9 | 2–4 | 1–3 | 3–7 |
| D2 | 2–3 | 0.7–1.8 | 0.4–1 | 2–5 | 1–3 | 3–8 |
| D3 | 2–3 | 1.3–3.5 | 0.7–1.6 | 4–10 | 2–4 | 6–14 |
| D4 | 2–3 | 0.6–1.8 | 0.4–1 | 2–6 | 1–3 | 3–9 |
| K2 | 2–3 | 0.8–2 | 0.5–1.2 | 3–8 | 1–3 | 4–11 |
| B4 | 4–7 | 2.3–5.2 | 1.4–3 | 5–9 | 3–5 | 8–14 |
| O3 | 6–10 | 2.7–6 | 1.6–3.5 | 5–11 | 3–6 | 8–17 |
| O4 | 3–4 | 1–2.4 | 0.7–1.5 | 2–5 | 2–3 | 4–8 |
| O5B | 5–8 | 2.5–5.5 | 1.4–3 | 4–8 | 3–5 | 7–13 |
| O5C | 2–4 | 1–2.8 | 0.6–1.6 | 2–5 | 2–3 | 4–8 |
| Q3 | 1–3 | 0.8–2 | 0.5–1 | 2–6 | 2–3 | 4–9 |
| SW5 | 1–2 | 0.5–1.5 | 0.3–0.8 | 2–4 | 1–3 | 3–7 |
| X2 | 3–5 | 1–2.4 | 0.7–1.5 | 3–8 | 2–4 | 5–12 |
| K3 | 2–3 | 1–3 | 0.7–1.6 | 3–10 | 2–4 | 5–14 |
| **303 behavior candidates** | **144–236** | **57.9–138.3** | **34.6–80.4** | **141–318** | **87–174** | **228–492** |

Reserve an additional 10–24 person-days to resolve the 72 audit and 13 host
boundary rows and 6–14 person-days for integration, release receipts, full-suite
triage and verification on the final frozen candidate. The combined planning
range is **244–530 person-days** (1,952–4,240 working hours). It includes the
303 mapped behavior candidates and their review/integration overhead. The
outside-mirror Sketch and specialized feature catch-up below can overlap
these batches and needs separate deduplication before assigning further
implementation effort. A new API or an uncovered behavior discovered during
audit needs its own scope estimate.

**Estimate revision:** after the first baseline comparisons in N1, T1, B1, O1
and one independently verifiable operation batch, replace the planning ranges
with counted behavior gaps and observed changed lines/effort. Keep verified
unchanged cases in the batch's proof, retire shared duplicate implementation
estimates and update the remaining work as each batch closes.

### Known target-pin reference gaps

The active target SolidCraft and matching SolidCore mirror define all future
managed behavior, including algorithms, edge cases, tolerances and refusals.
Historical fixtures preserve existing regression evidence during migration.
Every affected batch replaces the historical expectation with the verified
target behavior and retires its CI transition entry.

The native coincident-line-preclassification capture at mirror
0c742e1d panics at coincident_line_preclassification.rs:78:57
with "expected two cap runs". This is the WR619 cap crossing in
batch T2, associated with the coincident-strip predicate change
[4d51147](https://github.com/tangency-labs/solidcore/commit/4d51147).
The checked-in witness was captured at mirror d8b62e4f.
It remains required for the existing managed behavior. Reference CI attempts
the target capture first and accepts the recorded fallback only at this exact
target pin with the known error signature. It verifies historical fixture
provenance and runs the original managed comparison. Remove the fallback
when T2 has a verified current-pin capture and managed comparison.

The remaining 27 current-pin probes captured successfully during the initial
reference CI run. Of 457 managed comparisons, 455 passed and two exposed
target-pin differences. Wave 1A ports both changes and advances the bundled
`extent2d.solidcore.json` and `step_exchange.solidcore.json` to `0c742e1d`.
The corresponding historical-replay exceptions are retired. Current reference
CI requires the complete managed comparison to pass. The WR619 native capture
fallback above remains active while T2 is pending.

## Wave 1A — foundation comparisons

The baseline is `188da91876bfbd17e0948099fe7ba486c322c91b`. The frozen Release
candidate `D0CAFE340F96FC2913C60860D05E7F3D0E72D145F9F0A29F93EE11DC926CAF48`
contains 999 files, with test assembly SHA-256
`51CBFD4A0E538C0C060AFA4D41BD205CBD704627C6FCC4B05F67D0F38E8EDE73`.
The solution built in 1m 58s with zero warnings and errors. The combined targeted
run passed **232/232** tests with zero skips in 2.1s. The report and candidate
manifest are SHA-256-bound in the local `0c742e1-wave1-a/batch-receipt.json`.
At `4c047e1`, current SolidCore reference verification passed on both
[push](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/50726146808)
and [pull request](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/50726151504).
The [remote Release, Sketch and package workflow](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/50726151607)
also passed. The local frozen full suite passed **18,044/18,044** Geometry tests
with zero failures and skips in 45m 20s. The targeted and full-suite receipts
have complete SHA-256-bound evidence and zero pending rechecks.

| Batch / upstream | Managed comparison | Target evidence and outstanding scope |
| --- | --- | --- |
| Q1 `0a6d249` | `SolidCoreExtent2dTests` (18 cases) | Exact current-pin capture, finite-side membership, inward vector and tolerance-expanded corners. `GetBoundaryEdges` retains independent supporting-line flags. |
| Q1 `926cde5` | `PointSetPlaneFitParityTests` (4 cases) | Pinned Rust `issue_33608_best_fit_plane_counts_points_below_plane`; absolute orthogonal distance already matches for horizontal and tilted planes and either outlier side. |
| N1 `f3e59bb` | `EvaluateDerivativesTests` and `ProjectedCurveTests` (63 cases) | Pinned Rust perspective quotient recurrence, line/Hermite source goldens, high-order derivatives and eye-plane singularity. |
| N1 `df66a8a` | `EndpointDeformationParityTests` (4 cases) | Pinned Rust same-side and rational endpoint witnesses pass at both ends. General near-antiparallel fallback and sub-effective-zero direction handling still need comparison. |
| X3 `f35c421` | `StepPart21WriterTests` (5 cases), STEP readers/writers and exchange | Exact current-pin STEP capture and pinned `string_into` rules preserve tab, LF and CR. Part number/revision metadata and placeholder classification are still pending. |

Three of 303 behavior candidates have a verified targeted disposition; two
have partial evidence. All 42 batches still have outstanding work. Wave 1B extends these comparisons with degree elevation, coincident endpoint control validation, endpoint-frame behavior and product metadata.

## Wave 1B — spline and exchange foundations

The baseline is `4c047e1038e5b8ce9122d35862aebf347b5eab69`. The frozen Release candidate
`92FEADBF1AC363822D71ED50DCD54F41A33DFDD0327EE403F395063A78F47B72` contains 999 files, with test assembly SHA-256
`D97FEC5DB97AE0FBBC92A7E8223DB73BC7CC54B4106E7FD50F8B18208155515F`.
The first solution build completed in 2m 22s with zero warnings and errors.
The initial targeted run passed 576/577 tests. Its one failure was an existing
assembly test reading the product number instead of the product name. The test
now reads the name from PRODUCT[1] and explicitly verifies that the default
PRODUCT[0] number is empty, as the new native writer requires. The incremental
test-project build took 00:01:14.7568644. The repaired combined targeted run
passed **577/577** tests with zero skips in 00:00:04.9104584. The SHA-256-bound report,
candidate manifest and preceding targeted receipt are tracked in the local
`0c742e1-wave1-b2/batch-receipt.json`. The [current reference workflow](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/50728078661) passed at `e7cc96b`. The full-suite result is pending. The
targeted receipt carries 0 pending rechecks.

| Batch / upstream | Managed comparison | Target evidence and outstanding scope |
| --- | --- | --- |
| N1 `53a564c` | `SplineElevationUlpTests` | Pinned curve and surface knot sequences separated by a few ULPs, rational and polynomial C0 joins, and signed/zero homogeneous controls. The degree elevation chooses the longest stable span and evaluates the elevated Bernstein piece without dividing by the tiny interval. Managed surfaces currently construct the plan per row. |
| N1 `7365d81` | `CheckEdgeGeometryTests`, `CheckEdgeTrimTests` | Pinned quartic and reversed endpoint witnesses, inclusive scaled endpoint separation, true point-size exclusion, and tangent/planar zero-speed exemptions. The endpoint findings use distinct flags so the coincident-span repair and existing radius checks retain their separate contracts. |
| N1 `df66a8a` | `EndpointDeformationParityTests` | Same-rational-tangent cases from wave 1A, near-antiparallel frame selection, tiny nonzero direction, stationary endpoints and rotated higher derivatives. The managed API still validates an explicitly zero target and robustly normalizes extreme finite directions. |
| X3 `f35c421` | `StepProductMetadataTests` and the existing STEP exchange tests | Pinned single-part, assembly and faceted metadata, default empty product IDs, numeric and generated-looking part IDs, revision, explicit properties and placeholder/UTF-8 rules. Existing associated-document product definitions also resolve metadata. The managed reader exposes resolved IDs; native host-level skipped-property diagnostics remain outside this comparison. |

At the end of wave 1B, seven of 303 behavior candidates had verified targeted
dispositions. Wave 1C covers curve enclosure, Bernstein split roots, degenerate
rows and STEP presentation transparency.

## Wave 1C — curve bounds, surface checks and presentation styles

The baseline is `e7cc96bf4c0fdd5353a7f01e0237bc210d0b3b1c`. The frozen Release candidate
`CEB11A374D9CA906B8F1F5B510C4FA4A49817F63193195819E6E9604F4E15A96` contains 999 files, with test assembly SHA-256
`2EFF528145D674A4ADDE6C1100FB8C6DEDB0ECF5DA69C6FFE9E0A8A75394F769`.
The Release solution build took 00:03:10.7418883 with zero warnings and errors.
The cumulative targeted run passed **730/730** tests with zero skips in 00:00:05.6488910.
The report, candidate manifest and preceding targeted receipts are SHA-256-bound
in `0c742e1-wave1-c/batch-receipt.json`. The [current reference workflow](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/50728902181) passed at `f646bd6`. The full-suite slot is still pending,
and the targeted receipt carries 0 pending rechecks.

| Batch / upstream | Managed comparison | Target evidence and outstanding scope |
| --- | --- | --- |
| N1 `268b844` | `BezierControlBoundsParityTests` | Pinned polynomial quartic overshoot, straight control case, rational cubic overshoot and exact clipped line enclosure. The native control-polygon and degree/rationality gate protects edge and oriented subdivision bounds before their endpoint shortcut. |
| N1 `9eda27d` | `BernsteinPlaneContactParityTests` | The existing root isolation returns each of the four pinned root sequences exactly once in parameter order. Public rail tests cover shared split points, actual multiple roots and touches. Native prism segment candidate inversion has no matching managed public entry identified so far; that path remains open. |
| N1 `27c9b59` | `CheckControlNetTests` | Pinned size-based degenerate row detection, translation, inclusive tolerance, knot grouping and interior iso-line collapse, with the existing test-2 pole precedence. The one changed historical comparison is explicitly updated from the current source witness; the historical capture retains its original provenance. |
| X3 `4db6514` | `StepPresentationStyleWriterTests`, `StepProductStyleRecordTests`, `StepPresentationLayerWriterTests` | Optional authored body and ordered face styles, opacity range and face-index validation, exact nesting of transparency inside rendering properties, opaque style, unstyled defaults and parsed public style output. Styled faceted output is outside the corresponding native B-rep export contract. |

Ten of 303 behavior candidates have verified targeted dispositions and one is
partially verified. X3 has targeted evidence for both assigned behavior commits.
Wave 1D covers global solver setup and ray ordering, near-apex cone
recognition and the coalesced datum-plane measurement queries.

## Wave 1D — solver setup, cone recognition and datum-plane measurement

The baseline is `f646bd6ec1758d40dcff25f2db02e8d328fe37d7`. Frozen Release candidate
`D6D09882AFDEB25E2CBC64E5ACD7A4330A3DEFE8C2712A4B04F64CFF44815906` contains 999 files, with test assembly SHA-256
`64D20AA790F0BCBBB7153B935D2C0BD39AC36BB21A57A169D53B89A44CF3B92A`.
The initial solution build completed in 56s with zero warnings and errors.
The first targeted run passed 842/843 tests. Its translated-sphere measurement
failed after 3m 23s in the generic surface search. The repair reuses the exact
whole-sphere support and single-cover certificate to evaluate the sphere's
levels, bounds and closest-point callback analytically without changing the
recorded witness or its tolerance. The rebuilt solution took 00:00:30.9827156.
The cumulative repaired targeted run passed **843/843** tests with zero skips in 00:00:03.8196746.
Evidence is SHA-256-bound in the local `0c742e1-wave1-d2/batch-receipt.json`. After
wave 1A's full suite passed, the six frozen receipts were replayed in candidate
order and carried 0 pending rechecks at that time. The wave 1D full suite
completed in 34m 3s with 18,174/18,177 passing and three failed cases. The
[current-pin reference workflow](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/50731499216)
and Release build/Sketch checks passed, but two Geometry CI shards failed.
The three local full-suite failures are preserved in the D2 receipt and
were subsequently resolved on the distinct frozen wave 1E candidate.

| Batch / upstream | Managed comparison | Target evidence and outstanding scope |
| --- | --- | --- |
| N1 `4c1d529` | `GlobalSpatialSearchParityTests` | All native unsigned maximization categories begin at the maximizing sentinel when unset. Signed and explicit finite bounds retain their own meaning. Ray traversal can split either tree and orders children from the first active ray box's minimum. The managed B-rep ray primitive uses its existing specialized implementation. |
| N1 `f2beb01` | `NearApexConeRecognitionTests` | Pinned near-apex cone combinations with 0/100/1000 translation, exchanged UV, reversed orientation and stretched parameter intervals. Recognition derives a reliable frame from the far circle when the pinned direction-loss criterion applies and preserves the existing positive-nappe certificate. The managed analytic chart uses its documented positive-slope convention. |
| Q1 `8d8f4ef`, `97df951` | `PlaneDistanceParityTests` | Signed plane heights, actual orthogonal witnesses, first crossing, disconnected samples, strict first ties, level/closest-surface search, and exact nearest/farthest B-rep material-region selection. The pinned host's display-point/triangle selection is supplied through the kernel sample queries. The host's dedicated analytic ellipse nearest-point path is outside these two commits. |

The separate `2411e74` review identifies a SolidCraft build without the
geometry kernel and its seeded random-shape verification tool. The managed
packages always use a geometry kernel; there is no corresponding backend
stub or CLI fuzz generator in their runtime API. This candidate is reviewed
as host/verification scope with no managed runtime change.

Fourteen of 303 behavior candidates have verified targeted dispositions, one
has partial evidence and one has a reviewed host-only disposition. The N1
remaining implementation scope includes `6ed560d` (large spline nets and
the offset certificate budget), `69f9f0c` (corner-specific surface foot
rounding floor), and the open prism inversion path under `9eda27d`. The
large-net audit identified the shared evaluator allocation limit, retained
STEP/form-specific limits and root-plus-descendant offset budget. The corner
foot audit identified the Coons corner Newton iteration as its managed entry.

The observed waves 1A–1C changed 1,055 production C# lines across 25 files and
1,333 TUnit C# lines across 14 files (additions plus deletions, excluding
fixture serialization and documentation). These are early foundation
comparisons. Continue revising the original estimate when topology, Boolean,
blend and offset operation batches supply measured evidence.

## Wave 1E — corner-foot rounding, dense spline nets and inactive carriers

The baseline is `728253f3a6c8206e9c7ab6f3e8f5b25f92b6a1fa`. Frozen Release candidate
`B3503A512F5BDA164046900D8498B65E8949C43EABF219B7446635777E594B88` contains 999 files, with test assembly SHA-256
`D3EA530C366DD16C15357964D861AB8C009128CBA9611C5E8AE45FDCE3EB9539`. The solution built in 00:01:07.3125647
with zero warnings and errors. The cumulative targeted run passed
**974/974** tests with zero skips in 00:00:37.5325523.
The three pending full-suite recheck methods from D2 were expanded to their
complete classes in the combined filter. All three exact stable case IDs
passed on the later candidate with hash-bound manifest and report evidence.
The `0c742e1-wave1-e/batch-receipt.json` receipt has zero pending rechecks and
three resolved cases. The subsequent full Release run passed **18,190/18,190** tests with zero skips in 00:46:25.984. The updated receipt binds the full TUnit report and candidate manifest and has zero pending rechecks. The current-pin [reference workflow](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/50738572253) and [Geometry workflow](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/50738572153) also passed.

The D2 failures reproduced on B2, C and D2. The frozen cylinder-rim probe
identified inactive carrier start controls on edges 4 and 5. The repair to
`Brep.ToroidalNotchCapCurves.cs::ReadRestrictedCircularCarrier` allows only
validation findings belonging to excluded parts of the original carrier.
It checks the extracted active span with the new endpoint and coincident-span
validator and retains the original certified correspondence and edge clock.
This resolves `OrdinaryCylinderRimDraftParityTests` at 14.78°,
`TrackedCylinderDraftChordRoundTests` at 14.78°, and
`TryRoundSelectedToroidalNotchTests` at gap 2.33 without changing the assertions.

| Batch / upstream | Managed comparison | Target evidence and outstanding scope |
| --- | --- | --- |
| N1 `69f9f0c` | `CornerFootRoundingTests` and `CoonsCornerRefinementTests` | Pinned corner-specific Newton iteration, held axes, determinant, clamping, previous uncut step and coordinate-rounding convergence floor. The translated rational cylinder and axis/refusal witnesses pass, as do the managed Coons corner callers. Cancellation propagates through the same calls. |
| N1 `6ed560d` | `LargeSplineNetParityTests`, `LargeSplineNetStepTests`, `SurfaceEvaluationFailureTests` and `CheckOffsetRegularityTests` | Exact 869 × 515 affine Greville control net, boundary pcurves, derivatives, homogeneous/form and tessellation evaluators; 520 × 520 STEP net with every distinct control plus retained million-point refusal. The native evaluator knot cap is 2^18 and the managed point limit follows allocated storage. The planar 20k-plus offset cells prove root-plus-descendant budget capacity. The full 300 × 240 fuselage thickening witness and certificate-versus-budget order still need completion. |

Fifteen of 303 behavior candidates have verified targeted dispositions, two
have partial evidence and one has a reviewed host-only disposition. Next
foundation work completes the prism cubic-restriction query under `9eda27d`
and the offset certificate work under `6ed560d`. Independent Q1 measurement
queries can proceed while these comparisons run.

## Wave 1F — cubic profile restriction, planar-edge tolerance and bore extent

The baseline is `6169dc524ee9d224b72fb56d6e025b79c6471ac9`. Frozen Release candidate
`905BEED06BA3D066190052E2EF8A639CF94E6C71C29658CEA5E7D1332F9EC2B2` contains 999 files, with test assembly SHA-256
`6F74902AA5141B20F31AC33C37F1C8D5765BB9D869CA243436E7F4302FE07B26`. Following the explicit trace-derivative side and TUnit boolean-assertion syntax corrections, the incremental solution build took 00:00:31.4947910
with zero warnings or errors. The combined targeted run passed
**1089/1089** tests with zero skips in 00:01:19.1098265.
The `0c742e1-wave1-f/batch-receipt.json` receipt carries the three resolved D2 rechecks through the current candidate and has zero pending rechecks. The wave 1E complete Release run was still active when 1F was frozen. Its [current-pin native reference workflow](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/50738572253) passed.

| Batch / upstream | Managed comparison | Target evidence and outstanding scope |
| --- | --- | --- |
| N1 `9eda27d` | `PlanarProfileCubicRestrictionTests` plus `BernsteinPlaneContactParityTests` | The portable cubic restriction query proposes endpoint roots in source order with bounded Bernstein subdivision, then proves all four blossom controls; it accepts reversed sections and rejects false endpoint matches. The pinned four root scenarios, rail callers, cubic source/piece comparisons and noncubic refusals pass. The managed cubic Bézier record represents the native cubic segment form. |
| N1 `6ed560d` | `CheckOffsetRegularityTests` and `LargeSplineNetParityTests` | The root-plus-20,000 allowance applies only after testing the certificate and fold witness at a visited cell. The full 300 × 240 fuselage validation completed at the source stage; exact thickening/offset distance and portable form proof remain pending. |
| Q1 `37a40da` | `PlanarEdgeFittingTests` | The portable tolerance query reads all vertices and each intrinsic edge at quarter, half and three-quarter stations. The body size uses the largest axis span, with unit fallback for no extent and the native relative/absolute floor. Native box, subunit, curved trim, seam, vertex-only and empty witnesses pass. Existing kernel prism planar-edge fitting retains its distinct tolerance contract. |
| Q1 `93cbad4` | `CylinderAxialExtentParityTests` and `HoleStackTests` | The public cylinder chart query resolves angular V using the modeled UV rectangle and authored circle labels, with a trim fallback. Axial extent finds analytic conic extrema, encloses positive rational spline spans and samples bounded trace curves; the result identifies exhausted refinement. Native washer and exact curved-rim witnesses pass, including public portable hole-stack integration on the washer. The whole curved-cut body remains blocked by Boolean imprint (see below). |

The frozen `diagnostic-curved-roof-bore` probe reproduces the native
`holes_tests.rs::an_extruded_ring_bore_under_a_curved_cut_keeps_its_depth`
construction. The 20 × 20 × 8 base and Ø11/Ø5 ring join into a manifold ten-face body; the portable query reads one Ø5 blind bore with entry z = 6, axis −Z and depth 6. The native Ø100 transverse cutter should reshape its rim to z = 5.062539. The managed Boolean fails at `Brep.InsertFaceSection` with "The UV section intersects itself" before the hole query can run. Carry that complete witness into T2; the Q1 candidate remains partially verified.

An independent frozen E `diagnostic-thin-rotated-mass` probe reproduces the native thin cone-ring measurement inputs. The native Boolean construction refuses in the managed topology for both widths (.001 and .00002). Revolving the exact triangular section isolates the measurement gap: unturned relative volume errors are −1.31e-9 and −4.89e-8; turning produces relative errors up to −24.63/+12.02 and an invalid mass result for the thinner ring. Q1 `90e754d` needs the pinned oriented integration repair and T2 needs the original cone-cut witnesses. Preserve both proofs.

Seventeen of 303 behavior candidates have verified targeted dispositions,
two are partial and one has a reviewed host-only disposition. N1 still needs
the full dense fuselage operation. Q1's next work includes the exact boundary extremum, exact face-radius search and thin rotated mass measurements. The broader audit and host-boundary reviews below attach reusable geometry obligations to their implementation areas.

### Reference and record-layer audit

The following dispositions follow the individual upstream patches. They do not add to the 303 behavior-candidate verification count.

| Upstream | Disposition and evidence |
| --- | --- |
| `e5113b6` | Reference-only: the coaxial cylinder documentation updates its issue citations to describe the existing tests. No geometry or test expectation changed. |
| `8c0fe56` | Reference-only: the prism inset nonfinite-coordinate test changes a comment's issue citation. Its acceptance assertions are identical. |
| `e0637a7` | Reference-only: the Rust panic-site linter self-test captures its synthetic GitHub annotation and checks that the expected message was emitted; the managed Release pipeline has no corresponding Rust linter. |
| `89026bf` | Reference-only: remove a scratch-body face-count assertion on a refused partial cone while retaining the public `SweptEdgeCurveDropped` refusal. The affected translated planar-loop behavior and public refusal remain part of T1 (`0e671d2`). |
| `6835670` | Reference-only: the native kernel-case runner accepts a two-finite-bound inclusive volume interval, without widening by the relative tolerance. Managed comparisons use individual TUnit assertions and typed fixture readers; new interval witnesses must use both native bounds directly. |
| `2a1b479` | The history values move to `cad-values`, keeping the record re-export and failure text. Managed `TedToolkit.Geometry.Record/BrepHistory.cs`, `BrepHistoryOrigins.cs` and `SolidCoreNativeBrepFile.History.cs` already own the neutral values. No wire or composition algorithm changes in this patch. |
| `31678b3` | The blend definition moves to `cad-values` with the original record import path. `ProceduralBlendSurfaceRecord.cs` and `SectionBlendDefinitionRecord.cs` already keep these managed values in Record. The patch changes documentation and module declarations, not the definitions. |
| `95e9864` | The B-rep types and structural validation move to `cad-values`, retaining record paths and the previous error message. Five supporting source files and the tests are unchanged renames. Managed `BrepRecord.cs`, `BrepRecord.TopologyValidation.cs` and `BrepRecord.CanonicalTopology.cs` already belong to the standalone Record project. No managed serialization or validation change follows from the Rust relocation. |
| `58680e2` | Curve-query, projection and line-family values move with the original public paths. The line-family error replaces its derive with the same explicit display implementation. Managed portable profile/projection records already live in Record; the move adds no geometry behavior. |
| `890070d` | The thread catalogue values move unchanged, with the original record import path retained. `ThreadCatalogueRecord.cs` and the other catalogue records are already separate from the geometry algorithms. |
| `0a66f01` | Partial: the native tray's analytic expected volume is corrected to 145524.7077157 mm³, using the perimeter derivative `3π/2 + 2` for its one sharp corner and three R10 corners. There is no matching managed numerical fixture at this value. Carry this witness into B4 (`57944e6`, `402d5cb`, `275da1e`); completion requires the actual tray operation, not just the analytic integral. |
| `ab93bcd` | Reviewed in 2E100. Both weld ends are validated on closed paths. The managed joint records an edge and two explicit leg lengths. |

### Host-boundary audit

| Upstream | Disposition and evidence |
| --- | --- |
| `28ecad1` | Host stored-section identity: `same_cut` compares the saved point and normal to rounding, intentionally distinguishing different points on the same geometric plane. It removes an activated section when its owning document entry is deleted. The existing plane geometry and cut operations are unaffected. |
| `9afcd81` | Host dimension handles: `dimension.rs` adds projected outward directions, screen distance/unit, minimum grab-handle length, arrowhead grip offset and nearest screen grip. These operate on visual handles and selection rather than model dimensions or B-rep geometry; exact model face extrema remain in Q1 (`2e4da9c`). |
| `06d182f` | Reviewed — wave 2A verified reusable indexed mesh placement comparison; host save deduplication. |
| `45816d7` | Reviewed — wave 1G verifies bidirectional sampled deviation on the 1200 × 3 × 2400 panel and refuses empty levels. The regression is in MeshSimplificationTests. |
| `eabd518` | Reviewed — wave 2E covers the reusable Y-down frames, table separators and dimension segments. Text rendering and file import stay with the host. |
| `a729fad` | Reviewed — wave 2A verified explicit ray bounds and interior-knot bulge; host hover cache. |
| `79c0917` | Reviewed — wave 2A verified proper z frame and explicit-x refusal; host component insertion. |
| `bd12c2d` | Reviewed — wave 2A verified oriented plane-face predicate; host attachment recovery. |
| `b11fc34` | Reviewed — wave 2B-C1 verified rotated-rectangle polyline clipping and boundary retention. |
| `b6b1d41` | Reviewed — wave 2B-C1 verified longest straight edge and view alignment geometry. |
| `f9bea3d` | Reviewed — wave 2B-C1 verified straight runs, corners, circles and finite drawing dimension geometry. |
| `d7cebb4` | Reviewed — wave 2B-C1 verified centre-line endpoints and signed stroke projection. |
| `7dd4133` | Reviewed — wave 2E verifies direction before and after placement, removal of endpoints and slanted cuts. The host owns drawing state and persistence. |


## Wave 1G — exact face measurements and mesh coverage

The baseline is `c28ba43ff140a9a7b18a9caefe1cb6bf444bd815`. The first candidate
`F3769961B25E255522BE46E05AAEAFF983293313847E6CE5364C5D0A50ABD69B` passed 1,246 of 1,249 targeted cases. One
cap fixture incorrectly selected analytic plane labels on spline-backed
planar caps. The other two failures occurred before any mass evaluation:
the native hollow box Boolean refused because its selected face did not
separate material from void. The repaired cap selection proves the original
two z levels and retains the exact extremum assertions. The independent
nested-shell measurement tests use the exact outer and inner dimensions,
with distinct test method IDs from the native Boolean cases. The native
Boolean witnesses are preserved as open T2 evidence, alongside the native
cone-cut cases. The original three targeted failures remain visible in
the `0c742e1-wave1-g/batch-receipt.json` receipt.

The later frozen candidate `553C5A38B576FEAF65AA9E1F70BD2FF947D525B77C6A509C08C6F4CA0EAD9018` contains 999
files, with test assembly SHA-256 `576B8C52B00FCFE787F3E3C3C5C11E50CA0C66C9278B2EFFC1F38521C99D8779`.
The incremental solution build took 00:00:30.7350810 with zero warnings or errors.
The combined targeted run passed **1275/1275**
tests with zero skips in 00:01:20.6451466. The local
`0c742e1-wave1-g2/batch-receipt.json` records 0 pending full-suite rechecks.
The wave 1F [current-pin reference workflow](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/50742137328) and [Geometry verification](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/50742137281) passed. The full 1G2 frozen suite passed **18,237/18,237** cases with zero skips in 00:50:15.2337561 and zero pending rechecks. The [1G current-pin reference workflow](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/50743888750) and [Geometry verification](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/50743888792) both passed.

| Batch / upstream | Managed comparison | Target evidence and outstanding scope |
| --- | --- | --- |
| Q1 `1e40e0a` | `FaceMinimumRadiusParityTests` | Exact derivative curvature magnitudes, real trimmed row ranges with holes, monotone turning interval stations and native sequential 400-step compass search. Plane, translated cylinder, frustum, spline interior extremum, trimmed hole and retained exact blend comparisons pass. The documented sampled maximum can miss a peak outside the search's reach; procedural sweep uses its spline form as in the pinned adapter. |
| Q1 `2e4da9c` | `FaceBoundaryEndsTests` | Exact directional extrema for analytic caps, circle and ellipse, rational and polynomial splines and Hermite edges, including native near-perpendicular and large-coordinate witnesses. Face selections use ordered topology edges, including holes and shared edges, and retain strict first ties. The portable facade is available. Wave 2E adds procedural witnesses and explicit internal spline continuation. General curve coverage remains open. |
| Q1 `90e754d` | `ThinRotatedMassPropertiesTests`, `BrepBodyMeasuresTests` and `BrepMassPropertiesEnclosureTests` | Native 100× flux cancellation threshold, least-axis area covariance, exact analytic support snapping and copy turn followed by inverse moment tensor rotation. Direct triangular-section ring at native widths .001 and .00002 passes identity and both source turns, with relative volume error below 1e-7, centroid and projected inertia; portable re-import and exact nested hollow box measure pass. Native cone-cut ring and hollow-box Boolean constructions still require T2. |
| Host geometry `45816d7` | `MeshSimplificationTests` | Native 1200 × 3 × 2400 panel requires both directed deviations as a sampled coverage metric. Retained vertex fans seed source-to-level searches; original vertices and triangle centroids are measured and the accumulated lower floor is carried through. Empty or unmeasurable levels stop the sequence. The existing collapse and welding ordering remain unchanged. This resolves the reusable Tess contract; host display level selection remains host-owned. |

The frozen wave 1E exact fuselage probe finished native-size (300 × 240)
`ThickenSheet` in 24m 30.8s after passing Full source validation. The
portable readback then refused the offset definition on face 1 in
`BrepConverter.ReadFace`. The managed mapped certificate counted each root
cell toward its previous 65,536-cell cap, although the 297 × 237 source grid
already has 70,389 roots before subdivision. The 30 × 24 F stage probe
certified regularity in 4.522s and fitted a 187 × 191 control net in 3m 14.176s,
with bound 1.2648553612182472e-8. The next N1 group aligns mapped root capacity
and order-preserving independent patch preparation so the full native-size
operation, portable recovery and thickness witness can be completed.

Eighteen of 303 behavior candidates are verified, four are partial and one
has a reviewed host-only disposition. Continue N1's full fuselage proof,
N2 bounded trim/SSI and the remaining Q1 exact boundary and Boolean integration
witnesses. The host gap for mesh level coverage now has a verified disposition.

### Numerical and scheduling audit

| Upstream | Disposition and evidence |
| --- | --- |
| `cd37607` | Reviewed: native `Local::of` borrows stored active controls when its row sizes agree, avoiding an unconditional copy before surface operations; edits claim independent storage. Managed `BSplineSurface.Extraction.cs::EditControlLines` already reads immutable controls by row or column with one reusable line buffer and builds a new net. No native geometry, acceptance or public output changed. |
| `4b4994f` | Reviewed: native curve derivative and local basis tables select 4, 8 or maximum size according to degree/order, preserving arithmetic. Managed `BSplineCurve.cs` uses `Degree + 1` basis scratch, `BSplineCurve.Derivatives.cs` sizes homogeneous and higher-order coefficient buffers dynamically, and `SplineBasis.EvaluateDegreeRows` uses the requested degree. The allocation goal is already satisfied without the native const-generic table variants. |
| `483bbfc` | Reviewed: native first derivatives independently size U and V tables instead of both axes using the larger degree. `BSplineSurface.cs::EvaluateCore` allocates a single scratch span split into `DegreeU + 1` and `DegreeV + 1` basis/partial slices; higher partials also use distinct per-axis derivative orders. No native arithmetic or behavior change. |
| `74c579a` | Reviewed for functional scope: native large ordered band factorization shares block rows while performing the same update and subtraction order (explicit bit-for-bit native tests). Managed `OrderedBandMatrix.FactorRows` performs the ordered Cholesky updates serially with the same dependency contract. The native thread scheduling is a performance concern, retained as an option when a large G2 fit is profiled. No additional geometry feature follows from the patch. |
| `cdf863f` | Reviewed for functional scope: the native reusable worker pool now takes every core while limiting workers created from a mesher thread. Results and consumed work are folded in index order. The managed library uses .NET worker scheduling where implemented; preserving source-order decisions is the applicable contract. The large offset proof's concrete performance work is tracked separately. |
| `9e2cf51` | Reviewed for functional scope: the native mass integrator permits existing shared workers to take pieces of a face when other faces are finished. Each piece retains its input-only integral and original sum order; the managed `Brep.BodyMeasures.cs` and `Brep.FaceMeasures.cs` serial accumulation preserve material signs independently of worker count. The actual thin-ring numerical correction remains a distinct behavior candidate. |
| `b7e99e8` | Reviewed for functional scope: native blend certificates and curve/trim gap proofs adjust the speculative work-ahead batch from eight to the available workers, retaining the original consumed-piece ordering and dropping unused results. Managed gap/certificate geometry is still assessed in N2 and blend batches. No change to the native accepted or refused geometry is introduced by this scheduling patch. |
| `876dc74` | Reviewed for functional scope: native stack-ahead evaluates each surface-gap bisection bound on worker-local copies, keyed by the endpoints and their nearest points, and consumes only in original stack order. Managed `CurveSurfaceGapQueries.Certified.cs` retains explicit bounded sequential certification. Native acceptance and rounding behavior in N2 still need their separate current-pin evidence. |
| `f639165` | Reviewed in 2E45. SolidCraft `e8974cf` moves the T-mesh implementation from `crates/geom` into `solidcore-nurbs`. The managed kernel now handles local cuts, tensor exchange and rational Bézier charts. The 2E45 inventory links 18 upstream tests to managed fixtures. |
| `27eb568` | Reviewed for relocation scope: the matching SolidCraft change `1bf89ae` transfers its spline and generic grid definitions into `solidcore-nurbs`, re-exporting the original application paths. The compatibility changes use the same next-ULP operations and adjust module paths and Rust edition syntax. Existing managed B-spline curves/surfaces and grid operations already live in the Kernel. See the 2E45 relocation review for `f639165` and the separate N5 feature scope. |


## Wave 2A — bounded plane trims, translated proofs and placement geometry

The combined candidate also contains the independently reviewed wave 1H
offset-certificate changes. The full-size fuselage witness is running
on the separate frozen 1H candidate. No 1H behavior disposition is closed
by this targeted run. Wave 2A source and test changes are independent of
that offset proof.

Frozen Release candidate `6EA1ADC96E3E7344C13AED3F6AC8B46CE588735866117DF76F52AFE52AF2C22F` contains 999 files,
with test assembly SHA-256 `68C26C079275B1546218CCCCE72365B61FC4478F2B17501BC5F3C5AF27EE4AEC`.
The cumulative incremental solution build took 00:02:03.9043128 with zero warnings or errors.
The combined targeted run passed **1370/1370** cases with zero skips in 00:02:28.787.
Local `0c742e1-wave2-a/batch-receipt.json` records 0 pending full-suite rechecks.

| Upstream | Managed comparison | Target evidence and outstanding scope |
| --- | --- | --- |
| N2 `873cdd2`, `7881470` | `PlanarDomainTrimmingTests` | `PlanarSurface3d.TrimCurveToDomain` clips in the source curve's clock to the intersection of the requested rectangle and owned surface domain. The native three circle ranges, zero and positive tolerance, overlapping narrow sides, single degenerate-domain crossing, grazes, vertical conic, rational spline and hyperbola witnesses pass. Unsupported procedural curve representations retain their explicit contract. |
| N2 `291d955` | `TrimImageGapTests` | Translation-invariant candidate discovery and an outward error bound derived from active positive rational controls permit reuse of a fitted trim's relative proof. The original and translated traces return identical bound bits, including cache-disabled comparisons. The proof key covers active curve/surface ranges and scales, and uncertain fits fall through to certification. |
| N2 `6f07890` | `SurfaceDropBoundaryMoveTests` | Native local subdivision certifies the rational sphere pole clamp with the 5.4-radius witness, and public projection/trim tests preserve the original on cancellation. The native full STEP shell, cut and round-trip case is still open. |
| Host `06d182f` | `BrepMeshPlacedCopyParityTests` | `BrepMesh.IsPlacedCopy` checks exact triangle indexing, vertex position against the source mesh span, finite data and transformed normal coordinates. `Transform3d.TransformDirections` supports direction spans. Host mesh deduplication and file storage are separate application concerns. |
| Host `a729fad` | `BrepRayBoundsParityTests` | `Brep.GetRayBounds` and the portable facade preserve the quadratic-by-linear interior-knot bump, original shape extent and authored topology tolerances. Empty and cancellation cases are exercised. |
| Host `79c0917`, `bd12c2d` | `PlacementFrameAndOrientedPlaneParityTests` | `Transform3d.TryCreateZFrame` uses the proper shortest-turn frame, stable antipodal branch and explicit-x refusal. `PlanarSurface3d.MatchesOrientedFace` applies the strict alignment and inclusive absolute height boundaries. The source geometry witnesses are verified. |

Twenty-one of 303 behavior candidates are verified, five are partial and one
has a reviewed host-only disposition. Seven of thirteen host-boundary items
have a reviewed disposition. Continue the bounded spline SSI and Boolean
common-grid comparison, the 1H operation, and the remaining native integration
witnesses.

## Waves 2B–C1 — closed-loop planes, drawing geometry and history

The cumulative 2B and 2B2 frozen builds succeeded with zero warnings and
errors. The first grouped run passed 1,705 of 1,707 selected cases.
Its native STEP spherical-boundary case failed during the preceding Shell
operation, before STEP export or trim measurement. The second candidate
passed 1,726 of 1,727 cases. An existing near-flat spline SSI case still
reported `UnresolvedCell` instead of `BoundarySolveFailed`. A shallower
normal-cone regression now passes, but source interval propagation and
the unresolved search cell are being investigated. Both failed targeted
receipts and the full original native STEP witness remain preserved.
No SSI item is closed by the independent delivery below.

The independently reviewed closed-loop, drawing and history implementations
were then combined with the length query and analytic-form tests in 2C1.
Frozen candidate `5E00FE980A6F2E3DAF98669CE112DB62C9B3C3F679155558B38AFD6DF4CA48FF` contains 999 files,
with test assembly SHA-256 `CA68A95611D9100CFC88C95A408B1B9FF9677AEC9216D60B5BE8408D300B077F`.
The Release build took 00:00:56.88, and the focused independent run passed **66/66** cases with zero skips in 00:00:12.363.
The local `0c742e1-wave2-c1/batch-receipt.json` records 0 pending full-suite rechecks. Its source manifest also records the independently pending SSI and wave 1H sources and the separate source-equality diagnostic. The latter diagnostic failed before material equality could be established and is not part of the passing focused selection.
After the four source files' trailing empty lines were removed, the final
independent delivery candidate `F25840BC69A87AF18FCBD85B6AFB37FF8D4E0A67FB81449567FCDF94B80FE54D`
(test assembly SHA-256 `D6C58EEFDB6C365E4D501F4FAD529D888A43CBF8CD5389D4E49D174459166148`)
passed all **66/66** focused cases in 00:00:15.7953446. A separate 2C2 cumulative
run passed 1,746 of 1,747 cases, with only the same conservative SSI search
classification pending. The 2C1 EOF receipt includes the completed 1G2 full
suite and records zero pending full-suite rechecks.

| Upstream | Managed comparison | Target evidence and outstanding scope |
| --- | --- | --- |
| T1 `0e671d2` | `ClosedLoopPlaneParityTests` | Native centered chord area and bounded Newell selection repair translated and oblique slivers, preserve the closed-planar refusal, and combine multiple closed-loop normals with the source area weights. The witnesses include the five native slivers, unequal areas, reversed winding and very distant loop placement. |
| Audit `01555e8` | `BrepHistoryAllOperandsTests`, `BrepHistoryTests` | `BrepHistory.SubstituteOperands` concatenates operand lists in one pass, replays relevant last-to-first face change transitions, preserves sharing/split and meeting-side origins, and accepts a blend of whole source edges joined by an intermediate operation. Two thousand deterministic histories compare the result or refusal with sequential substitution. `Compose` preserves its common-source contract. |
| Audit `4fe170b` | `CurveLengthMidpointParityTests`, `BSplineCurveArcLengthTests`, `CurveDatumTests` | The combined curve and portable query returns a measured arc length and half-length position in source parameter order. The native line, circle, polyline and cubic witnesses pass along with zero lengths, very short source clocks, unbounded supporting-line records and angular seams. The portable conic representation covers a single turn. |
| Host `b11fc34`, `b6b1d41` | `DrawingLineGeometryParityTests` | Polyline runs are clipped in the rotated rectangle's axes with expanded gap and retained boundary-coincident runs. The longest straight edge uses strict first ties and the alignment rotation follows the native orientation. |
| Host `f9bea3d`, `d7cebb4` | `DrawingLoopGeometryParityTests`, `DrawingCentreLineGeometryParityTests` | The headless drawing geometry merges straight runs, identifies corners, outward directions and circles, and reports line foot, facing geometry and circle marks. Centre-line endpoint selection follows native last ties, and signed stroke projection and movement preserve the finite length threshold. |
| N2 `6f07890` | `AnalyticNurbsBoundaryMoveParityTests` | Finite positive derivative bounds across source sphere poles, torus, revolution and extrusion pass on the actual NURBS forms. The native full STEP witness still needs Shell. A separate analytic construction diagnostic reproduced its stock, inset cavity and hollow shell in 4.349s with full validity, 15 faces, 36 edges and 24 vertices. The independent material volume was approximately 2,942.956169 model units cubed. Both attempted bilateral Boolean equality checks against reconstructed source charts were refused. A direct certified support and boundary qualification remains open. |

The [2A Geometry workflow](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/50748093565)
and [current-pin reference workflow](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/50748093479)
also passed. Twenty-two of 303 behavior candidates are verified, five are
partial and one has a reviewed host-only disposition. Eleven of thirteen
host-boundary items have a reviewed disposition.

### Waves 1H and 2B–D4 — paused migration checkpoint

The previous 2A and 2C1 commits passed both remote workflows, including
[current-pin reference verification](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/50754151536)
and [Geometry verification](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/50754151529)
on `62e6f3968793f87ce51b286b9780b73845900d78`.

The frozen 2D4 candidate is
`3D3225DC843CCF481F3CB58E8D479B92CE8270DFD5E89FE1BE2843A44CEF94DD`,
with test assembly SHA-256
`E5F6321BFAB8334C49D51EC6DAB0B56DF406B9553BC93C2C83BA89F22240EFD9`.
Release built without warnings or errors in 53.561s. The combined targeted
run passed 1,931 of 1,934 cases in 3m 58.552s, with three failures and no
skipped cases. The frozen candidate contained an additional diagnostic
test which was run separately and intentionally failed to expose the
periodic-trim fault. It was excluded from the delivery. No unfiltered
suite ran on 2D4. Keep the receipt and original report under
`.reference/port-verification/0c742e1-wave2-d4` and re-run the three
failed cases on the next frozen candidate.

| Change | Targeted evidence | Result |
| --- | --- | --- |
| N1 `6ed560d`, audit `65bc149` | `LargeSplineFuselageThickenTests`, `DenseSplineCurveIntersectionTests`, `CheckOffsetRegularityTests` | The exact 300 × 240 source net passes the full native thickness witness, including portable readback, full B-rep validation and 10,201 samples. Least, largest and mean thickness are all 1.200000000 mm. Thickening took 1m 27.088s in the 2D4 group. Conservative large-cell ray bounds removed the prior exterior-region inference failure. |
| N2 `6f07890` | `AnalyticNurbsBoundaryMoveParityTests`, `AnnularSectorSphericalCutShellTests`, `SphericalBoundaryMoveRoundTripTests` | Full native revolved ring cut, spherical concave shell and STEP readback pass. Each curve and UV trim is evaluated at the same intrinsic edge station with the source surface continuation. The test checks 2,001 sites per occurrence against its authored edge tolerance. |
| T1 `35b1ecc`, `82633c4`, `8c3d4d5` | `BrepShellContainmentTests` 17/17, `FlushContactOverlapParityTests` 7/7, `RequestedStitchToleranceTests` 10/10 | Thin-shell crossings remain distinct in the native tolerance witness, flush contacts require positive overlap area, and requested stitch tolerance is enforced. |
| N2 `4664549`, `9d70607`, `192fc1a`; audit `efbbe67` | `PreparedSplineCoincidenceTests` 5/5, `PreparedSplineTraceSourceFitTests` 3/3, `HomogeneousSplineIntersectionRestrictionTests` 6/6, `BooleanCommonGridCoincidenceTests` 8/8, `BooleanSplineCoincidenceParityTests` 5/5, `SplinePlaneFieldSourceProofTests` 3/3, `SplineAnalyticFieldSourceProofTests` 9/9 | Bounded source-homogeneous restriction, root source-field checks and exact prepared correspondence pass. Recursive field and nonempty trace coverage, and complete native loft Boolean witnesses, remain open. |
| Audits `c6295fb`, `42d5896`, `a22e2a8` | `PreparedUvFluxCurveTests` 2/2, `SurfaceClosureMemoParityTests` 1/1, `CheckOffsetRegularityTests` 12/12 | Prepared flux and bounded surface closure memo pass, along with the narrow regularity proof. |
| Q4 `c59c5da`, `874d892`, `29ba91f` | `AnalyticCurveSupportGapParityTests` 4/4; `SampledTrimGapParityTests` 3/4 | Analytic support and sampled trim gap queries implemented. Held edit and generic connected round removal integration remain open. One retained offset-form fixture fails its certification precondition. |
| Audit `d0d853d` | `PreparedRayScanParityTests` 1/3 | The prepared and fresh scan comparisons match, but two cylinders with missing authored trims lose one of two expected crossings. The independent diagnostic identified overlapping periodic seam representatives in the recovered trim loop. |

The previous 1H candidate reached the full-size fuselage readback but
failed exterior inference after 1,308 of 1,309 targeted cases passed. 2D3
passed the full fuselage diagnostic in 2m 50.016s and the 2D4 cumulative run
passed the same native case again. The 2D3 targeted result was 1,912/1,916.
2D4 resolved the plane-field fixture and STEP roundtrip failures. The
following targeted cases failed on 2D4:

- `SampledTrimGapParityTests.Should_sample_an_exact_retained_offset_instead_of_its_nearby_spline_form`.
- `PreparedRayScanParityTests.Should_match_fresh_rays_on_a_cylinder_with_unwritten_trims(3)`.
- `PreparedRayScanParityTests.Should_match_fresh_rays_on_a_cylinder_with_unwritten_trims(5)`.

Wave 2D5 reran these three cases and the additional cubic failure from CI.

### Wave 2D5 — ray crossings, source bounds and torus projection

[Geometry CI on 90ba759](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/50760283125)
also found a fourth failure in the identical cubic chart comparison. Its
[SolidCore reference workflow](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/50760283171)
passed. The local frozen 2D5 Release build completed in 1m 17.620s with
zero errors and warnings. Targeted verification passed **316/316** cases
in 23.717s of TUnit time (24.651s wall time) with no skips. The target
includes all four failing cases from that revision. Manifest validation
covered 999 files. The candidate ID is
`80AA703E781352A642C4D48A65CB17DBF4F493AAE8D79486035B9D0E87D3EA3D`
and its test assembly SHA-256 is
`4A554BFEDD4DE15263574A7380FD54318808EC4FE04E3D064E0053BF15F350C3`.
The targeted report SHA-256 is
`3336409181383064679906513EA720E9E36033E2E8FC13EA1626266D9BE04B22`.
The local receipt under `.reference/port-verification/0c742e1-wave2-d5`
links to 2D4 and records zero pending full-suite rechecks. The latest
completed unfiltered pass at the start of this wave is 1G2.

| Upstream | Managed entry and witness | Targeted result |
| --- | --- | --- |
| Q2 `e39bb44` | `surface/surf_of_revolution/p3.rs::far_side_drop` and `surface/torus.rs::spindle_torus_nearest_point_reaches_the_tube_past_the_axis`. `SurfaceProjector.TryProject` searches both meridian circles of a full `ToroidalSurface3d`. | `SpindleTorusProjectionParityTests` 11/11, including all six native targets, signed radii, periodic copies and an axial hint. General swept generators and clipped angular sweeps stay open. |
| Audit `d0d853d` | `query/brep.rs::rays_kept_on_one_brep_hit_as_fresh_rays_do` and `eval/pcurve.rs` loop recovery. `FaceUvRegion` orders missing periodic uses around the complete loop and preserves authored representatives. | `PreparedRayScanParityTests` 4/4. The radius-3 and radius-5 cylinders now return both crossings from either direction. Both seam representatives, the authored-rim witness, fresh and prepared ray scans, and independent body snapshots pass. |
| Q4 `29ba91f` | `topology/edgeuse/p3.rs::sampled_trim_gap_parts`. `Brep.TrySampleTrimGap` evaluates the retained offset while its certified spline form has an independent 0.001 displacement. | `SampledTrimGapParityTests` 4/4. The 0.999-height form keeps the 0.002 certificate and the original 0.001 absolute gap. The form-only control measures 0.001. Generic held-edit policy remains open. |
| N2 `4664549` and `9d70607` | `SurfaceIntersections.TryIntersectSplineTraces` uses polynomial Greville controls to reproduce the affine UV clocks on the exact spatial knot vector. Source-plane zero exclusion keeps original upper-edge ownership under bounded subdivision. | `AlgebraicSplinePairTests` 8/8, `PreparedSplineCoincidenceTests` 5/5 and `SplinePlaneEmptySourceProofTests` 4/4. The weighted and permuted source case checks both knot vectors and both spatial lifts. |
| T1 `35b1ecc` | The disjoint-crossing unit proof remains valid. A separate diagnostic replayed `solidcore-ops/tests/boolean.rs::issue_32157_thin_spherical_shell_passes_inner_shell_check` in the frozen candidate. | All four positive cases refused at Boolean boundary face 6 on the final intersection. The 0.000005 negative control was refused. The positive integration witness remains open. |

At this checkpoint 26 of 303 behavior candidates have targeted verification,
11 have partial evidence and 1 has a reviewed host-only disposition.
The 276 unresolved candidates include the 11 partial rows. The audit
queue has 41 resolved and 6 partial dispositions. The host-boundary queue
has 11 reviewed dispositions out of 13.

### Wave 2D6 — thin shells, crease ownership and source controls

[Checkpoint 0c6e006](https://github.com/TedToolkit/TedToolkit.Geometry/commit/0c6e006440a44ded57740fa37cd5262457b38013)
built in Release in 5m 12.028s while the unfiltered 2D5 run was active.
The targeted run passed 373 of 379 cases in 2m 29.134s of TUnit time
(2m 31.155s wall time). Six cases failed. The 999-file candidate ID is
`B349FAC868BD7E36BF557536B6D0F7D994FCF830C12E0D4E030CCE35C8986376`.
The test assembly SHA-256 is
`F466E0F794F22A5B79429D963422775186582B11F57BB380D74206C5203E9E15`.
The targeted report SHA-256 is
`5F4A481824A020F75871BD1DC9F9D3D97975FB1C29D033859D4DAD897285E74C`.
The 2D6 receipt links to 2D5. This candidate had no separate unfiltered run.

| Fixed source and managed operation | Targeted evidence |
| --- | --- |
| T1 `35b1ecc` — `boolean/merge/p1.rs::classify_unmated_other_face_with_query`, `Brep.Boolean` | `ThinSphericalShellContainmentTests` passed 5/5. All four positive intersections in #32157 now produce valid bodies and the 0.000005 control is refused. The temporary face-zone limits in the shell query remain open. |
| Q2 `e39bb44` — `surface/surf_of_revolution/p3.rs`, `SurfaceProjector.TryProject` | `SpindleTorusProjectionParityTests` passed 15/15, including clipped and recharted sweeps. The generic far-side projection guards and all-solution order still need verification. |
| Q4 `29ba91f` — retained trim image coverage at sweep seams | `HeldTrimCoverageParityTests` passed 7/7. The native curved sweep and portable groups each passed 3/3. `WholeBodySweepTests` passed 56/56. |
| T1 `12a4573` — `BrepPrimitives` and `BrepOperations` creased sheet construction | `CreasedSurfaceVertexLoopTests` passed 6/8. Two splits without point loops exceeded the stored vertex zone at a composed crease. |
| N2 — `SplineImplicitField.TryGetMonotoneSections` and `TryTraceImplicitCell` | `SplineSectionSourceSeparationTests` passed 10/12. Two cylinder generators belonged to a later piece. `SplineAnalyticEmptySourceProofTests` passed 6/8. The sphere and torus controls reported a nominal isolated contact. |

### Wave 2D7 — source contacts, ray queries and straight pitch

The frozen Release build took 8m 58.539s. The targeted run took 4m 7.555s
wall time and 3m 57.128s of TUnit time. All six failing cases from 2D6
passed in the expanded selection. **504 of 508** cases passed. Three seam
failures also occurred in the [2D5 Geometry workflow](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/50786707879).
The fourth came from a new cylinder test. The 999-file candidate ID is
`9457AE3D23974B11F30C9680117BA0353194AF6EA31F9BF876627638166A5BA2`.
The targeted report SHA-256 is
`F7D63C861CABA3F32419EE26B073B0255F6C414CAB476C414CD80B45F1B3BFF0`.
The receipt links to 2D6. The next targeted filter includes the four failing
cases even though the pending file tracks only earlier unfiltered failures.

| Fixed source and managed operation | Targeted evidence |
| --- | --- |
| N2 — analytic source separation, repeated seams and isolated contacts | `SplineSectionSourceSeparationTests` 12/12, `SplineAnalyticEmptySourceProofTests` 8/8, `SplineMixedSectionSourceProofTests` 5/5, `SplineRepeatedSeamSourceProofTests` 4/4 and `SplineSourceContactTests` 6/6. `QuadraticValleyTracingTests` 7/9 and `PinnedSplineIntersectionTests` 4/5 exposed an outward-rounded negative homogeneous weight beside a repeated zero. |
| T1 `12a4573` — repeated cuts of a creased sheet | `CreasedSurfaceVertexLoopTests` 8/8, including the two ordinary splits that exceeded their stored vertex zones. |
| Q2 `bbc5d01` and `f68e2e9` — `query/brep.rs`, `Brep.RayFireAtShell` and prepared face hits | `RayAtStartParityTests` 8/8, `AnalyticRayFaceCrossingParityTests` 4/4, `BrepShellContainmentTests` 17/17 and `BrepClosedRegionSplitTests` 10/10. The ray start distance, strict limit, reverse direction and exact plane and cylinder contacts are covered. |
| Q2 `0087ba9` — `surface/face_evaluation.rs::nearest`, `BrepFaceSurface3d.TryGetClosestPoint` | `FaceNearestSaddleParityTests` 9/10. All eight seam cases and the mixed-curvature saddle passed. A radius-100000 cylinder rotated away from the midpoint despite equal distances around the axis. |
| K1 `cfe31d5` — `cad-geom/src/chord_step.rs::next_station` and `chord_copies`, `ChordSpacing` | `ChordSpacingParityTests` 8/8. The fixed six-unit chord, tangent fallback, search budget and end refusals pass. The placement consumer is in SolidCraft `crates/doc/src/eval.rs::straight_spaced_copies`. |

### Wave 2D8 — seam ownership, nearest points and shell classification

The frozen Release build completed in 3m 3.136s and the targeted run took
1m 34.096s wall time (1m 32.278s TUnit). **638/656** passed. The 18 failures were
six voxel gap histograms and twelve periodic trim partitions. All nine
[Geometry CI failures on 0c6e006](https://github.com/TedToolkit/TedToolkit.Geometry/actions/runs/51879553382)
passed locally. The 2D8 candidate ID is
`0F3E23BE1F3059682966F46596D3C1345C22BCD573190A3FAA63A3023FED8D4A`.
The SHA-256 of the targeted report is
`5F9E433C985CEA5F84741850753363AEC1499162FD061CCDF2DCC4D2D7453D2B`.
The receipt links to 2D7. No separate unfiltered run was made for 2D7 or 2D8.

| Fixed source and managed operation | Targeted evidence |
| --- | --- |
| N2 — exact signed weights and translation before rational division | `QuadraticValleyTracingTests` 9/9, `PinnedSplineIntersectionTests` 5/5, `SplineWeightedSeamSourceProofTests` 4/4 and `SplineHomogeneousContactProjectionTests` 2/2. Reversing an interval's sign preserves the zero adjacent to a knot. The homogeneous controls separate a radial gap of about 0.0080684 at the smaller tolerance and retain the witness at 0.02. |
| Q2 `0087ba9` — midpoint and supplied-guess face projections | `FaceNearestSaddleParityTests` 13/13. At radius 100000, the managed rational chart left a one-ulp positive curvature on the axis. The managed error bound sends an unresolved determinant to the metric step. The pinned solver tests strict positivity on its own chart. |
| Q2 `66ad1d5` — `query/brep.rs::classify_rays` | `CylinderClassificationRayOrderParityTests` 3/3. The prepared and fresh classifiers defer both directions of grazing axes in stable order. |
| T1 `35b1ecc` — `topology/shell.rs::is_inner_shell_of` | `BrepShellContainmentTests` 21/21 and `ThinSphericalShellContainmentTests` 5/5. Face-local caps include the origin, preserve the minimum across repeated pairs and leave authored tolerances intact. |
| T1 `609fa27` — `topology/brep/p8.rs` | `CreasedSurfaceLoopGroupTests` 6/6, including 22 authored sites. `PeriodicSurfaceTrimTests` 1/13. Separating the faces of an uncreased periodic sheet duplicated seam vertices. |
| K1 `26ae861` — `geom/hash_table.rs::map_point_to_voxel` | `VoxelGridTests` 9/9 and `SurfaceVoxelGridTests` 9/9. Six flat-axis cases in `FindHealingVertexCoincidencesTests` disagreed with the earlier histogram capture. All eight candidate sequences agreed. |

### Wave 2D9 — shared seams, voxel ownership and geometric patterns

The Release build completed in 00:05:58.9727913 during the older frozen suite.
The targeted filter passed **666/666** in 103.376 seconds of TUnit time
(00:01:45.2798540 wall time). It includes every 2D8 failure and the earlier nine
CI failures. The 2D9 report confirms the earlier inputs, including the original radius of 100000 and all eight healing configurations. The local receipt links to 2D8. The candidate ID is
`CB934DB3445D5744784A6B7A1A927E46D7357FBE5F481F72322B3EED8018CB4F` and the test assembly SHA-256 is
`098CE112DF61702B9F489F87BAD5EA778C7B60A469FDB109AA90652C0A3EDB10`. The targeted report SHA-256 is
`7511D33548683F02607BA4F71A056EE5360D765007C5BD9A374696009D1AFE06`. The unfiltered 2D5 run uses its own binary and receipt. Three spline regressions observed in that run passed on this filter. Their full-suite rechecks remain open. The 2D5 STEP round-trip clevis also reported 120 out-of-band centroids on face 12. A 2D9 diagnostic reproduced this independently of the grouped run.

| Fixed source | Managed operation and boundary |
| --- | --- |
| T1 `12a4573`, `609fa27` | `BrepPrimitives.CreateTrimmedSurfaceSheetWithVertexLoops` assigns each vertex loop to the face whose chart contains the site. The group tests use authored UV loops. Periodic sheets without a crease keep their shared seam vertices. |
| K1 `26ae861` | `VoxelGrid3d.GetVoxelIndex` clamps each coordinate independently. Healing assigns a flat axis to cell zero. The lower side takes precedence on coincident bounds, giving one comparison per occupied cell before pair deduplication. The eight authored examples use the pinned source rules in the test. |
| K1 `cfe31d5` | `ChordSpacing.TryCreateCopies` and `ChordCopy.GetPlacement` follow `crates/doc/src/eval.rs::straight_spaced_copies`. A translated circular bend in the XZ plane checks both the fixed starting pin and the far end of each link. |
| Q2 `e39bb44` | `surface/surf_of_revolution/p3.rs::far_side_drop` checks the active intervals and signed profile before accepting the opposite angle. The managed path covers bounded meridian profiles. Off-meridian and unresolved cases keep the general surface solver. |
| K1 `e0bc42b` | `prism/sheet.rs::loops_apart` and `holes_apart` certify a strict 0.1 clearance using boxes padded by 0.001. `PlanarProfileBoolean` groups separate loops, tracks all 30 slot sources, and sends overlapping or exterior loops through the ordinary Boolean. Wave 2D10 checks the planner and the hinge frame. |

Selected groups passed with their complete case counts.

`ChordSpacingParityTests` 10/10, `PlanarRegionBooleanTests` 25/25, `PlanarRegionBooleanHistoryTests` 14/14, `SplineWeightedSeamSourceProofTests` 4/4, `CreasedSurfaceVertexLoopTests` 8/8, `QuadraticValleyTracingTests` 9/9, `CreasedSurfaceLoopGroupTests` 7/7, `FaceNearestSaddleParityTests` 13/13, `FindHealingVertexCoincidencesTests` 8/8, `VoxelGridTests` 9/9, `PinnedSplineIntersectionTests` 5/5, `PeriodicSurfaceTrimTests` 13/13, `RevolutionFarSideDropParityTests` 5/5.

Across the 303 behavior candidates, 35 have targeted verification, 11 have partial evidence and one has a reviewed host-only disposition. The 267 unresolved rows include all partial items. The analysis queue retains 41 reviewed and six partial rows out of 72. Eleven of 13 host-boundary items have a reviewed disposition.

### Wave 2D10 — living hinges and cylindrical STEP seams

The frozen Release build completed in 00:03:39.3093049. The targeted run passed
**767/767** in 52.558 seconds of TUnit time (00:00:53.4953471 wall time).
The candidate ID is
`AC0CC407BD40332DEDE5A46530538806A17DB5B465AC7CBC5943394546731C82`, the test assembly SHA-256 is
`7B0979AE92392DE26E5DBE98FEA6D472762144286744721D49FACB293E661F05` and the targeted report SHA-256 is
`213F061EB86CBA98BE0049A26FAFFB18B9CC4E8B22FF4A7AD20A889C38C1F3E0`. The older 2D5 suite recorded three spline failures and one STEP mesh failure before the 2D10 build. The 2D10 filter passed all four cases. The 2D5 suite was still running when 2D10 targeted testing finished. The next unfiltered suite must verify the integrated changes.

**STEP clevis.** In SolidCraft #18783 the display plan follows the sag
of a curved face after exchange. On frozen 2D9, 120 of 128 display facet
centroids on STEP face 12 missed the chord check. The two endpoint
parameters fell outside the closed cylinder's U chart by
`2.75335e-14` and `8.43769e-15`. The first exceeded the ordinary rounding
allowance. The surface was a degree-(2,1) spline certified on the analytic
cylinder. Lifting those endpoints at the active boundary gave spatial gaps
below 0.00000251 in a body with tolerance 0.00001.

`BrepTessellator.TryMatchCylinderSeam` admits a second endpoint allowance
when U alone overruns a closed cylindrical chart. It checks an outward
bound on the lifted point against the held spatial sample and the applicable
model, face and chord limits. It preserves distinct chart nodes and the
existing normal, coverage and chord checks. `CylindricalSeamZoneParityTests`
passed 2/2. Both seam endpoints refused the next representable out-of-range value. `NativeObliqueClevisStepMeshTests` passed
1/1 for both the constructed body and its STEP round trip with the original acceptance thresholds.

**Living hinge.** SolidCraft provides the slot planner in
`crates/feature-cell-grid/src/route.rs` and uses it for plate outlines and slot profiles.
`LivingHingePattern.Plan` spaces round-ended cuts in the rotated sketch
frame and clips them to the material. `Brep.ReadLivingHingePlate` projects
the plate regions and distinguishes through holes from blind recesses.
The kernel follows `prism/sheet.rs::parallel_faces` and
`nurbs/b_spline_surface/p1.rs::is_parallel_to_vector`.
`LivingHingePatternParityTests` passed 19/19
and `LivingHingePlateParityTests` passed 5/5.
The SolidCore `solidcore-ops/tests/prism.rs::slotted_plate` replay keeps
the narrower plate with 16 holes and area 5616. Intersecting the same
slots as independent regions gives 16 regions with total area 384.
`PlanarRegionBooleanHistoryTests` passed 15/15.
The comparison checks counts, signed areas and original segment addresses. Native primitive-call counts remain open.

### Wave 2E1 — spline source bounds and dense loft comparisons

The unfiltered 2D5 Release suite finished in 1h 40m 32s with **18,410/18,414**
passing and zero skips. Its TUnit report SHA-256 is
`780638A37B6B1394E2E9DA4846A931A31CC5C23DF70DCEE4EF17A29EC5D26232`. Replaying the frozen batches in order matched
the cylinder tangent and both interior-knot cases to passing 2D8 results.
The oblique clevis STEP round trip passed on 2D10. All four cases passed
again on 2E1. The earlier full-suite receipt retains its four failures.

The frozen 2E1 Release build completed with zero warnings and errors.
The targeted run passed **228/228** with zero skips
and zero pending rechecks. The candidate ID is
`783CB32275F713E5F48F1E0F6E8C15D9F0E6AF2A8C9B3A41F0D2F5A8369DDEEE` and the targeted report SHA-256 is
`98B61361B25B6C6CE1BE53FE6DC3029E2F37493DBD097EC1250F4198D1E37A1D`.

- **N2 source bounds.** Following `solidcore-ssi/src/patch.rs` and
  `patches/intersect.rs`, center the authored homogeneous controls before
  restricting a translated patch. Preserve the existing positivity fallback
  for signed weights. `RecursiveSplineSourceEnclosureParityTests` covers
  a nonrepresentable corner and plane and cylinder sections through two
  successive axis splits. A cut at 0.19 rejects the crossing introduced by
  rounding. A cut at 0.20 retains the real section on both axis orders.
  Mixed branches in a single cell still need coverage.
- **N2 near-coincident lofts.** The four probes in
  `bspline_coincide.rs::fp_map_has_point_mismatch` reject unequal chart maps
  before constructing a dense common grid. The exact grid still checks
  surviving maps. `NearCoincidentLoftParityTests` covers a 300-span zigzag,
  a local perturbation missed by the probes, four boundary traces after
  axis exchange and 40- and 400-span lofts with a sub-tolerance difference.
  The complete loft union remains open.

### Wave 2E2 — kernel and operation audit

| Upstream | Execution path and managed evidence |
| --- | --- |
| #32244 | `geom/check_memo.rs` caches the spatial loop orientation when UV bounds are unnecessary. Its key includes edge order, senses, support and tolerance. `Brep.LoopOrientation.cs` computes UV or spatial orientation with bounds. `BrepSpatialLoopOrientationTests` covers orientation and cancellation. |
| #32444 | `surface/surface_cache/p1.rs` and `p3.rs` reuse a dense surface decomposition after its second construction. In `Brep.FaceTrims.cs`, `SplitFaceByCurves` reads cutter traces and classifies fragments directly. See `SplitFaceByCurvesTests`. The native cache lifetime and build counts belong to the kernel service. |
| #32870, #32911 | `solidcore-ops/src/blend.rs` separates single-edge and multiple-edge fallback. `fillet_executive/session.rs` records a Turn before a failed mitre can trigger an automatic retry. `BrepOperations.SelectedBoxRounds.cs` runs one parallel selection and `BrepOperations.SelectedRounds.cs` dispatches mitred rounds separately. `SelectedBoxRoundsTests` checks geometry and refusal. Native executive coverage remains in B3 and B4. |
| #33276 | The native feature chain consumes one matching validity certificate in `blend.rs`. Managed selected round entry points validate the input, including the malformed trim in `SelectedBoxRoundsTests`. |
| #33438, #33739 | `blend_setback/graph.rs` schedules degrees 3–5 early on both construction and proof-only scale search. `SetbackPlanarGraph.cs` tries 9 then 3–8 and `SetbackCurvedGraph.cs` tries 3–9. `SetbackCornerTests` covers the supported G1 boundaries and scale cases. G2 coverage and probe counts remain open. |
| #35315 | The off-station witness in `fillet_geom/tangent_end_rib.rs` requires a sample-first pass followed by refinement or certification when needed. `ExactRoundBuilder.NativeRegularTangentRib.cs` and `NativeTangentCuspRoundTests` exercise the certified route. Keep the fast mode and its fallback open. |
| #32534 | `curve/curve/p6.rs::interval_hull_box` intersects a whole ellipse box with a rounded arc hull. `CurveBounds.TryGetTightBounds` reads a certified profile for the trim. `TryGetTightBoundsTests` covers other curve families. The direct trimmed arc still needs an authored regression. |
| #35072 | `surface/implicit.rs::found_cone_on_form` retains a recognised cone with its rational net. `BrepConverter` carries the original form and cone label together. `AnalyticSurfaceFormTests` and `NativeWallConeChamferTests` exercise labelled forms. Recovery of arbitrary unlabelled nets remains separate. |
| #31084 | `surface/implicit.rs` and `offset/offset_executive/reach.rs` bound the radius and height of an authored ellipse in a translated frame. `Brep.DraftCylinderRim.cs` constructs circular rims directly. `OrdinaryCylinderRimDraftParityTests` and `AnalyticCurveSupportGapParityTests` cover that case. Wave 2E7 covers the trimmed coaxial Bernstein enclosure and local reach caller. |
| #32853 | `offset/offset_executive/edgeuse.rs` omits a retained edge from speculative mate intersection. Managed sheet stitching and `Brep.OffsetSolid.cs` dispatch on geometry directly. See `OffsetSolidTests` and `RoundedSolidOffsetTests`. |
| #33330 | `topology/brep/local_operation.rs::refuse_unsound` consults the previous input checks on a failed edit. Managed `DraftFaces.cs` checks material and shell orientation after immutable replacement. `DraftFacesTests` covers invalid inputs and cancellation. General defective-body acceptance remains open. |
| #35100 | `offset/construction/bernstein.rs` shares tensor evaluations across the 7 × 7 trial grid. The distance and second-difference tests retain their roles. `BSplineSurface.CertifiedNormalOffset.cs` uses adaptive intervals for `TryFitNormalOffset`. See `TryFitNormalOffsetTests`. |

### Wave 2E3 — section bounds, directional extrema and drawing geometry

The frozen Release build completed in 00:01:22.8092044.
The targeted run passed **323/323** with zero skips
and 0 pending rechecks. Wall time was
00:00:21.1103332.
The candidate ID is
`EB07144484E344EF13EC01598C2DA3301CC9742AB77C02D00C8F82EFA4BED294`. The targeted report SHA-256 is
`DF7EAEFE5B5BAB16EF278BCF4DD14011761CF742F3310990E127A2D5C5FA0995`.

The 2E2 filter passed 271/274. The continued spline peak differed by
1.4901161193847656e-8 in position. The cone and torus controls each lost a
real section. All three named cases passed on 2E3 with their original bounds.

**N2.** Following the original controls through the child splits in
`solidcore-ssi/src/patches/intersect.rs` and the sweeps in
`solidcore-ssi/src/patches/trace2d.rs`, `TryTraceImplicitCell` checks the
closed solver rectangle for each regular section. The nominal sweep may
drift on translation. At a 0.2 cut on the cone, the nominal middle station
missed the authored sheet by 0.03176 along X. The enclosing cell retained
the real crossing. At 0.19 a genuine early section can coexist with a
rounded late crossing. The late child is separated from both a plane and
a cylinder, even after interchanging the chart axes. The 0.2 model-distance
control retains both. Branches sharing a single cell and tangencies remain open.
`RecursiveSplineBranchSourceParityTests` 8/8 and
`SplineSectionSourceSeparationTests` 12/12.

**Q1.** The stationary search in `curve/curve/turning.rs` and
`curve/curve/p9.rs::add_perpendicular_points` supplies extrema for the
face boundary query. `CurveDirectionalEnds` evaluates bounded open
conics, lifted surface traces, regular spline offsets, projective curves
and exact spline images of volume curves. The two limits at a corner
are separate candidates. When projection rounds to a tie, a stationary
witness inside the derivative bracket precedes the two bracket ends.
The internal continuation controls exercise both end spans, uncertain
weights and pole refusal. Imported spline trims still require their
ordinary authored domain. Wave 2E4 follows up on stored UV charts and reversed offsets.
`FaceBoundaryEndsTests` 17/17.

**Drawing geometry at the host boundary.** The upstream KiCad reader and the sheet
session supply coordinates. The managed tests exercise the reusable geometry.

| Pinned source and witness | Managed operations and Release evidence |
| --- | --- |
| `cad-geom/src/annotation.rs`, four authored frame, table and aligned-dimension fixtures | `AnnotationTextFrame.Anchor`, `AnnotationLayout.TableLines` and `DimensionLines` preserve mirrored margins, Y-down rotation, merged headers, ordered extensions and arrow direction. `AnnotationLayoutParityTests` 6/6. |
| `drawing_break/mod.rs::keeps_direction`, `placed.rs` and SolidCraft `drawing_break_tests.rs::mitred_rail` | `DrawingBreakMap` maps each end at its own station. The 60–140 cut preserves 45° and 135° on the rail. The 170–190 cut turns the mitre. Placed endpoints, projected gaps, deleted ends, the 1e-9 length and sine thresholds, refusal and the 64-band limit are covered. `DrawingBreakDirectionParityTests` 7/7. |
| `cad-geom/src/path.rs::DashPhase` and `drawing_view_lines.rs` | `DrawingDashPath.TryAdvance` consumes lengths in stroke order. The 80- and 200-piece lines and measured tee joint cover carried phase, a shared grid cell, visibility resets and invalid inputs. `DrawingDashPathParityTests` 9/9. |
| `cad-geom/src/torus_view.rs`, three tube, circle and identity fixtures | `DrawingRadiusDimension` checks a usable view direction, retains centre order and tests both radii and the unoriented torus axis. `DrawingRadiusDimensionParityTests` 5/5. |

**T1 audit #34910.** `surface/normal_cone.rs::square_plane_and_cylinder`
bounds all normals before opening the trace. The two normal directions, reversed
normal, 0.019999 and 0.02 radian leans, unavailable hull, cancellation,
invalid domain and the 30° ellipse fallback exercise
`SurfaceNormalCones.GetIntersectionCrossingReach`.
`NormalConeCrossingParityTests` 5/5 and `SurfaceNormalConeTests` 23/23.
The seam strip and point strip callers still need Boolean integration evidence.

Of 303 behavior candidates, 37 have targeted evidence and one has a reviewed host-only disposition. The 265 open behaviors include 11 partial cases. The 72 audit entries have 53 reviewed and 9 partial dispositions. All 13 host boundaries now have a disposition for reusable geometry.

### Wave 2E4 — section cuts, continued charts and support separation

The frozen Release build completed in 00:03:21.0641037.
**454/454** targeted tests passed in 43.841 seconds of TUnit time
(00:00:44.8073065 wall time).
The receipt records zero skips and zero pending full-suite rechecks at freeze time.
The candidate ID is
`7C91D9F47AB348FF9E3DF286573803A7F12B60C0ABB5DAAAF452BCD84B228906`. The targeted report SHA-256 is
`AC46B20DD3A92B0B0F25192AD9A97E130A41BE593809BD596E1D2506C1C13B75`.

| Upstream | Public entry point, evidence and scope |
| --- | --- |
| M2 #19405 | `DrawingSectionView.Create` follows `drawing/cutting_line.rs` for a full cut and a square half cut. `GetKeptLoop` preserves the arrow side on the eight occupancy counts on a 40 × 40 grid. The 40 × 20 × 20 block retains 12,000 cubic millimetres in the half-view control. `IsCutFace` and `Hatch` compare visible legs, the open bore, clear paper spacing, thin material and shared phase from `drawing_view_hatch.rs`. `DrawingSectionViewParityTests` 9/9, `PlanarHatchingTests` 12/12. The caller still provides the cut material faces. Boolean ownership and projected trim recovery remain open. |
| Q1 #33269 | `BrepOperations.GetFaceBoundaryEnds` evaluates stored UV on the original support as in `curve/crv_on_surf.rs`. The raw parabola reaches Z=1.5 and the authored extended chart clips to Z=1.25. The reversed and retrimmed offset uses its source interval and keeps both limits of the reflected corner as in `offset_curve.rs`. `FaceBoundaryEndsTests` 22/22. |
| Audit #32534 | `TryGetTightBounds` separates the two opposite 1% trims of the radius-38 circle in `curve/curve/p6.rs`. All 17 stations on each trim and on the whole circle stay enclosed. `TrimmedArcBoundsParityTests` 1/1, `TryGetTightBoundsTests` 15/15. The trimmed managed bound already served this public query. |
| Audit #33318 | `BSplineSurface.CoverCoincidentSurface` adapts `surface/surface/p3.rs::analytic_far_from` before chart extension. The midpoint must miss the entire exact support by more than the larger of 1000 coverage tolerances and ten model tolerances. Tangent tube and plane, both operand orders, exact subdomain and strict refusal limits pass in `TangentPlaneRoundParityTests` 4/4, `CoincidentSurfaceCoverTests` 9/9 and `PeriodicSurfaceCoverTests` 10/10. The guard defers cones and uncertain identifications to the existing proof. |

Across 303 behavior entries, 37 have targeted proof, one belongs to the host and
265 remain open, including 12 partial entries. The 72 audits have 55 reviewed,
8 partial and 9 pending entries. All 13 host-boundary decisions are recorded.

### Wave 2E5–2E7 — selected drawing lines, cylinder contacts and offset reach

The 2E1 frozen full run passed 18,570 of 18,578 in 01:02:14.3872097.
The eight failures comprised one cone apex and seven split prisms.
The chronological 2E2–2E6 receipt replay matches the cone case to its
2E5 pass and all seven prism cases to 2E6 passes. Each match uses the
same TUnit case ID and a later SHA-256-bound candidate and report.

| Frozen candidate | Build | Targeted wall time | Result |
| --- | ---: | ---: | --- |
| 2E5 | 00:04:00.9629915 | 00:01:24.4010427 | 664/673. Seven split prism and two near-seam cases failed. |
| 2E6 | 00:01:27.3255967 | 00:00:38.4100929 | 676/678. Both near-seam cases still failed. |
| 2E7 | 00:00:44.8902208 | 00:00:38.8998475 | **704/704** in Release with zero skips and zero pending rechecks. |

The 2E7 candidate ID is
`3B39D58908B8E213366D5C0CE46C906E06CE335D989F44E58B269CEB38664DAE`.
The targeted report SHA-256 is
`DDAEAEA43E0F360E6885BAB43F3A0EF0431263E46BBE950DF564F4545A371CCA`.
Full-suite verification of 2E7 is tracked separately.

| Upstream | Scope and evidence |
| --- | --- |
| M2 #33425 | `OrthographicScene.Project` preserves occluders and earlier coincident owners when omitting lines. `OrthographicLineSelectionParityTests` compares all 128 masks on seven placements to the complete drawing. Additional native viewing directions and the dense crossing budget remain open. |
| M2 #33538 | `hlr.rs::contact_splits` and `nearest_param` locate the generator endpoints in edge parameters. `DrawingCylinderRimParityTests` compares the four corner views from `engine/src/cmd/drawing_view_tests.rs`, two near-seam views, placed sector and incident 3D ownership. A projected tolerance overlap near a true contact must also survive the tighter projection check. |
| Audit #31084 | `CoaxialRimReachParityTests` exercises `GetLocalOffsetReach` for the whole rim and trimmed arcs, either face order and the apex, displaced and tilted controls. The Bernstein bound applies only to a transverse cap and a certified coaxial rim. |
| Q1 #33269 | `FaceBoundaryEndsTests` adds positive rational projected and offset curves, reversed clips, continued charts and extrema beyond the first turn. |
| N2 #32774, #31553 | `NearCoincidentLoftParityTests` covers the dense zigzag knot and a mismatch between probes. The exact grid remains the fallback. General loft joins remain open. |
| Full-suite rechecks | `SurfaceFoldCertificateTests` bounds roundoff in the stored cone angle at the apex. `ShellTests` joins straight shoulders before matching support origins on the two surviving cavities, following `consumed.rs::bridge_cut`. |

Of 303 behavior candidates, 38 have targeted proof and one belongs to the host.
The 264 open candidates include 13 partial entries. Of 72 audits, 56 are reviewed,
7 partial and 9 pending. All 13 host-boundary decisions are recorded.

### Wave 2E8–2E10 — ruled walls, drawing work and loop orientation

The 2E8 assembly passed 276 of 277 targeted cases. The 400-span contact
at a positive offset of 10⁻⁹ failed when the fitted upper cap tilted by
5.84 × 10⁻¹⁷. Wave 2E9 passed that same case and all three extra loft
controls. Of its 334 targeted cases, 332 passed. The torus chart and the
portable sphere sheet failed in the new mid-surface tests. Wave 2E10 passed all **393/393**,
including both cases and the original 400-span join. A phase-independent
torus chart determines orientation while the authored chart supplies the
contact point. Two opposite uses of the complete sphere or torus bound
the exterior and a void. The record round trip reports zero solid regions.

| Frozen batch | Release build | Targeted wall time | Passed / run | SHA-256 of the TUnit report |
| --- | --- | --- | --- | --- |
| 2E8 | 00:03:39.2889821 | 00:00:59.0875977 | 276/277 | `217CEB6B10F3166F391260C44498D561ACE1EB1D7F51C01993D2E98C27ADB6F0` |
| 2E9 | 00:03:02.7546402 | 00:02:05.5461357 | 332/334 | `E48397D5A0F900CDB758E1F3427885CC05595D7ECCBB4713F8DAF2F934D8C5C0` |
| 2E10 | 00:02:11.0006902 | 00:01:57.9811725 | 393/393 | `03E416FA39920238F26F00BBD84BA5C7AB63C4DEA63CB544EC512662C966B554` |

The frozen 2E10 candidate ID is `5491CB4E13751CBF048EA4A3176864D78B744D0810902E790B587C2044C820D2`. All targeted cases passed with 0 skips. The 2E7 full suite later passed 18,674/18,674. See wave 2E19. All rechecks known when 2E10 was frozen were included.

| Upstream | Managed entry and checks |
| --- | --- |
| N2 #32774 and audit #31553 | `Brep.Boolean` pairs complete opposing ruled graphs in `Brep.BooleanLoftContacts.cs`. All four boundary edges must agree. The fitted cap may deviate by at most one ulp of the local height and 1/64 of the zone, with every rim pole on the authored station. `BooleanLoftContactTests` checks a valid manifold, one region, volume 32 and planar exterior at 40 and 400 spans. Refusals include a shifted profile, a fold, a split and a crossing translated by 10⁷. `NearCoincidentLoftUnionControlsTests` and `NearCoincidentLoftParityTests` exercise knot probes and exact fallbacks. Rust `bspline_coincide.rs` checks surface predicates and work counts. No equivalent closed-body timing capture was found. |
| M2 #33425 and #33652 | `OrthographicScene.Project` shares one direction per definition, traces its supports with worker-local output and merges them in request order. `OrthographicParallelSilhouetteParityTests` exercises cancellation, repeated placements and track limits. `OrthographicLineSelectionParityTests` checks the native seven-body assembly in four views, plus all 128 masks in two kernel views including the zero-budget fallback. Exact spline crossings use a different work model than the native chord grid. |
| X3 audit #4512 | `Brep.GetAnalyticOffsetThickness` and `GetAnalyticOffsetRelation` measure analytic supports and bound drift. `CreateAnalyticWallMidSurface` reads the oriented foot and projects each face box separately onto the axis. `OffsetWallParityTests` checks both senses and closed sheet records. `GetOffsetSheetBound` fits an inward offset and certifies the aligned rectangular chart. `OffsetSheetBoundParityTests` includes swapped axes, taper, interior drift and offset labels. General rational targets and the native over-budget refinement fallback remain open. |
| Audit #35079 | `Brep.GetFaceLoopUvOrientation` first encloses the chord polygon plus the maximum signed hull contribution for each positive-weight Bezier piece. An uncertain sign returns to `UvLoopArea.TryEnclose`. `BezierLoopOrientationParityTests` covers an extreme endpoint weight, translated orientations, a thin annulus and cancellation. |
| Audit #33252 | `cad-geom/src/simple_region.rs::prism_proven` authorizes a validity shortcut for the straight, undrafted host extrusion in `kernel-solidcore/src/smlib_sweeps.rs`. `BrepPrimitives.CreateProfilePrism` validates the section and checks for a manifold with one solid. `PrismCertificateTests` checks caps and spanning walls. Timing and host caching are outside this disposition. |
| Audits #33999 and #34102 | `blend/foot_blend.rs` seeds the foot proof at a quarter of the smaller leg and uses `joint_pair_clears` only for strictly positive derivative alignment and reach below the strip margin. `WeldBeadSupportStripTests` covers trimmed supports. The full adjacent-face proof remains open. |
| Audit #33559 | `cad-geom/src/endpoint_incidence.rs` and `extrude.rs` move reusable geometry. `BrepPrimitives.GetSymmetricPrismIntervals` and `PlanarProfileTopology` cover the straight extrusion path. The length-based location in `DatumCurveQueries.GetPointAtFraction` needs a drawing-leader comparison. |
| Audit #4577 and #4740 | The two retest diffs touch 29 and 28 paths respectively. Keep the spline-plan, shell, rail and sweep changes open. The penetration caller in `solidcore-ops/src/contact.rs` is tracked under #33323. |

### Wave 2K3a–2K3c — spatial wire contacts

The headless Sketch suite passed 267/267 on 2K3a and 275/275 on 2K3b.
Both frozen test directories used the Geometry binary from the corresponding
2E8 and 2E9 candidates. The extra 15 cases exercise perpendicular and tangent
relations for resolved wires. They cover explicit contact operands in #32195.
See the [Sketch source and cases](../sketch/porting.md#spatial-wire-contacts).
Wave 2K3c passed 281/281 with the 2E10 kernel. Six added cases exercise
endpoint selection before the solve. The cumulative Sketch inventory remains open.

Across 303 behavior rows, 38 have targeted proof and one belongs to the host. The 264 open candidates include 15 partial entries. Among 72 audits, 58 have a reviewed disposition, 13 carry partial evidence and one is pending. All 13 host boundaries are reviewed.

### Wave 2E11–2E12 — stitch distance, wall proofs and authored arcs

| Frozen batch | Release build | Targeted wall time | Passed / run | TUnit SHA-256 |
| --- | --- | --- | --- | --- |
| 2E11 | 00:02:49.6623353 | 00:01:10.9808669 | 300/300 | `79239A22C50392BFB0BF3803EDBB01CB1AEA429113CA302AD666218463F5B7FD` |
| 2E12 | 00:01:18.6612265 | 00:00:07.9468847 | 120/120 | `5B45A024D1F1A8C96817F618D1C10166477828DFE29E297C9B1F9F58E8735360` |

Wave 2E12 candidate `7D8773E756B26D74D0400BF1CE737FE3C56D198C6DCE12EA073D63B00A8766E3` includes the five 2E11 source inputs. Both targeted receipts report zero skips. Full-suite outcomes are recorded separately.

| Pin and caller | Public path and verification boundary |
| --- | --- |
| Audit #32610 | In `heal/stitch/bounds.rs`, the report phase prepares each trim before entering its cell loop. `BrepStitcher.ClosureReport.cs` calls `TryBoundCorrespondenceGap`. The centered proof caches normalized poles per operand, starts with 32 cells, and limits refinement to 4,096 cells and 24 levels. A repeated full knot retains both limits. `StitchCorrespondenceReuseTests` compares 400 and 401 controls over [3,390]. The 10⁻⁸ shift is enclosed below 10⁻⁷ in either direction. Subtracting independent boxes formerly charged over six units of travel. The rational wave, open parameter range and discontinuity are controls. No timing equivalence is claimed. |
| X3 #4512 | `Brep.GetOffsetWallRelation` reports the proof with the thickness and its deviation bound. It tries the analytic relation, an exact basis match including normal sense, then a certified sheet fit. A failed retained-form check cannot earn an exact reading. `OffsetWallRelationParityTests` compares same, reversed and exchanged axes, both operation orders, unequal bases and internal drift. The spline fallback proves the whole chart within tolerance and can refuse a case passing nine native stations. Keep full wall identification open. |
| M2 #33652 | `ProjectedCurveTracks.FindCuts` prepares exact spline forms and hulls once per track. Cached deviations in `OrthographicSceneCoverage` support selection and coincidence. `OrthographicParallelSilhouetteParityTests` projects eight separated pairs, each a radius-1,000 arc of sweep 0.2 and the chord moved one unit outward. Both cuts survive inside the chord sag in serial and worker runs with a one-sided request. Work limits remain with #33425. |
| Audit #33559 | `Polyline3d.GetNearestLengthFraction` and `GetPointAtLengthFraction` match `cad-geom/src/polyline.rs` at `drawing/dimension.rs:907,2322`. The source point (12, 10, 5) lands halfway along the 10 + 30 path, at (10, 10, 0). `PolylineLeaderStationTests` covers a changed edge, repeated sites, first ties, clamped values and a distant initial projection. The caller resolves a single whole edge. Inputs require a finite representable total length. |
| K3 #32191 | `SpatialArcPlacement` reads an authored circle, arc or signed bulge in its object coordinates and keeps elevation through the world transform. `SpatialArcPlacementParityTests` checks the 1/64 axis switch, angle wrap, opposite split for a near-full turn, extrema on the actual sector, pivot placement and chord or collapse decisions. Comparison uses numeric tolerances for trigonometric functions. File decoding, entity flags, layers and the authored wire list still need integration evidence. |

Across 303 behavior rows, 39 had targeted proof and one belonged to the host. The 263 open candidates included 15 partial entries. Of the 72 audits, 59 are reviewed and 13 remain partial. All 13 host scope decisions are recorded.

### Wave 2E13–2E19 — helix placement, length certificates and contact depth

The earlier unfiltered **2E7** Release suite passed **18,674/18,674** in
01:01:50.9630144. There were zero failures, timeouts, cancellations, skips and
flaky results. It reran all 127 shell tests and all 28 fold certificates.
The post-run verification matched all 999 files. The report SHA-256 is
`F9DF8391D0B330B7F37FC6D62EEA9290158A2494F67CB749449F08CE09A5A66D`.
The following targeted candidates contain later changes.

| Frozen batch | Release build | Targeted wall time | Passed / run | TUnit SHA-256 |
| --- | --- | --- | --- | --- |
| 2E13 | 00:01:01.3450583 | 00:00:09.5079627 | 140/140 | `D805257A60B5D3FB517DDDAE8ABCA36331401D2BC478BE620843C2A3C1616659` |
| 2E14 | 00:00:59.2047379 | 00:00:09.8582241 | 188/193 | `2CE8A073ED2A18285E19226A1869EE9A146A7F39560F42767062434209CC3812` |
| 2E15 | 00:00:56.8579592 | 00:00:11.6148230 | 223/224 | `12F7DAA51DAB36417CB5B7BE2517DC79E7012CE3DFE7B9876FB9C49565E86AA7` |
| 2E16 | 00:00:48.7071425 | — | Build failed | — |
| 2E17 | 00:00:35.5388870 | 00:00:12.4796516 | 325/326 | `7A97A9CE2B5E813A7A2AD0556B6987783E5262927FA4D4F40CC3E7666E276AB7` |
| 2E18 | 00:00:57.4966049 | — | Build failed | — |
| 2E19 | 00:00:51.8445120 | 00:00:16.0977885 | 385/385 | `6513E35D94780742FB541489341475AD6D4ACA5EF6BE01057D7B20888712BC36` |

The 2E19 candidate is `367CAD9CC52B62CAF9ABCE75F92DC2A951194339E7335C6DFAA3EE3333C3F71F`. The targeted report has zero skips. All known full-suite rechecks have matching frozen evidence. Wave 2E14 exposed an axis reset in the normalizer. Wave 2E15 passed all 14 helix examples and exposed the old chain refusal. Wave 2E16 stopped on a test type name. Wave 2E17 showed that carried rounding was still too small. Wave 2E18 stopped on duplicate capture of the work allowance. Wave 2E19 reruns the entire affected filter.

| Behavior | Upstream and managed evidence |
| --- | --- |
| M2 #33425 | `OrthographicScene.Project` checks the 50,000,000 crossing-grid entries and 500,000,000 candidate visits from `solidcore-hlr/src/hlr.rs::crossings_past_of` before visibility rays on straight scenes. `OrthographicChordWorkTests` uses two stacks of 250 rotated plates, full and selected output, a shifted camera, a repeated diagonal and a fine-cell control. Lines with sampled deviation or mixed curved geometry do not establish the same grid. The 50,000,000 hit limit remains open. |
| Audit #33559 | `DrawingLineConsolidation.MergeFamilyLines` ports `cad-geom/src/endpoint_incidence.rs` and `doc/src/project.rs::merge_family_lines` on resolved projected geometry. Count distinct incident pieces within the inclusive radius at each original site. Continue only through two-valent forward collinear sites. `DrawingLineConsolidationParityTests` recovers 2,404 edges from 4,808 pieces. Corners, retraces, arcs, first-piece order and a nontransitive cluster are controls. The signed face and unsigned axis cutoffs use a raw dot product. |
| K3 #33821 | `Brep.PlaceHelix` and `HelixPlacement.Place` use `cad-geom/src/helix.rs::place_helix` and `doc/src/project.rs::helix_on_face`. They read a complete rectangular cylinder or cone chart, snap in the selected direction and retain the signed axis toward the chosen station. `BSplineCurve.FitHelixSegment` increases the span count past the initial 994 following `nurbs/b_spline_curve_n_lib.rs::create_helix_segment`. `HelixPlacementParityTests` exercises 15, 60, 124 and 124.25 turns. The operation limit is 124. A placement can succeed while its fit refuses. |
| K3 station | `CurveLength.Certified.cs` intersects its enclosure with the interval speed integral of `curve/length_bound/simpson.rs`. The fourth Taylor term divided by 120 encloses the remainder. Subdivision tracks reducible width and retains the homogeneous coordinate and weight error of each source span. The width search keeps its existing control-polygon fallback and incremental sums. The native implementation uses a tangent-cone fallback and sums every 64 splits. Threshold decisions retain the geometric certificate. `DatumCurveQueries.GetPointAtFraction` and `DatumConstruction.PlaneFromNormal` provide a station and a frame. Long-chart construction and the threshold work limit are separate controls. |
| Stitch orientation | `BrepStitcher.TrimmedSurfaceOrientation.cs` follows the oblique vote in `topology/brep/p3.rs`. A frozen probe on 2E14 inverted the two narrow-sheet decisions because normalization cleared its own input. `StitchObliqueRayParityTests` checks aligned and shifted targets, an isolated sheet and both sphere controls. |
| Q2 #33323 | `GetPenetrationDepth` encloses the greatest depth of a boundary in the opposite material, taking both directions. Coincident cubes give zero while a centered two-unit cube inside a ten-unit cube gives four. `PenetrationDepthParityTests` compares the transformed cube, unit sphere, coaxial and refusal cases from `query/contact.rs::penetration`, `solidcore-ops/src/contact.rs` and `tests/contact_between_bodies.rs`. Only certified analytic and supporting-slab cases claim tight answers. Curved subdivision and exact fuel parity are pending. |

The active chain-length regression follows
`geom/datum/curve/tests.rs:707–740`. At the older 10⁻⁹ request, the line from
(−40, 0, 0) and the symmetric cubic now have a certified 75% station. At 10⁻¹⁰
the public call must return `LengthBelowFloor`, quote the requested tolerance
and report a larger bound. `CurveDatumTests` checks the carried width before
the local solve and compares the accepted point to an independent integral.
The saved `curve_datums.solidcore.json` records the historical 10⁻⁹ refusal.
The capture program now asks for the fixed revision's 10⁻¹⁰ refusal. This
wave used the pinned source and the independent integral for that case.

Across 303 behavior rows, 39 have targeted proof and one belongs to the host.
The 263 open candidates include 17 partial entries. Of 72 audits, 59 are
reviewed and 13 remain partial. All 13 host boundaries have decisions.

### Wave 2E20–2E23 — spline surface edits and directed depth

**2E19 integration evidence.** Sketch passed 281/281 against the frozen
Geometry library. The Sketch build followed the commit, which changed the
binary's embedded revision. The verifier populated a separate Sketch input
folder with the frozen 2E19 library before binding and checking its manifest.
The 2E19 unfiltered Geometry run exposed the 124-turn spiral regression.
The fixed `nurbs/spiral.rs::approx_spiral` still uses 1,000 − 6 spans as
the adaptive limit. Only `b_spline_curve_n_lib.rs::create_helix_segment`
refines past this threshold. The portable `ApproximateSpiralTests` fixture
requires 997 controls, 995 actual sites, the original midpoint deviation
and endpoint jets. Its recorded reported count includes a rejected doubling.

2E20 exposed six chart routing refusals on the new prism group. 2E21 passed all seven corner controls, including the three convex cases.

The three 2E21 failures came from two field replay controls and the
partly completed seam removal. Replay on a reversed sheet now tests
the original UV chart and the opposite first side. A refined target can
already hold a coarser displacement. A finer field moving a boundary
on a coarse target would change the grid, so the face operation refuses
it. For the quadratic seam the left recovered control is 1.000002.
Only the right receives the average, 1.000001. Both saved controls survive
the rejected row. Their joint value is 1.0000015. The revised checks cover
both rows, the accepted first pass, and the remaining knot vector.

| Case | Pinned source, public entry and checks |
| --- | --- |
| #33811 transverse knots | `nurbs/srf_tool/p3.rs::join` and `p2.rs::remove_conditional_rows` map to `BSplineSurface.Join`. `SurfaceJoinParityTests` splits the pinned cubic-by-quadratic patch at .4 in U or .3 in V, inserts .5 on one transverse basis and .2 on the other, and compares both halves on an 11 by 11 grid within 1e-9. The inputs include a count refusal, mixed weights, translated domains, the homogeneous tolerance on a translated net and partial row retention. |
| #33814 planar fold | `topology/brep/sheet.rs::face_spline_sheet` and `solidcore-ops/tests/face_cvs.rs` map to `Brep.GetFaceControlSurface` and `CreateEditableControlSheet`. The first six prism cap probes stopped at the rectangle reader on 2E20. The new path recognizes trimmed affine supports and builds the patch from oriented edge uses. The patch must keep its orientation at 25 interior stations and at four corner probes inset by 1e-4. `CoonsCornerFoldParityTests` exercises both sides of the reflex limit and the small fold inside the inset. |
| #32569 boundary | `BSplineSurface.GetHeldBoundary` follows `nurbs/srf_rebuild.rs::held_row`. `SurfaceHeldBoundaryParityTests` compares the exact raised controls on all four sides, reserves exact slots before rounding, and checks knot ordering and multiplicity. |
| #32569 refit | `nurbs/srf_rebuild.rs::{refit,refit_certificate,exact_poles}` and `solidcore-ops/src/surface_cvs.rs::rebuild` map to `RefitUniform`, `RebuildUniform` and `RebuildSplineSheet`. `SurfaceRefitParityTests` uses the native nonunit bent patch, an exact pole, a 1e-170 gap, a one-ULP sample domain and the certificate size refusal. `SurfaceRebuildTests` checks the fifth archived refusal at a cap of one via the certified bound and accepts the same two-by-two fit at 100. The stored capture and reference source remain the original controls. `SurfaceConstrainedRefitParityTests` compares exact and elevated held rows, incompatible plans, shared knots, budget refusals and the final certified bound. Multi-face constraints remain open. |
| #33514 field | `nurbs/offset_field.rs` maps to `CreateOffsetField`, `SplineOffsetField.Apply` and `GetMovedSides`. `SplineOffsetFieldParityTests` compares normalized replay after retiming, refinement and elevation. It covers repeated selections, held rows, weighted supports, changing basis, exterior knots and endpoint station rounding. |
| #33534 face | `solidcore-ops/src/surface_cvs/field.rs` maps to `Brep.CreateFaceOffsetField`, `WithFaceOffsetField` and `BrepOperations.ApplyFaceOffsetField`. `SheetOffsetFieldParityTests` follows a side into an adjacent sheet, checks a cylinder cap and rejects displacements that would open a seam. |
| #33323 signed search | `query/contact.rs::{directed_penetration,signed_depth_at,point_trim_lower}` maps to `Brep.GetPenetrationDepth`. `PenetrationSearchParityTests` compares the torus inside a box against the diagonal inner equator, the disk center against a planar boundary, and a point beyond a circular trim. `PenetrationCylinderParityTests` covers a pin with other end stations, a lateral shift, a cap witness, an eccentric disk corner and conical taper. Both scans preserve outstanding upper bounds on exhaustion. Axial sample tightening uses a canonical cone or cylinder with certified cap stations and rational wall radii. A nonzero taper still needs a variable radial bound. Further curved support pruning and exact caller fuel accounting remain open. |

| Frozen run | Build | Targeted | Passed / run | TUnit report SHA-256 |
| --- | --- | --- | --- | --- |
| 2E20 | 00:03:15.8466262 | 00:00:04.4831973 | 71/77 | `1F2D08A3D671D87B4B5324B23F31C828B7B808C8913F0DD5792481DB9E9A0D3D` |
| 2E21 | 00:03:18.4129999 | 00:02:29.3224627 | 170/173 | `2B632928B951F2614823BEA4472EFE3C6B755C7668B491262D97A72A96D9110B` |
| 2E22 | 00:01:31.4257179 | 00:00:51.8893857 | 194/194 | `DEE0F8F4F3A9E9EA6819E85D9E53506C5F96262539CD8E276C839D24A529B845` |
| 2E23 | 00:01:03.8592228 | 00:00:08.9664055 | 207/207 | `7495904791772F14CA7E799DDA3A03DB24A920CBCA7AC4D4B3125954F360FB35` |

2E22 passed 194/194, including all three earlier failures. 2E23 passed 207/207 with zero skips under the broader filter. The 2E23 candidate is `17A0AAA71A2C7D475E727B1DE958BD561216CED686A9B0448B45DDA28665E211`. Both targeted receipts have zero pending rechecks. The full-suite receipt follows the spiral comparison below.

Sketch passed 281/281 on the exact 2E23 shared Geometry binary with SHA-256 `188F3ED75A780B4BDFE82B4CBE84308498EF186E9385ED974DEE9A07E4CF74ED`. Sketch report SHA-256 `5E65E9B133C412397DF9947BBDEE42F3B18463AFBF835D958A1E5C021287FEAA`.

The completed **2E19** unfiltered Geometry receipt reports **18777/18778**,
one failure, zero skips and a wall time of 00:52:05.8075034.
The failing case was `ApproximateSpiralTests.Should_match_native_sites_radial_deviation_and_endpoint_derivatives(limit, 2, 2, 124, True, 0, 1E-09)`.
Its exact arguments and assertion passed on the 2E23 frozen candidate.
The 2E19 unfiltered report SHA-256 is `8C45ABF63C1FC1A3B5C977DED79580606B7A74AF1F9EDE8687E84A4967953962`.

The 2E23 unfiltered Geometry Release suite passed **18849/18849** with zero skips and zero pending rechecks in 00:52:22.5983730. It includes the spiral case that failed in 2E19. The runner verified its frozen manifest before and after execution. TUnit report SHA-256 `D633928BA0F649B51BAAB5AB72D9649C7322F420B17BD090942A2204F42C79B1`.

### Wave 2E24–2E25 — row agreement across spline charts

`BSplineSurface.RefitSharedPatches` follows
`solidcore-ops/src/surface_cvs/edit.rs::{edit_faces,share_knots,agree_corners,held_kept}`.
Each patch contributes its own chart, spline space and immutable sides.
The aggregate limits apply independently to samples and certificate points.
The solver checks the budgets before fitting and again after carrying the
planned knots between charts. The first held member of a linked direction
supplies the exact knots. A second held member must agree exactly. The solver
agrees all corners before sharing rows and measuring each installed patch.
A failed tolerance returns the complete vector of final bounds and no patches.

The 2E24 targeted run passed 214/215. The reversed seam test inserted a
knot into a linear space and then requested a quadratic space with a simple
interior knot. Elevation of the source knot requires **two** slots. The
held-row refusal matches `nurbs/srf_rebuild.rs::held_row`. The 2E25
fixture preserves this source as a separate refusal. For the positive case
it elevates the plane first and then inserts the single authored knot one
ULP above 0.5. The assertions compare the entire fixed row and both
transferred parameter values exactly. The two other charts run in opposite
directions and use different varying axes. The remaining controls cover
a periodic seam, incompatible spaces, reversed cycles, held corners and
atomic refusal when one installed chart exceeds its bound.

The caller supplies paired full sides in topology order. Edge discovery,
trim tracing and installation of a group into a solid are open under #32569.

2E24 built in 00:02:29.7502354. Targeted Release took 00:00:35.1383058 and passed 214/215 with 0 skipped. Report SHA-256 `FD540BC5F7E97F3CE4E5B2C705FD42E146001B256879565E34B895A72EE2E8A6`.

2E25 built in 00:01:43.5337802. Targeted Release took 00:00:31.2986948 and passed 216/216 with 0 skipped. Report SHA-256 `10AD47ECBDAD1B0DB3FDE717166347C0BB0C9C4AC70B2A6E53C3DEC95CCB68E2`.

2E25 passed all nine patch-set controls. Its SHA-256 receipt records 0 pending rechecks. Geometry candidate `F86B79DDA643F5D27CA786B00B4E2A081F15BA61ACB4507147ADE8C5541D23AD`.

### Wave 2K4c — sketch circle identity, offset overrun and spatial edits

The cumulative Sketch comparison is tracked by behavior in
[Sketch porting](../sketch/porting.md#current-pin-offset-link-and-trim-cases).
The build for 2K4b refused six calls to internal point helpers. The
2K4c build uses the public coordinate arithmetic and tests both coordinates
for finiteness. Its full Sketch suite passed 300/300, including
`SketchShortLineOffsetParityTests` (8), `ProjectedCirclePartitionParityTests` (5)
and `SpatialWireTrimParityTests` (6). The source fixtures cover
`cad-geom/src/sketch.rs::{same_closed_arc_circle,line_copy}`,
`engine/src/cmd/sketch_modify.rs::without_overrun_lines`,
`sketch/src/link.rs::saved_circle_partition`, `sketch/src/offset.rs::refresh_analytic_offsets`
and `sketch/src/wire_modify.rs::remap_trim_constraints`.
The checks compare public curve addresses, remapped references, points,
refusals and rollback. Circle comparison uses one positional neighbor on
each side of every endpoint and a full CCW turn. Arc count must be two
through 512. Wire cuts operate on resolved interval endpoints.

These runs cover headless inputs. Linked feature lookup, the interactive
stop finder, adjacent-face following and the general spatial corner
construction still need caller evidence. The 2E23 full Geometry run is
recorded independently from the patch-set and Sketch candidates.

2K4c ran 300 tests with 0 skips against 2E25 Geometry SHA-256 `940F50ABC7C30F96D3F69C97FC1DE67A07D16A7B5237FF55294E19D68484B10C`. Its TUnit report SHA-256 is `6CE6DB9D038A9D6A582656182A43066D9F09789F318A78EB1722269B2671D388`.

Across 303 behavior candidates, 72 have targeted evidence and one is outside the managed scope. The remaining 230 include 22 partial items. There are 64 completed audit decisions and 8 partial audits, plus 13 host-side decisions.

### Wave 2E26 and 2K4e — assembled patches, trimmed windings and projection updates

These comparisons use the checked-in SolidCore revision and the surrounding
SolidCraft document and Sketch sources. They run through the public face
and constraint APIs with explicitly supplied face addresses.

| Case | Native contract and managed evidence | Remaining work |
| --- | --- | --- |
| N4 #32569 | `surface_cvs/edit.rs::edit_faces` and `surface_cvs.rs::splice_judged` → `Brep.RefitSplineFaces`. `FaceSharedRefitParityTests` uses single supports, held cubic rows, dissimilar chart speeds and reversed input order. The operation certifies the installed net, keeps face IDs and verifies the new edge lifts and the original outward solid check. Bounds are returned in request order even on a tolerance miss. | Complete authored clamped polynomial rectangles with regular edges only. Split supports, following an unselected patch and optional continuity guards remain open. |
| K3 #33821 | `doc/src/project.rs::helix_on_face`, `nurbs/b_spline_curve_n_lib.rs::create_helix_segment` and `kernel-solidcore/src/iso.rs::FaceTrims::ranges` → `Brep.PlaceHelix` with a picked point. `HelixSectionParityTests` selects different generatrices on a trimmed cylinder, follows a split in a transposed chart, and checks a rational cone in both radius orders. The projected pick selects the axial extent. The winding keeps its independent start angle. | Wave 2E89 accepts a saved pick and a list of named bodies. Persisting the link and supplying a current host snapshot remain host responsibilities. |
| K2 #32551 | `eval/outline/pieces.rs::interior_line_indexes` and `doc/src/project.rs::closed_by_silhouettes` → `PlanarOutline.GetInteriorLineIndices` and `SketchConstraintSolver.TryProjectCurvedFace`. `PlanarOutlineInteriorLinesParityTests` covers distinct interior hits, inclusive proximity, strict end clearance and the scan cap. `ProjectedCurvedFaceParityTests` takes the radius-40 cylinder from −30 to 100 degrees, updates the height from 10 to 16, drops the interior chord, and checks support identity after the silhouette completes the boundary. | Wave 2E89 adds exact arcs, circles and seam-only supports. Nonanalytic replay and chart coverage remain open. |

2E26 targeted Release passed 158/158 with 0 skips. Candidate SHA-256 `59B27334032FF042C80A4F247B08C748687D50BE05FB2CE8385CD7374EAE2AFD`, TUnit report SHA-256 `0C94EED4BB451FBF28435359FD0579E7A8527A15F5F572B653073FCB4E5D2C7B`. The initial 2K4d build tried to use an internal point predicate from Sketch. The next build checks all three public coordinates for finiteness and validates the projection frame. The unfiltered 2K4e Sketch suite passed 304/304 with 0 skips. Its Geometry SHA-256 is `FE17BE674600136876E29883F4F251A07E6A8E7A02BC4F10E273F01CB01B5FD7` and its report SHA-256 is `5572347F5874072E8A434B0900190C427AC66D7C13612EAC8831A2CE131A5BB6`.

The complete frozen Geometry Release suite on 2E26 passed **18871/18871** in 01:04:19.7787828 with zero skips and zero pending rechecks. Its report SHA-256 is `F5E76140171A536AC5FFBCEAE7877A9074D7CC2FC174F003ADF0FA187DE3663A`.

### Wave 2E27–2E32 — sheet reach, edge certificates and network failures

The source comparison follows the pinned kernel, operations and surface
construction code. The new examples call the managed APIs directly. They
retain the pin's units, refusal conditions and angle convention.

| Item | Source and public checks | Limit of this evidence |
| --- | --- | --- |
| N3 #32926 | `surface/extend.rs::Local::mirrored` overwrites the second control during the curvature solve. A quadratic with one span consumes no normalized reflection. At a requested length of 0.08 the frozen 2E26 public call succeeded for a zero leg and a 0.01 leg but returned `DistanceNotCertified` for a leg of 1e−180. `SurfaceCurvatureReachParityTests` uses the two end rows and the analytic midpoint polynomial as separate controls. `SurfaceExtensionDistanceParityTests` checks the cubic on two and ten rows. | Higher-degree rows that use the reflection still need a resolved direction or an exact point reflection. |
| N3 #33017 | `surface/extend/uniform.rs::rows_are_square_translates` checks proportional weights, homogeneous translations and orthogonality. The release filter covers unequal rates, one-ULP changes, a rational arc and scales that exceed the expansion range. `solidcore-ops/src/extend.rs::all_along` tries a surface offset and reports when only the midpoint construction succeeded. `SheetVariableTrimParityTests` compares both charts on a side with generator lengths 2 and 4. | The straight neighboring rails can reach different parameters. A curved neighboring geodesic, a trim that grows around multiple support sides and a shorter proven offset limit remain open. |
| N3 #32004 | `topology/brep/trim_extend/curved.rs::moved_edge_gap` and `query/curve_surface_gap.rs::bisected_surface_gap_bound` check the fitted edge between stations. `SheetExtensionWitnessParityTests` puts a narrow bump between all 65 checks, follows a straight offset and contrasts an open proof with an excess. | Coverage is limited to the recorded support, authored curve pieces and rectangular input trims. |
| N3 #31352 | `kernel-solidcore/src/surface_extend.rs::each_other` and `query/edge_turn.rs::past_corner` select the two free ends. `SheetCornerExtensionParityTests` checks both pick orders, equal heights and a shorter common seam with one exposed edge above it. | Three rectangular planar panels. The direct plane intersection covers this case. Curved joins and general sewing remain open. |
| N3 #31971 | `surface/ruled_strip.rs::ruling_angle` accepts both signed right angles and rounds an overshoot of at most 1e−12 radians. `eval/surface.rs::straight_square_to` consults V first. `PerpendicularStripParityTests` and `SheetExtensionStripParityTests` check angle, fold, translation and seam orientation. | One fixed translation at the 16 authored stations. The earlier `strip-parameters` capture records the old right-angle refusal. Its other controls keep their original inputs. Variable rulings and multi-edge sewing remain open. |
| N3 #34257 | `nurbs/network.rs::fit_failed` and `geom/spline_space.rs::error` associate a solve failure with its cause and target. `BoundaryNetworkFitFailureTests` separates a singular shared solve at 2e−8 spacing from a geometric refusal and a successful 2e−6 control. Both U and V section orders are exercised. | Shared fits have no input index. Ordered maps and cross-tangent attribution have source review. A current-pin captured single-curve refusal is still needed. |

`SurfaceFoldCertificateTests` and `SurfaceFoldAnalyticPinTests` check the
signed cone radius and absolute rounding envelope, the trigonometric
extrema of sphere and torus patches, and the uncertainty interval near a
pole. These checks address the local orientation certificate in
`surface/surface/fold_certificate.rs`. Contact with the source face is a separate
check. For #34728, `kernel-solidcraft/src/surface_extend.rs::crossing_verdict`
drives the decision on a single prismatic support. In
`SheetContinuationOverlapParityTests` the cubic hook at distance 3 has
clearance. At 10 a potential crossing stays unchecked because a complete
cut is unavailable. A transverse interior cut of two linear segments is
a refusal. General imprint construction remains open.

The initial 2E27 test build stopped at TUnitAssertions0005 on a comparison
of constants. The next build uses the public ruling-angle function at that
limit. The 2E28 filter then failed four cases. The swapped rational chart
has a transverse component of magnitude 4.44e−16 at its end. The zero-tilt
test now checks both an exact interior station and the endpoint residual.
The tolerance is unchanged. Two moved-edge fits and one near-limit arch
also exposed gaps in the support enclosure. A piece needs an enclosure on
each spline span it touches. The offset fixture checks the finished trim
and the rejection path separately.

2E29 fixed the station and the arch. Two trim cases remained. 2E30
proved the flat offset by enclosing derivatives on every touched knot
span. The narrow bump case still reached assembly. A line had been split
into twenty-one curves at knots inherited from its support. That changed
the offset solver's input and let interpolation follow the bump. The
native fixture supplies one line. The control-net check in 2E31 keeps
that line's parameter interval when all its poles follow the affine
clock at the Greville sites. It preserves real corners and unequal
weights. The hidden bump is still subject to the whole-piece bound.

For #31971, `kernel-solidcraft/src/surface_extend.rs::one_face` selects
`Continuation::Ruled` for the sheet's tangent option.
`SheetTangentRunParityTests` checks x = 2u and z = u² at the joint u = 1
and verifies that x − z stays at 1 beyond the joint. Direct calls to
the kernel spline continuation keep their reflected tangent mode.

2E31 passed the four previously failing checks. It also exposed three
regressions when the feature's straight tangent law was applied at the
kernel entry point. The native cylinder and spline cases require a
reflected continuation. The corner command must reject the low-level `Ruled`
option. 2E32 preserves both contracts. Use
`ExtendSheetFeature` for the command law and its return check.
A direct `ExtendSheet` call can use `Ruled` and request a return check
separately. Both paths exercise the same curved hook. The targeted run
includes all seven distinct earlier failures and checks their case names
and methods against the frozen reports.

| Candidate | Incremental Release build | Targeted execution | Passed | TUnit report SHA-256 |
| --- | --- | --- | --- | --- |
| 2E28 | 00:02:07.3448897 | 00:08:30.3856854 | 304/308 | `6F866B4FE92E0B20E8340D87ECBB4F477ADF6E48876FE93793848E152935DD50` |
| 2E29 | 00:01:45.0716180 | 00:07:58.6877802 | 349/351 | `5CCFD465C8D30C6E9FD20EDDB02779A34AFE0B397740B0DE16586BDCD0BF422C` |
| 2E30 | 00:02:06.1701938 | 00:09:54.6126431 | 363/364 | `504678FFFE0B2BA30ECA8A25C360B85474A7010B9DC54C2AE5F85958ABFE85DC` |
| 2E31 | 00:02:54.0651910 | 00:00:55.0085486 | 371/374 | `15876F349129D4515A4FA65A6B5BD57C6F5694E5FADCF4BE5EABABD3C3E8FA2C` |
| 2E32 | 00:01:08.3062766 | 00:00:46.4747993 | 374/374 | `AEECB1C9463AB1B47BBB3AC2E3FC9A9180BC803E56769717B94EE8C3AC8B1CFB` |

2E32 passed 374/374 with zero skips and zero pending rechecks. Candidate SHA-256 `660503E045CBF951D7528A31BC9D6113619648DBE29B34184AF15B3229C23416`. The unfiltered 2K5b Sketch suite passed 304/304 with the same Geometry assembly. Its shared assembly SHA-256 is `A8AA188F70A76D7248B2624083C1DDF64880317177052751AD52EBC7E796A3D7` and its report SHA-256 is `C064E288555AFD2B2CB9D9F8A55FC718666E2FA89023014055B2A445F0B383C6`.

### Wave 2E33–2E37 — face editing, offsets and cage controls

The native checks use the tests and algorithms at the checked-in revision.
No new Rust build ran. The authored tests supply the input data and the
expected coordinates, topology and refusals. The extra control nets below
exercise branches beyond the saved examples.

| Item | Pinned behavior and public replay | Limits |
| --- | --- | --- |
| N3 #31352 | `kernel-solidcore/src/surface_extend.rs::{bitten_plate,each_other}` → `Brep.ExtendSheetCorner`. At 2E32 both pick orders refused before fitting. `SheetCornerExtensionParityTests` verifies that the base still has area 400 − 6.25π, an exact radius-5 arc and its original chart after sewing. Both orders have 11 edges and 9 vertices. | One planar outer loop and two rectangular strips on adjacent orthogonal rails. |
| N4 #33514 | `nurbs/offset_field.rs::OffsetField::apply` calls `nurbs/srf_tool/p1.rs::insert_knots`. At 2E32 the quadratic [0…7] replay refused a second copy of 2 or 5. The low-end blend gives x = 0.5, the high-end blend gives x = 3.5. `OffsetFieldExteriorParityTests` covers U and V and both replay orders. It also inserts 0.5 three times on the unit quadratic and checks the jump from either side. | A new station below 2 or above 5 fails on this chart. The public knot editor still enforces its ordinary multiplicity limit. Weighted replay requires the matching net. |
| N4 #33534 | `solidcore-ops/tests/face_cvs.rs::an_edit_face_flattens_a_round_into_its_chamfer_and_the_ends_follow` uses a 2 × 3 × 4 box with a radius-0.5 front edge. `RoundOffsetFieldParityTests` holds both rails and checks the change from 24 − 0.5(1 − π/4) to 23.75. The six neighboring spline supports retain their controls, knots and weights. Radial uses and loop IDs survive. | Closed-body and trimmed-neighbor replay continued in 2E61–2E67. |
| N4 #35146 | `solidcore-ops/src/surface_cvs.rs::{face_surface_net,face_edit_net}` and `tests/analytic_cv_edit.rs` → `ReadFaceControlNet`, `CreateFaceOffsetField` and `WithFaceOffsetField`. `FaceControlNetReadParityTests` checks the point cap before seam analysis and edit refusals. `AnalyticEditFieldParityTests` follows a sphere edit onto a second radius, keeps both torus seams and raises all nine cone apex controls together. | The read is over managed snapshots and validated records. Caller-side decisions about explicit conversion and stale selections remain separate. |
| N4 #32569 | `solidcore-ops/tests/face_cvs.rs::a_wall_rebuilt_as_a_quadratic_keeps_its_caps_by_following` → `Brep.RefitSplineFaces`. At 2E32 the cubic profile on a height-2 extrusion refused at MinimumU. `RefitWallFollowerParityTests` holds the two linear rails and checks both planar caps against the new quadratic trims. | This wave covered affine followers. Split and curved follower checks follow in 2E61–2E67. |
| N5 #33964 | `solidcore-forms/src/form_cage/smooth.rs::smooth_points` → `FormControlCage3d.TrySmoothControls` and its portable operation. `FormCageSmoothingParityTests` and `PortableCageSmoothingTests` cover simultaneous updates, tangent projection, sharp runs, sparse output, weighted selections and budget refusals. | The caller supplies the selected levels, weights and creases. The document evaluator owns the level assignments and pinned control policy. |

| N5 #32523 | `solidcore-forms/src/form_cage/pull.rs::{first_guess,land,step,bracketed}` → `FormTargetPull.Land`. `FormTargetPullParityTests` covers signed distances, directed starts, grazing hits, step limits and output order. | The caller supplies target measurements. Body selection and proof of clearance across the edited surface remain open. |
| N5 #32745 | `solidcore-nurbs/src/tspline/tests.rs` → `TSplineSurface3d`. `TSplineCellParityTests` checks visible lines, local knots on short rows, cell splits and merges. `TSplineTensorParityTests` checks knot insertion and regular tensor conversion. | Body assembly and portable replay need separate comparison. |

At 2E32 the torus with radii 10 and 3 refused a unit Z move of the
seam pair (0, 2) and (8, 2). Its two seams meet at a single vertex.
The vertex-only bounds gave the volume integral a zero work tolerance.
`mass/enclosure.rs::Work::over_within` uses the body box. The managed
projection now uses the body box when the vertices have no extent.
The regression requires a finite positive volume certificate after the
edit. Shell orientation, interval bounds and closure checks still apply.

The 2E33 compile stopped at CS0136 because the floor loop reused two
endpoint names from the joint. 2E34 renamed the locals. The 2E35 test build stopped at CS0122 on private
enum aliases in the generated test attributes. 2E36 names the same enum
members directly. A separate check
of every adjacent spline chart in the round case compares the original
knots, controls and weights. Two unchanged planar supports gained a plane
descriptor on replay. Comparing that optional descriptor would miss
the original support on faces that lack it.

2E36 passed 223 of 224 cases. The failing example moved an interior
control and expected a cap to leave its plane. The column fit interpolates
both endpoints. 2E37 retains this input and checks both cap rows after
a successful fit. A separate cubic profile with x = 4t³ puts the fitted
edge at x = −1/384 outside the cap chart. The follower refuses this case
at both budgets. The two regressions replace the earlier assertion.

| Candidate | Incremental Release build | Targeted execution | Passed | TUnit report SHA-256 |
| --- | --- | --- | --- | --- |
| 2E34 | 00:02:18.2041603 | 00:02:13.0459820 | 246/246 | `2E916093DB37A83C3195CEC79432DD8BB655BCD678BF8053908E8D913EE96EC1` |
| 2E36 | 00:01:05.7932573 | 00:00:23.5670420 | 223/224 | `1A25122DDC3A63F11AE3A6C8E315F3B52D720679864093FA8DC55B52EAAE0113` |
| 2E37 | 00:04:35.3149130 | 00:00:26.8277772 | 253/253 | `B8E00AF4064B48D005DDD6413E106ADF75737C78C39EFB21BE6C4C6EADDEED43` |

2E37 passed 253/253 with zero skips and zero pending rechecks. Candidate SHA-256 7625A026E2F1CF51E948ADB9028EE1FC8E556C439875635739303FAF949EE3C3. The unfiltered 2K5d Sketch suite passed 304/304 with the same Geometry assembly. Its shared assembly SHA-256 is 90036EB66286EB96EA9FE870C5F44D78E91A566D6989C24E3CB7E3CFC01E7C64 and its report SHA-256 is A98CA9579EC46A2261E6FFEA5816A32FB6F8B5E3512FDD6E1679AE28311DAFFE.

### Wave 2E38–2E40 — T-spline sheets, circular edits and pull targets

The complete 2E32 suite passed 18,952/18,952 in 1h 04m 47s with zero
skips. Its frozen report and manifest were verified after execution.
The receipt replayed 2E33 through 2E38 in order before the 2E40 run.
The table below gives the elapsed build and execution times separately.

| Item | Pinned entry and managed witness | Remaining work |
| --- | --- | --- |
| N5 #32745 and audit #32744 | `tspline/extract.rs::bezier_elements` and `kernel-solidcore/src/tspline.rs::patch_faces` → `BrepPrimitives.CreateTSplineSheet`. `TSplineSheetParityTests` retains a rational 48-control chart. `TSplinePatchBodyParityTests` checks six faces with 18 edges and 13 vertices. Two short edges share a long side with opposite uses. A lifted cross gives 25 patches. At the moved junction the height is 3240/577. | Local charts require a certified lift for each edge use and valid topology. A spatial jump at a repeated knot is refused. General local line insertion remains open. |
| N5 #32745 | `doc/src/tspline_surface.rs::nearest_point` and `engine/src/cmd/surface_tspline.rs::move_points` → `TSplinePickParityTests`. The first visible control wins a rounded tie. The resolver refuses duplicate picks before editing. `PortableTSplineParityTests` and `TSplinePortableWeightTests` retain a T-junction through strict JSON. Completing the short row at (14, 1) gives weight 4 and position (2, 1.5, 2.5). | The portable record uses model coordinates. Feature placement, document bytes and history replay are separate contracts. |
| N5 #32327 | `cad-geom/src/cage_symmetry/pairing.rs` and `feature-forms/src/make_symmetric.rs` → `FormCircularSymmetry3d.Project` and `TryConstrain`. `FormCircularProjectionParityTests` shares a displaced column across eight sectors or restores it from a kept sector. `FormCircularSymmetryParityTests` checks cycle length, axis controls, partner order, constrained edits and invalid selections. | Quad controls with a caller-supplied axis. Host history and repeated edits through a hierarchy need comparison. |
| N5 #32523 | `engine/src/cmd/forms_prototype/pull.rs::Target` and `solidcore-ops/src/measure.rs` → `FormTargetPull.PrepareBody`. `FormBodyPullParityTests` checks signed sphere distances, a selected hidden slab, equal forward and reverse hits, grazing sheet contact and sparse output. | A face selection restricts the initial contact. The entire target supplies subsequent distances and crossing checks. Proving clearance on the limit surface remains open. |

The 2E38 single-span cubic test expected a control move of −1 on X
to succeed. The end basis values are 1/4, 7/12 and 1/6. The hidden
control takes 5/3 of the edge shift minus 2/3 of its neighbor's shift.
Row propagation moves control 7 by −5/3. Column propagation then
moves corner 15 by +10/9 past the 100,000-unit bound. The corrected
test checks that refusal and moves controls 6 and 10 together to keep
the corner at 100,000 − 5/3. The original test ID passed on 2E40.
The production coordinate limit stayed at the checked-in value.
The 2E39 build stopped at CS0019 in the edge ownership test. 2E40
reads the required edge ID directly and checks each trim against its edge.

| Candidate | Incremental Release build | Targeted execution | Passed | TUnit report SHA-256 |
| --- | --- | --- | --- | --- |
| 2E38 | 00:01:01.1705549 | 00:00:11.4762565 | 269/270 | `964A90DE0DBDF0D9C6FC9AF93DD156AE2A55C82F474DDD5CA783F0DD4708FA6B` |
| 2E40 | 00:00:20.8328775 | 00:00:08.5964108 | 291/291 | `E46971F93750D6860E874FCDDB22AC2188682FE08ED785F6F691A4B9C4C1C823` |

2E40 passed 291/291 with zero skips and zero pending rechecks. Frozen candidate SHA-256 33519B10B633802D90BBB29BC428209775EFA0EE9D8AD0453FECF56B2C02040C. The complete 2K5e Sketch run passed 304/304 with the same Geometry assembly. Shared SHA-256 18DA0A0AB76B1831D1D0527320333D019A1D0F04BD52243C4728745FF0004EA4. Sketch report SHA-256 23AA1A21982DDB0969C8FE3045D654387E721A4838D3946B7D88C43B0D145629. The 2E32 full report SHA-256 is BF614D2C1822D56DEB14EEE3E41751B91D9D58731BC1CC7144598EB2EF59C81B.

### Wave 2E41–2E45 — local cuts, cage edits and signed separation

The relocation audit for #32744 follows the Rust module at the recorded pin.
The six files under `solidcore-nurbs/src/tspline` contain five
implementation files and one test module. The table maps the 18 upstream
tests by subject to managed public calls. The fixtures reuse the recorded seeds and tolerances. These runs execute
the managed implementation against checked-in examples from the pin.
No new native binary was built.

| Rust source | Managed entry and comparison | Boundary |
| --- | --- | --- |
| `tspline/mesh.rs` and `mod.rs` | `TSplineSurface3d.GetLocalKnotIndices`, `EvaluateBlendingFunction` and `TryEvaluateNormal`. `TSplineSuitabilityParityTests` checks a horizontal ray [2, 5] and two crossing extensions [3, 7] and [2, 6] through (5, 4). `TSplineBasisParityTests` checks unit sums, finite differences, one-sided jets and the normal at a weighted junction. | A visible edge can pass an index site without a control. A valid cage can have intersecting analysis extensions. |
| `tspline/refine.rs` | `TSplineLocalRefinementParityTests` compares a through-cut with tensor knot insertion, resolves support and crossing conflicts and keeps the pre-existing crossing on an unsuitable input. `TSplineCutSeriesParityTests` replays the Rust stream starting at 42. Each of the 40 rational surfaces retains its domain and suitability after the 79 ordered cuts in total. The maximum displacement over 148,840 stations is below 1e−12. | The algorithm examines at most 4,194,304 records per repair and accepts up to 4,096 cuts. For a request with several invalid cuts, the U and V checks can surface a different first diagnostic. |
| `tspline/extract.rs` | `TSplineTensorParityTests` checks control order, hidden rows, clamping and tensor completion. `TSplineLocalRefinementParityTests` checks `GetBezierElements` on the short row (seed 5), a weighted tensor (seed 8, 15 elements) and two local cuts. Each patch has 49 sample comparisons. The total chart area and pointwise displacement agree within 1e−12. | Each chart pairs a unit patch with the original rectangle. Control storage uses V as the fast index for a B-spline patch and U for the editable mesh. |
| `tspline/cage.rs` and `tspline/tests.rs` | `TSplineCellParityTests` checks the flat frame, rim response, split, boundary propagation and rectangular merge. `TSplineHostileParityTests` covers bad weights, anchors, broken runs, hostile knots and nonfinite inputs. The B-spline constructor rejects malformed tensor controls. | `TSplineKernelGridParityTests` checks quintic frame positions, a 17 × 17 planar replay and one-cell merge refusal. `FromHomogeneous` keeps the supplied numerators. Saved cages use linear or cubic authoring limits. |
| N5 #33964 | `engine/src/cmd/forms_prototype.rs::smooth` and `feature-forms/src/smooth.rs::{branches,smooth_points}`. The selection and refined smoothing tests check partner weights, pinned corners and decayed crease branches. A lift of 3.2 at the center of a regular cage evaluates at 1.8. Its coarse neighbours give a new Z of 0.3. The immediate evaluator neighbours would give 1.2. | Callers provide the active nets and first steps along each authored edge. Evaluating an application hierarchy and fitting the edited surface back to it remain open. |
| N5 #32327 | `engine/src/forms_prototype/symmetry.rs::refine_symmetric` → `TryPlanFaceRefinement`. The circular refinement and crease tests check swapped chart axes, overlapping split requests, shared fixed points, a four-edge orbit and empty removal. | The plan addresses root quads. Reusing a split chart inside a live evaluator requires further work. |
| N5 #32523 | `engine/src/cmd/forms_prototype/pull.rs` and `solidcore-forms/src/form_clearance.rs`. `FormCircularPullParityTests` checks pick order, nearest leader, blocked contact and held partners. `LimitCellParityTests` and `FormPullClearanceParityTests` check regular and extraordinary rings, crease decay, signed side, work limits and control uncertainty. | The clearance proof takes complete planar rectangular supports. Other trims and curved targets can return an unproven result. The first control proposal still needs a surface fit and acceptance step. |

The relocation audit concerns the source move and its geometry contracts.
It has 18 corresponding managed witnesses. The managed record is in model
coordinates. Wave 2E48 below covers #32745 placement and replay of the editable geometry.

In 2E41 the sparse maximum-size chart was given a full final row of controls.
Only three columns reach that row. The same test on the 4,096 × 256 grid
now counts two full rows, 253 two-point rows and three top vertices,
or 8,701 controls. It checks the last knot indices 4,095 and 255.
One extra row still exceeds the grid limit.

In 2E42 the zero-offset cage touching the top face of a closed slab
returned `Unproven`. A tiny in-plane projection residual had been scaled
to unit length and the shadow walked sideways. SolidCore's
`form_clearance/target.rs` and `form_clearance.rs` use the same
`normalized` operation at both direction choices. It needs a finite
length strictly above 1e−9. The repair uses the original normal on a
coincident foot and keeps the shadow displacement, interval bounds
and material-side checks. The original signed-depth fixture passed.
2E43 stopped before freezing because the random-cut test file started
with an initialization message. 2E44 removed the stray line and retained
the original random sequence and tolerances.

| Candidate | Incremental Release build | Targeted execution | Passed | TUnit report SHA-256 |
| --- | --- | --- | --- | --- |
| 2E41 | 00:03:11.0261101 | 00:00:48.2485717 | 304/305 | `B5FEBE91BA67FCC0C260EC15EE85C7787DA007D96725651B509894F7D16C6E8B` |
| 2E42 | 00:02:38.1987061 | 00:00:52.1222473 | 341/342 | `5F25ADE5E7F4FECC70E29344D93450B8C844B710BB8D33757B825B886D66AA33` |
| 2E44 | 00:01:55.3536300 | 00:00:39.5226590 | 365/365 | `C178531CEB65CBDA30DDF9A7D025863D71B20A13BA1D7AA8617F84027FE98761` |
| 2E45 | 00:01:21.9664268 | 00:00:22.5154232 | 369/369 | `8962F0FF9F4EFCC2C9B21A1331A957F81B2D8B532647C9806C0DA77648FB2731` |

2E45 passed 369/369 with zero skips. Both failed case IDs replayed on 2E44 and 2E45. The receipt has zero pending rechecks. Frozen candidate SHA-256 038AF98EE24EBD115A8A977BCD30B37C8569D103D7B1777A38C306087F463688. The 2K5h unfiltered Sketch run passed 304/304 against the same Geometry assembly. Its Geometry SHA-256 is BA65BD3DDC2A6BE03716170EC12380DF07933813E224180D4EBBC16114E99245 and the Sketch report SHA-256 is 46D3EA1C321B09E2A680BE941D1AE79642B04E3AE94E8BFEBEE44CABE6C10B28.

### Wave 2E46–2E48 — placed T-splines, fitted edits and clearance correction

| Behavior | Managed checks against the pinned implementation | Boundary |
| --- | --- | --- |
| N5 #32745 | `doc/src/tspline_surface.rs::{local_spline,placed_spline,sheet}` and `engine/src/cmd/surface_tspline.rs::{create,net,move_points}`. `TSplineDefinitionParityTests` saves the frame with the editable cage, restores a 49-control grid, adds five controls and merges the four children back to the original definition. Invalid axes, weights, runs and dimensions fail before sheet reconstruction. | The record is the geometry payload for replay. The caller resolves the construction plane and the component transform. Command dispatch, session history and the upstream wire format are host contracts. |
| N5 #32745 | `TSplinePlacementParityTests`, `TSplinePlacedEditParityTests` and `TSplineWorldNetParityTests` check a centered 100 × 60 chart, the 9-unit control lift that produces a 4-unit surface lift, and a translated instance whose center is (85, 5, 10). The 4 × 4 visible net reports 49 points, 24 hidden controls, 40 visible segments and 16 cells. The split 120 × 120 sheet keeps its area and one face. | The feature frame and occurrence map are applied in order. Picks and edits start at authored controls. Sheet construction places the checked kernel controls. `TSplineAuthoredWeightParityTests` exercises the rounded tie at 0.05 when the stored point has X = 0.1 and weight 3. |
| N5 #33964 and #32523 | `engine/src/forms_prototype.rs::{set_surface_unconstrained,solve_response,surface_inverse}` and `feature-forms/src/matching.rs::evaluated_vertices`. `FormSurfaceResponseParityTests` lowers the center to the mean of four raised neighbours. It accepts a compatible displacement on the cube and rejects a conflicting request. `FormSurfaceInverseParityTests` tests independent unit moves in triples. | The solver fits selected controls on an ordinary base cage, with at most 256 moving points and four million target-triangle pairs. A compatible singular edit can still lack an inverse. Refined cages and coupled frozen controls need separate replay. |
| N5 #32327 | `engine/src/forms_prototype/symmetry.rs::refine_symmetric` and `feature-forms/src/hierarchy.rs::subdivide`. `FormCircularEditParityTests` follows a four-face orbit past retired slots, swaps the chart axes, checks the first station at a T-junction and counts every slot toward 10,000. | The logical picks and plan consume an existing evaluator chart. Rebuilding hierarchy state after topology changes remains open. |
| N5 #32523 | `solidcore-forms/src/form_clearance/{target,round,raise}.rs`. `FormCurvedClearanceParityTests` checks both material sides, the hole of a torus and a seven-level spherical comparison. `FormTargetPatchParityTests` compares rational spans in both directions. `FormRaiseSolverParityTests` exercises the nine native constraint systems. `FormClearanceRaiseParityTests` applies the proposed raises to a plate and a quadball, then runs the clearance proof again. | Complete canonical spheres and ring tori and complete rectangular positive-weight charts have separation checks. Arbitrary trims and general corrective edits remain open. Patch storage and extraction work have additional managed caps of 2²² controls and 2²⁶ operations. A successful search still requires a separate proof. |

In 2E46 the planar control test expected the whole limit net to stay
still. The limit mask rounds a corner, so its neighbours can slide on the
rim. Selecting only the center leaves it stationary. The same test now
checks both selections.

Two cases in 2E47 had treated a hidden cubic frame as one uniform span.
The first Greville station averages (−1, −1, 0), placing the corner at
(80, −75, −70) after the two transforms. A lift of 6 propagates by
5/3 per axis, giving 50/3 at the hidden corner. Both tests retain the
original picks and the surface assertions.

A third case supplied a rectangular parameter subdomain. The face
constructor had already extracted a complete chart. The new comparison
checks the restricted and original charts separately. The original
refusal case now uses a triangular trim and checks the cost of refusal.
In the fourth case the generic foot search ran out of subdivisions near
a sphere pole at (0.05, 0.05, 15). The radial solution requires a
complete sphere with a checked rational net and full face domain.
The exact center has no radial direction. The material classification
and the final signed witness use the original solid.

| Candidate | Incremental Release build | Targeted execution | Passed | TUnit report SHA-256 |
| --- | --- | --- | --- | --- |
| 2E46 | 00:07:07.5973847 | 00:00:52.3297983 | 381/382 | `2D32FBEA0FC342C4400DB6FD091199DA970D83835B3D74256F2B56CC8043DB89` |
| 2E47 | 00:06:21.9279837 | 00:01:18.3685560 | 405/409 | `716488B7C594928CBE2035E98EE294A97E034F6EF5C7C424D18E55916042A5B4` |
| 2E48 | 00:06:47.0007539 | 00:01:19.1962091 | 421/421 | `A162DC471823C884D2CCE541FDE8F3F7B73EE363F7B8D9119C80744DBDFB5851` |

The failing 2E46 case passed on 2E47 and 2E48. All four failing 2E47 IDs
passed on 2E48. The replays match the case ID, method and display name.
The targeted and full-suite results have separate fields. The 2E48
receipt has zero pending rechecks. No targeted case was skipped.

The frozen 2E48 assembly SHA-256 is `A4FE83EA05775388003C3F5FABD24877E24936849BB16187381FE9EC720EEB22`.
The 2K5k unfiltered Sketch suite passed **304/304** with zero skips.
Both suites loaded Geometry `4F4D39E1531CBDEE72EC91651F313E24D8B292B1BCB7864C731DBBCD944B82D9`.
Sketch report SHA-256 `4AEA7B4C1A14880AFBE2C6F5EE9A32D7DE38E1A2E8A686C3A18D0E01512BAD22`.

The 2E40 full suite passed 19058/19058 with zero skips.
Its report SHA-256 is `6E7E845BF558224147445F54C527C1223B7B111F42C284BD185132F63D706993`.

### Wave 2E49–2E55 — refined controls, circular face edits and pull verification

The hierarchy records local face IDs separately from the uniformly
subdivided mesh. A visible logical edge can span several evaluator edges.
Retiring a face keeps its ID reserved. A hidden control can influence the
limit surface without becoming selectable.

| Behavior | Pinned source and managed witness | Remaining scope |
| --- | --- | --- |
| N5 #32327 | `feature-forms/src/hierarchy.rs::{subdivide,raw_layout,with_evaluator}` and `engine/src/forms_prototype/symmetry.rs::refine_symmetric`. `FormLevelLayoutParityTests` checks ownership below T-junctions and holes. `FormCircularReplayParityTests` applies two quarter-turn plans to a 2×2 sheet, preserving face slots, authored details and a frozen center as the evaluator grows from 9 to 25 to 289 controls. `FormRefinedRebindParityTests` checks rotated faces, levels and sharpness after renumbering. | The ordinary hierarchy supports quad splits and deleted leaf slots. A split appends children in count and face order. The caller retains the root cage and split history for subsequent edits. |
| N5 #32327 | `engine/src/cmd/forms_prototype.rs::{make_circular_reads_axes_of_a_moved_component_where_they_are_shown,circular_symmetry_drives_creases_extrusion_and_refinement_around_the_axis}`. `FormPlacedRepeatParityTests` restores six moved stations after rotating the tube and translating it by (80, 20, 5). `FormCircularExtrusionParityTests` checks a 3 mm drag, 16 new controls, 16 walls, sharpness decay and the next four logical splits. | The caller resolves the line in model coordinates. The extrusion starts from a base quad net. Extrusion above a previous split and whole-cage scale still need replay. |
| N5 #32327 and #33964 | `engine/src/forms_prototype/freeze.rs::{freeze_points,check_frozen,held_response,kept_frozen}` and `feature-forms/src/hierarchy.rs::apply_sharpness`. `FormRefinedHoldParityTests` compares positions at the shallower common depth and follows explicit renumbering at evaluator depth. `FormRefinedCreaseParityTests` checks both stations of a mirrored crease, its four segments, inherited values and removal. | The caller supplies the matching control map for a replacement cage and any validated mirror correspondence. |
| N5 #33964 | `feature-forms/src/smooth.rs::smooth_points` and `engine/src/forms_prototype.rs::set_hierarchical`. `FormSmoothFitParityTests`, `FormLevelSmoothFitParityTests` and `FormRefinedResponseParityTests` check profile rims, a mirrored pair with unequal weights, limit-space selection and stationary coupled controls. The solve keeps coarse and fine edits on separate rows. | Mirror projection and frozen constraints have numerical witnesses. Circularly coupled and matched surface edits need further checks. |
| N5 #32523 | `engine/src/cmd/forms_prototype/pull.rs::{pull,place}`. `FormApplyPullParityTests` follows the original control normal from a displayed station. `FormProfilePullParityTests` locks the outside of a guide grid. `FormLevelPullParityTests` compares a free child with a frozen one. The latter receives a −10/3 displacement against the parent's contribution of 10/3. | The clearance result for profiles and hierarchical forms is `NotMeasured` with reason `FormKind`. A successful control edit alone cannot establish the requested offset. |
| N5 #32523 | `solidcore-forms/src/form_clearance/target.rs::{clip,clipped_gap,separated}` and `engine/src/cmd/forms_prototype/pull.rs::place`. `FormContourPullParityTests` checks disks, linear outlines and a diagonal cut. `FormPullFitParityTests` replays the final candidate, accounts for unchanged faces and rejects a crossing on a folded sheet. | The planar proof uses a verified disk or the outer hull of a linear rim on an affine chart. Holes and unsupported trim representations can still leave clearance undecided. |

The first layout incorrectly used two opposite corners to locate the
lower-left cell. A child whose chart turns by 90° or 270° has that cell
on the other diagonal. The replay takes the minimum of all four grid
addresses, matching the pinned layout. Two assertions also assumed the
wrong number of selectable stations and a skin edge spanning a split.
The fixtures now name all 17 exposed and eight hidden stations and check
the two directed skin segments against the coarse path.

The 2E53 surface-pick witness counted only two of four incident quads in
the axial sum. Their area vectors give a transverse ratio of 120/800.
The 5 − 2/3 rise therefore adds 0.65 to X. A separate plate witness
detected a one-ULP change on a frozen child. The projection now clamps
coordinates on a complete axis-aligned rectangular chart with verified
opposite sides. The regression retains exact equality for the frozen point.
Trimmed charts still require the face query.

| Candidate | Incremental Release build | Targeted execution | Passed | TUnit report SHA-256 |
| --- | --- | --- | --- | --- |
| 2E49 | 00:01:49.5722004 | 00:00:32.1878017 | 439/444 | `18B612445FFCF3938C971870B9C8E737D27F7191216DFE32E4DAAD1501FFBC5E` |
| 2E53 | 00:01:01.8248187 | 00:00:25.5942434 | 495/499 | `F6F9D44FB4A7F1B48AA725270BDD01946BDCCE661D302C05C6FDE9F8CC65279A` |
| 2E54 | 00:00:56.7160319 | 00:00:25.3447922 | 504/504 | `327E6789F4EF3277D436A7A60ADEFC736448FD01118E0D05FD8343E5635A0DE7` |
| 2E55 | 00:02:18.5325596 | 00:00:55.0548982 | 510/510 | `20E351783127B4BEE01E75ABF0530275932E72D84E10504FAC3B7805B5C90A6E` |

The three builds between 2E49 and 2E53 stopped before execution.
2E50 lacked the level landing test adapter. 2E51 needed the hold layout
reader. In 2E52 the circular picker passed the request before the symmetry
argument. 2E53 compiled the complete group and ran the original cases.

2E53 replayed the five 2E49 failures. Three passed and two remained.
2E54 replayed all seven distinct failed cases across 2E49 and 2E53.
All seven passed again in 2E55 with the same ID, method and display name.
The 2E55 targeted receipt lists zero pending rechecks and zero skips.

The frozen 2E55 assembly SHA-256 is `7414868A500E2B244951C4AAC0DA8D0519A2D5B9AA1AC2DD92E1B8B6B204EC94`.
The 2K5p unfiltered Sketch suite passed **304/304** with zero skips.
Both suites loaded Geometry `266331A3219F13C0642D01EB9A9C4D2A8343963389B2DDC30F4FE4B84F2A5C48`.
Sketch report SHA-256 `284679F43AB789D757B50C2DD30FCEF3E7678C2370B3F7DCE51206A47C731FB3`.

The 2E45 full suite passed 19129/19129 with zero skips.
Its report SHA-256 is `5ED2F061A5FB5D32247AE7778682C6FF83CFCEAE2C8A315FB30AB61874976093`.

### Wave 2E56–2E60 — sector edits, derived rims and round targets

A kept sector can erase an authored crease. The copy with the most kept
endpoints determines the value. Each missing crease contributes zero
before the largest value wins across ties. On the eight-sector tube,
keeping control 18 gives edge and corner values of 5 and 2. Control 22
clears both. Averaging all sectors gives 5 and 5.

| Behavior | Source and managed checks | Disposition |
| --- | --- | --- |
| N5 #32327 | `feature-forms/src/make_symmetric.rs::creases` and `engine/src/forms_prototype/placement.rs::{try_rigid,apply_affine}`. `FormRepeatedSharpnessParityTests` tests both endpoint scores. `FormCircularControlEditParityTests` displaces the first control by (2, 1, −3), moves a limit pick by +1.5 in Z and checks the station half a turn away. Moving all 289 stations by a rigid map takes the placement path before the response budget. | Verified for the managed quad-cage behavior together with the earlier sector correspondence, placed axis, cap extrusion and split cases. Uniform scale ×1.5 retains the map. Doubling X alone refuses the edit and preserves the saved source. |
| N5 #33964 | `engine/src/cmd/forms_prototype.rs::smooth`, `feature-forms/src/smooth.rs::smooth_points` and `hierarchy/trim_wall.rs::append_preview`. `FormCircularSmoothParityTests` and `FormCircularLevelSmoothParityTests` check a one-step partner weight update followed by a complete response solve. `FormTrimWallSmoothParityTests` replays the 20 mm sheet split at slot 5 with child 16 removed. The moving skin lowers the 4 mm bump to the previous four-neighbour mean. The two upper controls follow the foot by exactly 2 mm. Selecting only those two refuses a new row. | Matched outer openings need further comparison. The rim preview uses the original path stations. The caller owns final tessellation and attachment persistence. |
| N5 #32523 | `engine/src/cmd/forms_prototype/pull.rs::{pull,place}`. `FormCircularApplyParityTests` checks partner picks, the nearest admissible leader, the affected cells, the final offsets and the response budget after expansion. `FormProofTargetParityTests` checks full turns, disk boundaries and the two radii of a frustum. | Complete uncut charts must match the supported rational net. Unsupported sectors or cap charts return an unproven result. |

The managed projection takes the local cage and a resolved rotation axis.
Loading a malformed geometric correspondence fails before an edit can
change a control. Undo stacks, command transactions, named construction
features and component lookup remain host responsibilities. Extruding a
patch above existing authored splits depends on the separate hierarchy
topology workflow.

The smoothing response on an order-two opening sees the same quadratic
continuation in the displayed positions and in every response column.
`FormMatchedSmoothParityTests` follows the coefficients 7/9, −2/9 and
1/9 around the opening. Control 17 reaches Z = 13/3 before the solve.
The expanded preview budget and the number of authored columns are
checked separately.

`FormRefinedApplyParityTests` checks which visible controls receive a
proposal on a split chart and records the installed positions in the
model frame. `FormPullEvidenceParityTests` replays offsets across a sheet,
a folded channel, an L corner and two grazing directions. The partial
scope still includes general trim loops and charts whose round labels
lack a matching control net.

2E56 stopped at compilation when a local error bound shared a name with
the catch variable. 2E57 built the same cap checks after the variable was
renamed. Its R25 by 100 cylinder case had a 100-query budget. Of the 50
queries available for the current proof, 25 went to the coarse net, 12 to
an incomplete lower-bound sweep and 13 to the final walk. The 38 visited
cells supplied a distance of 25(√2 − 1) at (25, 25, 1). The incomplete
round leaves 50 queries reserved. The result is `Unproven` with `WorkLimit`.

On the same frozen binary, budgets of 128 and 256 also ran out before
a negative witness. At 1,000 the walk found (6.25, −12.5, 1), one
millimetre inside the bottom disk. The 2E58 regression keeps the original
100-query input, checks the reason and exact work counts and then verifies
the signed distance −1 and 792 unused queries for the larger budget.

| Candidate | Incremental Release build | Targeted execution | Passed | TUnit report SHA-256 |
| --- | --- | --- | --- | --- |
| 2E57 | 00:02:10.4785240 | 00:00:54.4581393 | 527/528 | `6284D33F657C0E472650BAF0E82C06D49716BB061EDD3711A65CC55D86BFDB1A` |
| 2E58 | 00:02:53.7256409 | 00:01:05.6828490 | 540/541 | `DE47908FE6EB3695868557B4311A1173744F0AACEE94E907007C7E0D8F7A0FAD` |
| 2E59 | 00:02:43.7100388 | 00:01:02.9891050 | 559/562 | `66E6AA280A2FCA5B4FE22C1D811CF1FB8398CD9B33F916C07075D54EC96E264D` |
| 2E60 | 00:00:41.2158185 | 00:00:30.3610762 | 562/562 | `EFDF5AEA2F38C11ED30A62DF756B4C5D299B4AA9969062DBAA20F26BFBE7832B` |

The 100-query offset case passed under its original ID on 2E58.
The only 2E58 failure came from a surface pick on the outer edge of a 2×2
panel. Both neighbours of that open boundary had height zero, giving
the station (4P + A + B)/6 at height zero. The interior mask on the
pinned four-span panel includes the centre at coefficient 4/36.
With the centre at 6, that gives 2/3. The solver follows the control
normal from a limit pick at X = 10 to X = 10.65 at Z = 5. The original
method ID, the 2/3 starting height, the displacement and all four fitted
copies were replayed. The targeted receipt records no pending rechecks.

Three 2E59 fixtures failed. The short opening used indices of a third
row after removing it. The 2E60 case retains the bottom cap and remaps
its hub to slot 16. A 289-quad panel with 68 rim stations is now authored
directly, allowing the 64-station guard to run before a pinned corner can
select the ordinary mask. The open cylinder uses the same 448 authored
and 512 extended quads. Three preview levels require 28,672 and 32,768
faces respectively against a 30,000-face ceiling.

The refined pull now checks two distinct budgets. At a 4×4 split and four
preview levels, the response for 31 controls costs 4,063,232 pairs. A
limit selection over all 46 visible positions costs 6,029,312 pairs.
Both requests produce picks before the work refusal. A 16×16 split
requires 1,048,576 child faces at that preview level. This third request
refuses before a plan is available. All three original methods retained
their test IDs and passed on 2E60.

The frozen 2E60 assembly SHA-256 is `9CA97A3697EEE8FA6E8D2A818BC0BA0A86A4E194F3FF272530B11F76B0D1218F`.
The 2K5s unfiltered Sketch suite passed **304/304** with zero skips.
Both suites loaded Geometry `58C23B424CAD7394B98A033650428C011AD62C2817C1702420B27AB5BAD3DCD5`.
Sketch report SHA-256 `751B8575214CDD58CFF92A65543EC9D5D543736E1E0AF4FAF7B4810EA24E4281`.

The earlier 2E45 full suite passed 19129/19129 with zero skips.
Its report SHA-256 is `5ED2F061A5FB5D32247AE7778682C6FF83CFCEAE2C8A315FB30AB61874976093`.

### Wave 2E61–2E67 — spline refits and replayed face offsets

A fit can meet the distance budget and still break a seam. On the tangent
panels in `solidcore-ops/tests/face_cvs.rs`, the coupled fit respects the
installed boundary and loses G1. A caller who requests continuity gets
the first failing edge and both angles. An accepted fit reports the old
and new net dimensions in request order, then the unique affected edges
in record order. The movement limit for a held row is zero. For a moving
edge it is the largest of its selected faces’ certified bounds.

| Item | Fixed source and managed observations | Scope |
| --- | --- | --- |
| N4 #32569 | `solidcore-ops/src/surface_cvs/edit.rs::{edit_faces,edge_orders,seam_orders}` and `face_cvs.rs::a_rebuild_that_breaks_a_tangent_seam_is_refused_under_keep`. `SurfaceRebuildFollowerParityTests` compares 33 stations, both halves of a closed support, and a G2→G1 loss on a parabola. `CrescentRefitParityTests` replays the inverted chord at tolerance 3. The smaller budget returns the bounds first. A quadratic wall with four spans preserves the outward solid. | `RefitSplineFacesWithContinuity` preserves the original measured order through G2. `FaceRefitReportParityTests` checks held, followed, free, joined and closed edges. The unguarded edit of two panels reports a 40.601° change in normals. |
| N4 #32569 | `surface_cvs/edit.rs::{hold,follows,unproved}`. `SplitBoundaryRefitParityTests` cuts the spatial clock at 0.625, checks both traversal directions, and holds the complete control row including its knot one ULP above 0.5. Simultaneous selection across a split, a split seam and a target too small to hold the row all refuse. | `CurvedRefitFollowerParityTests` moves the old quarter point by 0.16875 on a parabolic cylinder. The adjacent chart uses another clock. Its replacement trim must pass both a lift screen and the full edge proof. Tilting the neighbor off the new curve refuses before a deviation miss. |
| N4 #33514 | `nurbs/offset_field.rs::{from_moves,on_net,moved_points,apply,moved_sides}`. `AuthoredOffsetFieldParityTests` checks both axes of an open net with a full break. Replaying one field on new weights produces independent heights 3 and 5 at the same parameter. | These seven cases use algebraic values and the pinned source. `SplineOffsetFieldParityTests` also evaluates the vector field independently at 121 stations and tests one ULP across the movement limit at a repeated knot. Independent native measurements for these additional open charts are absent. |
| N4 #33534 | `solidcore-ops/src/surface_cvs/field.rs::{field_of_moves,field_face}` and `surface_cvs.rs::follow_and_splice`. `TrimmedOffsetFieldParityTests` holds a cropped neighbor through an interior displacement of 9/128. The same moving row is refused at the cropped support and lifts to 9/32 on the complete support. | `ClosedWallOffsetParityTests` compares the portable extrusion with `face_cvs.rs` at 49 parameter pairs per field. The top cap follows the crest from 1.5 to 1.875. Volume changes from 8.4 to 9.45. The bottom cap retains its record. The back wall retains its plane, edge IDs and ordered UV controls. |
| N4 #35146 | `surface_cvs.rs::{face_sheet,untrimmed_face}`, `topology/brep/sheet.rs::exact_form_sheet` and `topology/face/p1.rs::trim_boundary_rectangle`. `LiteralTrimControlNetParityTests` sends literal rational UV trims through the portable face record. | The analytic conversion identifies a constant positive weight on an affine edge of the natural box. A reversed seam keeps its active interval. A literal rational trim on an authored spline still reports a trimmed net. |

The 2E62 back-wall check originally compared serialized curve tags. The
fixed test compares the support plane, ordered edge IDs and every UV
control point. Rebuilding a straight trim can change a segment to a
linear spline with a different parameter interval. The bottom cap still
requires equality of the entire face and its loops.

2E63 compared every edge other than the crest by serialized value.
The field seeds the entire moving row, including its two fixed corners.
`surface_cvs.rs::splice_judged` installs the two uprights from their
new sheet. The 2E64 check preserves the original vertex IDs, their
positions, directed affine controls and radial uses. Untouched edges
retain their complete records. For the other 2E63 failure the refusal
now names the edge the fit cannot hold and the face that cannot follow.

The support record matters when a face changes. An authored spline on a
cropped rectangle cannot provide a complete control row, even when it
describes a plane. A plane record with the same loop accepts an in-plane
trim. In 2E64 the first version refused five calls involving disk caps
and round ends. Conic primitives and parallel rounds can store their caps
as affine charts. Recognizing the original incident wall and its
perpendicular end support restores these trims. The cylinder offset
operation keeps its own support recognition. An unselected cropped
spline beside an ordinary spline still refuses a changed side.

`AuthoredSupportOffsetParityTests` compares the authored and converted
charts of triangles and quadrilaterals. A spline with just part of
the chart in use retains the trimmed refusal. An explicit plane edits
its three or four sides through a Coons patch. Profile prisms create
their analytic caps with the planar record so that the convex and
folded-corner controls take that path through record round trips.

`RationalBoxControlNetParityTests` exercises positive-weight boundaries
with multiple controls. The UV path must stay on its natural side,
cover the complete interval in order and lift to the spatial edge on
its authored clock. The chart using a shared seam accepts matching
retiming on both occurrences. Changing only one side refuses the edit.
An authored spline uses the literal boundary gate. General curved trimming
and nonmonotone UV nets remain open.

A portable caller can use `BrepOperations.RefitSplineFaces` on a body
record. `PortableRefitReportParityTests` reverses the numbering of two
faces and their request order independently. The edge IDs, primary
radial uses and certified bounds remain associated with the same
geometric objects. Loss of continuity and excess deviation return
the proposed bounds without publishing a replacement body.

The 2E65 build stopped on TUnitAssertions0015. The replacement
checks the same face sense with `IsTrue()`.

Three 2E66 cases lost the certificate for the original seam clock. Interval division rounded
an endpoint past the last knot of the cylinder even though its exact
value was 8. The bounded and full seam cases use the original intrinsic
interval. At t = 1/4 the quadratic numerator gives V = 2. On the retimed
line, both seam uses must agree with Z = 16t/(1 + t). Retiming only one
of them leaves a gap on the other lip. The 2E67 candidate uses
the active interval on the original carrier
and bounds the composed rational numerator in each parameter box.
Both occurrences of the common edge are checked. The mismatched,
backtracking and off-side examples still require refusal.

| Candidate | Incremental Release build | Targeted execution | Passed | TUnit report SHA-256 |
| --- | --- | --- | --- | --- |
| 2E61 | 00:03:31.8903406 | 00:01:10.2803981 | 575/575 | `AC05841D50541BC45A69207248A88BA123E20A0F15096C235766BB92770CF66D` |
| 2E62 | 00:02:04.2402994 | 00:00:58.2752991 | 591/592 | `EE96C22BABBD1D1CE243F65F695776D4DA6AC060BE1526AC324ED953DEB24A4E` |
| 2E63 | 00:01:10.0577023 | 00:00:59.7384841 | 599/601 | `10348F912C5B0EDA5A3B6ED94FCC4251D8CBBBB9CCE755FC9DA8731EA80EE4D9` |
| 2E64 | 00:03:34.5573819 | 00:01:24.6618475 | 683/688 | `32459DA15BE914D852601EE0FC2759A838EEC0745741443087AA38C81306C3D1` |
| 2E65 | 00:01:59.0546907 | No run | Build failed | — |
| 2E66 | 00:01:05.2598291 | 00:00:48.7597393 | 928/931 | `26FABC6274F67B3D87F1D2BB215BAD576F70390B562A0F58C101AE629FA21C82` |
| 2E67 | 00:01:45.4440749 | 00:00:51.3987017 | 931/931 | `923D374B09155E26821C42A731F3089160ABFE7DF5B5171582C68289380C522E` |

The closed-wall case failed on 2E62 and 2E63. The second run also caught
a missing explanation in the shared-edge refusal. Five cone, cylinder
and round cap cases failed on 2E64. All eight earlier failures passed
on 2E66. On 2E67 each of the eleven failure observations resolves to a
single passing case with the same ID, method and display name. The
closed-wall case accounts for two observations. Every run had zero skips.

The frozen 2E67 Geometry test assembly SHA-256 is `DC8B813D5D2839ADF2DB9189F196D47CB7D7C29E6FDC40E1E42FE7390CDA9A16`.
The 2K5z unfiltered Sketch suite passed 304/304 with no skips.
Both suites used the same Geometry DLL, SHA-256 `B2E982BBE92E809E6F588300B3D4C73806C0C1CC6AF4EF434EDCD68F0C1A6A4D`.
Sketch report SHA-256 `2C4655EEBC03ACC0DD352089EDE7199AB802ACA5AD76F46FAB0E33837876BD86`.

The previous full 2E60 Geometry candidate passed 19,322/19,322 in
01:08:16.5082377 with zero skips, cancellations, timeouts or pending rechecks.
Its report SHA-256 is `3E6CEDAD24076740F83D875B5A27552A34199383A9D3B6589A55D527D48BC0FA`.

### Wave 2E68–2E77 — sheet corner and curve fitting repairs

The 2E68 build failed because the call for the detached sheet passed its
tolerance in the radial-order slot. The corrected call names the tolerance.
The 2E73 promotion guard stopped before compiling because the two
targeted failures from 2E72 needed review. The 2E74 compiler rejected the untyped
zero in the separating-plane comparison. 2E75 gives that zero the
same exact rational type as the signed distance.

| Candidate | Behavior and evidence | Remaining coverage |
| --- | --- | --- |
| N3 #31352 | `kernel-solidcore/src/surface_extend.rs::sewn_at_corner` → `Brep.ExtendSheetCorner` and `BrepOperations.ExtendSheetCorner`. [Detached sheets](../../tests/TedToolkit.Geometry.Tests/ApartSheetCornerParityTests.cs) place a shelf over the continued rail or move it 20 million units away. Both component orders preserve the detached edge, radial uses and face attributes. Only the selected component sets the reach. | A planar base with two perpendicular strips. |
| N3 #31971 | `surface_extend.rs::law_strip`, `surface_ruled.rs::far_curves` and `surface/ruled_strip.rs` → `BSplineSurface.CreateExtensionStrip`. [Ruling checks](../../tests/TedToolkit.Geometry.Tests/VariableStripParityTests.cs) cover the original parameter interval, an exact cone, a fitted sloping rim, axis exchange and refusal at the apex. | One full natural side. The fitted branch checks 65 stations. Sewing several edges and stopping at a target remain open. |
| N3 #32926 | `surface/extend.rs::Local::mirrored` → [cubic reflection checks](../../tests/TedToolkit.Geometry.Tests/CurvatureReachParityTests.cs). Squaring the terminal leg at 1e−180 gives zero and calls for point reflection. The 1e−150 control still uses its direction. The rational case retains the source weights and checks both new end weights. | These cases cover the local row construction. General rational reach and sheet selection remain open. |
| N3 #34728 | `surface_extend.rs::runs_back_through_nothing` → [rational return checks](../../tests/TedToolkit.Geometry.Tests/CurvedExtensionReturnParityTests.cs). A radius-10 quarter cylinder grows tangentially by 15, 26, 30 or 40. The new row lies strictly beyond the seam plane and the original rows remain on their own side. Changing a weight prevents this certificate. | One positive-weight continuation span with an axis-aligned separating plane. General contact classification remains open. |
| N3 #31352 | `surface_extend.rs::a_strip_meets_two_others_at_both_its_corners` → [two successive corners](../../tests/TedToolkit.Geometry.Tests/BothSheetCornerParityTests.cs). The strip between two neighbors keeps its first cut when the second corner closes. Both orders preserve the old joint, its exposed tip and the original base chart. Each meeting adds the same pair of triangular areas to 820. | One opposite neighbor attached to the same base. A wall attached to a top rail still blocks the pick. |
| N3 #34257 | `nurbs/network.rs::{Track::new,Piece::new,fit_failed}` → [source curve attribution](../../tests/TedToolkit.Geometry.Tests/NetworkTrackPreflightParityTests.cs). The single-piece input at index 1 uses a terminal chord of 2⁻²⁴. With 256 cells the final small pivot falls below the scale-dependent threshold. U and V failures retain their family and index before ordering. The chained input keeps both joints 2⁻⁴⁴ apart on the shared chord scale. Renormalizing each piece independently would admit the singular section. A larger end chord exercises the control case. | Source analysis and managed witnesses. Native capture and transverse derivative attribution remain open. |
| N3 #31971 | `surface_extend.rs::sewn_to` → [attachment tests](../../tests/TedToolkit.Geometry.Tests/LawStripSheetParityTests.cs). The selected edge on a clamped sheet remains the seam. Each local chart keeps its own knots. The two uses traverse the edge in opposite directions and the entire edge must meet the gap tolerance. | One complete free side of a single open spline rectangle with four corners. |
| Audit #33651 | `crates/solidcore/tests/kernel_cases/fillets/1008-fillet-tray-floor-and-three-of-four-corners.json` → [pinned selection](../../tests/TedToolkit.Geometry.Tests/TrayFilletVolumeParityTests.cs) and [translated stock](../../tests/TedToolkit.Geometry.Tests/TrayRoundSelectionTests.cs). The four floor edges and three uprights accept R10 in one operation. Three spherical patches meet the floor rounds. The fourth corner keeps a straight edge above the elliptical miter. The 100 × 100 × 50 stock has volume 145524.7077157 after rounding, with 21 faces, 44 edges and 26 vertices. | The audit covers the corrected expectation. The construction needs a planar rectangular blind pocket, equal radii, three selected uprights and clearance above and across the floor. |
| N3 #34728 | `surface_extend.rs::cuts_the_face` → [tilted rational cylinder](../../tests/TedToolkit.Geometry.Tests/CurvedExtensionReturnParityTests.cs). All three coordinates vary on the seam. The projected end ruling provides an exact separating plane. Its signed value must vanish on every seam pole, be strictly negative on the other source poles and strictly positive on every added pole. Both growth directions finish at (−19, −4.5, 25) at mid-height. | A one-span rational strip with a nonzero projected ruling. Mixed signs and an unresolved seam keep the check open. |
| Audit #32274 | `goldens/src/units/surface_plane_p2.rs::wr455` → [trim properties](../../tests/TedToolkit.Geometry.Tests/PlaneTrimTruthParityTests.cs). The 45 authored inputs and 377 trim selections from the first 2,000 unit seeds each run twice. Projected containment and interior coverage use an independent rectangle calculation. | Covers the plane trim truth test. The native helper may warm its spline chart and discards the status of that setup. |
| Audit #32291 | `goldens/src/units/surface_trim_srf_cache/native_face.rs` → [face point decisions](../../tests/TedToolkit.Geometry.Tests/NativeFacePointAuditTests.cs). Thirteen inputs supply 51 chart sites and 40 trim sites, tested on the face and through the prepared query. | The pinned loop excludes the modified-plane row. The comparisons check classification and ownership. Native cache bits stay internal. |

| Candidate | Incremental Release build | Targeted execution | Passed | TUnit report SHA-256 |
| --- | --- | --- | --- | --- |
| 2E69 | 00:02:26.9923645 | 00:02:18.8002433 | 205/205 | `F31A9A57BC7417F50C08DF5C4E59AAA44B84586C80DF8AFCDE10DC2CDA1D634F` |
| 2E70 | 00:04:18.6530856 | 00:02:49.4645992 | 305/305 | `191972A5C8A7917A3D2174306920A4CE58A7D1B721A88682CF542CD3AD2F42A8` |
| 2E71 | 00:02:48.6968577 | 00:01:24.2206253 | 315/315 | `11068181F8B5BA63CF63CBA3F57DAA8B75A507A354F22EC2A8FD8EB8766EEFC6` |
| 2E72 | 00:01:11.8747176 | 00:02:14.9177471 | 384/386 | `6AC48C9F27D7B66A9CE2493BEB65B89DB652F7D213DFDEF5ECF0F6040DACD376` |
| 2E75 | 00:01:13.9606090 | 00:02:21.7925531 | 388/388 | `DFE76F5B46A9ED0BBE7882D7521D4897F8EC4B98059116B99B5FBC0126CFD953` |
| 2E76 | 00:00:41.5234982 | 00:02:19.3711496 | 435/443 | `B9AD24016877AB46E1CAA624AD965212EF900E749557830BA6B08CFBA496DA7C` |
| 2E77 | 00:00:58.6926556 | 00:02:01.4728946 | 444/444 | `0C79BF356F26219639BDD85F1F65D542E173AC7B0EEE41B7B003D514F919A898` |

The two failed cases in 2E72 used a translated 105 × 63 opening.
The Boolean cut produced one vertex at 63.000000000000007 on a roof at
63. Reading that height as an extra level led to a refusal for both
untouched corners. The tray path now groups local coordinates within
a rounding bound below one sixteenth of the available tolerance.
Both tests passed in 2E75 with their original IDs and display names.
The corrected SolidCore case passed before and after the repair.

Two additional truth checks in 2E76 exposed eight errors in the
managed replay. Seven rows used vertex 0 at the minimum of a reversed
trim. Its natural minimum maps to (7.5, 2.5, 0), vertex 5. The eighth
failure applied a degree-one control-hull bound to a line in gen0206.
The pinned wr455 whole-piece check applies to ellipse pieces and
unweighted linear spline pieces. The replay retains all 4,097 stations
on the line and separately checks the same endpoints expressed as a
linear spline. The line starts 0.899175979073 units outside the region
at tolerance 0.5. All 1,961 interior stations remain covered. The 2E77
run passed the eight original case IDs and both earlier tray cases.

The unfiltered 2E67 run passed 19,374 of 19,374 cases in 01:23:10.9129728.
There were zero skips and zero pending rechecks. Its TUnit SHA-256
is `A2B3F96BFC02346DEFD876FD1CD960CBBCCA5B5EF0223F9C35BAD2E2F640584C`. Its source snapshot predates this group.

Each targeted run used a new frozen Release build. The separate Sketch
runs passed 304/304 on the matching Geometry assembly. The receipts
record no pending rechecks, skips, cancellations or timeouts.

### Waves 2E78 and 2E79 — sheet extension, spline contact and joint plates

The unfiltered 2E77 Geometry Release suite passed 19,431/19,431 in 01:15:09.3963608.
Its report SHA-256 is `EB2E0AC96D0FCC4182F3D47A82B6717ECBBED12AAAB4C71A365C810C56B9CC2A`. The 2E77 candidate
predates both groups below. Each later run used a separate frozen Release
build. Sketch passed 304/304 on each matching Geometry assembly. The
receipts carry zero pending rechecks, skips, cancellations and timeouts.

| Candidate | Incremental Release build | Targeted execution | Passed | TUnit report SHA-256 |
| --- | --- | --- | --- | --- |
| 2E78 | 00:03:19.5397243 | 00:01:54.9048597 | 195/195 | `D41F9AFA179F5023EE5FB2312DEC4FDCC151361CD336C1F62F908098D0914CE8` |
| 2E79 | 00:02:23.4685530 | 00:01:30.0944986 | 264/264 | `695C030E28BC47505E547AB7EB4631F13AF0C99F54A23261DDB9F00B8A9E2300` |

| Pinned source | Public comparison | Remaining work |
| --- | --- | --- |
| N3 [#32926](../../tests/TedToolkit.Geometry.Tests/CurvatureReachSheetParityTests.cs), `surface/extend.rs::mirror` | A ten-row sheet reaches 1, 5, 10, 22 and 40 model units. Direct interval division preserves the reflected direction when the squared homogeneous leg is positive and its reciprocal overflows. At weight 2⁻²⁷⁵ the squared leg vanishes and the point reflection applies. | General rational reach and multi-face extension. |
| N3 [#34728](../../tests/TedToolkit.Geometry.Tests/TiltedSheetReturnParityTests.cs), `surface_extend.rs` | A tilted hook crosses its source along a common ruling for either end and both chart orders. Moving one pole by one floating-point step leaves the classification unresolved. | General curved cuts and contact classification. |
| N3 [#31971](../../tests/TedToolkit.Geometry.Tests/LawStripPlaneStopParityTests.cs), `surface_extend.rs::law_up_to_tools` and `ruled_strip.rs::up_to_target` | [Varying stops](../../tests/TedToolkit.Geometry.Tests/LawStripVaryingPlaneTests.cs) retain the spline clock and rational weights when parallel rulings reach the plane at different lengths. A partial crossing, a skew cut across turning rulings and a stop beyond a fold are refused. | Partial edges, strip chains and multiple tools. |
| N3 [#31352](../../tests/TedToolkit.Geometry.Tests/RemoteThirdStripTests.cs), `surface_extend.rs` | Closing both ends of a strip preserves the earlier seam and a separate sheet in both selection orders. The selected component rejects a fifth panel. | General curved joins and sewing. |
| Audit [#31553](../../tests/TedToolkit.Geometry.Tests/CompactCommonGridMismatchTests.cs), `surface/bspline_coincide.rs::fp_map_has_point_mismatch` | On the 203 + 11 knot input the last chart station detects a mismatch before the common grid consumes work. Moving the defect past the probes still charges the full proof budget. | Native end-to-end timing. |
| D3 #21887, `cad-geom/src/plate_layout.rs` | [Segments and clipping](../../tests/TedToolkit.Geometry.Tests/JointPlateBoundaryTests.cs), [corner placement](../../tests/TedToolkit.Geometry.Tests/JointPlateOutlineTests.cs) and [strip contact](../../tests/TedToolkit.Geometry.Tests/JointPlateContactTests.cs) exercise straight and circular edges, limited cuts, half-plane intersections, ownership, clearance and packer pieces. | Independent comparisons for primitive degeneracies. |
| D3 #31855, `feature-frames/src/joint_plate.rs` | [Frame and member measurements](../../tests/TedToolkit.Geometry.Tests/JointPlateFrameTests.cs), [hole placement](../../tests/TedToolkit.Geometry.Tests/JointPlateHoleTests.cs) and [plate regions](../../tests/TedToolkit.Geometry.Tests/JointPlateRegionTests.cs) cover measured ends, staggered rows, reach limits, contact areas, packer ordering and touching-hole refusals. | Assembly of both sides, merging touching packers and subtracting holes from them. |

The 2E79 targeted run included 52 joint-plate cases. At that point both D3 rows were
partial. Replaying the three receipts in order left the recheck filter empty.

### Waves 2E80–2E84 — validation cost and partially ported geometry

The pinned SolidCore sources supply the geometry comparisons below. The
[Release performance notes](release-performance.md) give the filter, the two
selection orders and the frozen replays. On the same two-case filter, the
tapered boss went from 1,544.337 s on 2E79 to 75.797 s on 2E81. The cylinder
went from 59.679 s to 70.042 s. The previous full-suite observation of
4,252.572 s for the taper belongs to 2E77.

| Behavior | Pinned source and managed entry point | Comparison |
| --- | --- | --- |
| D3 #21887 | `cad-geom/src/plate_layout.rs` → `JointPlateLayout` | [Corner primitives](../../tests/TedToolkit.Geometry.Tests/JointPlateCornerPrimitiveTests.cs), [projection](../../tests/TedToolkit.Geometry.Tests/JointPlateProjectionTests.cs), [circle construction](../../tests/TedToolkit.Geometry.Tests/JointPlateCircleTests.cs) and [limits](../../tests/TedToolkit.Geometry.Tests/JointPlateLimitTests.cs) extend the 2E79 comparisons. They cover tilted axes, singular fits, line and arc junctions, limited cuts and the translated plate sweep. |
| D3 #31855 | `feature-frames/src/ops/frame_joint_plate.rs` and `feature-frames/src/joint_plate.rs` → `JointPlateLayout.CreateJoint` and `CreateLayout` | [Measured assemblies](../../tests/TedToolkit.Geometry.Tests/JointPlateRecipeTests.cs) and [drilled packers](../../tests/TedToolkit.Geometry.Tests/JointPlateDrilledTests.cs) keep member order, signed near and far levels, merged contact areas, three bores in each of two disconnected parts per side, thin gaps, fit warnings and refusals. Managed geometry ends at the planar regions and signed extrusion limits. The host measures solids, extrudes the returned profiles, applies feature names and maps the geometric refusals to command errors. |
| N2 #33547 | `ssi/src/patch.rs` → `SurfaceIntersections.PrepareSplineIntersectionPatch` and `PrepareHomogeneousSplineIntersectionPatch` | [Eight clipping cases](../../tests/TedToolkit.Geometry.Tests/RestrictedPatchRoundingTests.cs) supplement the ten restriction proofs, six homogeneous comparisons and five prepared-coincidence controls. They cover both chart orders, uncut and snapped domains, degrees 17 and 18, full knot breaks, the nonrepresentable rational corner after two splits, zero weight refusal and the adjacent positive rectangle. |
| Q4 #33889 | `topology/face/p2.rs::keep_trim_covered` → `Brep.TryFixUvTrimCurves` | [Edited trim tests](../../tests/TedToolkit.Geometry.Tests/FastTrimToleranceTests.cs) replay the two box gaps, an unchanged allowance, sampled growth, prior coverage, the model cap, refusal and cancellation. The default certifies the entire curve. Fast mode may raise the allowance to twice the sampled gap when the original samples are covered and the result stays below 1,000 times the model tolerance. |
| Q1 #33109 | `solidcore-ops/tests/measure.rs` and `solidcore-kernel/src/mass/integrator/properties.rs` → `Brep.Boolean`, `Brep.Transform`, `TryGetMassProperties` | [Turned mass witnesses](../../tests/TedToolkit.Geometry.Tests/TurnedMassOperationTests.cs) use the actual cone cuts at widths 0.001 and 0.00002, the nested box difference and a tilted hollow cylinder. [Axial bore](../../tests/TedToolkit.Geometry.Tests/CoaxialBoreParityTests.cs) and [box containment](../../tests/TedToolkit.Geometry.Tests/NestedBoxDifferenceParityTests.cs) check the material side and refusal boundaries. [Turned work limits](../../tests/TedToolkit.Geometry.Tests/TurnedMassBudgetTests.cs) check pass counts, cancellation and the exact final integration poll. |

Regularity validation follows `nurbs/b_spline_curve/p3.rs::enclosed_bounds`.
[Enclosure checks](../../tests/TedToolkit.Geometry.Tests/BSplineCurveTests/EnclosedRegularityBoundsTests.cs)
cover a clipped interval, a cusp, a tight bend, a rational curve with 193 control points,
cancellation and the degree ceiling. The exact search stays available for
inconclusive intervals. [Bernstein evaluation](../../tests/TedToolkit.Geometry.Tests/BSplineCurveTests/BernsteinEvaluationTests.cs)
compares the scalar and vector results at the bit level and checks a domain shift.

Wave 2E84 passed 88 joint-plate cases, 29 patch cases and 20 trim cases.
The plate set includes tilted joints, drilled packers on both sides and 33
layouts with seven corner treatments each.

The SSI controls follow restriction through two-axis subdivision,
the projected hull and solver preparation. They include the snapped
rectangle, knot ownership and repeated knots on both axes.

The nine fast-trim cases share the run with seven held-trim tests and
four gap comparisons. This verifies the tolerance decision after an edit
to a regular joint. The caller chooses the mode. The bowed-trim proof
counter, periodic seam remapping and multi-pole repair need separate
evidence.

The 2E80 cone probes originally failed during side selection and section
matching. The new axial difference checks the input surfaces, trim domains,
direction, through travel and station separation. The two surviving walls
share the intersection ring. For a strictly nested axis-aligned box, reversing
the cutter wall leaves a bounded void. The displaced cavity and open
pocket control exercise orientation and fallback. The five turned-mass
cases include both cone widths, the two box orientations and the tilted tube.

#### Validation throughput

With the same 101-batch input through 2E79 and serial execution, the earlier
receipt writer took 260.583 seconds and the new reader took 31.634 seconds.
The SHA-256 digests of the receipt, pending JSON and filter matched. The
[receipt comparison script](../../build/test-release-batch.ps1) passed 28
comparisons against the previous revision, including missing reports,
identity collisions, incomplete runs and modified files. The passing-lane
reader checks the assembly, status, case identities and counts. Mixed results
and batches with open checks use the complete per-case index.

| Frozen Release group | Compile | Freeze after compile | Targeted | Verification and receipt after runner | Start through receipt |
| --- | ---: | ---: | ---: | ---: | ---: |
| 2E82 · 239 tests | 173.887 s | 54.142 s | 87.647 s | 87.572 s | 403.248 s |
| 2E84 · 233 tests | 64.821 s | 23.791 s | 103.772 s | 128.177 s | 320.560 s |

Both fillet orders passed in the same 2E84 group as the new Boolean
work, at 96.723 and 85.492 seconds. The runner took 103.772 seconds for
the whole group. Source scope, test membership and host load changed
between the two builds. Use the replay above for the single-pair comparison.
The last column includes promotion and manifest checks. Sketch used a
separate timer on the matching assembly.

#### Frozen Release records

| Candidate | Build | Targeted runner | Passed | TUnit report SHA-256 |
| --- | --- | --- | ---: | --- |
| 2E80 | 03:39.726 | 03:05.739 | 179/180 | `33D42154CA77CC0CD8E36DDDDE24A2404E935633242DB64E0EE14FEE3D88EEC6` |
| 2E81 | 03:04.225 | 02:53.441 | 257/262 | `010F51CC2854581C05F4EA1CA287527FE7D545F71AC41300A33B22A45D30043F` |
| 2E82 | 02:53.887 | 01:27.647 | 239/239 | `3EC4D02CA9397D8262BF5DF7825E94CC8245AF7A7770180912508D2406E26608` |
| 2E83 | 03:39.172 | 01:32.710 | 207/209 | `C1091968C507FE6A64CAC38A2CBFF2B809128359ADC851124B78A2427829D64D` |
| 2E84 | 01:04.821 | 01:43.772 | 233/233 | `A312EC348E742BBB2DDE286D02E5DEDE1919C99234CEC414DA59AE25F5DADE10` |

The first two timing columns give minutes and seconds. The initial polynomial had
its smallest radius at an endpoint. The 2E81 replay uses the symmetric
degree-six curve with a unique interior radius of 0.8. Two box trim fixtures in
2E81 used the wrong degree and three fixtures had coincident UV ends.
Wave 2E82 restored the pinned linear knot vector and an open trim joint.
The nine trim cases include a closed-joint refusal. The two nested box
differences that failed side selection in 2E83 both passed on 2E84.

The 2E84 runner verified 999 frozen files before and after the targeted
run. Its assembly SHA-256 is
`12D347B0B6FAB722E0B4D31A82F67FE71DC925D4F0353D335A4E39491DAC1B9B`.
The matching Sketch Release candidate passed 304/304 in 4.610 seconds.
Its report SHA-256 is
`EC5753E8F40B7BE4BCAA2143C2C99977F85E1AEFA2DE3367EEF1A4C69D43C94B`.
The 106-batch targeted receipt references 16 resolved full-suite failures.
The pending list and filter were empty after the targeted batch. The failed targeted runs
above remain in the history. Each failed case has a later passing witness.

### Wave 2E85 — preserve the original face order during box cuts

Wave 2E84 ran the complete frozen Geometry Release suite. It passed 19,582
of 19,583 in 01:13:36.697. The runner reported no skips, cancellations,
timeouts or flaky cases. The [closed shell history case](../../tests/TedToolkit.Geometry.Tests/OpsTests/OffsetHistoryTests.cs)
failed for `history-shell-box-closed, -1, False`. The first different vertex
was at character index 149 of the serialized record. The ordinary edit had
used a new containment path before walking the original boundary. The
history edit still copied vertices as the first incident edge visited them.

Replaying the two ordinary boxes on 2E82 returned the outer order
`0, 2, 5, 3, 4, 1` and the corresponding inner indices plus six. The thin
box in `properties.rs` failed during the material-side count. Wave 2E85
keeps the original face walk, edge uses, vertex identifiers and source maps.
A closed, uncut difference can use the strict box containment proof only
when material assignment fails. The [two exact orders](../../tests/TedToolkit.Geometry.Tests/NestedBoxDifferenceParityTests.cs)
are independently asserted on the original asymmetric cut and the
200 × 400 × 300 thin stock. A tool crossing the top face leaves an open
pocket. Ordinary cone differences also take the general path first. The axial proof can rescue the two
originally refused cuts, with cancellation and provenance checks intact.

| Release evidence | Cases | Report SHA-256 |
| --- | ---: | --- |
| 2E84 Geometry unfiltered | 19,582/19,583 | `4B76ADB75CB77CD3318D43DA5A03358B99C346959534FD8FCC77A5209C4BF2D1` |
| 2E85 Geometry targeted | 280/280 | `53E1D201D0640337CA6669A0BB66C7E03C9BF3409F73E95C47BAD17A4967BE75` |
| 2E85 Sketch unfiltered | 304/304 | `618E7832F45A1BFB1814BC1DCAE5C25E97E4C7E0D8E8CD6AEA3884597F1FDA13` |

The 2E85 Release build took 03:09.478 and the targeted runner took
01:47.517. Both the Geometry and matching Sketch Release runs checked
their frozen manifests. The targeted run included all 31 `OffsetHistoryTests`
and the exact failing argument row. The 107-batch replay kept the original
failure and recorded its later pass against the same identity. There were
17 resolved cases and zero open rechecks. Full-suite coverage ends at
2E84. Wave 2E85 has targeted Geometry evidence and unfiltered Sketch
evidence.

### Waves 2E86–2E88 — intersection work and managed geometry

Four of the 29 partially verified behaviors at 2E85 now have targeted
verification. This leaves 25 partial and 224 queued items. Of 303 behavior
candidates, 53 are verified and one has a host-only disposition. The checks follow the
pinned source. Imported sketch ownership, feature names and UI actions
belong to the host review.

| Pin issue | Managed evidence and limits |
| --- | --- |
| Q4 #31062 | [Held trims](../../tests/TedToolkit.Geometry.Tests/HeldTrimCoverageParityTests.cs) exercise the production coverage check before measuring an edit. The nine fast checks and four sampled-gap cases cover an old trim already outside tolerance, the held endpoints and the measured fallback. No native ray time is inferred. |
| Q1 #33109 | [Turned mass](../../tests/TedToolkit.Geometry.Tests/TurnedMassBudgetTests.cs) counts an attempted second pass before copying the body. Both passes and the preliminary scan spend the same allowance. Exhausting it on the final tube poll refuses the answer, caller cancellation propagates, and an unrelated call retains its own state. Poll units follow managed integration pieces. |
| Q2 #33746 | [Opposite meridian](../../tests/TedToolkit.Geometry.Tests/SpindleTorusGeneratorParityTests.cs) adds seven checks for weighted quadratic and self-crossing cubic generators, a negative control hull with no witness, both periodic endpoints and the general unclamped fallback. With both meridians in bounds the distance uses the absolute signed radius at each station. A negative winner therefore has a witness on the opposite meridian. The hull only admits the search. The result still needs a negative station. STEP exposes both bounded seam parameters in parameter order. |
| K3 #32191 | [Spatial DXF assembly](../../tests/TedToolkit.Geometry.Tests/DxfSpatialAssemblyParityTests.cs) exercises text input through layer wires, unit conversion, object frames, retained Z, closed polylines, flags, skipped types and the order of straight and curved pieces. The seven placement controls also run in this batch. Host sketch allocation and selection remain external. |

Two entries gained narrower evidence. For K1 #17485 the 2E86 selector
reported two self-crossing UV sections during the general solid difference.
[Living hinge cuts](../../tests/TedToolkit.Geometry.Tests/LivingHingeCutParityTests.cs)
now verify matching caps and straight walls, read the real tool sections,
subtract all apertures and rebuild the stock between its original elevations.
The eight cases include both orientations, a blind pocket refusal, a tool
that stops short and the 95-slot design with 67 enclosed holes. The expected removal is 1,062.314070 mm³.
Both 16-slot cases also exercise separated profiles in `PlanarRegionBooleanHistoryTests`.
The direct UV refusal and the upstream
`primitive::boolean_2d` profile count remain open.

For Q4 #34343 the [fillet removal planner](../../tests/TedToolkit.Geometry.Tests/FilletRemovalPlannerParityTests.cs)
certifies the reconstructed crest against both supports before lifting
replacement trims. A plane distance fallback charges every span against the
tighter rail budget. Checking spans independently can accept a section that
fails the whole-curve test. The existing split-hemisphere topology is the
supported path. General connected chain rewriting is still pending.

| Release evidence | Passed / total | TUnit report SHA-256 |
| --- | ---: | --- |
| 2E86 Geometry targeted | 287/289 | `3C432550CD55E96B86E331B7ACE88D0E41FDB1C4D0511B90A8CB635122CB7F4B` |
| 2E87 Geometry targeted | 365/365 | `3A52F306CD4702016150B8774D68B792D53D95E5CF180DBADE71D0D88C4D9A8C` |
| 2E88 Geometry targeted | 373/373 | `4AC6AC7F5E123F47C9E60139A26F75D8CC1A5398A1B9F8289262AAE43EFEFFC8` |
| 2E88 Sketch unfiltered | 304/304 | `2D5968CD9D7B299EBE00669B3BD27ADC7FA51633DF1AB7E13666B65E24B5F31A` |
| 2E88 Geometry unfiltered | 19,618/19,618 | `209A9A17FBF9E7F24D4F03E5EC7B56E61207B6F6FE5E30EE04A91EB47FE12D9C` |

The cumulative run passed every row, including
`history-shell-box-closed, -1, False`. The report has zero skips, cancelled
cases, timeouts and flaky rows. The targeted and unfiltered manifests
match on all 999 frozen files. Both lanes used the test assembly with
SHA-256 `5CEEFDC0CA8FEFA88C72B7F01009C4B9FC034409CEC49F0FDD3550823C983EAC`.
The [timing comparison](release-performance.md#cumulative-integration-measurement)
records the 42.0% reduction in unfiltered runner time against 2E84.

Replaying all 110 frozen batches left 17 resolved cases and zero pending
rechecks. The receipt preserves the 2E84 closed-shell failure and its
2E85 pass. Both hinge arguments that failed in 2E86 pass in 2E87 and 2E88.

The last group included all 31 offset-history tests, the two original hinge
argument rows, the four new crest-planning cases, three delete-chain
controls and the removal entry point. The same kernel DLL backs the Sketch
report. See the [performance controls](release-performance.md) and
[grouped runner](../../build/run-release-batch.ps1) for verification scope.

### Wave 2E89 — replay the selected support and preserve the contact address

| Pin behavior | Public path and witnesses | Remaining scope |
| --- | --- | --- |
| K3 #33821 | [Helix replay](../../tests/TedToolkit.Geometry.Tests/HelixReplayParityTests.cs) exercises `Brep.ReplayHelix` against the ordered exact bodies. `doc/src/project.rs::helix_on_face` picks the nearest trimmed face before testing support or accepting a pick within a quarter of the body size. A tie keeps its first body. A named replay follows the edited 12 mm radius and 60 mm height through 401 samples. The `kernel-api/src/face_surface.rs::nearest` support foot clamps to a cone apex behind the tip. | The six stations from `engine/tests/unit/cmd/sketch_helix_tests.rs` cover fractions 0, .13, .5, .77 and 1 of a ten-turn path and .13 of a 124-turn path. Position error is below 0.001 mm and normalized normal alignment error below 1e-6. Body naming, timeline persistence and mesh routing live in the host. This verifies the replay and station cases within the certified fitting domain. |
| K3 #32195 | [Model contacts](../../tests/TedToolkit.Geometry.Sketch.Tests/WireModelContactParityTests.cs) use `WireReference3d.FromCircularEdge` and `FromEdgeEndpoint`. The sampled end and supporting circle have different jobs in `sketch/src/wire_solve.rs::operand` and `curve_operand`. `SketchConstraintSolver.ResolveWireTangent` reads the Coincident slot in either operand order, preserving the first matching end and the strict 1e-9 test. `SolveWires` repeats the solve after resizing. | All ten rows include the straight edge against a drawn arc, a referenced circular edge, matching coordinates with different identities, invalid references and missing trim data. The caller supplies current wire IDs and ordered ends. |
| K2 #32551 | [Round projections](../../tests/TedToolkit.Geometry.Sketch.Tests/SketchConstraintSolverTests/RoundFaceProjectionParityTests.cs) extend `SketchConstraintSolver.TryProjectCurvedFace` through `PlanarOutline.TidyStretch` and `TidySilhouette`. The circle of a seam-only sphere has no open tip. The frustum keeps the two original rims. A sector keeps the source addresses of both rays and both counterclockwise arcs. `TryRebindProjectedFace` preserves linked curves through edits. | The targeted path follows `doc/src/project.rs::closed_by_silhouettes`. A projected conic must simplify to a supported analytic piece. General splines, freeform trim-chord reach and nonlinear contour replay remain partial. |

The cone-sector test initially assumed that the runtime stores a straight
generator as a line. All four source edges of that frozen cone are B-splines.
An independent probe on the same assembly found two arcs, two segments, five
points, no unmatched end and a successful solve. The new assertion checks
each owner by projecting the endpoints of its trimmed interval. Reversing
an arc to keep a counterclockwise span preserves the endpoint pair. The
replay checked both production DLL hashes against the original failing run.

| Frozen targeted Release result | Passed / total | TUnit report SHA-256 |
| --- | ---: | --- |
| Geometry, seven classes | 44/44 | `D162F6EADBEC1F82C89076D5FE138DF52AFC445867CB873C5E2B12AF42AC3B02` |
| Sketch, first ten-class run | 108/109 | `19FC6C69C98D1923C0752FEB80180F97839D49ABEDC7BEB6527A01370C6A1E09` |
| Sketch, corrected witness | 109/109 | `AA225942C68950BF4CEDD3A8CF780D820C0DC397CF7118A2FBF2CF41FB6C7BA3` |

The shared kernel SHA-256 is `BC7436AA8FD7C3E6F037157E5723B803E1EA769ECCA8BEEAE66AECF4A2AE1068`.
The Sketch DLL SHA-256 is `C0147535A98EFD8F0A95BE3EB074AE13AD4F2B2780BEB59FA901D7B127DBB62C`.
The Geometry build took 81.994 s, the grouped runner 9.248 s and the full
incremental cycle 243.408 s including verification and historical receipts.
Sketch rebuilt in 15.774 s and took 5.527 s to run the grouped checks.
The 111-batch Geometry receipt has 17 resolved and zero pending rechecks.
Unfiltered evidence stays at 2E88. These three groups used saved sources
and authored tests. New native paired output remains uncaptured.

### Wave 2E90 — preserve the authored curve interval and the offset walk

All three behaviors below have new targeted evidence. Their bounds still
matter when selecting a comparison from the queue.

| Row | Pinned path and managed regression | Outstanding proof |
| --- | --- | --- |
| Q1 #33269 | `curve/curve/p9.rs::add_perpendicular_points`, `curve/curve/p4.rs` and the projected and offset curve derivatives reach `BrepOperations.GetFaceBoundaryEnds`. [Three witnesses](../../tests/TedToolkit.Geometry.Tests/ExactFaceCornerProceduralParityTests.cs) cover the projected Hermite curve and its chord, the reversed offset and the clipped conic. The quadratic height 1.5t − 2t² reaches 0.28125 at t = .375. | Transformed lines, segments, Hermite spans and supported conics use the existing derivative intervals. Nested procedural sources, composite curves and general surface carriers await independent verification. |
| Q2 #33323 | `query/contact.rs::penetration`, `candidate_separating_cylinders` and `body_outside_cylinder` feed the bound in `BrepOperations.GetPenetrationDepth`. The [radial controls](../../tests/TedToolkit.Geometry.Tests/OpsTests/PenetrationPruningParityTests.cs) put the corner at x = y = √0.5 on a unit cylinder. A probe of the frozen 2E88 record entry spent all 2,000 polls in both orders. Both new rows enclose zero with upper bound less than 1e-9 for tolerance 1e-6. One fewer poll raises the work exception. The .96 radial witness still enters material. | This requires a proven parallel cylinder and opposing patches whose projected boxes certify the entire outside boundary. General curved separation and an independent native budget comparison remain open. |
| K2 #32565 | `engine/src/cmd/sketch_modify.rs::offset_pool`, `chain` and `offset_group` map to [walk selection](../../tests/TedToolkit.Geometry.Sketch.Tests/OffsetWalkParityTests.cs) and [chain replay](../../tests/TedToolkit.Geometry.Sketch.Tests/OffsetChainReplayParityTests.cs). `SelectOffsetWalk` keeps the first picked closure, construction scope, stray picks and transitive coincident tips. `TryReplayOffsetChain` assembles each side from the same source. A mixed walk reaches the freeform trimmer before the short-line reduction. | The selection radius is 1e-4. An analytic chain requests joins within 1e-6. A pick can succeed when replay refuses. Single-curve special cases, multiple groups in one edit and native spline node selection require separate evidence. |

#### Correcting the attained point

The 2E90b grouped report contains a failed translated arc witness.
At t = 3 / 2²⁸ a projected X of 1 + cos(t) rounded to the extremal value
2 before subdivision reached the true turning parameter. Its Y was
1.1175870895385742e−8. The [direction query](../../src/TedToolkit.Geometry/CurveDirectionalEnds.Procedural.cs)
now isolates both child intervals before admitting a parent midpoint.
Inside an accepted interval it first probes the one-sided derivatives,
then estimates the station between opposite signs. It retains the existing
variation certificate and the original endpoint order. The exact same
argument row passes with the original 1e−8 point threshold.

#### Release evidence and replay boundary

| Targeted Release | Passed / total | TUnit report SHA-256 |
| --- | ---: | --- |
| 2E90b Geometry | 75/76 | `650C4C1CAAAF0E1C8D1B81524D1ABA1DCABCDBA52048B3180F9764A16AF5CFCD` |
| 2E90b Sketch | 58/58 | `74ED8EB880FDF84679C4D5A0833276AA9D911A1594B5997CA796369A47456AB5` |
| 2E90c Geometry | 76/76 | `D4EA710979F40A6C8A51F86C8F34050898904937408015905B0132C0943FEBC5` |
| 2E90c Sketch | 64/64 | `747A7267DCFBC1ACC5420799CE403AB68C00590515167C391B47626D263BAA6C` |

2E90 stopped during the build with missing TUnit files. Restoring the
pinned package graph to scratch made the same Release build available.
2E90c took 43.937 s for the incremental build and 35.371 s for the
grouped runner. Sketch took 3.746 s and 1.773 s. The two lanes used
the same kernel SHA-256 `35423E96F667FBDD017C131F782C7B1CC7F85E298A6E09EFA379AEF12632688C`.
The original 2E89 receipt remains archived with SHA-256
`ADAF020CEAC0F98FBE37C2A2CB58424CAE2718E8573567242D69EBC28DCE279E`.
Its original 111-batch list includes 21 historical directories absent
from this checkout. The local replay starts from the 90 surviving
batches in their original order, after checking their evidence hashes.
With 2E90b and 2E90c it covers 92 batches, 14 resolved cases and zero
pending rechecks. Three earlier resolutions used evidence from the absent
directories. The following former failures passed again in both argument
replays on 2E90b and 2E90c.

| Test class | Display arguments |
| --- | --- |
| `OrdinaryCylinderRimDraftParityTests` | (14.78, 44113.655202) |
| `TryRoundSelectedToroidalNotchTests` | (2.33) |
| `TrackedCylinderDraftChordRoundTests` | (14.78) |

The coordinator compared the assembly, namespace, type, method signature
and argument display string for each new pass. These three witnesses are
additional to the 14 cases in the replay. The original chronology is
preserved in the archived receipt. The latest cumulative unfiltered run
is still 2E88. New native output and host transactions remain outside the
evidence of these targeted lanes.

### Waves 2E91 and 2E92 — offset groups, source edges, loft contacts and STEP tolerances

The source comparison uses the checked-in SolidCraft and SolidCore trees.
The tests exercise public managed operations. The STEP chart and loft trims
adapt the pinned examples to inputs that the managed readers accept.

| Candidate | Pinned call and public evidence | Disposition |
| --- | --- | --- |
| K2 #32565 | `engine/src/cmd/sketch_modify.rs::{offset,offset_group,offset_side}` → [OffsetGroupsParityTests](../../tests/TedToolkit.Geometry.Sketch.Tests/OffsetGroupsParityTests.cs). `SketchConstraintSolver.TryReplayOffsetGroups` offsets the first line to (10,2), where it meets a second source. Only the second line feeds the next group. The construction diagonal stays separate. An independent second distance of 1 leaves the original radius-2 circle with copies of radii 4 and 1. A second distance of 3 refuses the entire pose. | 2E91 proved one copy per side. The repeated geometry and driver slot checks follow in 2E95. |
| N2 #32677 | `solidcore-ssi/src/patches/intersect.rs` and `patches/trace2d.rs` → [SharedSplineCellParityTests](../../tests/TedToolkit.Geometry.Tests/SharedSplineCellParityTests.cs). `TryTraceImplicitCell` checks a factored edge on the closed source boundary. The real crossing in the same cell cannot justify a rounded zero at .25. Both axis orders reject the authored gaps 1/64 and 3/64 at 1e−6, retain their exact counterparts and allow the wider .05 zone. | A repeated factor fixes the location of a tangent edge. A free valley contact still needs a separate source proof. |
| N2 #32774 | `surface/bspline_coincide.rs::near_identical_many_span_sheets_stop_at_the_first_unequal_cell` → [TrimmedLoftJoinParityTests](../../tests/TedToolkit.Geometry.Tests/TrimmedLoftJoinParityTests.cs). Public `Brep.Boolean` at 1e−7 joins opposed ruled faces at 40, 64 and 512 spans after restricting the proof to the active rectangle. The union has volume 32 and passes full B-rep validation. A crossing in the active patch excludes the shortcut. | Exact representable restrictions at multiple U knots and linear V cuts. General bicubic contact and nonrectangular trims remain open. |
| Q1 #33269 | `solidcore-ops/src/measure.rs::face_boundary_ends` → [FaceBoundaryEndsTests](../../tests/TedToolkit.Geometry.Tests/FaceBoundaryEndsTests.cs) and [ExactFaceCornerProceduralParityTests](../../tests/TedToolkit.Geometry.Tests/ExactFaceCornerProceduralParityTests.cs). The interval [.5,3.5] includes stations 1, 2 and 3. Strict comparisons keep the first witness on ties. A line with a stored spline uses its [4,6] clock. A bare intersection refuses the extrema query. | `cad-values/src/brep.rs` permits a standalone spline form on a line, circle or ellipse. `solidcore-convert/src/brep.rs` refuses the bare intersection. The public record path therefore requires no extra evaluator for an arbitrary composite curve. Direct managed procedural curves retain the 2E90c evidence. |
| X2 #32683 | `solidcore-step/src/assembly.rs::raise_edges` → `StepGeometryReader.ReadSplineFace` in [StepSplineEdgeGapParityTests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepSplineEdgeGapParityTests.cs). On the first 1/128 of a unit patch the authored trim has error 3δs(1−s)(1−2s). Every uniform sample and span midpoint agrees. At δ = .0005 the required edge tolerance is at least .0005/√3 mm. The endpoint tolerances follow the edge, the trim keeps its authored controls, and the other edges stay at 1e−4 mm. | The lifted spline proof uses a resolution of one hundredth of the held tolerance, stops within half the allowance and covers the bound twice within the growth cap. Other supports, periodic wraps, the rotated five-edge example and generated-trim notes (#35284) still need evidence. |

| Frozen Release lane | Passed | Geometry assembly or Sketch report SHA-256 |
| --- | ---: | --- |
| 2E91 Geometry | 118/118 | `91BF18F7186FF858E0E97DF56D3E24F75DE20EAC8A2186525C562E20C513AD5D` |
| 2E91 Sketch | 62/62 | `A7D90932955A28918A79C7C740B33AC880AE66D6734346CD8BEB59DDF9B6DF83` |
| 2E92 Geometry | 162/162 | `A4609A5C5FC489EBD57FFE50ADFDAB2E3C2FC862B38F537EC310C7BBA68287B0` |
| 2E92 Sketch | 62/62 | `35ACD8BED3DC4259B1979845DC66F48DAF732BBD087CF517111327599E3E44A3` |

The Sketch rows identify their TUnit report hashes. The 2E91 and 2E92
shared kernel hashes were `2F619BA7832BBC5B01F7457CB6300E97B81800EA449126C6C9551AB1E8FCA40C`
and `C21CC96925DA267FCB936693F2D55E04022E88FC13699E3758F64AA4E68F5973`.
The incremental builds took 63.513 s and 63.288 s. The corresponding
Geometry runners took 2.998 s and 5.174 s across 16 and 21 test classes.
Sketch ran the same eight classes each time. Both receipts extend the
2E90c replay in order, with 94 reviewed batches, 14 resolved cases and
zero pending rechecks at 2E92. Both full lanes were `NotRun`. The most
recent unfiltered integration evidence remains 2E88.


### Waves 2E93–2E95 — STEP edge reach and repeated offsets

**STEP #32683.** The first proof ran on fitted winding rims and seam
copies in a shifted chart. Its natural-domain lift changed seven coil
allowances. For the pitch-3, 16-span unit coil the result was
0.004481243408765275 mm against the archived provider's
0.006716796319027635 mm. Ordinary open spline loops now opt into the
proof. Fitted winding rims and re-seated periodic seams retain their
original chart-aware samples and their original assertions. A certified
wrapped-chart proof and new native allowances for those files remain open.

The injected trim in
`solidcore-step/src/topology_tests.rs::an_edge_tolerance_covers_a_pcurve_gap_between_its_samples`
arrives after the provider checks authored trims. [StepRotatedPcurveGapParityTests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepRotatedPcurveGapParityTests.cs)
calls the reader's internal `TryProveSplineEdgeTolerance` with the same
five edges in both coordinate frames. After inserting knots at 1/64, 2/64
and 3/64, shifting the third U control by .0001 leaves the 17 checks
exact. At 1.5/64 the gap reaches at least .00075 mm. Each bound covers
1,025 evaluated stations and meets the native upper limit. The right
trim lifts on the continued boundary polynomial where U exceeds one.
The witness retains .002 mm when already held and returns to the fallback
at the 1000× growth cap for 1e−6 mm. The public reader comparison uses
the authored cubic in 2E92. Generated-trim notes (#35284) remain open.

**Sketch #32565.** [Walk selection](../../tests/TedToolkit.Geometry.Sketch.Tests/OffsetWalkParityTests.cs)
starts on the skipped short segment. [Chain replay](../../tests/TedToolkit.Geometry.Sketch.Tests/OffsetChainReplayParityTests.cs)
compares all four corners of the 62 × 48 chamfer witness in
`engine/src/cmd/sketch_modify_tests.rs::offset_leaves_out_a_short_line_its_neighbours_run_over`.
The 4.5 mm side keeps four outputs, .3 mm keeps five on a new walk,
and a collapsed side refuses the entire pair.
[Refresh](../../tests/TedToolkit.Geometry.Sketch.Tests/SketchShortLineOffsetParityTests.cs)
covers `sketch/src/offset.rs::refresh_analytic_offsets` in both storage
directions. The displaced base takes the lower copy to y = 2.5.
A .3 mm edit or a 10 mm chamfer leg would need a fifth output.
Both refuse the edit and preserve the previous geometry.

`SketchConstraintSolver.TryReplayOffsetLadder` adapts
`engine/src/cmd/sketch_modify.rs::{offset_rung,offset_beyond,offset_ladder}`.
[OffsetGroupsParityTests](../../tests/TedToolkit.Geometry.Sketch.Tests/OffsetGroupsParityTests.cs)
checks both sides' construction markers against the first surviving
source set. The second walk prepends a segment to the stored arc.
Following the arc address through the chain yields radius 14.
For a fitted ring of radius .5 the +2 samples fold across the centre.
The next probe lies on that sampled copy and about 1 mm from the
negative side. A separate −2 control succeeds. The selected positive
side fails the managed geometry check on step two. Regular two-step
offsets yield radii 1.5 and 6.5. These are source-derived controls.
A native capture for the folded fit remains unavailable. Parameter
expressions and document undo belong to the host.

| Frozen lane | Passed | Geometry test assembly or Sketch report SHA-256 |
| --- | ---: | --- |
| 2E93 Geometry | 940/947 | `A023A2AFE4C02B271A50C7B480103A51F03573AC0EF24FBB43B60C6902AD917D` |
| 2E94 Geometry | 951/951 | `326031ECC790FA8838008668AF77636B6C86288838D03076B153F2AF565E1C45` |
| 2E94 Sketch | 76/78 | `FDF511E95B1492261C4EABDB92966915DE4038A6DEC2DDAF8A3546C002BA8454` |
| 2E95 Geometry | 68/68 | `326031ECC790FA8838008668AF77636B6C86288838D03076B153F2AF565E1C45` |
| 2E95 Sketch | 80/80 | `627698651671F1135BB47C3B3BDBDB1697A0BACD1084658F0EE3917114D355F0` |

The 2E93 Sketch compile failed on a 3D point difference in the probe.
2E94 computes the two components in the drawing plane. Both later
candidates share the kernel SHA-256
`D61BEADBA5D3C3AF77D61363C358106CD11C4D48585F3FE80062E8B2ECCA84B2`.
The 97-class STEP run took 16.421 s. The 2E95 incremental build took
3.003 s, the eight Geometry classes 7.525 s and nine Sketch classes
1.310 s. These lanes reuse local restore outputs.

The 2E95 receipt covers 97 linked batches, 14 resolved cases and zero
pending rechecks. The 2E93 targeted failure and the separate Sketch
report are retained. Matching test IDs and argument displays on 2E95
confirms all five rim and both tangent-wire rows, plus the arc and
ellipse rows with their original IDs. All new runs were targeted.
The latest unfiltered integration result remains 2E88.


### Waves 2E96–2E97b — STEP fitted trims and winding seams

**#35284.** The reader follows `solidcore-step/src/assembly.rs::raise_edges`
and the body notes emitted after edge tolerances settle. With a file
tolerance of 0.00001 mm, [StepSplineAllowanceNotesParityTests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepSplineAllowanceNotesParityTests.cs)
imports the same bowed edge with a supplied trim and with a fitted trim.
Both cover the measured 0.000008 mm displacement. Only the supplied trim
reports a file discrepancy. The second face can raise an already reported
shared edge. The body counts it once and prints the final tolerance.
[StepWholeBilinearBoundaryTests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepWholeBilinearBoundaryTests.cs)
checks the diagnostic on complete patch boundaries. This disposition
covers the fit-slack reporting rule on the supported paths. The extent of
the gap proof on other carriers is tracked under #32683.

**#32683.** This supersedes the temporary winding exception in 2E94.
The reader seats both seam copies before bounding their lifts. Each
occurrence uses the guide allowance already earned by that edge. It
commits the staged allowances after the loop succeeds. An unsupported
lift or one over the growth limit falls back to the 17 stations.
[StepWindingLiftParityTests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepWindingLiftParityTests.cs)
keeps the historical sample comparison separate from the lift bound.
For the unit tangent coil the sample allowance is 0.004333620247404532 mm.
The two lifts reach 0.005411590822098521 and 0.005425455947641276 mm.
The tests retain the original cut, topology, guide and volume checks.
The coil results use the pinned source algorithm and managed witnesses.
Fresh native output on these inputs and coverage of additional support
surfaces remain open.

| Frozen Geometry | Targeted | Test assembly SHA-256 |
| --- | ---: | --- |
| 2E96b | 954/954 | `64685971F055752731296015915F9D0D4BB480DFA833E9AA6322DF379E43D090` |
| 2E97 | 110/113 | `6F1719389B745CBB819FCD164E58570F689A0794DF459DBADA9B064ADBE8CBA9` |
| 2E97b | 113/113 | `62279406D9432EC9BE8FB4C9EA03BD721B06A873A7649B8829D998F821589069` |

2E96 stopped at compilation on a missing record namespace in a test.
2E96b exercised the 98 STEP classes after the import fix. On 2E97 the
three tangent-coil seam rows failed. All three IDs with matching arguments
passed on 2E97b at scales 0.998, 1 and 1.002. The 2E97b receipt links 101
batches with 14 resolved cases and zero pending rechecks. Its incremental
build took 23.109 s, freezing took 27.700 s and TUnit took 36.636 s.
The latest full Geometry result is still 2E88.

### Wave 2E98 — STEP trim orientation and circle recognition

**#33711.** `solidcore-step/src/eval.rs::senses_reversed` walks through
offsets and rectangular trims. Reversing exactly one sense flips the
normal. The original U and V still locate the same point.
[StepTrimSenseParityTests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepTrimSenseParityTests.cs)
covers all four pairs in the evaluator and on imported open bands.
It also checks nested offsets, authored distances on export, inward
cylindrical offsets, end caps, unknown flags and unresolved normals.

**#32365.** The reader follows
`solidcore-step/src/topology/swept.rs::spline_circle`. The 65 direction
samples establish the sweep and estimate its size. Recognition requires
enough sagitta and a bound over every active rational Bézier span.
[StepCubicExtrusionCircleParityTests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepCubicExtrusionCircleParityTests.cs)
checks a true cubic cylinder through the public importer. A shifted
straight seam, an almost straight huge-radius arc and perturbations
between stations decline recognition. Short arcs and an unclamped full
circle exercise the positive path. The guard preserves the spline when
the proof fails.

The 100-class STEP run passed 974/974, including 12 trim and eight
recognition cases. No tests were skipped, cancelled, flaky or timed out.
Geometry test assembly SHA-256 `5712105BB37DFCC94DBBDF6A5E0D8D223942B962E5641B260047247598B81A68`. The linked receipt reviewed
102 batches with 14 resolved cases and zero pending rechecks.
The incremental build took 39.490 s, freezing took 45.450 s and the
targeted runner took 58.632 s. This candidate used the local restore
cache. The comparisons use the pinned source and constructed STEP inputs.

### Waves 2E99–2E99k — spline boundaries and shell directions

**#34147.** On an open revolution with both profile endpoints on its axis,
the two meridians alone allow either sector. The STEP reader uses the
incident flats and adjoining parts of the same surface to confirm the side
in `solidcore-step/src/assembly/seams.rs::settle_lunes`. It checks edge
directions before repairing shell incidence and samples 16 intervals on
each shared meridian. An outer flat reaching the axis can contradict an
inward-facing side. A cavity can be authored in either orientation. A
contradiction or missing evidence leaves the shorter-arc rule in place.
The parameter chart uses the confirmed winding at both poles.

[StepTwoPoleSectorParityTests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepTwoPoleSectorParityTests.cs)
adapts the pin's two-pole cubic. The radius is `30t(1−t)`, so the sector
volume is `2700/7` times the angle in radians. At 4.7 radians, selecting
the complementary angle loses about 1,202.2 cubic millimeters.
The import tests cover nine widths from 0.2 to 6.2, including both sides
of π, reversed loops, wrong sense, disagreeing flats, both orientations of
the inner shell and complementary sectors with a common or duplicated
support. They check trim pairing, shell topology, diagnostics and volume.
The wide contradictory-flat control checks the magnitude of the smaller
sector as in the pin.

**#29404.** A projected trim crossing a C0 knot line within 1e−6 of
a fitted endpoint in UV can leave a vanishing control span.
[SurfaceKnotLimitParityTests](../../tests/TedToolkit.Geometry.Tests/BSplineSurfaceTests/SurfaceKnotLimitParityTests.cs)
checks both directions, a clipped interval, a stretched chart and crossings
far enough from both endpoints for a split.
[StepSplineKnotLimitParityTests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepSplineKnotLimitParityTests.cs)
reads the STEP text in the pinned `solidcore-step/tests/knot_line_slab.rs`.
The interior knot on the roof divider falls just past the support knot. The body must pass
trim-parameter matching, a manifold check, full B-rep validation and a
volume comparison with 375 cubic millimeters.

2E99 passed 88/99 targeted tests. Seven sector and four knot-limit cases
failed. On 2E99b the same 11 case IDs and arguments passed, including the
wide cavity in both orientations. The wider run passed 298/299. Direct
inspection of the frozen import found 94 cubic UV controls on each side
of shared edge 1. The first control span flagged for repeated poles ran from
0.9999997615814209 to 0.9999998211860657. The measured volume agreed with the 375 mm³ reference. Full validation still failed on both uses.

On 2E99c the 486 targeted tests passed. A separate inspection of both
uses on the frozen assembly exposed a narrower failure. Uniform sampling
at 513 parameters measured about 7.16e−15 mm. Sampling every nonempty
knot interval at 257 stations measured 4.48848e−5 mm. The imported edge
still held only the file uncertainty of 1e−7 mm. Neither the correct
volume nor the repeated-pole check detects this local mismatch.

**Gap coverage.** The two limits in the pinned
`assembly.rs::raise_edges` call serve different purposes. Half the held
tolerance is sufficient for an early exit. Half the maximum growth is the
largest acceptable final proof. At the subdivision floor, the STEP path
can accept a finite enclosure up to that ceiling when the other pieces
have also been enclosed. A failed evaluation still declines the proof.
The slab test checks 257 stations on each nonempty interval in the union
of both knot sequences for each use of the divider. Both sides must fit within
the final edge tolerance, capped at 1,000 times the file uncertainty.

**#30048.** The initial trim fit uses the written spline. A retry can
continue each open end by up to one tenth of the corresponding original
end span. It keeps the original parameters and uses homogeneous
coordinates for rational patches. A closed direction, nonpositive weight
or excessive request refuses the extension. When the reader has no
usable authored parameter curve, it tries the 17 spatial stations per
edge on a wider temporary patch and keeps only the extension needed by
the accepted loops. [StepOpenSplineExtensionParityTests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepOpenSplineExtensionParityTests.cs)
checks the patch domain, the neighboring face, the lifted trims and the
body note. [StepSplineContinuationTests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepSplineContinuationTests.cs)
covers the rational control net and the individual end-span limits.

**#29426.** `solidcore-step/src/assembly/seams.rs::Perpendicular::span`
requires the radial bound of the control hull to exceed the working
tolerance. A nearly antipodal pair can fail that check just inside π.
The reader bisects the span, up to depth four, and measures the two
ranges before choosing the seam.
[StepHalfTurnRimParityTests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepHalfTurnRimParityTests.cs)
uses a STEP cylinder with rational cubic rims. The first import keeps both actual half-turns
on their original clocks. The near-half-turn and clear controls
vary height to keep the original spline in the public import.

After normal lift certification refuses a piece, the STEP retry checks
for a spatial knot whose UV enclosure lies within 1e−6 of a first
derivative break on the support. The two sides of a carrier knot may
need different derivative bounds. On each smooth trim interval, bounding
the first derivative about a midpoint gives a second enclosure for UV.
Intersecting both boxes can rule out a spurious crossing. The tighter
proof reuses the depth-first order, the published file uncertainty and
the growth ceiling. A completed certificate stays authoritative because
a second use inherits the first use's guide allowance. The frozen 2E99j
body held approximately 8.98517e−5 mm at the divider and both uses had
a measured maximum gap of 4.48848e−5 mm.

**#31145.** Shells in a STEP solid can each have their own sense.
The reader checks the orientation it received against the signed
volume and the sum of the absolute face fluxes about a common center.
An estimate with a margin greater than 1/16 can retain the authored
orientation. A sign change requires certification. Parity repair also
requires a certificate. The work budget includes initial cells and
subdivisions, with a 16,384-cell ceiling on the bounded path.
[StepVoidShellOrientationParityTests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepVoidShellOrientationParityTests.cs)
covers one and five voids, a reversed inner shell and a reversed first
face. The limited volume path is exercised before and during subdivision.
The STEP reader can distinguish the file's winding from the record
importer's later cavity correction.

**#34366.** Record conversion follows
`solidcore-kernel/src/topology/brep/cavity_shells.rs` at the managed
record boundary. It finds the outside from region adjacency. For a
material shell with more than one boundary it can reverse a cavity whose
certified volume sign matches that of its exterior. The two regions
sharing an interface keep opposite uses. An undecided sign leaves that
pair as written.
[BrepCavityOrientationParityTests](../../tests/TedToolkit.Geometry.Tests/BrepConverterTests/BrepCavityOrientationParityTests.cs)
exercises both public conversion paths, an enclosure out of order, one
or two cavities, an unreachable exterior and a globally inverted body.
The two-cavity part has volume 14,488 mm³ and area 4,984 mm².

**#32465.** [StepSplitBallSideParityTests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepSplitBallSideParityTests.cs)
checks four cuts, each at the origin with a split meridian and with
the support moved in both the split and continuous representations.
All 12 variants check the solid and its area and volume. The same
world-space point on either pole may represent both angular limits.
The incident planes do not justify a rotation of a spherical chart
with an existing retraced meridian.

**#32466.** [StepTouchingSphereParityTests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepTouchingSphereParityTests.cs)
exercises seven directions for a point contact and five placements
apiece with a vertex or a hole next to a retraced seam. The existing spherical chart
recognizer already preserves the frame in those cases. The public solid
and shell calls check the support axes and the retained trim clocks.

**#34309.** A shared spherical support can have a retraced meridian in a
single loop. The new check includes the join between the last and first
uses. Opposite uses of the same edge at an actual pole keep the original
seam. A pole on an ordinary rim makes the winding test ambiguous and
the other faces can still select the chart.
[StepSphereSharedSupportSeamParityTests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepSphereSharedSupportSeamParityTests.cs)
uses the pinned `step_poles.stp` as a basis for three constructed inputs.

**#31145 reference change.** Entity #52 uses #42 to reverse the exterior
shell #10 while #50 and #51 retain #10. The current
`solidcore-step/src/assembly.rs` reports that reversal on a solid with
cavities. The ninth field of the historical capture records whether
the reader reported the file tolerance. Shell diagnostics are independent of that field.
2E99k checked the exact reversal message for #52 but used the presence
of any note on the other rows. Wave 2E100 checks the file-tolerance
flag on every row, following `tests/Reference/SolidCore/src/step_file_import.rs`,
and checks the single exact reversal note on #52 separately.

**Release verification.**

The coordinator copied the pinned STEP slab by the existing test reference
link. Only its Part 21 section is read. No native test executable, new
native capture or historical allowance replacement was used.

* 2E99d selected 109 classes. It passed 1,053/1,054 after the spatial
  continuation, roof-gap check and seam clearance guard were staged.
  The new roof check cast the trim through the wrong spline type.
  The class query also missed the new continuation and angular tests.
* 2E99e fixed the trim type, selected those classes explicitly and exposed
  five failures in 135 cases. A breadth-first proof spent its work budget
  before clearing the carrier and disturbed two coil certificates.
  The near-π negative control had moved its own control hull off the
  cylinder. A projected continuation moved an untouched V endpoint by
  one rounding step. 2E99f passed 135/136. The interval enclosure, radial
  geometry, projected endpoints and slab were corrected. One stored
  allowance on the 0.998 coil still differed.
* 2E99g and 2E99h stopped at compilation on vector scaling and tuple
  type inference respectively. 2E99i passed 1,308/1,315. The 0.998 coil,
  the STEP body order, four cavity cases and one cell-budget case failed.
  2E99j passed 196/197, including the STEP slab, three tangent coils and
  17 sphere cases. The historical note for #52 still differed.
* 2E99k passed all 1,335 tests in 123 classes, with zero skips. The
  incremental Release build took 74.89 s. The targeted run took 82.68 s.
  The manifest covered 1,000 frozen files. The receipt links 113 batches
  with zero pending rechecks. Earlier targeted failures were checked by
  case ID and arguments on the later candidates. The last unfiltered run
  remains 2E88. The 2E99k test assembly SHA-256 is
  `CA7253DC0C1C2D050D8A85DF35DACB0C5A04F9BBB06E2281D4661188098C1B1A`.

### Waves 2E100–2E100c — conical STEP faces, line trims and weld ends

**#33979.** [StepNearCylinderParityTests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepNearCylinderParityTests.cs)
covers the raw half-angle in `solidcore-step/src/geom_tests.rs` and the
file cases in `topology_tests.rs` (#33823). A zero angle and both signs
of a rounding-sized angle remain available on the authored support.
Only the bounded face can determine whether the cylinder of the same
reference radius fits. The reader bounds the change in radius over the
boundary supports. A single loop winding around the apex keeps its cone.
For offsets it tests the composed radius. The CADIR reader uses the
stored support, matching `solidcore-cadir/src/lib.rs`.

**#32683, line segments.** A STEP line is stored as a segment with the
trim on the same parameter interval. Following `solidcore-ops/src/curve_gap.rs`
and `solidcore-kernel/src/curve/line.rs`, the STEP proof builds a linear
spline through the two evaluated endpoints. It subtracts the rounding
allowance from the early exit threshold and adds it to the cutoff.
The final certificate includes that allowance. If it cannot prove a
finite bound within the growth limit, the reader uses the existing
17 stations. [StepLineSplineLiftParityTests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepLineSplineLiftParityTests.cs)
replaces the spatial spline in `step_spline_shell.stp` with a line at
twice unit speed. A cubic trim originally on 7 through 11 agrees at all
17 stations and peaks at δ/(2√3) between them. The public import checks
both endpoints, the recorded trim and the unaffected edges. A restricted
interval and a refusal at the cap exercise the internal proof.

**#32683, rational circular forms.** The
[stored conic cases](../../tests/TedToolkit.Geometry.Tests/StepTests/StepStoredConicLiftParityTests.cs)
read `cylinder_nurbs.step` and `dome_nurbs.step` from the pinned
`tests/step-conformance` directory. Both imports keep two weighted
quadratic arcs on integer intervals and 1e−7 mm on every edge, as in
`solidcore-step/src/topology_tests.rs::spline_circles_a_rounding_past_a_quarter_line_end_on_it`.
The cylinder has two labeled rims. The dome stores one labeled circle and
an exact rational quarter meridian from the spline patch. Its start,
end, midpoint and radius are checked on [0, 1]. The final lift proof
checks both uses of the seam and the rims against the fitted trims.
The two authored files supply spatial curves without parameter curves.

**#34257, single-target solves.** [NetworkDerivativeFitParityTests](../../tests/TedToolkit.Geometry.Tests/NetworkDerivativeFitParityTests.cs)
exercises the single-target adapter in `BSplineSurface.CertifiedGordon`.
It extends the source-level witness in `solidcore-kernel/src/nurbs/network.rs::fit_failed`
to both derivative fields. Four distinct sites on one cubic span put
the first interior pivot below the solve floor. The refusal identifies
the authored family, index and derivative flag. Repeating a site gives
an argument error. The shared solve and input preflight retain their own
public witnesses. A public derivative failure and a fresh native capture
remain open.

**Audit #31513.** The pin moves Size, End and Placed to
`solidcore-weld-values/src/lib.rs`. The managed joint record addresses
a part, an edge and two leg lengths directly. It has no variant tag for
an unknown choice of size or placement. The current API for throat
conversion computes leg length separately. The managed end enum can
carry an unrecognized value. `solidcore-ops/src/bead.rs::bead_end`
refuses it before constructing the weld. A complete closed path skips
the end planner, so the same check now runs before dividing that path
into four zones. [WeldBeadCurvedSpanTests](../../tests/TedToolkit.Geometry.Tests/WeldBeadCurvedSpanTests.cs)
and [WeldBeadPortableSolidTests](../../tests/TedToolkit.Geometry.Tests/WeldBeadPortableSolidTests.cs)
cover empty and merged spans, either invalid end and the priority of a
bad first support. See the joint record and the two end planners for the supported shapes.

**Release verification.** Wave 2E100 passed 1,727 of 1,728 cases in
167 classes. Incremental build took 65.83 s and the targeted run took
127.35 s. The file-order capture and the line, network and weld cases
passed. The sole failure exercised STEP import followed by CADIR export
and reimport. The STEP rims carried rational forms with authored circle
labels. The writer used the spline fallback. Reimport rejected a face
domain outside its spline's support. The direct CADIR case in 2E100b
preserves the original ID, angle (0.0002 radians), radii and file
tolerance (0.005 mm). It checks the cone stored explicitly in the input,
including its topology and the height of its chart. Wave 2E100d replays the original
STEP-to-CADIR path separately.

2E100b passed 491 of 492 cases in 38 classes, including all 15 near-cylinder
rows. Build took 33.34 s and targeted execution took 65.11 s. On the dome
the fitted boundary supplied a seam parameter of 9.02916624220919e−48.
The corresponding STEP vertex coincides with the evaluated knot at zero.
The spline cap now checks that spatial witness before constructing the
seam and both UV uses. The rule protects distinct nearby vertices and
the first distinct knot. The integer-parameter assertion is exact.

2E100c passed all 621 cases across 51 classes. The incremental build
took 7.71 s. The targeted run took 75.93 s. Both earlier failures passed
with the original case IDs and arguments. The runner verified 1,002
frozen files after execution. The receipt links 116 batches with 14
historical resolutions and no pending rechecks. The latest unfiltered
local run is still 2E88. The 2E100c test assembly SHA-256 is
`F7A8DA4CB1B0ADE7A5A9EBF2ECC0FF064AD26AA8BEA9C280868BDBD3DDA88BEA`.

### Waves 2E100d–2E100f — CADIR cone bands, planar trims and extension checks

**#33979.** [CadIrImportedConeBandParityTests](../../tests/TedToolkit.Geometry.Tests/CadIrImportedConeBandParityTests.cs)
reads the original 2E100 wall from STEP at half-angle 2e−4 and writes it with
a CADIR tolerance of 0.005 mm. A complete circle has a four-quarter spline
interval but the analytic label runs in radians. A cone band needs two
verified rims. The writer checks the canonical band and each rim against
its circle, then reads the proposed sheet before committing the pair.
An unproved rim keeps both splines. This follows the named interval path
in `solidcore-cadir/src/write.rs`. The test compares the two analytic
circles, the stored angle, the seam and both heights. A stale label on
either rim must produce the same fallback as removing both labels.

**#32683.** [StepPlanarSplineLiftParityTests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepPlanarSplineLiftParityTests.cs)
covers a generated planar parameter curve. The authored spatial spline
moves above and below a plane entirely within one 1/128 span. All 17
stations and the span midpoint land exactly on the plane. On an explicit
plane the reader bounds the recovered lift on a patch covering the loop.
The file's measurement precedes this step. At 1e−4 mm with a 0.0005 mm
control displacement the edge and both vertices must cover twice the
interior peak. At 1e−7 mm the same proof exceeds the growth ceiling.
The sampling fallback retains the stated allowance.

**#32004.** [SheetExtensionLabelLiftParityTests](../../tests/TedToolkit.Geometry.Tests/SheetExtensionLabelLiftParityTests.cs)
covers the exact extrusion net in `query/curve_surface_gap.rs` and the
moved-edge witness in `topology/brep/trim_extend/curved.rs`. A spline
extrusion with the original profile clock can use the existing spline
proof once the reconstructed net, axis order, knots, weights and domains
agree. A hidden bump between stations must fail certification. A changed
label, subrectangle or unrelated clock leaves the proof open. This scope
covers the witness. Other extension topologies remain open.

**Release verification.** The 67-class group 2E100d passed 692/693
with no skips. The incremental build took 99.71 s and tests took 58.31 s.
The CADIR round-trip test expected a Cartesian spline record. The frozen
STEP input retained homogeneous controls on both circles over [0, 4].
The authored cone chart ran from −3.55e−19 to 10.000000000000002 in V.
The writer now proves the full turn on the original homogeneous controls
and rebuilds the canonical cone with the stored height knots. The two
projected heights must still agree to roundoff. The spline net comparison
remains exact. A trial read keeps the final JSON independent of the probe.

The final 2E100e Release candidate passed 360/360 across 35 classes, with
zero skips, cancellations or timeouts. The incremental build took 46.27 s
and tests took 11.01 s. The runner verified 1,002 frozen files. All three
earlier failing cases passed in this run on the same test IDs and arguments,
including the original STEP cone round trip and both stale-label controls.
The five targeted reports cover 2,054 distinct case IDs and argument sets.
Every case has a pass. This total includes earlier builds. The receipt
links 118 batches and has no pending rechecks. The latest local unfiltered
checkpoint is 2E88. The 2E100e test assembly SHA-256 is
`485BC40D29DF0A7A9A6396F8807DDBCB58DD9541011A0FCA72D529563653E1E3`.

2E100d passed 692/693 in 67 targeted classes. Build took 99.71 s and
tests took 58.31 s. The cone round trip stopped on the first edge.
The original STEP import stores homogeneous quadratic controls for both
rims over [0, 4]. The first writer proof required a Cartesian control
record. In 2E100e the writer checks each turn on its original homogeneous
controls and uses the authored height knots for the canonical net.
Both projected endpoint heights must still agree within the trim
roundoff budget. The canonical spline comparison is exact.
2E100e passed all 360 cases in 35 classes including that round trip
and both stale-label controls. Build took 46.27 s and tests took 11.01 s.

**2E100f passed 482/482 in 43 classes.** This candidate removes one
trailing blank line from the derivative diagnostic test. The build
took 45.10 s and targeted execution took 62.53 s. There were no skips,
timeouts, cancellations or flaky results. The runner checked 1,002
frozen files after execution. All three failures from 2E100 through
2E100e passed again with matching case IDs and arguments. Across the
six targeted reports, 2,054 distinct case keys each have a pass. The
final receipt links 119 batches with zero pending rechecks. Full-suite
verification remains at 2E88. Test assembly SHA-256 follows.

`32A878B4DB8A5B3964A5272739EC4A6C916CDF3FC3F21EBE47521DFED9285612`

### Wave 2E101 — signed reach and exact face picks

**Q2 #32664.** `crates/cad-geom/src/vector.rs` adds the geometry used by
selection. [DirectionalReach](../../src/TedToolkit.Geometry/DirectionalReach.cs)
maps `direction_between` to `TryGetDirection`, `reach_along` to `TryMeasure`
and `arc_reach_along` to `TryMeasureArc`. The first point wins a tied
maximum. A partial arc must reach both the other end and the supplied
halfway point under the same rotation. A full turn takes its radial
direction from the first end. The solver tests the stationary projections
on the swept interval, including a minimum opposite the maximum.
[DirectionalReachParityTests](../../tests/TedToolkit.Geometry.Tests/DirectionalReachParityTests.cs)
ports all four `select_tests` groups. It also checks extreme direction
scales and the transition to a full turn. The selection command belongs
to the host.

**Q2 #33410.** The caller supplies a face, a nearby point and a positive
finite distance in model units. The managed
[Brep.TryGetFacePointClearOfEdges](../../src/TedToolkit.Geometry/Brep.FacePickPoint.cs)
follows `solidcore-kernel/src/query/api_queries.rs::face_point_clear_of_edges`
and `solidcore-ops/src/measure.rs`. Chart seams are excluded from the
clearance calculation. The search visits every interior interval on
twenty lines in each surface direction, using the midpoint rule from
`topology/face/p2.rs::interior_line_samples`. The required clearance
is the smaller of the requested reach and half the best observed gap.
The existing interior sampler still takes the first result at its
own fraction. [ExactFacePickParityTests](../../tests/TedToolkit.Geometry.Tests/ExactFacePickParityTests.cs)
ports the box and periodic-wall cases from `solidcore-ops/tests/measure.rs`.
The ring from `doc/src/name_lookup.rs` checks both placements at 16
angles each. The result must select the same face and clear the exact rim.
The calling host owns the default distance and the stored-point fallback.

**Release verification.** The incremental build took 101.11 s. The
targeted group passed 90/90 cases in 15 classes in 4.31 s.
The runner checked 1002 frozen artifacts after execution. The
receipt links 120 batches with zero pending rechecks. The local
unfiltered checkpoint remains 2E88. The test assembly SHA-256 is
`80348186800895ED77F1C8882D500C66A04AA1401EB7B80777D29180FD05100A`.

### Wave 2E102 — moved edges on analytic supports

**N3 #32004.** The fitted edge check in
`topology/brep/trim_extend/curved.rs::moved_edge_gap` uses the definition
allowance from `query/curve_surface_gap.rs::net_to_surface_bound`.
[SheetExtensionAnalyticSupportParityTests](../../tests/TedToolkit.Geometry.Tests/SheetExtensionAnalyticSupportParityTests.cs)
covers sphere and torus patches cut between quarter turns and both axis
orders of a placed revolution. The witness rebuilds the spline chart and
compares knots, weights and controls. A changed net or a clock that
cannot be recovered leaves the result unproved.

[SheetExtensionPlaneWitnessParityTests](../../tests/TedToolkit.Geometry.Tests/SheetExtensionPlaneWitnessParityTests.cs)
checks `plane_gap_bound` and `plane_net_to_surface_bound`. For a clamped
bilinear patch, every projected control must fit inside the patch. The
bound adds the twist of the fourth corner and the offset between the
stored net and the plane. A large translated plane checks all four
offsets against exact integer arithmetic. A jump at an interior knot
prevents a whole-interval certificate. An inconclusive enclosure falls
back to subdivision. Constructing extensions on arbitrary trims remains
open.

**Release verification.** The incremental build took 114.77 s. The
targeted group passed 205/205 cases in 24 classes in 86.04 s.
The runner checked 1002 frozen artifacts after execution. The
receipt links 121 batches with zero pending rechecks. The local
unfiltered checkpoint remains 2E88. The test assembly SHA-256 is
`56836E96208AE4B9F88F4A7E1F3A8679BAAC623B42158E76CC56A5E9259A3639`.

### Additional native performance audits

| Upstream | Disposition |
| --- | --- |
| `263f90e` | Source check-memo salt removes only the editing flag; that flag selected a trim-cache path and did not change the checks. Managed `BrepValidationMemo` uses immutable snapshots plus validation level, tolerance scope and geometry input keys. |
| `a67d535` | Native ownership-taking check performs the same tests and uses the owned edge order, avoiding a second copy. Managed `BrepOperations.Check` converts one record and checks that snapshot directly. |
| `13290f5` | Native septic Bézier samples use an in-place eight-control row instead of allocating at each de Casteljau level. Managed `SurfaceParameterCurves.Folded.cs::CheckPiece` already evaluates each sample in a stack-local eight-control row. |
| `2c4b365` | Native SVD reflection skips the trim proof before a mirror that will regenerate trims. Managed `Brep.Transform` maps one affine transformation directly, reverses face uses when required and retains the existing UV intervals. |
| `7e1fc6e` | Native closure-strip work is scheduled in parallel but accepted quadrature parts are accumulated in the original order. Managed serial closure integration in `Brep.FaceMeasureClosure.cs` has no parallel ordering change to migrate. |
| `b7c0d75` | Native scaled subnormal products and outward rounding retain their bits. Managed `RoundedInterval` and the curve directional-end widening use hardware arithmetic. The source-specific optimization has no new numerical contract. |
| `a125c48` | Native row and Householder dot workers reduce terms in their original order. Managed `SetbackLeastSquares` retains ordered serial dot products. |
| `025b720`, `9a09ca1` | Native work-ahead takes a span certificate only with its original starting level or when the level is immaterial. Untaken pieces do not change the accepted walk. Nested work shares the workers. Managed certification remains separately scheduled. |
| `611d0f8` | Native equal-area Simpson terms are evaluated beside each other and reduced in node order. Managed `GetEqualAreaThumbweight` evaluates its area sum serially. |
| `967940d` | Native sampled span workers retain the original accepted error, stations and halving order. The sampled-mode geometry contract remains a separate migration obligation. |
| `b8f79fc` | Native scale search stops speculative attempts whose outcomes cannot be consumed. Managed `SetbackScale.BisectThousandths` selects only the next bisection candidate. |
| `2bfdfd7` | Native compile-time attempt logging captures path names, outcomes and diagnostic values, and its records never feed operation results. This is native diagnostic infrastructure. |
| `75e30e9`, `b984f1c` | Native golden files re-record changes originating in other behavior commits. Retain existing managed observation provenance. The actual trimmed and twisted-cut operations and draft cases stay open in their respective behavior batches. |
| `fa6e55c`, `68f62a9` | Native truth tests replace digests with in-domain trim and face-derived point-classification checks. The current managed plane-trim witnesses pass. The larger native trim matrix, pointer-check immutability and all editing-mode face cases still need matched evidence. |

## Delivery and verification

1. Match each candidate to the current managed public entry point, upstream
   source and witness. Coalesce related rows only after tracking their proof
   obligations. Use baseline probes to establish existing parity where possible.
2. Review shared numeric, spline, trim and topology contracts before their
   consuming Boolean, blend and offset batches. Keep moved values compatible
   with existing managed records. Re-evaluate performance and certification
   mode separately from geometry outcomes.
3. Confirm current reference probe dependencies and fixture layouts. All
   157 literal external fixture paths and three external globs used by the
   managed Geometry test project have the same blobs or matching path set
   across these pins. Retain historical JSON with its original provenance.
4. For each accepted managed behavior, replay native inputs, record numeric
   and topology checks and typed refusals in TUnit, and compare native and
   managed results. Use the [Release batch receipts](README.md#release-batch-receipts)
   for targeted and full-suite outcomes, carrying unresolved cases to the next
   frozen candidate. The previous receipt has no pending rechecks.
5. Update the main ledger with comparison evidence and mark each affected
   row below. The migration is complete after every in-scope behavior has a
   current-pin disposition and all pending cases close on frozen candidates.

## Mirror review queue

The commit links identify the upstream change and its complete diff. The source
column shows one representative changed file; further paths and regression
inputs are available through the commit. Rows without evidence remain pending. The initial
classification is subject to correction from the actual managed comparison.

### NURBS, surfaces, SSI and numerics

| Upstream change | Review | Batch | Representative path | Status |
| --- | --- | --- | --- | --- |
| [`aad18a6`](https://github.com/tangency-labs/solidcore/commit/aad18a6ac153b1dff67706507b51b33bd31f77d3) #32004 Surface Extend: prove the moved edge lies on its surface | Behavior | N3 | `crates/solidcore-kernel/src/kernel.rs` (+3) | Partial — wave 2E102 checks exact extrusion, sphere, torus and revolution charts and bounds bilinear planes. General trimmed extensions and other carriers remain |
| [`325db18`](https://github.com/tangency-labs/solidcore/commit/325db18503ea2a262fa0f6f4dfabaee178c228ad) #31352 Surface Extend: two strips at a corner extend at each other to meet and close it (#31078) | Behavior | N3 | `crates/solidcore-kernel/src/query/edge_turn.rs` (+1) | Partial — wave 2E79 The selected component can retain a prior joint when a distant component is present. Curved joins and general sewing remain open |
| [`873cdd2`](https://github.com/tangency-labs/solidcore/commit/873cdd23f8f6d2b9079ff593abc26fd96332dcec) #32294 solidcore: trimming a curve to a plane past the plane's own edges keeps only the part on the plane, once | Behavior | N2 | `crates/solidcore-kernel/src/surface/plane/p2.rs` | Verified — wave 2A (plane domain source-clock clipping and overlaps) |
| [`7881470`](https://github.com/tangency-labs/solidcore/commit/78814709a5b9f11b900755c61ed93fc666974418) #32334 solidcore: plane trim at zero tolerance keeps only the in-domain stretches (#32305) | Behavior | N2 | `crates/solidcore-kernel/src/surface/plane/p2.rs` (+1) | Verified — wave 2A (zero tolerance, clamped domain and boundary contacts) |
| [`cd37607`](https://github.com/tangency-labs/solidcore/commit/cd37607818f852a0ab82c095b63557d7a4ef8d06) #29319 solidcore: Local::of borrows the surface's control net instead of copying it (#28903) | Audit | — | `crates/solidcore-kernel/src/nurbs/srf_basic.rs` (+2) | Reviewed — active immutable source net read by line; no managed geometry change |
| [`74c579a`](https://github.com/tangency-labs/solidcore/commit/74c579a50c76a0d7790e6f5d115e87f42b76394f) #32968 solidcore-nurbs: a G2 patch's large banded solve shared over threads, same bits | Audit | — | `crates/solidcore-nurbs/src/ordered_solve.rs` (+4) | Reviewed — bit-preserving native scheduling; managed ordered serial factorization |
| [`9e2cf51`](https://github.com/tangency-labs/solidcore/commit/9e2cf518d33a4d5af1fc6aa7a26f620c44e3f09f) #32912 solidcore: a body's faces share their trim pieces over the beside pool | Audit | — | `crates/solidcore-kernel/src/beside.rs` (+1) | Reviewed — native mass-piece scheduling preserves sum order |
| [`b7e99e8`](https://github.com/tangency-labs/solidcore/commit/b7e99e8e564cd1cea5b44a7ef87a96d1ddaef4df) #33093 solidcore: work ahead a round of the workers at once; a lifted trim's parts ahead | Audit | — | `crates/solidcore-kernel/src/beside.rs` (+3) | Reviewed — native speculative work-ahead scheduling preserves consumed order |
| [`876dc74`](https://github.com/tangency-labs/solidcore/commit/876dc7452d17bed61faed8690d62873160bd398c) #33139 solidcore: a surface gap bisection's stack pieces worked out beside each other | Audit | — | `crates/solidcore-kernel/src/query/curve_surface_gap.rs` | Reviewed — native gap-bisection scheduling only |
| [`4664549`](https://github.com/tangency-labs/solidcore/commit/4664549db21e070d5c32dc0c14f377079c132f74) #32774 solidcore: a join of two near-identical lofted faces no longer hangs proving they coincide | Behavior | N2 | `crates/solidcore-kernel/src/surface/bspline_coincide.rs` (+3) | Partial — wave 2E92 exact rectangular restrictions of opposed lofts through 512 spans. General trimmed and bicubic joins remain |
| [`efbbe67`](https://github.com/tangency-labs/solidcore/commit/efbbe67fe32fa78822a6a08e726762be3f588e64) #31553 solidcore: unions of densely knotted lofts no longer spend minutes certifying surfaces that are far apart | Audit | — | `crates/solidcore-kernel/src/surface/bspline_coincide.rs` | Partial — wave 2E78 Small and dense chart probes can reject mismatches before the common grid. Native end-to-end timing remains open |
| [`f639165`](https://github.com/tangency-labs/solidcore/commit/f6391657bc029a48070038bcf9402dfca878b99e) #32744 solidcore: the T-spline library moves from crates/geom into solidcore | Audit | — | `crates/solidcore-nurbs/src/lib.rs` (+6) | Reviewed — wave 2E45 maps the six pinned files to cage, analysis, local insertion, tensor and Bézier operations. N5 keeps the document integration open |
| [`9d70607`](https://github.com/tangency-labs/solidcore/commit/9d70607cbc1147f853c4e2c7d0540f24f904d84f) #32677 Surface intersections: preserve spline bounds through subdivision | Behavior | N2 | `crates/solidcore-ssi/src/patches/intersect.rs` (+6) | Partial — wave 2E91 source proof for simple and repeated zero edges sharing a cell with a genuine crossing. General tangencies remain |
| [`4d48cfa`](https://github.com/tangency-labs/solidcore/commit/4d48cfa0682ac08f9fb1660ebcf21c4d27c6bc84) #32569 Rebuild Surface: refit B-spline faces to a chosen degree and span count, within a certified tolerance | Behavior | N4 | `crates/solidcore-kernel/src/geom/assert_array.rs` (+13) | Partial — wave 2E67 Ordered face and edge reports, measured continuity guards, split boundaries, whole-edge evidence on a curved neighbor and portable replay. Periodic follower charts and broader neighbor types remain open |
| [`4b4994f`](https://github.com/tangency-labs/solidcore/commit/4b4994ffcd1b7033c1e51c8cc7f145626a9e6a3c) #33396 NURBS evaluation: size the curve derivative and basis tables to the degree (same bits) | Audit | — | `crates/solidcore-kernel/src/nurbs/crv_nurb.rs` (+1) | Reviewed — degree/order-sized managed curve basis scratch already available |
| [`6ed560d`](https://github.com/tangency-labs/solidcore/commit/6ed560d0876738c479f883cf53320cec3bd84fc3) #33464 Kernel: thicken, offset and import spline nets past 2^18 points (an imported 869 × 515 aircraft loft) | Behavior | N1 | `crates/solidcore-kernel/src/eval/spline.rs` (+7) | Verified — waves 1E, 1F and 2D4 (full 300 × 240 fuselage thickening and portable form) |
| [`483bbfc`](https://github.com/tangency-labs/solidcore/commit/483bbfc7b4daf6e5fe793f4111cbe75249a99e42) #33484 NURBS surfaces: size the first-derivative tables to each direction's degree (same bits, up to 15% faster on ruled walls) | Audit | — | `crates/solidcore-kernel/src/nurbs/srf_nurb.rs` | Reviewed — separate U/V managed allocation sizes already available |
| [`fefc5a2`](https://github.com/tangency-labs/solidcore/commit/fefc5a290b4e155e9e50bfcdfe2d821d32ebc357) #33514 solidcore: offset fields, a live edit of a spline surface that follows the surface's later changes | Behavior | N4 | `crates/solidcore-kernel/src/nurbs.rs` (+2) | Partial — wave 2E67 Six fixed field checks, direct displacement samples, weighted replay, open charts and the boundary threshold at a repeated knot. Open-net values still lack independent native capture |
| [`291d955`](https://github.com/tangency-labs/solidcore/commit/291d95591f096e2212df97e33c324fcbd053c1ad) #33667 solidcore: a translated copy of a fitted trim reads back its proof | Behavior | N2 | `crates/solidcore-kernel/src/query/curve_surface_gap.rs` | Verified — wave 2A (translation-invariant certified fit reuse and proof-key bounds) |
| [`2411e74`](https://github.com/tangency-labs/solidcore/commit/2411e74960bd661a7985faa72cfb8e8eccf83581) #33790 Kernel stub: stand-ins refuse instead of answering wrong values, and fuzz sample shapes move to cad-geom | Behavior | N1 | `crates/cad-geom/src/lib.rs` (+1) | Reviewed — SolidCraft host stub and fuzz tooling (no managed runtime path) |
| [`be9b17e`](https://github.com/tangency-labs/solidcore/commit/be9b17e420c900d5e6d805d58ba52abbaa494328) #33534 solidcore-ops: Edit Face's in-place edit of a spline face by an offset field | Behavior | N4 | `crates/solidcore-kernel/src/nurbs/offset_field.rs` (+3) | Verified — wave 2E67 All five pinned operation tests, matching controls on adjoining sheets, closed walls, unchanged radial uses and refusals for cropped spline supports |
| [`7365d81`](https://github.com/tangency-labs/solidcore/commit/7365d818ecc359efd832c40422589b7b9905135e) #33998 solidcore: a B-spline curve check finds coincident control points at its end as at its start | Behavior | N1 | `crates/solidcore-kernel/src/nurbs/b_spline_curve/p3.rs` | Verified — wave 1B |
| [`4c1d529`](https://github.com/tangency-labs/solidcore/commit/4c1d529bac0ef0b21d5b8fb2628d97349682fede) #34117 solidcore: the global solver's maximising start and Rayfire split order hold for every set-up | Behavior | N1 | `crates/solidcore-kernel/src/geom/global_solver.rs` | Verified — wave 1D |
| [`f3e59bb`](https://github.com/tangency-labs/solidcore/commit/f3e59bbb88c04de0e3831a729979baaa33a5c67d) #34011 solidcore: a perspective-projected curve's derivatives are those of the projected curve | Behavior | N1 | `crates/solidcore-kernel/src/curve/projected_curve.rs` | Verified — wave 1A |
| [`94e836a`](https://github.com/tangency-labs/solidcore/commit/94e836a8d2ba237692d8d5787ca122cf3d168829) #32926 Surface Extend: Curvature builds every distance on a B-spline edge that it can reach (#32920) | Behavior | N3 | `crates/solidcore-kernel/src/surface/extend.rs` (+1) | Partial — wave 2E78 Ten-row curvature reach and rational leg projection through the sheet entry point. General rational reach remains open |
| [`819f0e0`](https://github.com/tangency-labs/solidcore/commit/819f0e0c1fe25872c8599e59a8abbf5912961aef) #33814 Spline edit: a dart-shaped flat face whose Coons patch folds at its reflex corner is refused | Behavior | N4 | `crates/solidcore-kernel/src/topology/brep/sheet.rs` (+1) | Verified — wave 2E21 reflex prism refusals, convex neighbors and triangular inset control |
| [`53a564c`](https://github.com/tangency-labs/solidcore/commit/53a564c38ee938baa80edbc969bae843aaa848f0) #33669 Kernel: degree elevation stays on the curve when two knots are ulps apart | Behavior | N1 | `crates/solidcore-kernel/src/nurbs/crv_tool/p1.rs` (+1) | Verified — wave 1B |
| [`192fc1a`](https://github.com/tangency-labs/solidcore/commit/192fc1a4ac8f9ac9a93eedc09f02a94458e9a2ba) #33547 Enclose rounding when restricting SSI faces | Behavior | N2 | `crates/solidcore-ssi/src/patch.rs` (+1) | Verified — wave 2E82 Public patch restriction preserves original-coordinate enclosures through chart clipping, multiple knots, homogeneous projection and two-axis splits, including weight and degree refusals |
| [`268b844`](https://github.com/tangency-labs/solidcore/commit/268b844f5e11eabd218a0fb0d5f761461c675cff) #33579 solidcore: the bounding box of a 'line' Bezier span of degree 4 or more covers where it runs past its ends (#33569) | Behavior | N1 | `crates/solidcore-kernel/src/nurbs/b_spline_curve/p2.rs` | Verified — wave 1C |
| [`9eda27d`](https://github.com/tangency-labs/solidcore/commit/9eda27dd42675a00796b6683ac88d2ef9462434e) #33577 solidcore: bernstein_roots returns a root on a split point once (#33570) | Behavior | N1 | `crates/solidcore-kernel/src/query/tangent_edge.rs` | Verified — waves 1C and 1F (root, rail and portable cubic restriction) |
| [`f2beb01`](https://github.com/tangency-labs/solidcore/commit/f2beb019394ab8b2ab0343427bd9567fe0123afd) #33136 Kernel: a cone that ends near its apex keeps its frame and its angles when it is read far from the origin | Behavior | N1 | `crates/solidcore-kernel/src/surface/cone/p2.rs` (+1) | Verified — wave 1D |
| [`df66a8a`](https://github.com/tangency-labs/solidcore/commit/df66a8a326f4382ea607a29caa80511781948c04) #33630 solidcore: deforming a spline's end keeps its side when the tangent asked is the one it has, and reads a rational end's tangent from its points (#33565) | Behavior | N1 | `crates/solidcore-kernel/src/nurbs/b_spline_curve_n_lib.rs` | Verified — waves 1A–1B (documented managed input limits) |
| [`9c12c09`](https://github.com/tangency-labs/solidcore/commit/9c12c091c6b370a711045f18808eefc6be3707d9) #33017 Surface Extend: meet the distance all along the edge, not only at its middle | Behavior | N3 | `crates/solidcore-kernel/src/surface/extend.rs` (+7) | Partial — wave 2E32 Certified row uniformity, analytical charts and geodesic distance on rectangular splines. General trim growth, curved neighbors and shorter uniform reach remain open |
| [`42493ff`](https://github.com/tangency-labs/solidcore/commit/42493ff238f04509967cf967bd63b8061a2d602f) #33964 Forms: Smooth and Even out take bumps and uneven spacing out of the selected points | Behavior | N5 | `crates/solidcore-forms/src/form_cage.rs` (+3) | Partial — wave 2E60 Ordinary, split, mirrored and radial controls, wall rims and one matched opening. Collapsed openings, filled leaf slots and matched split rows need integrated replay |
| [`65bc149`](https://github.com/tangency-labs/solidcore/commit/65bc1492204adb5a118b23717c5a4b872008608d) #33475 Kernel: thicken and offset a big spline net several times faster (its patches worked beside each other) | Audit | — | `crates/solidcore-kernel/src/offset/construction/sheets.rs` (+2) | Reviewed — wave 2D4 deterministic parallel offset work and native full-size fuselage witness |
| [`05e347b`](https://github.com/tangency-labs/solidcore/commit/05e347bcedefc8ea59ebdd924f9ca115210922ca) #32523 Forms: Pull moves the points of a Form onto a CAD body and proves the offset over the whole surface (#29425) | Behavior | N5 | `crates/solidcore-forms/src/form_cage.rs` (+22) | Partial — wave 2E60 Circular and refined placement, full disk and round-wall proofs. General clipping and compound target coverage remain open |
| [`27eb568`](https://github.com/tangency-labs/solidcore/commit/27eb56887011b4b50f3802086e03a2b49b10d56d) #35041 solidcore-nurbs: geom's spline types move in (spline, Grid) | Audit | — | `crates/solidcore-nurbs/src/grid.rs` (+7) | Reviewed — native spline/grid relocation with original re-exports |
| [`5a53eca`](https://github.com/tangency-labs/solidcore/commit/5a53eca6952434ec10a2545c2ad360b696b4cbaf) #33811 solidcore: joining two surface pieces keeps both when their knots across the joint differ | Behavior | N4 | `crates/solidcore-kernel/src/nurbs/srf_tool/p3.rs` | Verified — wave 2E22 both split directions, unequal transverse knots and homogeneous seam budget with partial row retention |
| [`cca95ef`](https://github.com/tangency-labs/solidcore/commit/cca95eff206aa0dce15396e09ba3a3ffbb919dea) #31971 Extend: Tangent runs off flat, and a strip can stand perpendicular to the surface | Behavior | N3 | `crates/solidcore-kernel/src/eval/surface.rs` (+4) | Partial — wave 2E79 A complete free side can stop on a plane at a shared parameter or along parallel translations of different lengths. Chains and general targets remain open |
| [`33a3601`](https://github.com/tangency-labs/solidcore/commit/33a360193e28ed4f2577f07b03890f9bd6788207) #34257 Boundary Surface: a failed curve fit says which curve and why, instead of "status 1001" | Behavior | N3 | `crates/solidcore-kernel/src/geom/spline_space.rs` (+1) | Partial — wave 2E100 the single-target solve identifies curve and derivative fields. Public derivative refusal and new native capture remain open |
| [`27c9b59`](https://github.com/tangency-labs/solidcore/commit/27c9b59e53c8b038224416c98ae93ae06eb17c93) #34169 solidcore: the degenerate row check measures a row's size, and calls a collapsed row degenerate only where an iso line collapses (#34157) | Behavior | N1 | `crates/solidcore-kernel/src/surface/surface/assert_valid.rs` | Verified — wave 1C |
| [`69f9f0c`](https://github.com/tangency-labs/solidcore/commit/69f9f0c0e13da0ea77ac3f5fc73ae1763554654a) #33312 Stop corner foot-on-surface Newton at the 3D coordinate rounding floor | Behavior | N1 | `crates/solidcore-kernel/src/blend/blend_corner/patch.rs` (+1) | Verified — wave 1E |
| [`7229f97`](https://github.com/tangency-labs/solidcore/commit/7229f97e6c5e85fb56ea874c3dc84db788769e3d) #34728 Surface Extend: refuse an extension that curls back through the face it extends | Behavior | N3 | `crates/solidcore-kernel/src/query/api_queries.rs` (+2) | Partial — wave 2E78 Oblique separating planes and a transverse return through a tilted right prism. General contact classification and sheet splitting remain open |
| [`5756059`](https://github.com/tangency-labs/solidcore/commit/5756059031507129b8e24733fb753d135919322a) #32327 Forms: make a Form circular about an axis, and keep it circular while you edit | Behavior | N5 | `crates/cad-geom/src/cage_symmetry.rs` (+5) | Verified — waves 2E40–2E60 Managed circular quad edits include kept-sector creases, placed axes, surface and control picks, scale, extrusion, splits and rebind. The host stores the session |
| [`6f07890`](https://github.com/tangency-labs/solidcore/commit/6f07890c2b4ec1393ec6c9c5e26b43d8bef3daad) #33292 Keep dropped UV trims within tolerance on spherical and analytic NURBS faces | Behavior | N2 | `crates/solidcore-kernel/src/intersect/surface_drop_lib/boundary_moves.rs` (+1) | Verified — waves 2A, 2C1 and 2D4 (four analytic forms and full native Shell/STEP roundtrip) |
| [`bc5d368`](https://github.com/tangency-labs/solidcore/commit/bc5d3685e4e32cc8a67cec75be0ceb2818f14104) #35146 Edit Face: any plane, cylinder, cone, sphere or torus face, through Convert to freeform, on its exact NURBS form | Behavior | N4 | `crates/solidcore-kernel/src/nurbs/offset_field.rs` (+4) | Partial — wave 2E67 Explicit support kinds, trimmed affine control nets and exact analytic charts including ordered rational sides. More general trim boxes and additional carrier clocks need replay |
| [`6ac5bec`](https://github.com/tangency-labs/solidcore/commit/6ac5beca6404dc03265e7be3689b5df874fc36c1) #32745 Surfaces: a freeform surface shaped by a grid of control points whose squares split in four and merge | Behavior | N5 | `crates/cad-geom/src/vec_geom.rs` (+3) | Verified — waves 2E40–2E48 Local cuts, rational edits, authored weights, placed picks, occurrence net, definition replay and sheet construction. The caller owns command history |

### Boolean, sew, topology and contact

| Upstream change | Review | Batch | Representative path | Status |
| --- | --- | --- | --- | --- |
| [`35b1ecc`](https://github.com/tangency-labs/solidcore/commit/35b1ecc2968cb3a2256cc11e245b3ba43c388e7b) #32180 Check: keep inner-shell containment ray crossings distinct on thin shells | Behavior | T1 | `crates/solidcore-kernel/src/topology/shell.rs` (+1) | Verified — waves 2D6–D9 spherical Boolean, cap inequalities and thin-shell containment |
| [`19c525c`](https://github.com/tangency-labs/solidcore/commit/19c525cfbdc744966e28fdb4a2efc8276d7d03c2) #32006 Boolean: keep near-pole cylinder-sphere breakout curves distinct from sphere poles | Behavior | T2 | `crates/solidcore-kernel/src/intersect/curve_class/p1.rs` (+9) | Pending |
| [`ad6af2a`](https://github.com/tangency-labs/solidcore/commit/ad6af2a869db64ebbbb7872946f4e9553034c3ff) #32244 solidcore: memoize the 3D loop-orientation walk | Audit | — | `crates/solidcore-kernel/src/geom/check_memo.rs` (+1) | Reviewed — kernel memo for spatial orientation only. Managed spatial and UV walks retain separate results |
| [`56cb97a`](https://github.com/tangency-labs/solidcore/commit/56cb97a715fe7ab733ed893b81854bda658b381b) #32197 Boolean: keep distinct linked tori non-coincident when their seams meet a contact circle | Behavior | T2 | `crates/solidcore-kernel/src/boolean/topology_intersector/p2.rs` (+2) | Pending |
| [`b3d4120`](https://github.com/tangency-labs/solidcore/commit/b3d412059711ccef13f997d7d29b64e75aa6e073) #32432 Boolean: pass face context to point drops in face intersection post-checks | Behavior | T1 | `crates/solidcore-kernel/src/topology/face/p3.rs` (+1) | Pending |
| [`b61a557`](https://github.com/tangency-labs/solidcore/commit/b61a557688cb7c108b5b2034cb49dbcdbcd92822) #32141 Split Body: a plane on one facet of a mesh-converted body cuts it (tangency-labs/solidcore#3700) | Behavior | T2 | `crates/solidcore-kernel/src/intersect/curve_class/p3.rs` (+6) | Pending |
| [`12a4573`](https://github.com/tangency-labs/solidcore/commit/12a4573c09b9c3e268d1c1102f8abbb6fefa2907) #32533 Kernel: a vertex loop's point goes to the piece of a creased surface it lies on | Behavior | T1 | `crates/solidcore-kernel/src/error/topology.rs` (+1) | Verified — waves 2D7–D9 vertex-loop ownership across both crease directions |
| [`93d7a96`](https://github.com/tangency-labs/solidcore/commit/93d7a96da51292cf436185a7dbe329102fdd163b) #31716 Combine: cutting a band touching a full-depth chamfered round pocket builds | Behavior | T3 | `crates/solidcore-kernel/src/boolean/topology_intersector/duplicate_edge_run.rs` | Pending |
| [`2c9c8a9`](https://github.com/tangency-labs/solidcore/commit/2c9c8a9ae905163075414592efa72b18d5711a3a) #32444 Split Face: a dense face split by a closed 3D spline builds its surface's decomposition twice, not once per span (#26359) | Audit | — | `crates/solidcore-kernel/src/kernel.rs` (+6) | Reviewed — per-surface decomposition reuse. Managed face split reads each trace and classifies fragments directly |
| [`6c0cd48`](https://github.com/tangency-labs/solidcore/commit/6c0cd4816694633501cc8c19fb28ee8af0715ce6) #32568 Boolean: cut a large torus slightly off its seam meridian without collapsing onto the seam | Behavior | T2 | `crates/solidcore-kernel/src/nurbs/b_spline_curve_n_lib.rs` (+2) | Pending |
| [`0e671d2`](https://github.com/tangency-labs/solidcore/commit/0e671d2f3782318e5f3cbd8901a0fcba67e2e976) #32331 Planar faces: fit single closed loops off the origin using the translation-invariant chord area sum | Behavior | T1 | `crates/solidcore-kernel/src/topology/trimming_tools.rs` (+1) | Verified — wave 2B-C1 (translation-invariant closed-loop normal and weighted multi-loop plane) |
| [`609fa27`](https://github.com/tangency-labs/solidcore/commit/609fa27661423d92e7b21dd0e46b4db8ae9c86a0) #32775 Kernel: a vertex loop's point in a later loop's region of a creased surface goes to that loop's face | Behavior | T1 | `crates/solidcore-kernel/src/topology/brep/p8.rs` (+1) | Verified — wave 2D9 multiple bounded loop groups and periodic seam ownership |
| [`d5990e0`](https://github.com/tangency-labs/solidcore/commit/d5990e089360f8000b47c7e98559ff2eb30df00d) #32776 Split Body: a sheet cuts from an inside corner at an acute angle | Behavior | T3 | `crates/solidcore-kernel/src/boolean/merge/p4.rs` (+10) | Pending |
| [`642f87e`](https://github.com/tangency-labs/solidcore/commit/642f87ea3dd1c07e62aa9daa975c3210b94eca8e) #32448 Boolean: a tapered Join extrude of a loft's flat circular end is united, not refused in the merge (tangency-labs/solidcore#3718) | Behavior | T2 | `crates/solidcore-kernel/src/intersect/surface_intersector/p3.rs` | Pending |
| [`6f17264`](https://github.com/tangency-labs/solidcore/commit/6f172646cdc7e4aced6a49d71827bb8288761666) #32502 Boolean: a drafted side that stops a hair inside the other body's wall is cut, joined and intersected instead of refused | Behavior | T3 | `crates/solidcore-kernel/src/boolean/merge/p4.rs` (+4) | Pending |
| [`d3d17e8`](https://github.com/tangency-labs/solidcore/commit/d3d17e8f35a7aacf2a8e8c41a9f465935049f2b4) #32661 Booleans: a ball joins a round post whose wall runs through its pole (#31802) | Behavior | T2 | `crates/solidcore-kernel/src/boolean/merge/p2.rs` (+1) | Pending |
| [`13edbe9`](https://github.com/tangency-labs/solidcore/commit/13edbe93bf83ebb1c94bc0ee09e29ed43c515790) #32763 Booleans: join a ring to a domed floor when holes touch the ring inner wall (tangency-labs/solidcore#3651) | Behavior | T3 | `crates/solidcore-kernel/src/topology/proto_topology/p1/proto.rs` (+2) | Pending |
| [`7e1fc6e`](https://github.com/tangency-labs/solidcore/commit/7e1fc6ea24882194538e0bc8ae3a04bf4099cc6f) #33007 solidcore-kernel: a face's closure strip pieces share the beside pool, same bits | Audit | — | `crates/solidcore-kernel/src/mass/integrator/properties.rs` | Reviewed — native strip scheduling preserves sum order; managed closure integration is serial |
| [`eccc8e1`](https://github.com/tangency-labs/solidcore/commit/eccc8e184a41cbd6d859ae134e185cd8f2c43aa8) #32381 Mirror and Pattern: a feature copied after a Move is copied where the Move carried it (#32379) | Behavior | T4 | `crates/cad-geom/src/values.rs` | Pending |
| [`75d51f3`](https://github.com/tangency-labs/solidcore/commit/75d51f37b7044bf35dcd546422f24852b8ff7bb1) #33285 Boolean: a box screwed inside a rod 100 times larger cuts its tunnel again | Behavior | T2 | `crates/solidcore-kernel/src/surface/implicit.rs` | Pending |
| [`c6295fb`](https://github.com/tangency-labs/solidcore/commit/c6295fbd394dfd57c8e2540c7f7836ae5e9dfbe5) #33368 Sew: skip flux quadrature work that cannot change the answer (same bodies, faster) | Audit | — | `crates/solidcore-ops/src/pcurve.rs` | Reviewed — wave 2D4 prepared UV flux quadrature retains source clock and trim flux |
| [`13290f5`](https://github.com/tangency-labs/solidcore/commit/13290f5e6a4345a81c37d1b50a98d943e5cd173e) #33369 Sew: check folded pcurve pieces without allocating (same pcurves) | Audit | — | `crates/solidcore-kernel/src/eval/folded.rs` | Reviewed — native allocation removal; managed degree-seven evaluator already uses a stack-local row |
| [`9e71a4f`](https://github.com/tangency-labs/solidcore/commit/9e71a4f31aecd84a8b177d0614878a0f23a438d1) #30393 Boolean: a boss overhanging a block's edge by a hair joins instead of being refused | Behavior | T3 | `crates/solidcore-kernel/src/topology/face/assert_tests.rs` (+2) | Pending |
| [`79e45f6`](https://github.com/tangency-labs/solidcore/commit/79e45f66faa075a72ace20fbde7a8a77d1c568e7) #31571 Boolean: cut a solid with a twisted sweep (tangency-labs/solidcore#3691) | Behavior | T2 | `crates/solidcore-kernel/src/intersect/surface_drop_lib/knot_lines.rs` (+5) | Pending |
| [`4a72f5f`](https://github.com/tangency-labs/solidcore/commit/4a72f5f9d3e9d73e9ce935578e325ac5b885a8c6) #33002 Mirror keeps a torus face a torus, so a mirrored bent pipe is drawn with exact (dashed) hidden lines (#26246) | Behavior | T4 | `crates/solidcore-kernel/src/nurbs/b_spline_surface/p2.rs` (+1) | Pending |
| [`cbc26fa`](https://github.com/tangency-labs/solidcore/commit/cbc26fa70ac94d9782a446b27a1a2fa248bd2ac2) #33417 solidcore: a Boolean that reads a joined screw wall past half a turn as lying on a cylinder is refused, not built wrong | Behavior | T2 | `crates/solidcore-kernel/src/boolean.rs` (+6) | Pending |
| [`4d51147`](https://github.com/tangency-labs/solidcore/commit/4d51147e5a138185ee9c42bae4769039472205c6) #33546 solidcore: a cube cut at a hair's slope keeps its top's crossing, so the cut closes instead of refusing | Behavior | T2 | `crates/solidcore-kernel/src/boolean/topology_intersector/coincident_strip.rs` (+1) | Pending |
| [`263f90e`](https://github.com/tangency-labs/solidcore/commit/263f90eaf7f4adaa53da340853b23451759439b4) #33654 Kernel: the incremental check reuses a clean pass whether editing is on or off (fewer whole-body checks per round resize) | Audit | — | `crates/solidcore-kernel/src/geom/check_memo.rs` (+1) | Reviewed — native editing flag is cache-only; managed immutable validation keys already omit editing state |
| [`49a3b51`](https://github.com/tangency-labs/solidcore/commit/49a3b515a5f5fab3cff3ee2b8ece4aba3676923f) #33006 Intersection curves: meeting_edges reads the imprinted curves (#33005) | Behavior | T1 | `crates/solidcore-kernel/src/intersect/curve_class/p3.rs` (+4) | Pending |
| [`7102d02`](https://github.com/tangency-labs/solidcore/commit/7102d02a1b3662c60d8959b8cb904895be993c95) #33048 Kernel: decide whether bodies meet from exact geometry | Behavior | T1 | `crates/solidcore-kernel/src/query/contact.rs` | Pending |
| [`a67d535`](https://github.com/tangency-labs/solidcore/commit/a67d535aa598e25bc6c52c676191d73ad554e224) #33238 Speed: check each feature's new body without copying it a second time | Audit | — | `crates/solidcore-ops/src/check.rs` (+2) | Reviewed — native ownership optimization; managed record conversion checks one immutable snapshot |
| [`1821626`](https://github.com/tangency-labs/solidcore/commit/182162649d6134f7fc28ebf72b75502dce90e31c) #34139 Booleans: a result whose face loops would touch within the tolerance is refused, not returned invalid | Behavior | T1 | `crates/solidcore-kernel/src/boolean/api_brep.rs` (+3) | Pending |
| [`96b997f`](https://github.com/tangency-labs/solidcore/commit/96b997f5efde1142c48e997d71f660ce9524d4c8) #33661 Fast mode (Certify geometry off): sample carried trims, stitch raises and tangent edges instead of proving them (up to 1.6× on spline booleans) | Behavior | T4 | `crates/solidcore-kernel/src/query/tangent_edge.rs` (+3) | Pending |
| [`c9af6c5`](https://github.com/tangency-labs/solidcore/commit/c9af6c57650c59db629dd42a0efced08625bd248) #33668 Boolean cut: a coaxial cut keeps the thin tube attached to its base | Behavior | T3 | `crates/solidcore-kernel/src/boolean/operand_tolerances.rs` (+2) | Pending |
| [`ed3de4b`](https://github.com/tangency-labs/solidcore/commit/ed3de4b124872bfea81faaeeb0f96728c19c2f99) #33736 Boolean: a separating cut reads its loops' orientations from their UV trims, not a 3D walk | Behavior | T1 | `crates/solidcore-kernel/src/topology/brep/p9.rs` | Pending |
| [`82633c4`](https://github.com/tangency-labs/solidcore/commit/82633c4cf3c159a81bf011f1e1940902b8d03a67) #33702 Kernel: require positive-area face overlap in flush_contact_points | Behavior | T1 | `crates/solidcore-kernel/src/query/flush_contact.rs` (+1) | Verified — wave 2D4 (positive-area flush contact and tangential refusal) |
| [`42a06d7`](https://github.com/tangency-labs/solidcore/commit/42a06d7100be991e8aa13f6bdd692d8935cf0fe4) #33794 solidcore: a screw wall meets a coaxial cylinder in closed form for curved profiles and profile ends; the joined-wall refusal passes those sections | Behavior | T2 | `crates/solidcore-kernel/src/boolean/merge/p4.rs` (+4) | Pending |
| [`b03349d`](https://github.com/tangency-labs/solidcore/commit/b03349d1eb256796d3f6bc2f0cfd42a53e4c84a2) #34910 Booleans: a hole square to a face reads its crossing angle in closed form (drilled holes 1.2x faster) | Audit | — | `crates/solidcore-kernel/src/surface/normal_cone.rs` | Reviewed — wave 2E whole-support plane/cylinder crossing at the public reach query. Seam-strip integration remains with Boolean work |
| [`a121a1b`](https://github.com/tangency-labs/solidcore/commit/a121a1b907b3eb2f507b72b081bf58c167fe9d7b) #34939 solidcore-ops: a retry keeps nothing on a body changed meanwhile, and a rolled-back edit leaves the body's change count | Behavior | T4 | `crates/solidcore-ops/src/body.rs` (+1) | Pending |
| [`42d5896`](https://github.com/tangency-labs/solidcore/commit/42d58960c3be08e528b3c2fd1efff416cf66564d) #34941 Booleans: a surface answers whether it is closed once per question (cuts 1.05-1.19x faster) | Audit | — | `crates/solidcore-kernel/src/surface/surface/p6.rs` (+1) | Reviewed — wave 2D4 bounded immutable per-surface closure memo |
| [`ccbc5d3`](https://github.com/tangency-labs/solidcore/commit/ccbc5d36f10abd248f10a1decba46734a24318c0) #33647 Boolean: a cut keeps the intersector's trim on a cylinder or torus face instead of dropping the curve again | Behavior | T2 | `crates/solidcore-kernel/src/boolean/merge/p2.rs` (+3) | Pending |
| [`836eef9`](https://github.com/tangency-labs/solidcore/commit/836eef957433fca2f6a9a09c2c71675799ffc37f) #32933 Boolean: keep near-pole inward cylinder-sphere cuts distinct from sphere poles | Behavior | T2 | `crates/solidcore-kernel/src/intersect/curve_class/p9.rs` (+1) | Pending |
| [`de68301`](https://github.com/tangency-labs/solidcore/commit/de6830171b881be820597eaac4f5e34a5192a335) #32373 Boolean: a cylinder cut along a planar wall that leans a hair off parallel builds instead of being refused (#31988) | Behavior | T2 | `crates/solidcore-kernel/src/surface/cone/p3.rs` (+2) | Pending |
| [`c083161`](https://github.com/tangency-labs/solidcore/commit/c0831612155c64af356a707ad45e82acc0734610) #35129 Booleans: a Form resting on a box joins (a trim at a collapsed corner runs straight into its pole), and 21x faster | Behavior | T2 | `crates/solidcore-kernel/src/topology/edgeuse/p3.rs` (+2) | Pending |
| [`eef7789`](https://github.com/tangency-labs/solidcore/commit/eef778983ed068606585652dc0b927c085f4c774) #34342 Boolean: cutting a cone and a rod that touch along a line keeps both solids (#34101) | Behavior | T2 | `crates/solidcore-kernel/src/boolean/merge/p4/arena_pair.rs` (+4) | Pending |
| [`2c4b365`](https://github.com/tangency-labs/solidcore/commit/2c4b365f1bf00d3d476f23ef916e4419a8628fc8) #34458 Mirror: stop checking trims twice when mirroring a body | Audit | — | `crates/solidcore-kernel/src/topology/brep/mirror.rs` (+1) | Reviewed — native skips discarded mirror trim proof; managed reflection is one direct affine transform |
| [`8c3d4d5`](https://github.com/tangency-labs/solidcore/commit/8c3d4d587f6f996d62db8760276cb99b8592bee5) #30637 Sew: faces further apart than the requested tolerance are no longer sewn shut | Behavior | T1 | `crates/solidcore-kernel/src/topology/brep/p4.rs` (+2) | Verified — wave 2D4 (strict requested stitch tolerance and generic preservation) |

### Blend, fillet and chamfer

| Upstream change | Review | Batch | Representative path | Status |
| --- | --- | --- | --- | --- |
| [`1489ebc`](https://github.com/tangency-labs/solidcore/commit/1489ebc62b221ab886fcb91fe9fd600045747886) #32238 Fillet: scale surface-of-revolution test 10 tolerance by generator extent | Behavior | B1 | `crates/solidcore-kernel/src/surface/surface/assert_valid.rs` | Pending |
| [`1e6db48`](https://github.com/tangency-labs/solidcore/commit/1e6db484c7bcea71003e81025a92b391b9f0b641) #32321 Fillet: keep whole-turn revolution domain aligned with closed polar curve far from origin | Behavior | B1 | `crates/solidcore-kernel/src/surface/surf_of_revolution/p1.rs` | Pending |
| [`aa99d09`](https://github.com/tangency-labs/solidcore/commit/aa99d0946a219887f2f4fa941ce5d55e4c569e11) #31193 Fillet: a round ending on the wall of a pocket cut beside it runs on across the pocket instead of being refused | Behavior | B3 | `crates/solidcore-blend/src/blend.rs` (+10) | Pending |
| [`b63ed3b`](https://github.com/tangency-labs/solidcore/commit/b63ed3bbe2e91b56f78f36d4c97065ae27d5f6e6) #32386 Fillet: keep exact radius when extending cylindrical rounds far from origin | Behavior | B1 | `crates/solidcore-blend/src/blend/fillet_solver/p2.rs` (+1) | Pending |
| [`aa0ce9e`](https://github.com/tangency-labs/solidcore/commit/aa0ce9ea9f670f63a07237a83f2b00ef6070a417) #32421 Fillet: a round past a hole's rim no longer depends on the cutting cylinder's length (#31932) | Behavior | B1 | `crates/solidcore-blend/src/blend/fillet_outline.rs` (+1) | Pending |
| [`b7c0d75`](https://github.com/tangency-labs/solidcore/commit/b7c0d7596d5f41c4e596944047e0b4d87b500f3a) #32467 Fillet: G2 and curvature fillets certify their sections up to 20% faster, same results | Audit | — | `crates/cad-geom/src/interval/rounded.rs` | Reviewed — native bit-preserving interval arithmetic optimization; managed directed rounding remains hardware arithmetic |
| [`95f9ff6`](https://github.com/tangency-labs/solidcore/commit/95f9ff6734cdeb818d911ead5623126d8b7f0c57) #30728 Pattern of a round or chamfer: copies on one shared face are blended together, and a split's face domains are worked out once (#6478) | Behavior | B3 | `crates/cad-geom/src/blend_groups.rs` (+9) | Pending |
| [`b1d1ae4`](https://github.com/tangency-labs/solidcore/commit/b1d1ae4479aa24f7b7b8c1ecf976dd0d73e9aff2) #32459 Fillet: a round that rolls past the side of a thin tilted disc builds again instead of being refused | Behavior | B3 | `crates/solidcore-blend/src/blend/fillet_executive/session/trim_at_creases.rs` (+1) | Pending |
| [`a125c48`](https://github.com/tangency-labs/solidcore/commit/a125c481b3cb17ec608fe2edb20e20c90288ed55) #32647 Fillet: G2 corners where three rounds meet build up to 1.7x faster, same results | Audit | — | `crates/solidcore-kernel/src/blend/blend_setback.rs` (+1) | Reviewed — native ordered row and Householder dot scheduling; managed setback least-squares is serial |
| [`025b720`](https://github.com/tangency-labs/solidcore/commit/025b720a16f7dcd3274afa1057e0fd06f0670d7b) #32593 Fillet: G2 and curvature fillets certify a section's spans in parallel, up to 2.3x faster, same results | Audit | — | `crates/solidcore-kernel/src/blend/fillet_section/certificate.rs` (+2) | Reviewed — native span work-ahead preserves accepted stations and bounds; managed certification scheduling is separate |
| [`1322bcc`](https://github.com/tangency-labs/solidcore/commit/1322bccb55fa05992284079eb34f43cc876fd624) #32660 Fillet: a rim touching another edge is refused on every side, not built folded (#32171) | Behavior | B1 | `crates/solidcore-blend/src/blend/fillet_executive/session.rs` (+1) | Pending |
| [`775f2d4`](https://github.com/tangency-labs/solidcore/commit/775f2d44a622d639f2728aaa545e9c76a86bb9f4) #32662 Fillet/Chamfer: an open rim's seam goes into the gap its wall leaves, not across the rim (#32169, #32170) | Behavior | B1 | `crates/solidcore-blend/src/blend/seam_pieces.rs` (+1) | Pending |
| [`8ad25cf`](https://github.com/tangency-labs/solidcore/commit/8ad25cf5be79df79bef69b8f17c1a2dd2d0f231e) #32870 Fillet: a refused fillet of several edges is no longer built a second time to roll past | Audit | — | `crates/solidcore-ops/src/blend.rs` (+2) | Reviewed — single versus multiple edge retry policy reviewed in 2E. Managed parallel box rounds call the builder once |
| [`05ecc6d`](https://github.com/tangency-labs/solidcore/commit/05ecc6d3bbc4e2819a404614d078ca6b4926e682) #32764 Fillet, Chamfer: a boss's foot blend past a leaning round wall's rim is trimmed by that wall | Behavior | B3 | `crates/solidcore-blend/src/blend/fillet_executive/session/trim_at_creases.rs` (+4) | Pending |
| [`75fce3e`](https://github.com/tangency-labs/solidcore/commit/75fce3e94e400701f265bb99fd8ffc8023f9a8e7) #32795 Blend: end a rail on its side edge, not on the edge's trim curve (#32021) | Behavior | B1 | `crates/solidcore-blend/src/blend/fillet_solver/p2.rs` (+1) | Pending |
| [`a86bc26`](https://github.com/tangency-labs/solidcore/commit/a86bc26bf84589ac02b4505a1553c0b55714f654) #32911 Fillet: no Auto rerun of a refused MitreFirst round that met no Turn corner | Audit | — | `crates/solidcore-blend/src/blend/fillet_executive/session.rs` (+3) | Reviewed — native Turn-gated retry scheduling. Managed parallel and mitred entry points have separate dispatch |
| [`2dce616`](https://github.com/tangency-labs/solidcore/commit/2dce61606c5bcbb6e08fe7bcdffdd93d76f8e9c5) #32762 Chamfer: let a pocket's two open ends meet at the plate's side (#32020) | Behavior | B3 | `crates/solidcore-blend/src/blend/blend_corner/end.rs` (+17) | Pending |
| [`f3c689c`](https://github.com/tangency-labs/solidcore/commit/f3c689c8fbc5192abcd673fc6576c4f7760a035b) #25587 Blend: exact section symmetry and ray-first solid classification in ball_regular and band_cuts | Behavior | B1 | `crates/solidcore-blend/src/blend/fillet_executive/session/ball_regular.rs` (+2) | Pending |
| [`9a09ca1`](https://github.com/tangency-labs/solidcore/commit/9a09ca163646a213b6e8ca5f21677e737d0709fc) #32923 solidcore: G^n section spans worked ahead share their pieces over the pool | Audit | — | `crates/solidcore-kernel/src/blend/fillet_section/certificate.rs` (+1) | Reviewed — native nested work-pool scheduling changes no consumed piece order |
| [`d7b1590`](https://github.com/tangency-labs/solidcore/commit/d7b1590438e4dbc7f077f4ae734e0d8d0cb25171) #32730 Chamfer: the rim of a ball's pocket keeps the size asked, or is refused where it does not fit | Behavior | B2 | `crates/solidcore-blend/src/blend/fillet_executive/session/two_offsets.rs` (+1) | Pending |
| [`402d5cb`](https://github.com/tangency-labs/solidcore/commit/402d5cb2258a02b96db38874e08ba63979b547ea) #30647 Fillet: a pocket's floor round meeting corner rounds a hair wider than it builds | Behavior | B4 | `crates/solidcore-blend/src/blend/fillet_executive/p1.rs` (+5) | Pending |
| [`611d0f8`](https://github.com/tangency-labs/solidcore/commit/611d0f806e29fcdde0e65aa2cbd5943f79f69cc9) #33217 solidcore: a G^n section's equal-area sums worked out beside each other | Audit | — | `crates/solidcore-kernel/src/blend/fillet_section/tay.rs` | Reviewed — native Simpson terms retain node and sum order; managed equal-area integration is serial |
| [`aaa3c84`](https://github.com/tangency-labs/solidcore/commit/aaa3c84a72dd149831a3197916db3384f651f309) #33253 Chamfer: a curved section's offset may be negative, so a bored ball's rim chamfer keeps the size asked | Behavior | B2 | `crates/solidcore-blend/src/blend/chamfer_section.rs` (+1) | Pending |
| [`f167e05`](https://github.com/tangency-labs/solidcore/commit/f167e057a58daa46be9b98214320cc23a9e2331e) #33276 Speed: a fillet skips re-checking its input when the previous feature's check already passed | Audit | — | `crates/solidcore-ops/src/blend.rs` (+2) | Reviewed — the native prior-feature certificate is session state. Managed box inputs still undergo topology validation |
| [`967940d`](https://github.com/tangency-labs/solidcore/commit/967940d52bb2e9172b0ad35de92f343c6bdc1b58) #33342 solidcore: Certify Geometry off, a round's sampled span errors worked out beside each other | Audit | — | `crates/solidcore-kernel/src/blend/fillet_section/section.rs` | Reviewed — native sampled span work-ahead retains accepted results; sampled-mode behavior tracked separately |
| [`88adafb`](https://github.com/tangency-labs/solidcore/commit/88adafb88cea853b066fcbd91b9c581830146695) #33295 Kernel: take a round off, or change its radius, on a part with no history (remove_blends, resize_blend) | Behavior | B5 | `crates/solidcore-blend/src/blend.rs` (+4) | Pending |
| [`f258f6c`](https://github.com/tangency-labs/solidcore/commit/f258f6c7ff568d30bf657b61937f1920a7235dc5) #33438 solidcore: a setback corner fill tries its cheap degrees before 9 | Audit | — | `crates/solidcore-kernel/src/blend/blend_setback/graph.rs` (+1) | Reviewed — setback degree scheduling only. Managed planar and curved searches retain separate attempt orders |
| [`98cfa40`](https://github.com/tangency-labs/solidcore/commit/98cfa4041576a855a0f2f90adab4c212a80ede22) #33431 Kernel: taking a round off an imported part no longer fails with status 1001 (fillet removal continues the tangent planes) | Behavior | B5 | `crates/solidcore-blend/src/blend/fillet_removal.rs` (+1) | Pending |
| [`fb1e26c`](https://github.com/tangency-labs/solidcore/commit/fb1e26c886b7bb3fdb4c9babc1307b1e6671686c) #32757 Fillet/Chamfer: a rim blends past the points a neighbour's rim is only split at | Behavior | B1 | `crates/solidcore-blend/src/blend/seam_pieces.rs` (+1) | Pending |
| [`7760b46`](https://github.com/tangency-labs/solidcore/commit/7760b4685fcdffdecde1c729a8d31238429c3162) #33432 Chamfer: a bored ball's rim builds with the default tangent chain | Behavior | B2 | `crates/solidcore-blend/src/blend/seam_pieces.rs` (+1) | Pending |
| [`57944e6`](https://github.com/tangency-labs/solidcore/commit/57944e68a47dea39fda65a0e7fb295746a907436) #33056 Fillet: round a hollow tray floor at its corner radius (tangency-labs/solidcore#3637) | Behavior | B4 | `crates/solidcore-blend/src/blend/fillet_geom/p4.rs` (+1) | Pending |
| [`382152e`](https://github.com/tangency-labs/solidcore/commit/382152e254c21ec3c6e63be0923e1b0378a51c60) #33487 Fillet: a round past a rim that touches its edge builds, trimmed by the rim's side | Behavior | B3 | `crates/solidcore-blend/src/blend/fillet_corner/p3.rs` (+11) | Pending |
| [`e38a033`](https://github.com/tangency-labs/solidcore/commit/e38a0336e2f4666b558ecc308cc361b92bd2cf43) #33739 solidcore: certify-only setback fills try the cheap degrees first too | Audit | — | `crates/solidcore-kernel/src/blend/blend_setback/graph.rs` (+1) | Reviewed — native proof-only scale probes use the same degree preflight. See 2E for the managed schedules |
| [`5451aa7`](https://github.com/tangency-labs/solidcore/commit/5451aa7091b75abc6353bd38d89c7e8d0cbd32c4) #33561 Kernel: taking off a slot's round end says the walls never meet, not a solver failure | Behavior | B5 | `crates/solidcore-blend/src/blend/fillet_removal.rs` (+1) | Pending |
| [`b8f79fc`](https://github.com/tangency-labs/solidcore/commit/b8f79fcc6ea3e1a5fc2a5b87a92f50c76bdaa4e5) #33571 solidcore: the setback scale search stops look-ahead attempts off its path | Audit | — | `crates/solidcore-kernel/src/blend/blend_setback.rs` (+3) | Reviewed — native speculative off-path attempts stop early; managed scale search follows the bisection path directly |
| [`4259cbe`](https://github.com/tangency-labs/solidcore/commit/4259cbefd255ba7c016455e6b6748419eec2fad6) #32904 Fillet: two edges cut short by a wide notch are rounded (#32866) | Behavior | B3 | `crates/solidcore-blend/src/blend/fillet_solver/p5/rails_fit.rs` | Pending |
| [`2f473f8`](https://github.com/tangency-labs/solidcore/commit/2f473f8875e7127a36f7ddedd07f5d9f6f4d7512) #32534 Chamfer: a long chain of short arcs round a part's outline is chamfered in about half the time | Audit | — | `crates/solidcore-kernel/src/curve/curve/p6.rs` | Reviewed — wave 2E4 38-unit authored tooth-tip boxes separate and enclose both trims. Native chamfer timing belongs to the operation |
| [`2bfdfd7`](https://github.com/tangency-labs/solidcore/commit/2bfdfd7de326eb244831475b9144bc31926e0f6f) #33911 Fillet: an opt-in log of the paths each blend tries, to find where blend time goes | Audit | — | `crates/solidcore-blend/src/blend/fillet_executive/p3.rs` (+11) | Reviewed — optional native attempt instrumentation observes results only |
| [`bf45433`](https://github.com/tangency-labs/solidcore/commit/bf45433adfe38bfcc59584a725f02bf0d7440da1) #33575 Fillet: a round running into a wall on its face is cut off by the wall, not refused | Behavior | B3 | `crates/solidcore-blend/src/blend.rs` (+6) | Pending |
| [`b7c0f2c`](https://github.com/tangency-labs/solidcore/commit/b7c0f2c8ba23c6db1dce29450fe127827df2534f) #33900 solidcore: a Mixed corner composes its patch along every crossing, in order | Behavior | B4 | `crates/solidcore-kernel/src/blend/blend_corner/mixed/algebra.rs` | Pending |
| [`4132a61`](https://github.com/tangency-labs/solidcore/commit/4132a615e21d5712333eb4b343eb21e7e7541685) #33593 Fillet: round all six valley edges where two seams cross (#33159) | Behavior | B4 | `crates/solidcore-blend/src/blend/blend_corner/ball.rs` (+2) | Pending |
| [`bf493eb`](https://github.com/tangency-labs/solidcore/commit/bf493ebcca1a7f83c7243042a3dbb79c04bd29a8) #34290 Fillet: a round ending on a rim round that runs into its end face builds up to the ball that fits | Behavior | B3 | `crates/solidcore-blend/src/blend/blend_corner/end.rs` (+2) | Pending |
| [`ceadeb0`](https://github.com/tangency-labs/solidcore/commit/ceadeb0cde0e20199461631db612f021ed9f5308) #31194 Fillet: a convex and a concave round meeting at a notch in a four-edge corner build instead of failing with status 1001 | Behavior | B4 | `crates/solidcore-blend/src/blend/blend_corner/rollover.rs` (+10) | Pending |
| [`137ca1a`](https://github.com/tangency-labs/solidcore/commit/137ca1ad8085fcad973506781047e9d02deb68d0) #33759 Kernel: a round in the crease between a flat and a cylindrical wall can be taken off | Behavior | B5 | `crates/solidcore-blend/src/blend/fillet_removal.rs` (+1) | Pending |
| [`a79ee59`](https://github.com/tangency-labs/solidcore/commit/a79ee59f6e76bce3db36fd7a147c8b39905030b3) #34594 Fillet: a wall's foot rounded past a pocket that touches it runs on across the pocket (T-7369) | Behavior | B3 | `crates/solidcore-blend/src/blend/past_opening.rs` (+4) | Pending |
| [`83ab46e`](https://github.com/tangency-labs/solidcore/commit/83ab46ed005f17c4e4f3bb8437cfb42d8a3966a0) #34313 Chamfer: two distances held at every station where an equal chamfer is (T-7073, part) | Behavior | B2 | `crates/cad-values/src/blend.rs` (+23) | Pending |
| [`3f710c1`](https://github.com/tangency-labs/solidcore/commit/3f710c1861bf39a3882480ecd8f60aeda3f22950) #30495 Fillet: a refused G2 fillet next to an earlier G2 fillet names the geometric limit on its radius | Behavior | B1 | `crates/solidcore-blend/src/blend/fillet_executive/p3.rs` (+3) | Pending |
| [`8212ef3`](https://github.com/tangency-labs/solidcore/commit/8212ef3faa247e31dad42404495a09b64671e79b) #33671 Fillet: a round on a tangent chain right after another round builds again, as on 0.53.0 (#25836) | Behavior | B3 | `crates/solidcore-blend/src/blend/fillet_geom/p1.rs` (+3) | Pending |
| [`d724c95`](https://github.com/tangency-labs/solidcore/commit/d724c9523008499ff8fcbae551b0c3b756a33747) #34587 Fillet: a blend on a cavity floor's edge runs up to the cavity's wall (T-7366, T-7367) | Behavior | B3 | `crates/solidcore-blend/src/blend/round_into_wall.rs` (+2) | Pending |
| [`41ad429`](https://github.com/tangency-labs/solidcore/commit/41ad429a29f194149d497285cb06e4a2ff244c79) #34256 Fix 3-edge corner round failing past thin block thickness | Behavior | B4 | `crates/solidcore-blend/src/blend/blend_corner/mixed_saddle.rs` (+1) | Pending |
| [`df19b5d`](https://github.com/tangency-labs/solidcore/commit/df19b5db4600b39afa0e33e05561f5766af8818a) #33476 Round: a bored ball's rim takes a two-distance round | Behavior | B2 | `crates/solidcore-blend/src/blend/fillet_exact.rs` (+4) | Pending |
| [`40c088c`](https://github.com/tangency-labs/solidcore/commit/40c088c5138c4c447900b16d6123233a1355a844) #34854 Chamfer: four or more chamfers at a corner asked for the mitre close with the flat facet instead of being refused | Behavior | B4 | `crates/solidcore-blend/src/blend/blend_corner/chamfer.rs` (+4) | Pending |
| [`a15912e`](https://github.com/tangency-labs/solidcore/commit/a15912e8b61f1e33b5aea7c6783421c196972845) #34868 Fillet: a round past an opening keeps its result when the cusp heal fails | Behavior | B3 | `crates/solidcore-ops/src/blend/past_opening.rs` | Pending |
| [`71a5133`](https://github.com/tangency-labs/solidcore/commit/71a513302568444a02ee09d1d415c273b6e6e450) #33301 Chamfer: a knife edge's distances are measured along its faces, as on any other edge; designs saved before keep theirs | Behavior | B2 | `crates/solidcore-blend/src/blend/chamfer_section.rs` (+12) | Pending |
| [`4deb465`](https://github.com/tangency-labs/solidcore/commit/4deb465241e3b2f8c6d7482a2904aadc1c333452) #33974 Blend: a round or chamfer beside a rounded boss with chamfered feet builds (tangency-labs/solidcore#3741) | Behavior | B3 | `crates/solidcore-blend/src/blend/fillet_executive/session/keep_features.rs` (+2) | Pending |
| [`9952457`](https://github.com/tangency-labs/solidcore/commit/995245784cd6a7423f5252b1c3396a2b5d54e67f) #34696 Fillet: catch rounds breaking into internal curved voids between uniform stations | Behavior | B1 | `crates/solidcore-blend/src/blend/fillet_executive/session/band_cuts.rs` (+1) | Pending |
| [`8590e4e`](https://github.com/tangency-labs/solidcore/commit/8590e4efbedfa8f3eb8509ecc635e402bc8b5dad) #34792 Fillet: a chamfer or round that runs into a wall leaning over its face is cut off by that wall (T-7242) | Behavior | B3 | `crates/solidcore-blend/src/blend/round_into_wall.rs` (+3) | Pending |
| [`03c62da`](https://github.com/tangency-labs/solidcore/commit/03c62daf1dbdd98d0d307b0653d10d025808a6b2) #34716 solidcore: a sharp corner's rounded ball keeps tight edges (a regular tetrahedron grown by 1) | Behavior | B4 | `crates/solidcore-kernel/src/nurbs/b_spline_surface/p2.rs` | Pending |
| [`305f6b2`](https://github.com/tangency-labs/solidcore/commit/305f6b20e0ad9d73f074064d1a835aea09f6b2dc) #34094 Fillet: round the wall edges of a scalloped knob (tangency-labs/solidcore#3742) | Behavior | B3 | `crates/solidcore-blend/src/blend/blend_corner/mixed_saddle.rs` (+18) | Pending |
| [`7217d29`](https://github.com/tangency-labs/solidcore/commit/7217d29e8c2f0d5947af662177ab54aa81387eb4) #34931 solidcore: a variable round can be built square to its edge, as other kernels build it, beside the rolling ball | Behavior | B2 | `crates/solidcore-blend/src/blend/fillet_solver/p1.rs` (+7) | Pending |
| [`9005438`](https://github.com/tangency-labs/solidcore/commit/90054387615022d36b3f36e2778033825d2884eb) #35072 Chamfer: a chamfer's cone reads back the same after every feature, so later checks stop re-testing it | Audit | — | `crates/solidcore-kernel/src/surface/implicit.rs` (+1) | Reviewed — labelled cones preserve both form and radii in the managed record. Inferring unlabelled cones remains separate |
| [`15b8adb`](https://github.com/tangency-labs/solidcore/commit/15b8adbb019395119a25c4666c3b4d760b6a970f) #34810 Fillet and chamfer: a short edge in a chain, narrower than the blend, is swallowed by its neighbours' blends | Behavior | B3 | `crates/solidcore-blend/src/blend/run_out.rs` (+4) | Pending |
| [`1e6d10f`](https://github.com/tangency-labs/solidcore/commit/1e6d10f01b9ce31e01478603b7c747678d5c73b1) #33863 Chamfer: a too-large angle is refused in the units it was typed in | Behavior | B1 | `crates/solidcore-ops/src/error.rs` | Pending |
| [`321740b`](https://github.com/tangency-labs/solidcore/commit/321740bef6586e67706f1207f69f086810989b35) #33516 Fillet: allow equal-radius flange-foot round across prior hub-bar blends and outer rim | Behavior | B3 | `crates/solidcore-blend/src/blend/blend_refusal.rs` (+7) | Pending |
| [`4122f8f`](https://github.com/tangency-labs/solidcore/commit/4122f8f99de6cdd23114bd0296680255d8de4f57) #35082 Chamfer: a bored ball's rim chamfered down the bore's whole length builds the cone to the far rim instead of being refused | Behavior | B2 | `crates/solidcore-blend/src/blend.rs` (+4) | Pending |
| [`b011737`](https://github.com/tangency-labs/solidcore/commit/b01173733b1aab773b2892c8e81e42b84906b50e) #34847 Fillet: a variable radius runs evenly along a curved edge, and a half-cylinder rim's variable round builds | Behavior | B2 | `crates/solidcore-blend/src/blend/blend_refusal.rs` (+6) | Pending |
| [`23d21ad`](https://github.com/tangency-labs/solidcore/commit/23d21ad7d7c69e3cd0d56ddb1ff8a5708fd46a41) #33071 Choose round joint origin ends from exact geometry | Behavior | B1 | `crates/cad-geom/src/cylinder.rs` (+3) | Pending |
| [`d46f338`](https://github.com/tangency-labs/solidcore/commit/d46f338ec479e8fdd9996350d7cd572cc2508b56) #33383 Chamfer: a hemisphere's or ball segment's rim chamfered to its centre builds the cone to its apex | Behavior | B2 | `crates/solidcore-blend/src/blend.rs` (+4) | Pending |
| [`6a68690`](https://github.com/tangency-labs/solidcore/commit/6a68690ec6a461bb8b4d66471e2255ee1bf180c8) #35315 Fillet: a fast fillet into a cylinder samples its tangent-end rib instead of proving it, 3.4x faster | Audit | — | `crates/solidcore-blend/src/blend/fillet_geom/tangent_end_rib.rs` | Partial — certified rib controls exist. B3 sampled fast mode, off-station repair and fallback pending |
| [`275da1e`](https://github.com/tangency-labs/solidcore/commit/275da1e9da746ee37867b77602428374bc90607f) #33346 Fillet: a floor round builds where the pocket's corner is wider than it by less than the part resolves | Behavior | B4 | `crates/solidcore-blend/src/blend/fillet_exact.rs` (+3) | Pending |
| [`2d34351`](https://github.com/tangency-labs/solidcore/commit/2d34351173843267f8ed41f839769327dd1c285d) #34863 Fillet: a round wider than a low step keeps the step's foot, or rolls past it onto the floor | Behavior | B3 | `crates/solidcore-blend/src/blend/run_out.rs` (+2) | Pending |

### Offset, shell, thicken and draft

| Upstream change | Review | Batch | Representative path | Status |
| --- | --- | --- | --- | --- |
| [`691ec25`](https://github.com/tangency-labs/solidcore/commit/691ec25cdd4c6d27740ed5bb702526bb2b919b20) #31779 Draft: four sides drafted until the top face is two tolerances wide build (#31774) | Behavior | O4 | `crates/solidcore-kernel/src/heal/stitch/p1.rs` (+4) | Pending |
| [`9642860`](https://github.com/tangency-labs/solidcore/commit/964286052ef115532cce18f03f7f870f194daf19) #31986 Transform Face: move a round beside a tangent round (tangency-labs/solidcore#3710) | Behavior | O5A | `crates/solidcore-offset/src/offset/offset_executive/edgeuse.rs` (+4) | Pending |
| [`40cb4a4`](https://github.com/tangency-labs/solidcore/commit/40cb4a4edc35047d43e1358733c0fd5f6381baf6) #32187 Shell: a pointed cone 100 mm high or higher shells instead of being refused (#31827) | Behavior | O2 | `crates/solidcore-kernel/src/topology/face/p2.rs` (+2) | Pending |
| [`ffcd928`](https://github.com/tangency-labs/solidcore/commit/ffcd928de2777b8e6baec5924abe19f4b3324c46) #32204 offset(construction): add Stage S4 winding-number cavity labelling and refusals (#13827) | Behavior | O1 | `crates/solidcore-offset/src/offset/construction.rs` (+3) | Pending |
| [`d0bf18b`](https://github.com/tangency-labs/solidcore/commit/d0bf18ba8463ff6180423d75dc18b8629698835f) #32283 Shell: allow narrow cavities on large blocks during surface trim | Behavior | O2 | `crates/solidcore-kernel/src/nurbs/b_spline_surface_n_lib/p2.rs` (+1) | Pending |
| [`7e19ab3`](https://github.com/tangency-labs/solidcore/commit/7e19ab36c54274b70274124498e1d331db7c5bf9) #32183 Shell: a cylinder wall split in two faces shells after STEP as it does when modelled (#27815) | Behavior | O2 | `crates/solidcore-kernel/src/topology/brep/seam_turn.rs` (+2) | Pending |
| [`98df387`](https://github.com/tangency-labs/solidcore/commit/98df3875ac6a5897284f77815a6fe5d2ad02d4d8) #32374 Shell: keep circle proof bounds tight for large rounds far from origin | Behavior | O2 | `crates/solidcore-kernel/src/nurbs/certificate.rs` | Pending |
| [`b83b178`](https://github.com/tangency-labs/solidcore/commit/b83b1782ff6f014105956130b9b624a659f8ad76) #32203 Move Face: a bore's wall moved through a side face leaves a slot instead of being refused | Behavior | O5A | `crates/solidcore-offset/src/offset/offset_executive/crossing_loops.rs` (+3) | Pending |
| [`673ecee`](https://github.com/tangency-labs/solidcore/commit/673ecee6e642fd6d34ea6ea952f587ecc0727125) #32383 Draft: a shelled part's sides drafted past its inner walls cut the walls down instead of refusing | Behavior | O4 | `crates/solidcore-offset/src/offset/offset_faces.rs` (+4) | Pending |
| [`059e3b4`](https://github.com/tangency-labs/solidcore/commit/059e3b477f7bfb70cfbd0e45a3438f0e1e028ea1) #31919 Shell: a body with a small piece of a ball or ring in its walls is no longer refused at some wall thicknesses (#31382) | Behavior | O3 | `crates/solidcore-kernel/src/surface/face_surface/tests.rs` (+5) | Pending |
| [`5fa175f`](https://github.com/tangency-labs/solidcore/commit/5fa175fa4be6f92ace3757b3261e3bf6c4014c5a) #32420 Shell: a box with round corners and a bottom chamfer up to the corner radius builds (#31521) | Behavior | O3 | `crates/solidcore-kernel/src/surface/cone/p1.rs` (+8) | Pending |
| [`57a3482`](https://github.com/tangency-labs/solidcore/commit/57a3482b4cce604a956bd6af6161e9f715cce8e6) #32357 Shell/Offset: a wall outline rebuilt without its spurs has its curved sides proved apart | Behavior | O1 | `crates/solidcore-offset/src/offset/offset_executive/spurs.rs` | Pending |
| [`8f70c36`](https://github.com/tangency-labs/solidcore/commit/8f70c36ef985bdd1ad8bd417993242152b2d5244) #26669 Move: a profile span around the moved offset bound's proof (#26513) | Behavior | O5A | `crates/solidcore-kernel/src/surface/offset_definition.rs` | Pending |
| [`303f778`](https://github.com/tangency-labs/solidcore/commit/303f77838ec99a0b46792dd655bd61ab8816de1f) #32309 Offset Face: move a flat cut inward on a thin ring (tangency-labs/solidcore#3711) | Behavior | O5A | `crates/solidcore-kernel/src/query/distance_bound.rs` (+4) | Pending |
| [`9eb9ade`](https://github.com/tangency-labs/solidcore/commit/9eb9adeb20dbe5efe06325cb2f701667f331286e) #32485 Shell: eliminate collapsed rim chamfer bands beside coaxial spheres | Behavior | O3 | `crates/solidcore-offset/src/offset/offset_executive/eliminated_strip.rs` (+2) | Pending |
| [`a22e2a8`](https://github.com/tangency-labs/solidcore/commit/a22e2a849b4b30f6df48c189a9faddc084901504) #31457 Offset regularity proof: a box the parameters cannot split is searched once, not again and again (tangency-labs/solidcore#3447) | Audit | — | `crates/solidcore-kernel/src/offset/construction/sheets.rs` | Reviewed — wave 2D4 shared narrow-box regularity proof |
| [`55fff01`](https://github.com/tangency-labs/solidcore/commit/55fff0171a6852f0aa74748c8d297c70e0713f8e) #32501 Offset Face, Move Face, Draft: a ring's face moves, and a cylinder, cone, sphere or second ring moves beside it (DM-2.3a) | Behavior | O5B | `crates/solidcore-offset/src/offset/offset_executive/reach.rs` (+1) | Pending |
| [`0620681`](https://github.com/tangency-labs/solidcore/commit/06206814ef58d92fd2dce2a6a4c544449378a3f2) #32419 Shell: keep chamfered-rim cylinders working far from origin | Behavior | O2 | `crates/solidcore-kernel/src/surface/implicit.rs` (+4) | Pending |
| [`fffda8c`](https://github.com/tangency-labs/solidcore/commit/fffda8c16448b62d82ba8705eb169ece326bed3f) #32692 Shell: keep rounded holes and bosses building after STEP | Behavior | O2 | `crates/solidcore-kernel/src/surface/extend/analytic.rs` (+3) | Pending |
| [`5d082c2`](https://github.com/tangency-labs/solidcore/commit/5d082c274ef6c30567114be165e741f4d7ec26d6) #22053 solidcore: offset simple evaluation at a collapsed boundary returns the one-sided limit | Behavior | O1 | `crates/solidcore-kernel/src/surface/offset_surface.rs` (+1) | Pending |
| [`5ed0eca`](https://github.com/tangency-labs/solidcore/commit/5ed0ecae96d65343c277fe0fd3de33af4f5d2150) #32498 Offset Face: trim moved faces on the outer circle of a tangent bore groove | Behavior | O5A | `crates/solidcore-kernel/src/surface/surface/p11.rs` (+3) | Pending |
| [`11e036a`](https://github.com/tangency-labs/solidcore/commit/11e036ac8a6261b0e7eb098ab6f48639bc832766) #31084 Draft: tapering a hole's wall bounds its circle edges in one step, about 4x faster | Audit | — | `crates/solidcore-kernel/src/surface/implicit.rs` (+1) | Reviewed — wave 2E7 trimmed coaxial rim bounds and cap reach, including reversed supports and off-axis fallback |
| [`18c7b69`](https://github.com/tangency-labs/solidcore/commit/18c7b69b882ad3ba1116ddfb9d767071215e63e4) #32547 Offset Face: move the flat face of a cut sphere regardless of orientation | Behavior | O5A | `crates/solidcore-offset/src/offset/offset_geometry_creation.rs` (+1) | Pending |
| [`60a7869`](https://github.com/tangency-labs/solidcore/commit/60a786908176d4db0d04b6060546e74543d550dc) #32778 Offset Face, Move Face: a pipe elbow's end face moves and turns, instead of "no certified bound" (DM-2.3a) | Behavior | O5B | `crates/solidcore-offset/src/offset/offset_executive/reach.rs` (+3) | Pending |
| [`6e0d70f`](https://github.com/tangency-labs/solidcore/commit/6e0d70f4bec97bc0bb9d70309e2fd105c43297db) #32837 Shell: keep open-top slotted rounded plates free of almost-kink edges | Behavior | O2 | `crates/solidcore-offset/src/offset/offset_executive/crossing_loops.rs` | Pending |
| [`0f295c0`](https://github.com/tangency-labs/solidcore/commit/0f295c0806763cd0d257cd0ccaa6b7878a71bb0a) #32711 Move Face: a bore of radius 5000 moved 8000 or more sideways keeps its seam (#32076) | Behavior | O5A | `crates/solidcore-offset/src/topology/brep/local_operation.rs` (+2) | Pending |
| [`5077bdb`](https://github.com/tangency-labs/solidcore/commit/5077bdbc52741198d4512f6fd7442309353d813c) #32578 Shell: a closed cavity already in the body stays empty (#32524) | Behavior | O2 | `crates/solidcore-offset/src/offset/offset_executive/by_shell.rs` (+1) | Pending |
| [`a0dd9e2`](https://github.com/tangency-labs/solidcore/commit/a0dd9e2f05638aafb65298a99e3f054083d03017) #32726 Shell: keep open-top slotted rounded plates building just past the round inset | Behavior | O2 | `crates/solidcore-kernel/src/geom/tools.rs` | Pending |
| [`dd8ab72`](https://github.com/tangency-labs/solidcore/commit/dd8ab72343b2e1eb853c1b93eb0dd58bfb09c2b0) #32665 Replace Face: put a flat face onto a plane at any angle, not only a parallel one | Behavior | O5A | `crates/cad-geom/src/plane_geom.rs` | Pending |
| [`47ae971`](https://github.com/tangency-labs/solidcore/commit/47ae971da2be65316eed1a987cd17305ce8337b2) #32604 Delete Face: deleting a chamfer left as a groove round a plug in a hole or notch fills the groove | Behavior | O5C | `crates/solidcore-blend/src/blend/fillet_removal/ring.rs` (+2) | Pending |
| [`138e762`](https://github.com/tangency-labs/solidcore/commit/138e762876d39f7aa0d0f2300d08c27ee8a6e748) #32756 Offset Face: a pin, ball or block in a closed cavity moves the right way | Behavior | O5A | `crates/solidcore-kernel/src/blend/foot_blend.rs` (+4) | Pending |
| [`ea483ec`](https://github.com/tangency-labs/solidcore/commit/ea483ec61a88c65507aff7a9f9d565bd6a8d0590) #32779 Offset Face, Move Face: a ring through a block's edge, and two rings crossing in a flat face, move at their corners (DM-2.3a) | Behavior | O5B | `crates/solidcore-offset/src/offset/offset_executive/reach.rs` (+2) | Pending |
| [`74555c6`](https://github.com/tangency-labs/solidcore/commit/74555c6fbc647e4377d90626b42e7071a2aaa082) #32182 Shell: a block with a half ball on a side face hollows as it does with the ball on top (#31454) | Behavior | O2 | `crates/solidcore-offset/src/offset/offset_executive/p2.rs` (+4) | Pending |
| [`4e4a075`](https://github.com/tangency-labs/solidcore/commit/4e4a075ecdf07aeba79ce85cc34ef4a2af338886) #32853 Offset: the work ahead takes only the mates that intersect, not a kept edge's (#27064) | Audit | — | `crates/solidcore-kernel/src/kernel.rs` (+2) | Reviewed — native mate scheduling skips retained edges. Managed offset construction has no matching worker prepass |
| [`de3de4c`](https://github.com/tangency-labs/solidcore/commit/de3de4c556762128e5d491f98c01bd90c3e7c7a1) #31252 Shell: prove a gap bridge on a chamfer's offset from the chamfer's definition, where a chamfered rim meets a twisted wall (#20432) | Behavior | O1 | `crates/solidcore-blend/src/kernel_tests/blend_fillet_section_definition_box.rs` (+8) | Pending |
| [`0a066a8`](https://github.com/tangency-labs/solidcore/commit/0a066a8ec13faecf2210335e7cc27409810e2eb2) #32864 Thicken: keep lofted cones with tiny tips building far from the origin | Behavior | O3 | `crates/solidcore-kernel/src/offset/construction/bernstein.rs` (+4) | Pending |
| [`28369fa`](https://github.com/tangency-labs/solidcore/commit/28369fa6ba37d1ee193bd77267f99185968dcf21) #33318 Face edits: the heal before an offset rules out tangent plane/round edges in closed form instead of a point solve | Audit | — | `crates/solidcore-kernel/src/surface/surface/p3.rs` | Reviewed — wave 2E4 exact support separation before chart continuation. See the two cover controls and threshold cases |
| [`28f31dc`](https://github.com/tangency-labs/solidcore/commit/28f31dc14fe9631c1fd6813bd41c7dada819c381) #33330 Face edits: the kernel checks the body before an edit only when the edited body fails its check | Audit | — | `crates/solidcore-offset/src/topology/brep/local_operation.rs` | Reviewed — native failure-path scheduling. Managed drafting checks resulting material and shell orientation |
| [`c895870`](https://github.com/tangency-labs/solidcore/commit/c895870bee0a8780118397b36550daa681ad636e) #33289 Offset: a part with a round hole grows past the hole's radius, the hole filled with a dimple over each rim | Behavior | O3 | `crates/solidcore-offset/src/offset/offset_executive.rs` (+4) | Pending |
| [`b4d0594`](https://github.com/tangency-labs/solidcore/commit/b4d0594e77acf3d7c99781eee33f1390f5525bb8) #33291 Offset: a round hole's rim is grown up to its radius before its tube is refused as folding | Behavior | O1 | `crates/solidcore-kernel/src/query/tangent_edge.rs` (+1) | Pending |
| [`6ec3e6d`](https://github.com/tangency-labs/solidcore/commit/6ec3e6db23fffd50c7469146dd96821c5ad25f89) #33343 Offset: a pocket's, window's or inside corner's round corner grows past its radius, square above the apex | Behavior | O3 | `crates/solidcore-offset/src/offset/offset_executive/tube_pinch.rs` (+2) | Pending |
| [`db7083b`](https://github.com/tangency-labs/solidcore/commit/db7083bb5372805a55e6a28fc46013b5bc84c9a5) #33435 Offset: a round rim's exact fold distance is taken only on an exact circle, not a fitted one | Behavior | O1 | `crates/solidcore-kernel/src/query/tangent_edge.rs` | Pending |
| [`dab97e7`](https://github.com/tangency-labs/solidcore/commit/dab97e78c5f92296093ec607797f1e330c17dab2) #29729 Shell: a closed shell that comes out with no cavity is refused, not returned unchanged (#29727) | Behavior | O2 | `crates/solidcore-ops/src/offset.rs` | Pending |
| [`71505d0`](https://github.com/tangency-labs/solidcore/commit/71505d094dfb6315d47b3ed444c145af7b14025e) #28437 solidcore: a full cylinder wall given a coaxial cylinder of another radius is built, not refused | Behavior | O5A | `crates/solidcore-offset/src/topology/brep/local_operation.rs` (+2) | Pending |
| [`224342f`](https://github.com/tangency-labs/solidcore/commit/224342fca043cc9d5873c5eac1966a8a6cadec13) #32335 Shell: a rounded box with two bottom chamfers accepts a thicker wall | Behavior | O3 | `crates/solidcore-offset/src/offset/offset_executive/eliminated_strip.rs` (+3) | Pending |
| [`9837450`](https://github.com/tangency-labs/solidcore/commit/9837450c64cca34b73afde31b44b7725dd03bc36) #30837 Delete Face: a corner round a later round or cut runs into comes off, with the later feature done again | Behavior | O5C | `crates/solidcore-blend/src/blend/fillet_removal.rs` | Pending |
| [`3892b7a`](https://github.com/tangency-labs/solidcore/commit/3892b7ad638140a5a93d5ec0e3968cda790e8e1d) #32905 Offset Face: open walls cleanly when a grown pocket or cavity breaks through | Behavior | O5B | `crates/solidcore-kernel/src/error/offset.rs` (+5) | Pending |
| [`89eb68c`](https://github.com/tangency-labs/solidcore/commit/89eb68c936d6d87a43e6400f1b2f786b97b41ce6) #33543 Offset Face, Move Face: three curved faces at a corner move, with a ring among them or not, instead of "no certified bound" | Behavior | O5B | `crates/solidcore-offset/src/offset/offset_executive/crossing_loops.rs` (+5) | Pending |
| [`5ebc253`](https://github.com/tangency-labs/solidcore/commit/5ebc253e17c0556ff0a7a2655bb6e4bc53d0775b) #33649 Shell, Thicken: a fold refusal names the thinnest wall the whole body allows, not the first folding face's | Behavior | O1 | `crates/solidcore-offset/src/offset/offset_executive/p2.rs` (+2) | Pending |
| [`34265e6`](https://github.com/tangency-labs/solidcore/commit/34265e68d659884875ac1aadcbcc7e09e32fb5ee) #34006 Draft: a wall drafted into another solid of the same body joins it into one solid | Behavior | O4 | `crates/solidcore-offset/src/offset/offset_faces.rs` (+3) | Pending |
| [`06b1677`](https://github.com/tangency-labs/solidcore/commit/06b16779f679084f792969adebc53d6484fff7c5) #33798 Offset: a rounded inward offset no longer keeps a sliver past a corner | Behavior | O1 | `crates/solidcore-offset/src/offset/offset_executive/p2.rs` (+1) | Pending |
| [`5fe6106`](https://github.com/tangency-labs/solidcore/commit/5fe6106182d2314761d320e56bc5c86e24b6e812) #32913 Offset: a sphere face far from the origin offsets without failing the check's parameterization tests | Behavior | O5A | `crates/solidcore-kernel/src/surface/sphere.rs` | Pending |
| [`9fd40db`](https://github.com/tangency-labs/solidcore/commit/9fd40db28f7bfa150f04d026d5e78f9a120405a2) #32958 solidcore: the offset construction closes a thickened sheet where a free edge meets a sharp edge at a slant | Behavior | O1 | `crates/solidcore-offset/src/offset/construction/mitres.rs` (+3) | Pending |
| [`8c165c6`](https://github.com/tangency-labs/solidcore/commit/8c165c6230c91cbb90e03366e75071f6fcda354d) #33293 Offset: a UV trim along its face's edge that strays 1e-10 outside keeps its whole length | Behavior | O1 | `crates/solidcore-kernel/src/surface/surface/p1.rs` (+1) | Pending |
| [`e5113b6`](https://github.com/tangency-labs/solidcore/commit/e5113b64e9b4c01cde8c5fdef93d37555e7c9e62) #33581 Offset docs: the coaxial cylinder paragraphs name code and tests, not issue numbers | Audit | — | `docs/offset-and-shell.md` | Reviewed — documentation citations only |
| [`9953080`](https://github.com/tangency-labs/solidcore/commit/99530806f9ea5518afd4f0f92d4f14d14e764630) #32511 Delete Face: a stretched cone or cylinder's edges get pcurves proved on it, not fitted at samples | Behavior | O5C | `crates/solidcore-kernel/src/nurbs/certificate.rs` (+4) | Pending |
| [`34a670a`](https://github.com/tangency-labs/solidcore/commit/34a670a2ee796e4b92d9464593d167d8b09d2287) #33441 Shell: hollow a body whose round is a hair larger than the wall (#30027) | Behavior | O3 | `crates/solidcore-offset/src/offset/offset_executive/p2.rs` (+2) | Pending |
| [`8bdc261`](https://github.com/tangency-labs/solidcore/commit/8bdc261197048ca098590f9ec949c2a890d0aa7d) #34351 solidcore: a rib shelled with its side open by exactly its width is solid, not refused | Behavior | O2 | `crates/solidcore-offset/src/offset/offset_executive/consumed.rs` (+2) | Pending |
| [`c7b8420`](https://github.com/tangency-labs/solidcore/commit/c7b8420b334ca543a29af6e61b6c81d228ea7142) #34551 solidcore: a shell's wall stays its thickness where a notch's offset runs through the step to the opening | Behavior | O2 | `crates/solidcore-offset/src/offset/offset_executive.rs` (+6) | Pending |
| [`9c38bf5`](https://github.com/tangency-labs/solidcore/commit/9c38bf548df34f0ac5086a3ec438395f55a9420c) #34708 Offset Face: a whole torus moved past its hole is trimmed at its axis, instead of refused | Behavior | O5B | `crates/solidcore-ops/src/offset.rs` (+1) | Pending |
| [`a339666`](https://github.com/tangency-labs/solidcore/commit/a33966652e198010be888a1f03fc21821eada11e) #34242 Fix closed shell failing past round radius when meeting a G2 round | Behavior | O3 | `crates/solidcore-offset/src/offset/offset_executive/edgeuse.rs` (+2) | Pending |
| [`96b04dc`](https://github.com/tangency-labs/solidcore/commit/96b04dcb285b4ba2953f354665e5db02a0032013) #34292 solidcore: a piece of a split cone face moves off its twin on a step wall that ends on its neighbours | Behavior | O5B | `crates/solidcore-kernel/src/surface/implicit.rs` (+3) | Pending |
| [`94c4e41`](https://github.com/tangency-labs/solidcore/commit/94c4e4187e492441b0ac41344538f9eb9b15f34e) #34853 Thicken: a sheet thickened past a bend's radius, or a half sphere to its centre, builds | Behavior | O3 | `crates/solidcore-offset/src/offset/construction/mitres/edges.rs` (+4) | Pending |
| [`35c76dc`](https://github.com/tangency-labs/solidcore/commit/35c76dca2b279495336764394970c25a0794d63f) #33419 solidcore: a convex prism section's outline moved in by a wall, in closed form (shell fast route, part 1) | Behavior | O2 | `crates/solidcore-kernel/src/prism.rs` (+1) | Pending |
| [`abdb7e1`](https://github.com/tangency-labs/solidcore/commit/abdb7e166db47928abd8aad2bb40b8e6a476ae10) #34970 Face edits: with Certify geometry off, an offset or moved face no longer comes back with edges raised to millimetres | Behavior | O1 | `crates/solidcore-kernel/src/topology/edgeuse/p3.rs` | Pending |
| [`21618cb`](https://github.com/tangency-labs/solidcore/commit/21618cb190f23ddee6c384285150794773f8d371) #30385 Parting Draft: draft every wall of a body away from a parting plane, without picking faces | Behavior | O4 | `crates/solidcore-kernel/src/query/pull_side.rs` | Pending |
| [`f33f585`](https://github.com/tangency-labs/solidcore/commit/f33f5857c7125cc2fdc4ae57297c8af2e3315ef7) #34287 Shell: a prism opened at one end is shelled in closed form, 4-13x faster (shell fast route, part 2) | Behavior | O2 | `crates/solidcore-kernel/src/prism/measure.rs` (+4) | Pending |
| [`8c0fe56`](https://github.com/tangency-labs/solidcore/commit/8c0fe5608e3ad11747e5a0b5fa96855dc5410ffa) #35116 solidcore: the prism inset's NaN test comment cites its pull request | Audit | — | `crates/solidcore-kernel/src/prism/inset.rs` | Reviewed — native test comment only |
| [`dbfffd3`](https://github.com/tangency-labs/solidcore/commit/dbfffd3525f5c89e3169ae9dedd00c0a59be5910) #33983 Thicken: the fold refusal names the point its thickness limit comes from (#33871) | Behavior | O1 | `crates/solidcore-kernel/src/error/offset.rs` (+3) | Pending |
| [`1f8451f`](https://github.com/tangency-labs/solidcore/commit/1f8451f5a156c8aac56041f467259018ada8eba9) #35100 Thicken and Shell: sampled offset sheets are judged a third faster (spline nets evaluated on each patch's sample grid at once) | Audit | — | `crates/solidcore-kernel/src/offset/construction/bernstein.rs` (+1) | Reviewed — native 7 by 7 sample evaluation order. Managed fitting uses interval certification |
| [`d49a8e3`](https://github.com/tangency-labs/solidcore/commit/d49a8e355e4043b304d1e6b01c0043617103cff7) #34216 Offset Face: recognise extended moved faces on revolved and spline surfaces | Behavior | O5B | `crates/solidcore-offset/src/offset/offset_faces.rs` (+1) | Pending |
| [`9901636`](https://github.com/tangency-labs/solidcore/commit/9901636509d6353103ba8ecaaf673fbafb2c5656) #33272 Direct modelling: tell which topology events a planar face move causes, before building it (solidcore#3608 L2) | Behavior | O5B | `crates/solidcore-offset/src/topology/brep.rs` (+4) | Pending |
| [`cd19108`](https://github.com/tangency-labs/solidcore/commit/cd191088df03772956ff0b967146cebb9808ea5f) #33861 Shell: a round whose support vanishes at the wall thickness keeps its exact offset instead of refusing | Behavior | O3 | `crates/solidcore-kernel/src/surface/procedural_blend/offset.rs` (+1) | Pending |
| [`8e109ac`](https://github.com/tangency-labs/solidcore/commit/8e109ac89dc2afbee5841bd351b0095049f6e7ef) #33805 Kernel: a runaway offset fit is built to its distance's tolerance (Thicken of an imported loft: 782 s refused → 12 s) | Behavior | O1 | `crates/solidcore-kernel/src/kernel.rs` (+6) | Pending |
| [`320553c`](https://github.com/tangency-labs/solidcore/commit/320553c4aae83759e969622f596af117ac30d30c) #32959 Surface Offset: faces across a sharp edge move as one sheet, extended to meet or trimmed where they cross | Behavior | O1 | `crates/solidcore-kernel/src/error/offset.rs` (+23) | Pending |
| [`70c109f`](https://github.com/tangency-labs/solidcore/commit/70c109fbd82399fe6bc399e0efc01cf5bb85407b) #33867 Shell: a plate with a cone boss as high as the wall is thick is hollowed instead of staying solid | Behavior | O3 | `crates/solidcore-offset/src/offset/offset_executive/cancel.rs` (+3) | Pending |
| [`8246bfd`](https://github.com/tangency-labs/solidcore/commit/8246bfdb3a44972e38a6a36237815d4b4b2f2916) #34967 Offset: a sharp inset or shell of a part with a neck thinner than two walls fills the neck | Behavior | O3 | `crates/solidcore-offset/src/offset/offset_executive/consumed.rs` (+3) | Pending |
| [`caf796b`](https://github.com/tangency-labs/solidcore/commit/caf796b64bd3a3f633f2f94ae8e3b0bdf28478f0) #35127 Delete Face: a groove cut into a shaft by a boolean closes with the shaft's cylinder run on across it | Behavior | O5C | `crates/solidcore-blend/src/blend/feature_executive/annular.rs` (+2) | Pending |
| [`6f3b9e5`](https://github.com/tangency-labs/solidcore/commit/6f3b9e55af301c44252ca34750b22a7e4d5d4d7a) #34561 Shell: keep a thin sealed cavity in a small block away from the origin (Part of #32125) | Behavior | O2 | `crates/solidcore-kernel/src/surface/surface/assert_valid.rs` (+4) | Pending |
| [`a121479`](https://github.com/tangency-labs/solidcore/commit/a121479a05afe7b051f86c64e6d034f2d251b576) #33473 solidcore: allow inward draft to swallow an adjacent bottom chamfer (#33411) | Behavior | O4 | `crates/solidcore-offset/src/offset/draft.rs` (+2) | Pending |
| [`b97e476`](https://github.com/tangency-labs/solidcore/commit/b97e476bcbc76108e78157fd715a2b054df732be) #33993 Edit Face: move a spline face's control points, kept as a live offset field that follows upstream changes | Behavior | O5B | `crates/solidcore-ops/src/surface_cvs.rs` (+1) | Pending |
| [`c55177c`](https://github.com/tangency-labs/solidcore/commit/c55177cf7d37137e54ac393917ead20dba02007d) #35154 Kernel: a wall counts as upright or parallel by a length tolerance over its reach, not within half a degree | Behavior | O1 | `crates/solidcore-blend/src/blend/fillet_executive/session/keep_features.rs` (+5) | Pending |
| [`c4c5838`](https://github.com/tangency-labs/solidcore/commit/c4c5838b6f9fa1dc35e12c85fe0565d7da92cf0d) #34221 Shell: a capsule with a flat side keeps the rim of its open dome instead of being cut flat | Behavior | O3 | `crates/solidcore-offset/src/offset/offset_executive/p1.rs` (+5) | Pending |
| [`930e76f`](https://github.com/tangency-labs/solidcore/commit/930e76fe8fa0061e0995833e649e2a0829ccfa87) #33855 Shell: a refusal says when the wall size wasn't the reason, instead of claiming a largest wall | Behavior | O2 | `crates/solidcore-ops/src/error.rs` | Pending |
| [`0c742e1`](https://github.com/tangency-labs/solidcore/commit/0c742e1ddbe2546d805b7597785e6dfc66ba6c6d) #34153 Shell: a test for the narrow inner chamfer on a large cylinder far from the origin, which main now builds | Behavior | O2 | `crates/solidcore-ops/tests/offset_surface.rs` | Pending |

### Sweep, loft, revolve and extrusion

| Upstream change | Review | Batch | Representative path | Status |
| --- | --- | --- | --- | --- |
| [`25765a0`](https://github.com/tangency-labs/solidcore/commit/25765a067c881e4bd5e34d1646c67b00891e7168) #29644 Loft: the skin ends exactly on a small off-centre end section (#15863) | Behavior | SW1 | `crates/solidcore-kernel/src/error/sweep.rs` (+6) | Pending |
| [`92e359b`](https://github.com/tangency-labs/solidcore/commit/92e359b307ae4739f71a7c63eed6bec0b5ed75ab) #23379 Surface Loft: plain edges of two sheets loft without asking which way the next section lies (#23066) | Behavior | SW1 | `crates/solidcore-kernel/src/sweep/section_blend.rs` (+5) | Pending |
| [`a2ee948`](https://github.com/tangency-labs/solidcore/commit/a2ee948da1d62ec5f3951d0b504f889f3c308e35) #32085 Loft: cut a rounded body with a loft to a point (tangency-labs/solidcore#3706) | Behavior | SW2 | `crates/solidcore-kernel/src/boolean/merge/p2.rs` (+2) | Pending |
| [`0e1d432`](https://github.com/tangency-labs/solidcore/commit/0e1d432814769101952ef53d66eccb1313f63c0e) #32177 solidcore: a rail through the sections' middles moves a one-rail loft along it | Behavior | SW2 | `crates/solidcore-sweep/src/sweep/loft_rails.rs` (+1) | Pending |
| [`716188a`](https://github.com/tangency-labs/solidcore/commit/716188a5cb237906868d187484c795a743fda023) #23655 Revolve: stop at a plane or flat face | Behavior | SW3 | `crates/solidcore-kernel/src/geom.rs` (+5) | Pending |
| [`76279ec`](https://github.com/tangency-labs/solidcore/commit/76279ec938dbdc12fd251bde4b92201190c0a8ca) #31254 Extrude To Object: picking a face on a filleted body no longer rebuilds every fillet each frame (frames 170-430 ms to 3.5-6.6 ms) | Behavior | SW3 | `crates/solidcore-kernel/src/intersect/api_intersectors.rs` (+1) | Pending |
| [`c95743d`](https://github.com/tangency-labs/solidcore/commit/c95743df4b39a95ddef68850905a14381a59b604) #32772 Revolve: partial turns close spline ends at the axis | Behavior | SW3 | `crates/solidcore-kernel/src/sweep/rotational_sweep_geometry.rs` (+5) | Pending |
| [`6cc56da`](https://github.com/tangency-labs/solidcore/commit/6cc56da0a3727e79989bbd0d7b48aa6437c6dfa9) #30641 Loft: two sections of a spline and a line each pair up by their pieces, whatever the spline's knot span | Behavior | SW1 | `crates/solidcore-kernel/src/primitive/primitive_creation/p2/skin.rs` (+1) | Pending |
| [`4a4d12d`](https://github.com/tangency-labs/solidcore/commit/4a4d12d90f9b42d359997e15101c871ee40656e3) #30628 Revolve: a whole turn of a circle about an axis square to its plane is refused, instead of returning an empty body | Behavior | SW3 | `crates/solidcore-ops/tests/sweep.rs` | Pending |
| [`c747724`](https://github.com/tangency-labs/solidcore/commit/c747724aaf2dc0f6898ef426fd7b7d0f249589ed) #32789 Tapered extrude: a face with a hole and arc-line corners tapers, its corners met where the moved arc and line cross (#32786) | Behavior | SW3 | `crates/cad-geom/src/lib.rs` (+1) | Pending |
| [`86589a5`](https://github.com/tangency-labs/solidcore/commit/86589a5e86a4f46ddc0432d288cfde0f812d2da7) #33277 Swept volume: a drum screwed about a parallel axis sweeps a solid again | Behavior | SW4 | `crates/solidcore-ops/src/swept_volume.rs` (+2) | Pending |
| [`b9406fa`](https://github.com/tangency-labs/solidcore/commit/b9406fa812be0e9872f1bae63de078434d639500) #33531 Loft: two sections sharing an edge on their planes' common line loft to a wedge | Behavior | SW1 | `crates/solidcore-ops/src/sweep.rs` (+1) | Pending |
| [`697d43f`](https://github.com/tangency-labs/solidcore/commit/697d43fcddecdafa9064a9ff67231cf3c9b45fd8) #33205 solidcore: sweep a ball or an upright mill along any tool path (CAM grooves and slots), and a design note for solid sweeps | Behavior | SW4 | `crates/solidcore-ops/src/curve_fit.rs` (+7) | Pending |
| [`a4f986f`](https://github.com/tangency-labs/solidcore/commit/a4f986fb549a12db4118aea587ff7d8670953d39) #27652 Loft: three or four guide rails accept sections drawn with different lines and arcs | Behavior | SW2 | `crates/solidcore-kernel/src/nurbs/crv_tool/p2.rs` (+3) | Pending |
| [`a542eeb`](https://github.com/tangency-labs/solidcore/commit/a542eeb643e35e27f40c8620a75b7e2d64c70951) #29747 Loft: a section vertex where the lines turn by less than half a degree stays a vertex (#29313) | Behavior | SW1 | `crates/solidcore-kernel/src/primitive/primitive_creation/p2/skin.rs` (+7) | Pending |
| [`f608fe5`](https://github.com/tangency-labs/solidcore/commit/f608fe5bd191b42187101f2ab3307e162ba8f835) #34115 Sweep: a sheet sweep with a profile curve along its path is refused instead of losing that curve's wall | Behavior | SW4 | `crates/solidcore-kernel/src/primitive/primitive_creation/p3/construct.rs` (+1) | Pending |
| [`816c86f`](https://github.com/tangency-labs/solidcore/commit/816c86fbb903c09ff28b30ee28a8d539a1020380) #32816 A coil cut with many turns builds (#32635) | Behavior | SW4 | `crates/solidcore-kernel/src/intersect/surface_intersector/p4.rs` | Pending |
| [`65bc6f4`](https://github.com/tangency-labs/solidcore/commit/65bc6f4920aa3444ea9a7f1d42dcea88c861ef27) #33252 Speed: a straight extrude of a proven simple profile skips its validity re-check | Audit | — | `crates/cad-geom/src/lib.rs` (+1) | Reviewed — wave 2E10 the host skips a redundant validity pass. Managed extrusion checks the profile and resulting shell |
| [`5a675d6`](https://github.com/tangency-labs/solidcore/commit/5a675d67cce6214bca783f51e96a9467ad62732e) #34340 Loft: circles drawn from different directions keep a straight bore instead of twisting it | Behavior | SW1 | `crates/solidcore-kernel/src/primitive/primitive_creation/p3/construct.rs` (+1) | Pending |
| [`31a6daa`](https://github.com/tangency-labs/solidcore/commit/31a6daa1fe61ca1b9e79762651e469feb5375fe9) #32997 Surface Loft: a loft through 3D sketch curves follows them exactly without guide rails | Behavior | SW1 | `crates/solidcore-kernel/src/primitive/primitive_creation/p2.rs` (+3) | Pending |
| [`425532e`](https://github.com/tangency-labs/solidcore/commit/425532e125470e84ebfaf9430551bc80513d17df) #34411 Swept volume: a convex body with straight spline edges is certified convex | Behavior | SW4 | `crates/solidcore-sweep/src/sweep/swept_volume.rs` (+1) | Pending |
| [`d3abd4f`](https://github.com/tangency-labs/solidcore/commit/d3abd4f06046fb30f5ccb1a8c90371e0e745bce6) #34818 Loft: a ruled loft between circles turned against each other can keep its twist (align_circle_seams) | Behavior | SW1 | `crates/solidcore-kernel/src/primitive/primitive_creation/p2/skin.rs` (+6) | Pending |
| [`2f18e06`](https://github.com/tangency-labs/solidcore/commit/2f18e066c8583aa4e0da1c82d4921eb637dc8de5) #34650 Sweep: a capped sweep whose walls cross where its path comes back is refused instead of built | Behavior | SW4 | `crates/solidcore-ops/src/sweep.rs` (+3) | Pending |
| [`2e2f46b`](https://github.com/tangency-labs/solidcore/commit/2e2f46b03c912e752073d7dfcd8488265f326355) #32401 SolidCore: tapered extrusions keep small square caps | Behavior | SW3 | `crates/solidcore-kernel/src/surface/surface/assert_valid.rs` | Pending |
| [`d338592`](https://github.com/tangency-labs/solidcore/commit/d33859230adfbbbdfe35bc2c14381651b368ba54) #33009 Surface Loft: closed sections drawn in a 3D sketch loft through their own curves (stacked on #32997) | Behavior | SW1 | `crates/cad-geom/src/bezier.rs` (+6) | Pending |
| [`6962fdc`](https://github.com/tangency-labs/solidcore/commit/6962fdcfc462e7a84a0a7e7505d3b23e57dcd2da) #30493 Extrude: a drafted extrusion on a sketch plane a hair off XY keeps flat and conical walls, and can be shelled | Behavior | SW3 | `crates/solidcore-sweep/src/sweep/api_brep.rs` (+1) | Pending |
| [`8ee64b1`](https://github.com/tangency-labs/solidcore/commit/8ee64b185022bf0157a6673dea3985daf7d86ccc) #34088 Cable routes: a flat ribbon cable, swept as its rectangle, with its edgewise bends and twist in Route Check | Behavior | SW5 | `crates/cad-geom/src/lib.rs` (+1) | Pending |
| [`83f33f4`](https://github.com/tangency-labs/solidcore/commit/83f33f43b23f4f6a73a322b92ed6ac7452ab93e6) #33937 Cable Body: a route's sharp corners can be rounded for the body alone, at a corner radius you give | Behavior | SW5 | `crates/cad-geom/src/arc_fit.rs` | Pending |

### STEP, CADIR and portable records

| Upstream change | Review | Batch | Representative path | Status |
| --- | --- | --- | --- | --- |
| [`0ca0641`](https://github.com/tangency-labs/solidcore/commit/0ca064161ad13ed75b17b51c55f3a42407cb4660) #31145 STEP import: a solid with voids decides its shells' sides on the volume estimate first (#27097) | Behavior | X1 | `crates/solidcore-step/src/assembly.rs` (+2) | Verified — wave 2E99k shell directions use flux estimates and certified reversals for solids with voids |
| [`a729fad`](https://github.com/tangency-labs/solidcore/commit/a729fad639b4ef267762d9c2aa4a879c67f6a6e5) #30729 Hover on imported parts: whole edges come from a table worked out once per body, not from the exact record per hovered edge (#7961) | Host boundary | — | `crates/solidcore-kernel/src/query/api_queries.rs` (+2) | Reviewed — wave 2A verified explicit ray bounds and interior-knot bulge; host hover cache |
| [`2abce95`](https://github.com/tangency-labs/solidcore/commit/2abce95b60074273d5e556fc8849700faafa38bc) #32466 STEP import: a ball that touches another body at one point is read whole (#31933) | Behavior | X1 | `crates/solidcore-step/src/assembly.rs` (+2) | Verified — wave 2E99k point contacts preserve the spherical chart and trim clocks |
| [`2a1b479`](https://github.com/tangency-labs/solidcore/commit/2a1b479fde444831a8c84fa7a8e7793a590e08c6) #32084 cad-values: a body's face and edge history is plain data, under the record's path | Audit | — | `crates/cad-values/src/history.rs` (+3) | Reviewed — neutral history values relocated; managed Record already owns them |
| [`31678b3`](https://github.com/tangency-labs/solidcore/commit/31678b34f591ce318a1a1386b15770cd15770f40) #32322 cad-values: a blend face's definition is plain data, under the record's path | Audit | — | `crates/cad-values/src/blend.rs` (+3) | Reviewed — neutral blend values relocated; managed Record already owns them |
| [`95e9864`](https://github.com/tangency-labs/solidcore/commit/95e986409ea605e0720033e4bb6a390da552ef9d) #32323 cad-values: the portable B-rep record is plain data, under the record's path | Audit | — | `crates/cad-values/src/brep.rs` (+15) | Reviewed — neutral B-rep record relocation with original re-exports |
| [`bbdb9b2`](https://github.com/tangency-labs/solidcore/commit/bbdb9b22416906647a98b12d387c56171c9c4146) #32465 STEP import: a ball joined on a block's edge is no longer read as a dent (#31934) | Behavior | X1 | `crates/solidcore-step/src/assembly/seams.rs` (+1) | Verified — wave 2E99k split and continuous meridians retain the material side on a cut ball |
| [`58680e2`](https://github.com/tangency-labs/solidcore/commit/58680e223aa674f40ea42f849c2623b68cb8bff7) #32324 cad-values: projections, curve-query answers and line families are plain data | Audit | — | `crates/cad-values/src/curve_query.rs` (+11) | Reviewed — neutral query/projection/profile values relocated |
| [`890070d`](https://github.com/tangency-labs/solidcore/commit/890070d69d39fa0ecc8404170f77f4a200a8ec5d) #32408 cad-values: the thread catalogue's values are plain data, under the record's path | Audit | — | `crates/cad-values/src/lib.rs` (+3) | Reviewed — unchanged thread values relocated |
| [`b54303c`](https://github.com/tangency-labs/solidcore/commit/b54303c27f5bd58374e29fccff277d79bc414ea2) #32610 STEP import: a body's repair checks each trim spline once, not once per cell | Audit | — | `crates/solidcore-kernel/src/heal/stitch/bounds.rs` | Reviewed — wave 2E12 prepares valid spline controls per correspondence and bounds the signed parameter runs. Work counts and limits in the ledger |
| [`01555e8`](https://github.com/tangency-labs/solidcore/commit/01555e87d8ef5c2a9d2cb17a0c299c2a133a6c10) #29126 perf(doc): compose a many-operand feature's lineage in one pass, not one history rewrite per operand | Audit | — | `crates/cad-values/src/history.rs` | Reviewed — wave 2B-C1 verified one-pass many-operand history substitution |
| [`a969c20`](https://github.com/tangency-labs/solidcore/commit/a969c20781f5104561506f3271fdf66f9894b00e) #29404 [#29195] STEP import: an edge whose knot lies within 1e-6 mm of its surface's C0 knot line gets a trim the check refuses ('Bad Repeated CPts') | Behavior | X2 | `crates/solidcore-kernel/src/intersect/surface_drop_lib/p3.rs` (+1) | Verified — wave 2E99k the roof divider at a C0 line has valid trims and a bounded lift gap on both uses |
| [`8f42b4b`](https://github.com/tangency-labs/solidcore/commit/8f42b4b9316a20fbb769aaa27070c6d977f6e38b) #29426 STEP import: a band whose rim has sloped half-turn spline pieces gets its seam (#29424) | Behavior | X1 | `crates/solidcore-step/src/assembly/seams.rs` (+1) | Verified — wave 2E99k sloped half-turn spline rims retain their angular coverage |
| [`f650330`](https://github.com/tangency-labs/solidcore/commit/f65033071322e3e39b2a8e4bcd8a64f442f627b4) #30048 STEP import: faces that run a little past their spline patch are kept | Behavior | X2 | `crates/solidcore-step/src/assembly.rs` (+2) | Verified — wave 2E99k open spline ends continue within the original end-span limits |
| [`d719b22`](https://github.com/tangency-labs/solidcore/commit/d719b22a3e11fe314c9189d077c366438e72d9f9) #32365 STEP import: add a safety guard for cubic extrusion circle recognition | Behavior | X2 | `crates/solidcore-kernel/src/eval/sphere.rs` (+1) | Verified — wave 2E98 circle recognition requires a resolved sweep and a whole-span residual bound |
| [`03a76b8`](https://github.com/tangency-labs/solidcore/commit/03a76b8afa8e2d522a6d83651c9ffaa1bca7b1ff) #33711 STEP: honour RECTANGULAR_TRIMMED_SURFACE u_sense and v_sense | Behavior | X1 | `crates/solidcore-step/src/eval.rs` (+2) | Verified — wave 2E98 trim senses compose through offsets and face orientation while preserving the basis coordinates |
| [`4db6514`](https://github.com/tangency-labs/solidcore/commit/4db651408dec824851d897eeb37a1072761f713f) #34028 STEP export: a see-through body's transparency is written inside a rendering style (#33772) | Behavior | X3 | `crates/solidcore-step/src/write/product.rs` | Verified — wave 1C |
| [`9558d35`](https://github.com/tangency-labs/solidcore/commit/9558d35f3e6098cc79449cc24f78ee09f4647e09) #34366 solidcore: a record's inside-out void shell is read as a void, not as material | Behavior | X1 | `crates/solidcore-kernel/src/kernel.rs` (+7) | Verified — wave 2E99k conversion corrects certified cavity signs using region adjacency |
| [`e22976c`](https://github.com/tangency-labs/solidcore/commit/e22976c7ab48b8986b429b4013868ca2957f3315) #34309 STEP import: a cut ball whose surface has a line from pole to pole is read as the ball, not as the piece cut off | Behavior | X1 | `crates/solidcore-step/src/assembly/seams.rs` (+2) | Verified — wave 2E99k a pole retrace on a shared spherical support preserves the seam |
| [`ee6d3e1`](https://github.com/tangency-labs/solidcore/commit/ee6d3e1a2d84a5c92af681ec8576eef500d96205) #33979 STEP import: a cone face that is a cylinder to rounding error no longer loses its whole solid (#33823) | Behavior | X2 | `crates/solidcore-cadir/src/lib.rs` (+9) | Verified — wave 2E100 a cone within the file tolerance becomes a cylinder only on a bounded STEP face, with offset and winding guards |
| [`76267e0`](https://github.com/tangency-labs/solidcore/commit/76267e068d479577a9b665131ed983019c544478) #32683 STEP import: an edge's tolerance covers its pcurve's gap between the 17 samples (#17740) | Behavior | X2 | `crates/solidcore-kernel/src/curve/line.rs` (+5) | Partial — wave 2E100f spline, line and generated plane lifts plus two stored conic fixtures. Other carriers and a fresh current-pin coil capture remain |
| [`6491347`](https://github.com/tangency-labs/solidcore/commit/64913472b7a0629a98b91168ad2c79bd952e253e) #35284 STEP import: a pcurve's fit slack raises its edge without saying the file is off (#35256) | Behavior | X2 | `crates/solidcore-step/src/assembly.rs` | Verified — wave 2E96b distinguishes fit slack from producer gaps and retains one shared-edge note at the final allowance |
| [`263a5c9`](https://github.com/tangency-labs/solidcore/commit/263a5c97380df556c014b08b188a921b5747308b) #34147 STEP import: a spline that touches the axis at both ends, turned past half a turn, comes back whole | Behavior | X1 | `crates/solidcore-kernel/src/eval/form.rs` (+6) | Verified — wave 2E99k incident faces decide the interval for a two-pole revolution |
| [`f35c421`](https://github.com/tangency-labs/solidcore/commit/f35c421526c6fe5c0d6331da539a8313435739d9) #30509 STEP: a part number and revision survive our own export and import, and placeholders like UNKNOWN are not taken as part numbers | Behavior | X3 | `crates/solidcore-step/src/write.rs` (+2) | Verified — waves 1A–1B (strings and metadata) |

### Measurement, queries and tolerances

| Upstream change | Review | Batch | Representative path | Status |
| --- | --- | --- | --- | --- |
| [`1e40e0a`](https://github.com/tangency-labs/solidcore/commit/1e40e0a9a58f66ac9803d8a90b07ffb952fbe60a) #32078 Minimum Radius: a face reads its exact surface, not the display mesh (#32050) | Behavior | Q1 | `crates/solidcore-kernel/src/eval/normal_section.rs` (+3) | Verified — wave 1G (exact trimmed derivative search) |
| [`f8ad0bf`](https://github.com/tangency-labs/solidcore/commit/f8ad0bf7f50d19dcedb6f07462bcbf1a860789b9) #31253 Volume enclosure: read a round of one radius through its definition, not its net (#13644) | Behavior | Q3 | `crates/solidcore-blend/src/kernel_tests/blend_fillet_section_definition_box.rs` (+8) | Pending |
| [`37a40da`](https://github.com/tangency-labs/solidcore/commit/37a40da0bb791d12e2f6eed88aebba5106b351f4) #31512 Kernel layer: a body's planar-edge tolerance is a kernel-api query the adapter answers | Behavior | Q1 | `crates/cad-mesh/src/guide.rs` (+2) | Verified — wave 1F |
| [`bbc5d01`](https://github.com/tangency-labs/solidcore/commit/bbc5d01b9674579fd96e0fd7ba90ecc98b8479a1) #28430 solidcore: a ray that hits at its own start is one error, with its distance, for shells and B-reps | Behavior | Q2 | `crates/solidcore-kernel/src/error/topology.rs` (+2) | Verified — waves 2D7–D9 shell and body start-hit distance with one reverse retry |
| [`93cbad4`](https://github.com/tangency-labs/solidcore/commit/93cbad4b301202172d98d0c2ea5be5c4166af6e3) #31319 Inspect Holes: an extruded ring's bore under a curved face is measured along its axis, not round it | Behavior | Q1 | `crates/solidcore-kernel/src/eval/query.rs` (+2) | Partial — wave 1F (exact extent and portable washer; native curved-roof Boolean imprint pending T2) |
| [`8d8f4ef`](https://github.com/tangency-labs/solidcore/commit/8d8f4efe068f9c791734ec74c92dd392b0bc45f1) #31918 Measure: a body, a curved face or a circle measures to a datum plane, not to the plane's origin | Behavior | Q1 | `crates/cad-geom/src/plane_geom.rs` | Verified — wave 1D (coalesced plane queries) |
| [`076170d`](https://github.com/tangency-labs/solidcore/commit/076170dbf1514dc9ddc5efcd3b40a57012bd9cb2) #32388 Volume enclosure: read a G² to G⁴ round of constant radius on its definition | Behavior | Q3 | `crates/solidcore-blend/src/kernel_tests/blend_fillet_section_definition_box.rs` (+6) | Pending |
| [`7042e4d`](https://github.com/tangency-labs/solidcore/commit/7042e4d9b782f989f9115b25050e5eaca95a8dff) #32664 model.select: one face/edge query for every host (RFC #32260 PR 2) | Behavior | Q2 | `crates/cad-geom/src/vector.rs` | Verified — wave 2E101 the pin moves the direction, extent and circular projection helpers into cad-geom |
| [`97df951`](https://github.com/tangency-labs/solidcore/commit/97df951ff615cf22ce779767c689d66a9a20bd4d) #32674 Measure: the greatest distance to a datum plane is the height off the plane, not the way to its origin | Behavior | Q1 | `crates/cad-geom/src/plane_geom.rs` | Verified — wave 1D (coalesced plane queries) |
| [`2c7cfcd`](https://github.com/tangency-labs/solidcore/commit/2c7cfcd7acf63caf8462211575ec252318315c13) #27913 Thickness Analysis: add rolling-ball method and clipped out-of-range colours | Behavior | Q2 | `crates/solidcore-kernel/src/eval/query.rs` (+4) | Pending |
| [`874d892`](https://github.com/tangency-labs/solidcore/commit/874d892292da0a48ef3c9551aa7f5833c2f75569) #31062 solidcore: a trim's cover is checked before its edit is bounded: slowest ray 65-117 s to 15 s | Behavior | Q4 | `crates/solidcore-kernel/src/query/curve_surface_gap.rs` (+2) | Verified — wave 2E88 held-cover screening in the default edit and sweep paths, sampled gap, measured fallback and fast admission |
| [`4fe170b`](https://github.com/tangency-labs/solidcore/commit/4fe170ba4dbcdc323427ebd9f04ef8c4980a5f88) #29374 perf(engine): model.edges measures a body's edges once per geometry, not on every call (#29328) | Audit | — | `crates/solidcore-kernel/src/query/api_queries.rs` (+1) | Reviewed — wave 2B-C1 verified combined arc length and midpoint query |
| [`99e5228`](https://github.com/tangency-labs/solidcore/commit/99e52285d4412ebcea26aacacea4690580eea215) #33023 Hole threads: find tapped walls from exact geometry | Behavior | Q2 | `crates/solidcore-kernel/src/eval/query.rs` (+1) | Pending |
| [`d0d853d`](https://github.com/tangency-labs/solidcore/commit/d0d853ded8bf5a13120dead14f4497b8b04faf2b) #33545 solidcore: a probe's rays share the body's query cache instead of building it every ray | Audit | — | `crates/solidcore-kernel/src/query/brep.rs` (+3) | Reviewed — wave 2D5 fresh and cached scans and both missing-trim seam crossings pass |
| [`2e4da9c`](https://github.com/tangency-labs/solidcore/commit/2e4da9c7f2c2c9a61587d713c432a0821448ab4f) #33269 Drawing dimensions: read face_corners from exact geometry (#33268) | Behavior | Q1 | `crates/cad-geom/src/affine.rs` (+4) | Verified — wave 2E92 face boundary ends over admitted analytic and spline edges. Interior polyline stations, strict ties, authored clocks and unsupported traces checked after the 2E90c directional witnesses |
| [`1ef2a79`](https://github.com/tangency-labs/solidcore/commit/1ef2a79da25ea33545811ca99dc7ff01aa2d9396) #33323 Motion contact: a solid penetration query for ContactGeometry::depth | Behavior | Q2 | `crates/solidcore-kernel/src/query/contact.rs` (+2) | Partial — wave 2E90c radial exclusion on a certified finite cylinder and exterior patch hulls. General curved pruning and work replay pending |
| [`29ba91f`](https://github.com/tangency-labs/solidcore/commit/29ba91f8b5202e388ad6dc0f874fef163953480a) #33889 Fast mode: raise an edited trim's edge tolerance from its samples instead of an interval proof (weld cut -45%) | Behavior | Q4 | `crates/solidcore-kernel/src/topology/face/p2.rs` | Verified — wave 2E82 TryFixUvTrimCurves selects the sampled tolerance raise with previous coverage and model cap, with proof fallback and certified edits by default |
| [`89026bf`](https://github.com/tangency-labs/solidcore/commit/89026bf88ebea1bf3dcaa7445ba7edfc7a41ff02) #33614 solidcore goldens: the below-tolerance cone test no longer pins the face count of a B-rep that the refusal drops (#32293) | Audit | — | `crates/goldens/src/units/primitive_primitive_creation_p2.rs` | Reviewed — reference scratch topology assertion removed; public refusal tracked in T1 |
| [`f68e2e9`](https://github.com/tangency-labs/solidcore/commit/f68e2e9d1637f7fb052891bf1f0fa2dc32b2aef5) #33744 solidcore: a probe's ray hits are placed by their face, and plane and cylinder faces are crossed in closed form | Behavior | Q2 | `crates/solidcore-kernel/src/query/brep.rs` (+1) | Verified — waves 2D7–D9 plane and cylinder crossings, prepared face placement and stale labels |
| [`0e01816`](https://github.com/tangency-labs/solidcore/commit/0e01816c02ad1455c28f86443fb3cceb9907b6a8) #33410 Name lookup: a found face's pick point (face_triangles, pick_point) from the exact face, not the display mesh | Behavior | Q2 | `crates/solidcore-kernel/src/query/api_queries.rs` (+2) | Verified — wave 2E101 the exact trim query clears real edges and reselects the same face through a bore |
| [`e39bb44`](https://github.com/tangency-labs/solidcore/commit/e39bb443afb5be121528a6695fbef1e98bf6cc47) #33746 solidcore: the nearest point on a spindle torus reaches the tube past the axis | Behavior | Q2 | `crates/solidcore-kernel/src/surface/surf_of_revolution/p3.rs` (+1) | Verified — wave 2E88 general planar generator, negative-radius witnesses, periodic seam, multiple minima and unclamped fallback |
| [`c59c5da`](https://github.com/tangency-labs/solidcore/commit/c59c5da19c3e4b9ae60307c61f4458c908def591) #34343 Kernel: rounds on imported parts no longer refused as supports that never meet (sharp edge checked within tolerance) | Behavior | Q4 | `crates/solidcore-blend/src/blend/fillet_removal/chain.rs` (+2) | Partial — wave 2E88 continuous two-support proof before hemisphere chain removal. General connected topology repair remains open |
| [`926cde5`](https://github.com/tangency-labs/solidcore/commit/926cde5dd7e5d528a18070209097693b78e201be) #33700 Kernel: measure absolute orthogonal distance in best_fit_plane_to_points | Behavior | Q1 | `crates/solidcore-kernel/src/geom/geom_utility/p2.rs` (+1) | Verified — wave 1A (existing behavior) |
| [`66ad1d5`](https://github.com/tangency-labs/solidcore/commit/66ad1d5eb551630142112daa47a90b114c3dd783) #33510 solidcore: point classification fires last an axis that grazes one of the body's cylinders, so points on a cylinder's tangent lines classify fast | Behavior | Q2 | `crates/solidcore-kernel/src/query/brep.rs` (+1) | Verified — waves 2D8–D9 stable paired-axis order near a cylinder tangent |
| [`0a6d249`](https://github.com/tangency-labs/solidcore/commit/0a6d24903db787fb806ddd16979e6f23ffebb082) #33809 solidcore: a point past a side's end is not on a 2D extent's boundary | Behavior | Q1 | `crates/solidcore-kernel/src/geom/extent2d.rs` | Verified — wave 1A |
| [`2a4b886`](https://github.com/tangency-labs/solidcore/commit/2a4b886ecd124a2ca547b34457b29719de241b86) #33931 Volume enclosure: use the exact shape of circular rounds with a linear radius (#13644) | Behavior | Q3 | `crates/solidcore-blend/src/kernel_tests/mass_enclosure.rs` (+5) | Pending |
| [`90e754d`](https://github.com/tangency-labs/solidcore/commit/90e754df95390330dfddf83b603109da16765f4a) #33109 Measure: a thin body turned off the z axis measures the same volume as unturned | Behavior | Q1 | `crates/solidcore-kernel/src/kernel.rs` (+2) | Verified — wave 2E88 thin cone cuts, tilted tube, rotated shell, shared work limit, cancellation and last poll |
| [`0087ba9`](https://github.com/tangency-labs/solidcore/commit/0087ba9139f7ba2b3233b579de21f542ed823fb5) #30631 Kernel: the nearest point on a cylinder's seam is the near one, not the one opposite | Behavior | Q2 | `crates/solidcore-kernel/src/surface/face_evaluation.rs` (+2) | Verified — waves 2D8–D9 all eight seam inputs, mixed saddle and equal-distance controls |

### Mesh, tessellation, HLR and drawing geometry

| Upstream change | Review | Batch | Representative path | Status |
| --- | --- | --- | --- | --- |
| [`06d182f`](https://github.com/tangency-labs/solidcore/commit/06d182f9e2f51be692465753034d72f173b62209) #31996 Saving: a part placed many times keeps one display mesh in the file, not one per copy (#31607) | Host boundary | — | `crates/cad-geom/src/lib.rs` (+1) | Reviewed — wave 2A verified reusable indexed mesh placement comparison; host save deduplication |
| [`2d04816`](https://github.com/tangency-labs/solidcore/commit/2d0481646d6740d059ec455507c37e522b4950c8) #19405 Drawings: full and half section views, with hatching (#13046) | Behavior | M2 | `crates/cad-geom/src/aabb2.rs` (+2) | Partial — wave 2E4 full and half cut frames, caps, kept loops and prepared face hatching. Body trimming and history pending |
| [`0d696c6`](https://github.com/tangency-labs/solidcore/commit/0d696c650671c223170e61b0593a58f90da6f49f) #26490 Drawings: keep hidden-line dashes continuous across joined curve pieces | Behavior | M2 | `crates/cad-geom/src/path.rs` | Verified — wave 2E ordered dash lengths, visibility reset and joined grid-cell controls |
| [`b11fc34`](https://github.com/tangency-labs/solidcore/commit/b11fc34b8082643142b56eada175929a1e639710) #32397 Drawings: leave a gap in an angular dimension arc for its value | Host boundary | — | `crates/cad-geom/src/vec_geom.rs` | Reviewed — wave 2B-C1 verified rotated-rectangle polyline clipping and boundary retention |
| [`b6b1d41`](https://github.com/tangency-labs/solidcore/commit/b6b1d411ea8fd3187022326204c26fc96fec538f) #26839 Drawings: align a flat view to a bend or its longest straight edge | Host boundary | — | `crates/cad-geom/src/view_orientation.rs` | Reviewed — wave 2B-C1 verified longest straight edge and view alignment geometry |
| [`298678d`](https://github.com/tangency-labs/solidcore/commit/298678d3d5b5a7bb73ccc6ce475d2a1aae397fc7) #32340 Reduce Mesh: Clean up zero-area triangles without opening closed meshes | Behavior | M1 | `crates/solidcore-faceted/src/mesh_reduce.rs` (+4) | Pending |
| [`5f06ac3`](https://github.com/tangency-labs/solidcore/commit/5f06ac3baeb4e42d1bba83b46a009c0b1420ab6b) #32680 Drawings: the radius of a rounded edge on a round part can be dimensioned (#32589) | Behavior | M2 | `crates/cad-geom/src/lib.rs` (+1) | Verified — wave 2E tube circles, oblique refusals, centre order and strict torus identity |
| [`45816d7`](https://github.com/tangency-labs/solidcore/commit/45816d7639c7d30d974e3056abe8fba1fca07a79) #32739 Viewport: a thin plate placed three or more times is drawn whole at every zoom | Host boundary | — | `crates/cad-geom/src/simplify.rs` (+1) | Reviewed — wave 1G verified reusable two-way Tess simplification deviation; host LOD selection stays host-owned |
| [`cda352a`](https://github.com/tangency-labs/solidcore/commit/cda352a3c701a8a675cb94d973a2db1595e4b73d) #33425 Drawing views: hidden lines only for the bodies drawn exact, the rest only occlude | Behavior | M2 | `crates/solidcore-hlr/src/hlr.rs` (+2) | Partial — wave 2E19 adds grid and visit limits for exact straight tracks, including shifted views. Curved and mixed scenes and crossing-hit limit pending |
| [`d444bac`](https://github.com/tangency-labs/solidcore/commit/d444bac6bedd0342bfd196cc1b81e22c9a6aa438) #33538 Drawings: a cylinder's rims change visibility exactly where its side lines touch them | Behavior | M2 | `crates/solidcore-hlr/src/hlr.rs` | Verified — wave 2E7 incident silhouette contacts split cylinder rims in four views, at close seams and on a placed sector |
| [`94f1dea`](https://github.com/tangency-labs/solidcore/commit/94f1dead788021a786eeb05657835a32d28b5d6c) #33652 Drawing views: spread silhouette tracing over the workers and stop re-reading chord sags in the crossings | Behavior | M2 | `crates/solidcore-hlr/src/hlr.rs` | Verified — wave 2E12 support tracing preserves request order, cuts, selection and cancellation. Exact crossings use stored supports |
| [`f9bea3d`](https://github.com/tangency-labs/solidcore/commit/f9bea3d4c89af437ace1edc925e27cdbba866f9b) #27746 Drawings: dimension a flat pattern view's edges, bend lines and cut-outs | Host boundary | — | `crates/cad-geom/src/lib.rs` (+2) | Reviewed — wave 2B-C1 verified straight runs, corners, circles and finite drawing dimension geometry |
| [`15e9ef8`](https://github.com/tangency-labs/solidcore/commit/15e9ef8654b2186e8ad8df95e6beef9df628380b) #33995 Mesh export: Fine and Finest no longer fail on a small face that narrows to a point | Behavior | M1 | `crates/solidcore-tess/src/mesher/mod.rs` (+1) | Pending |
| [`d7cebb4`](https://github.com/tangency-labs/solidcore/commit/d7cebb4ae40db7af96e842b6e8fa25aef3c31210) #32423 Drawings: Centre Mark and Centre Line place on each click, and right-click or Finish keeps them (#32422) | Host boundary | — | `crates/cad-geom/src/circle_points.rs` | Reviewed — wave 2B-C1 verified centre-line endpoints and signed stroke projection |
| [`7dd4133`](https://github.com/tangency-labs/solidcore/commit/7dd4133fcea78b5dc8c49f23b5f46a588cb1265d) #34409 Drawings: an angle dimension can share a view with a break when both edges stay straight | Host boundary | — | `crates/cad-geom/src/drawing_break/mod.rs` (+1) | Reviewed — wave 2E model and placed direction tests on the mitred rail. Host command ordering and persistence |
| [`758a135`](https://github.com/tangency-labs/solidcore/commit/758a1350173b0fb61b35c69b37073c0128db49ff) #35370 Mesh: a hole touching a cylinder's seam twice meshes closed instead of torn | Behavior | M1 | `crates/solidcore-tess/src/mesher/mod.rs` | Pending |

### Sheet, threads, welds and domain geometry

| Upstream change | Review | Batch | Representative path | Status |
| --- | --- | --- | --- | --- |
| [`99b06c7`](https://github.com/tangency-labs/solidcore/commit/99b06c75e55411edc9d545fb43c381c865b7782c) #23360 Emboss: a revolved face that reaches the axis takes an emboss away from its pole (#21347) | Behavior | D4 | `crates/cad-geom/src/emboss_patch.rs` (+3) | Pending |
| [`ab93bcd`](https://github.com/tangency-labs/solidcore/commit/ab93bcd8ce0bc6161b22e702ff80aa1ddce610b5) #31513 solidcore-weld-values: a weld bead's plain values move to a new neutral crate | Audit | — | `crates/solidcore-blend/src/blend/weld_bead.rs` (+12) | Reviewed — wave 2E100 the joint record fixes the size and placement shapes and closed paths now refuse invalid end values |
| [`3da4fac`](https://github.com/tangency-labs/solidcore/commit/3da4fac102045698c3e5657e0f60bbff8e71dc71) #32577 Insert Fastener: accept a hole drilled into a curved surface | Behavior | D1 | `crates/cad-geom/src/cylinder.rs` | Pending |
| [`230450e`](https://github.com/tangency-labs/solidcore/commit/230450ef6684a0b4e5a1491a1f5baf0d1101900e) #21887 Weldments: Joint Plate, stage 1: layout geometry in cad-geom (part of #21885) | Behavior | D3 | `crates/cad-geom/src/lib.rs` (+2) | Verified — wave 2E82 JointPlateLayout reproduces tilted frames, line and arc construction, ordered cuts, run ownership, circle and degeneracy decisions and the crossing sweep |
| [`b06ea58`](https://github.com/tangency-labs/solidcore/commit/b06ea584b9d465d9a3db2592b1153430dc4b989d) #32206 Thread: a modelled thread cuts a drilled hole with a curved opening (#30859) | Behavior | D1 | `crates/solidcore-kernel/src/boolean/topology_intersector/p1.rs` (+3) | Pending |
| [`3b248a8`](https://github.com/tangency-labs/solidcore/commit/3b248a82571e8dbdcba3590e4ff5e1187e707308) #32848 Flat pattern: a helical edge of a rolled sheet unrolls to one straight line (#32628) | Behavior | D2 | `crates/cad-geom/src/vec_geom.rs` | Pending |
| [`da6ce8c`](https://github.com/tangency-labs/solidcore/commit/da6ce8c05c92100c9af4fa5b79be020f8f89a3ca) #33043 Lip and Groove: recognise shallow rims from exact face boundaries | Behavior | D4 | `crates/cad-geom/src/profile.rs` | Pending |
| [`bd12c2d`](https://github.com/tangency-labs/solidcore/commit/bd12c2d4213aafddf446e2a79ec0cb1721f43001) #30471 Opening an old sheet metal design reattaches a sketch on a flange panel's verified face instead of reporting it lost | Host boundary | — | `crates/cad-geom/src/plane_geom.rs` | Reviewed — wave 2A verified oriented plane-face predicate; host attachment recovery |
| [`8a5b824`](https://github.com/tangency-labs/solidcore/commit/8a5b82450a3742c8e69919dfee0b3361942094a3) #33999 Welds: a bead's foot proofs start on quarter-leg pieces, building beads about 1.5x faster with the same results | Audit | — | `crates/solidcore-kernel/src/blend/foot_blend.rs` | Partial — wave 2E10 reviewed the quarter-leg seed. Managed strip construction lacks the native continuous foot proof |
| [`f19ad8a`](https://github.com/tangency-labs/solidcore/commit/f19ad8a21de8ee892a774beb79f76b8e98fb4192) #31855 Weldments: Joint Plate, stage 2: feature, command and plate (part of #21885) | Behavior | D3 | `crates/cad-geom/src/plate_layout.rs` (+1) | Verified — wave 2E82 CreateJoint and CreateLayout cover measured members, both plate levels, merged and drilled packers, reach fitting and refusals in the managed geometry scope |
| [`65a308e`](https://github.com/tangency-labs/solidcore/commit/65a308e42347fde6ab849d11a9290e12352201d8) #33599 Sheet metal: build a 90 degree return flange on a slightly skewed upstand (tangency-labs/solidcore#3751) | Behavior | D2 | `crates/solidcore-kernel/src/curve/line.rs` (+3) | Pending |
| [`02badfe`](https://github.com/tangency-labs/solidcore/commit/02badfef38a1d90037f4fccb122e4a80f0ba91c7) #29831 Thread: a modelled thread's groove starts at the same place on the part however the part is turned (#16875) | Behavior | D1 | `crates/cad-geom/src/cylinder.rs` | Pending |
| [`2af2380`](https://github.com/tangency-labs/solidcore/commit/2af23802e3979a5041d8c36936ea317e21189e69) #34102 Welds: a bead's strip proof clears its own joint edge at once, building beads about 1.7x faster | Audit | — | `crates/solidcore-kernel/src/blend/foot_blend.rs` | Partial — wave 2E10 located the own-edge clearance test. Joint and other-edge strip proofs remain open |
| [`6552252`](https://github.com/tangency-labs/solidcore/commit/6552252604d0b0e7e49558b6faafda9072f22448) #28999 Fillet weld: round a tube on a tube, the bead stops past 135° or where its leg runs off its face | Behavior | D3 | `crates/solidcore-blend/src/blend/weld_bead.rs` (+7) | Pending |
| [`e2fb107`](https://github.com/tangency-labs/solidcore/commit/e2fb107ac4a03cb0e21f37e1cfbfe3b00dfe6f05) #35079 solidcore: threads build faster: a cylinder piece's loop orientation is read from its control polygons | Audit | — | `crates/solidcore-kernel/src/mass/loop_area.rs` (+2) | Reviewed — wave 2E10 directed Bezier hull slack with the interval area fallback at the public face loop query |
| [`fd2110b`](https://github.com/tangency-labs/solidcore/commit/fd2110b91d67e1c4a5157418ebf74071005d5272) #34408 Emboss: a profile wider than a partial cylinder wall says it runs past the wall's side edge | Behavior | D4 | `crates/cad-geom/src/profile.rs` | Pending |
| [`1590562`](https://github.com/tangency-labs/solidcore/commit/1590562d55f459b9e40b13f587a8cfb0b67bb6db) #34546 Fix(engine): Sheet metal: close cuts across a bend that reach the sheet boundary | Behavior | D2 | `crates/cad-geom/src/lib.rs` (+2) | Pending |

### Sketch, profiles and planar pattern

| Upstream change | Review | Batch | Representative path | Status |
| --- | --- | --- | --- | --- |
| [`cfe31d5`](https://github.com/tangency-labs/solidcore/commit/cfe31d5c9748a9f3d4e921c8a82db14d5f3d112b) #25915 Pattern on Path: space copies by straight-line distance, so chain links meet pin to pin | Behavior | K1 | `crates/cad-geom/src/chord_step.rs` (+1) | Verified — waves 2D7–D9 chord stations, refusals and world placement on a bend |
| [`69221a6`](https://github.com/tangency-labs/solidcore/commit/69221a690b0ae8582f080ac1c209a412c80591d8) #32191 Insert DXF with Keep Z: arcs, circles and polyline bulges come in as 3D arcs (#32162) | Behavior | K3 | `crates/cad-geom/src/placement3.rs` | Verified — wave 2E88 Keep Z text reader, units, world and object frames, bulges, layer wires and arc insertion order |
| [`92ed52c`](https://github.com/tangency-labs/solidcore/commit/92ed52c4e451e42dfb606b15892036cfa0db001c) #32565 Sketch Offset: a short line overrun by its neighbours is dropped, not a reason to refuse the offset (#32535) | Behavior | K2 | `crates/cad-geom/src/sketch.rs` | Verified — wave 2E95 for short-side elimination and refresh. Picking the eliminated source, refusing a collapsed side and preserving outputs after an invalid edit match the chamfer case |
| [`0c68aa4`](https://github.com/tangency-labs/solidcore/commit/0c68aa4fa19b308b925547a34eb42f9cb45b7638) #30627 Opening a design: a projected circle keeps its saved arcs when only its seam moved | Behavior | K2 | `crates/cad-geom/src/sketch.rs` | Verified — wave 2K4c closed unnamed circle supports retain their saved pieces after a seam-only change, with distinct named and open controls |
| [`58f402a`](https://github.com/tangency-labs/solidcore/commit/58f402afb51d65109f25391b99ce5def54f2da72) #32195 Sketch: 3D Tangent with 2D curves, model edges and planes, and 3D Perpendicular to planes | Behavior | K3 | `crates/cad-geom/src/constraint.rs` | Verified — wave 2E89 model references use the linked trim end on the first solve and after resize, with both operand orders |
| [`e89bbde`](https://github.com/tangency-labs/solidcore/commit/e89bbdeb95b2541d1267b078d175a0e844504228) #32551 Sketch: a projected curved face keeps following later edits | Behavior | K2 | `crates/solidcore-kernel/src/eval/outline/pieces.rs` (+1) | Partial — wave 2E89 closed silhouettes, arc and rim assembly, source order and analytic face replay. General spline projections and freeform reach remain open |
| [`e0bc42b`](https://github.com/tangency-labs/solidcore/commit/e0bc42ba130f8f869b91a60f729ec17099f59d61) #17485 Living Hinge: fill an area of a plate with staggered slots so a laser-cut plate can bend (#17484) | Behavior | K1 | `crates/cad-geom/src/plane_geom.rs` (+3) | Partial — wave 2E88 real 95-slot through cut and both orientations on certified prismatic stock. Primitive-call profile and edits to nonuniform plates remain open |
| [`26ae861`](https://github.com/tangency-labs/solidcore/commit/26ae861ea20342c0cc7260a906b3a79623b313fe) #33810 solidcore: a point before a voxel grid maps to its first voxel, not its last | Behavior | K1 | `crates/solidcore-kernel/src/geom/hash_table.rs` | Verified — wave 2D9 native boundary points and first-cell placement on flat axes |
| [`ca537f3`](https://github.com/tangency-labs/solidcore/commit/ca537f3b8e94e571e70a42cfe0366ff1b5f1c548) #33821 Sketch: a Helix command winds a helix on a cylinder or cone face, and Plane Along Path works on long helices | Behavior | K3 | `crates/cad-geom/src/helix.rs` (+7) | Verified — wave 2E89 nearest trimmed face, named radius replay, winding and fractional normal stations on long helices |

### Host and reference infrastructure

| Upstream change | Review | Batch | Representative path | Status |
| --- | --- | --- | --- | --- |
| [`75e30e9`](https://github.com/tangency-labs/solidcore/commit/75e30e94816ddb86403e494322dddf7e9ead31e5) #32301 solidcore goldens: re-pin the rows #31126, #31931 and #31779 moved on purpose | Audit | — | `crates/goldens/src/certify/trim_tolerance_rows.jsonl` (+4) | Reviewed — native golden recapture of changed trim, round and draft observations; associated managed behavior remains open |
| [`fa6e55c`](https://github.com/tangency-labs/solidcore/commit/fa6e55cee966802c61a08d5df016622cc3dbed66) #32274 solidcore goldens: truth tests replace the pinned plane-trim and WR-446 rows | Audit | — | `crates/goldens/src/units/surface_plane_p2.rs` (+1) | Reviewed — wave 2E77 Plane trims replay 45 authored and 377 generated inputs. The native chart cache stays private. |
| [`68f62a9`](https://github.com/tangency-labs/solidcore/commit/68f62a9aeed279dbbc2f1324285c1743619af3f1) #32291 solidcore goldens: native-face point tests checked against the face, not pinned digests | Audit | — | `crates/goldens/src/units/surface_trim_srf_cache/native_face.rs` | Reviewed — wave 2E77 Managed direct and prepared queries agree with the face oracle at 91 stations in the 13 applicable cases. The pin excludes the modified face. |
| [`38beddc`](https://github.com/tangency-labs/solidcore/commit/38beddcf6fc62c68106939cf303c4fd8b993c953) Retest batch #4512 on main bb6a5b9395 | Audit | — | `crates/solidcore-kernel/src/query.rs` (+10) | Partial — wave 2E10 analytic offset pairs and mid-surfaces, bounded sheet checks. Full wall recognition, clearance and crossing loops pending |
| [`eabd518`](https://github.com/tangency-labs/solidcore/commit/eabd518da7b7d5075255f8d8f25c77678593d6db) #27283 KiCad import: text boxes, dimensions and tables draw their text (#21320) | Host boundary | — | `crates/cad-geom/src/annotation.rs` (+1) | Reviewed — wave 2E text anchors, merged cells and dimensions. Host import and rendering |
| [`cdf863f`](https://github.com/tangency-labs/solidcore/commit/cdf863fa21baeee566ce412db7716cba3ce67d9b) #32826 solidcore: work items beside each other on every core, not at most 8 | Audit | — | `crates/solidcore-kernel/src/beside.rs` | Reviewed — native worker-pool scheduling only |
| [`9afcd81`](https://github.com/tangency-labs/solidcore/commit/9afcd818848de19e33843ba0f6a041d5884a6e69) #28278 3D view: click a face to see and change the dimensions that made it (#6642) | Host boundary | — | `crates/cad-geom/src/dimension.rs` (+1) | Reviewed — screen handles and host selection; Q1 exact dimensions tracked separately |
| [`28ecad1`](https://github.com/tangency-labs/solidcore/commit/28ecad1c417cb336c4e56769ea26f147fd96cf1a) #32637 Section Analysis: deleting a saved section that is on show takes its cut off the model (#32599) | Host boundary | — | `crates/cad-geom/src/plane_geom.rs` | Reviewed — stored host section identity; no model geometry change |
| [`cc87543`](https://github.com/tangency-labs/solidcore/commit/cc87543c53f1b3902ba323952a281352aebeb4f3) Retest batch #4577 on main a10f65bfd5 | Audit | — | `crates/solidcore-hlr/src/hlr/curve.rs` (+28) | Partial — wave 2E10 selected HLR traces and held shell fixtures. NURBS plan, moving mitres and remaining blend checks pending |
| [`e0637a7`](https://github.com/tangency-labs/solidcore/commit/e0637a7bda02dd0666e34310edb59d029a137679) #33354 solidcore CI: the panic-site self-test no longer puts a fake ::error in every fmt-and-clippy log | Audit | — | `scripts/ci/test_check_panic_sites.py` | Reviewed — Rust reference CI self-test only |
| [`8352a36`](https://github.com/tangency-labs/solidcore/commit/8352a36d6e7e6fe2272502d76c820b03776e6f92) #33559 Kernel layer: cad-geom takes the plain maths a build without solidcore's kernel needs (direction, box, polyline, endpoint incidence) | Audit | — | `crates/cad-geom/src/affine.rs` (+17) | Partial — wave 2E19 projected endpoint incidence and family merge, raw angle threshold, prism and leader stations. Further shared callers under audit |
| [`0a66f01`](https://github.com/tangency-labs/solidcore/commit/0a66f01c359b53114f25daeef18a29be94827a64) #33651 Kernel cases: correct the tray fillet case's expected volume (one corner is sharp) | Audit | — | `crates/solidcore/tests/kernel_cases/fillets/1008-fillet-tray-floor-and-three-of-four-corners.json` | Reviewed — wave 2E75 matches the corrected tray volume, area, closed topology and retained sharp edge on the seven-edge selection. B4 remains open for other corner networks |
| [`6835670`](https://github.com/tangency-labs/solidcore/commit/683567071c71f51a0f926f7652e8da23781d1990) #34405 Kernel cases: the replay grades a volume given as an interval [lo, hi] | Audit | — | `crates/solidcore-ops/tests/kernel_cases.rs` (+1) | Reviewed — native reference-only interval grading; inclusive bounds for direct witnesses |
| [`c64aed0`](https://github.com/tangency-labs/solidcore/commit/c64aed012247355f29c044117838a6694ff4125d) Retest batch #4740 on main f9b4921c89 | Audit | — | `crates/cad-geom/src/affine.rs` (+27) | Partial — wave 2E10 maps contact depth to Q2 #33323. Other callers include rail fitting, swept volume and a screwed disc |
| [`b984f1c`](https://github.com/tangency-labs/solidcore/commit/b984f1cb1159669898eab349fdcd307e86a818b6) #34252 solidcore goldens: the rows #31571 moved in feature_executive and brep_local_operation's tolerances (#32293) | Audit | — | `crates/goldens/src/certify/trim_tolerance_rows.jsonl` (+2) | Reviewed — native golden recapture of twisted-cut and local-operation tolerances; associated managed behavior remains open |
| [`79c0917`](https://github.com/tangency-labs/solidcore/commit/79c091779e69af4d72debbd164be6c6805c048c4) #33934 Insert Part: a script places one standard part at many poses in one call, inside a chosen component | Host boundary | — | `crates/cad-geom/src/frame.rs` | Reviewed — wave 2A verified proper z frame and explicit-x refusal; host component insertion |
