# SMLib inventory and porting plan

The target is geometry capability parity with the NVIDIA USD BRep `v1.0.2` SMLib kernel
and its `SM_API` geometry operations. Geometry exposes managed APIs and retains the
algorithm, geometric meaning, and supported case coverage of each port.
The [baseline manifest](../../smlib-pin.json) pins commit
`9701dd0cf4b8f4fe379290b3032e9407deb220df`.

## Source inventory

| Inventory | Coverage |
| --- | --- |
| [Files](smlib-files.tsv) | All 463 `source/SMLib` files and 29 `source/SM_API` files, 58 native test files, 368 model fixtures, and related build or documentation sources |
| [Includes](smlib-includes.tsv) | Direct textual include edges across the two native libraries and their test harnesses, with local resolution and external headers |
| [Operation exports](sm-api-exports.tsv) | Every `SMAPI_EXPORT` function declaration in the public operation headers, with overload locations and batch owners |
| [Ownership rules](smlib-ownership.json) | File families, operation overrides, and native test owners used to reproduce the inventory |

The primary file owner identifies where its port is coordinated. For example, `SmBrep`
also contains modeling operations owned by later batches. Batch 01 takes the evaluation
slice of the surface implementation, whose other algorithms belong to Batch 04. The
include inventory contains conditional source references and declaration dependencies.
Operation prerequisites in the batch plan also account for shared geometry behavior and
verification requirements.

Run the inventory checker with the codeload ZIP from the pinned commit:

```sh
python build/inventory-smlib.py .reference/usd-brep-9701dd0.zip --check
```

The archive URL is
[NVIDIA's pinned source ZIP](https://codeload.github.com/NVIDIA-Omniverse/usd-brep/zip/9701dd0cf4b8f4fe379290b3032e9407deb220df).
The checker verifies its SHA-256. Omit `--check` when updating the tracked tables after a
reviewed ownership or baseline change.

## Dependencies and boundary

| Upstream dependency | Role and managed disposition |
| --- | --- |
| NLib, `NL_*`, and the `SmNurbs*` layer | In-tree B-spline bases, rational evaluation, fitting, algebra, curve/surface/volume operations, and computational helpers. Port the required algorithms into managed code. |
| SMLib context, C++ arrays and lists, allocators, caches, status codes, and thread-local state | Port observable ownership, lifetime, identity, cache invalidation, and failure semantics. Use .NET storage and explicit operation state. |
| C++ standard library, Windows/POSIX headers and PCH, and Premake/Packman | Native build and platform plumbing. The managed kernel builds with MSBuild. |
| oneTBB and its allocator | Native parallel work and allocation. The NVIDIA build obtains it from the pinned OpenUSD 25.11 bundle through `use_usd_tbb()`. Managed concurrency follows the owning operation's explicit contract. |
| `SM_API` | The native application-facing operation layer links SMLib. Its geometry operations are a second coverage checklist. Context creation and display calls have managed-runtime and presentation dispositions in the export table. |
| Native test harnesses, examples, and models | `prog_test` links SMLib. `SM_API_test` links both libraries. Their tests and models supply fixtures, behavior, and reference cases. Optional VLD and `NCLIB` test headers and the generated build-info header are tracked as build references. |
| Official Python wheel and CPython 3.12 | Test-only entry to the pinned C++ binary. Wheel hashes are in [the reference requirements](../../tests/Reference/requirements.txt). Extend the test-only C++ adapter when the wheel omits a required operation or observable. |
| OpenUSD/Hydra integrations, OCCT translators, viewers, rendering, and Python developer UI | Host or interoperability components. Geometry retains the underlying tessellation, silhouette, sectioning, and other geometric queries. Display lists, camera interaction, renderer callbacks, and raster outputs remain host responsibilities. |

Read [the upstream build definition](https://github.com/NVIDIA-Omniverse/usd-brep/blob/9701dd0cf4b8f4fe379290b3032e9407deb220df/premake5-libraries.lua)
and [third-party notices](https://github.com/NVIDIA-Omniverse/usd-brep/blob/9701dd0cf4b8f4fe379290b3032e9407deb220df/THIRD_PARTY_NOTICES.md)
when bringing in another component. Each imported or adapted document and fixture records
its source path and applicable attribution. Geometry keeps the code, selected regression
inputs, and geometric results needed for the port.

## Batch plan

Target API names describe contracts for discussion and implementation. Test names refer
to upstream source files or suites unless identified as managed tests.

| Batch and prerequisites | Algorithms and behavior | C# API direction | TUnit sources and proof | C++ differential acceptance |
| --- | --- | --- | --- | --- |
| **00. Curve evaluation** | Clamped 3D polynomial and rational basis, parameter span, first derivative, and exact stationary derivative | Immutable `BSplineCurve`, `Point3d`, `Vector3d`, point-only and point-plus-derivative evaluation | Carried over `TestSmCreateCanonicalCurve` and `TestSmCreateArc` regressions. Analytic line, quarter-circle, knots, ends, and invalid input. | Pinned `SmApiCreateCanonicalCurve` and `SmApiEvaluateCurve`. Compare 314 samples and prove the documented stationary derivative difference separately. |
| **01. Tensor-product surface evaluation** · 00 | Clamped U/V knot spans, tensor basis, rational quotient, point and first partials | Immutable `BSplineSurface` with explicit U/V degrees, knot vectors and control grid. `Evaluate(u,v)` and `EvaluateWithDerivatives(u,v)`. | Adapt `TestSmCreateSurface` and `smSurfaceTest.cpp` evaluation inputs. Cover asymmetric grids, a bilinear saddle, analytic rational patches, knots, corners and invalid U/V. | Evaluate a bicubic SMLib control net and a rational swept or ruled patch at the same parameters via `SmApiEvaluateSurfaceDerivatives`. Compare point, `dU`, and `dV` by component. |
| **02. Numeric and spatial foundations** · 00 | Extend vectors, transforms and interval algebra. Port matrix factorization, polynomial roots, quadrature, local/global solvers, spatial trees and bounding boxes. | Value types for frames, bounds and transforms. Keep solver workspaces internal and expose explicit per-operation tolerances and failure results. | `smAdvancedTest.cpp` unit suite and `TestSmGeneral.cpp`. Verify inverse composition, singular solves, interval boundaries, residuals and deterministic search. | Compare transformed points, sorted root sets, quadrature values and bounds. Check residuals and classifications independently. Use low-level C++ probes for solver outputs. |
| **03. Curves and spline editing** · 00, 02 | Lines, arcs, conics, Hermite and composite curves, closed and periodic forms. Knot insertion/removal, degree changes, trimming, split/reverse, reparameterization, interpolation, approximation, length, and continuity. | Concrete curve types, immutable editing operations, typed continuity and fitting options. Keep algorithm work buffers private. | `smCurveTest.cpp` and `TestSmCurves.cpp`, including unclamped reverse and nontrivial knot removal. Test endpoint, continuity and shape-preservation laws. | Compare sample positions, derivatives, length, parameter mapping and closest distance. Allow equivalent control nets where the operation permits them. |
| **04. Surfaces and parametric volumes** · 01, 02, 03 | Analytic surfaces, STEP parameterization, isocurves, periodic and singular directions, higher derivatives, normals, curvature, surface fitting, refinement, B-spline volumes and embedded curves/surfaces. | Concrete analytic surface types, surface frames and typed UV bounds, spline refinement and evaluation methods. Keep STEP parameterization as geometry. | `smSurfaceTest.cpp`, `TestSmSurfaces.cpp`, and `TestSmSTEPDerivativesExample.cpp`. Verify poles, seams, orientation and parameterization. | Compare matching UV/UVW evaluations, normals and finite differences. At singularities compare valid status, limit behavior and error contracts. |
| **05. B-rep topology and primitives** · 02, 03, 04 | Vertices, edges, loops, faces, shells and regions, oriented uses, incidence, cloning, attributes and tracked edits. Construct analytic closed solids and partial primitives. | Stable typed topology IDs, explicit topology queries, immutable snapshot or scoped edit ownership, typed validity diagnostics, `BrepPrimitives`. | `smTopoTest.cpp`, `smFaceTest.cpp`, `TestSmBrepCopy.cpp`, and `TestSmPrimitives.cpp`. Port seam, orientation, incidence and manifold cases. | Normalize topology by geometry and incidence. Compare closure, manifold classification, geometry type, extents and analytic mass properties. |
| **06. Intersections, projection and trimming** · 03, 04, 05 | CCI, CSI, SSI, topology intersection and distance, overlap and tangency, projections, UV lifting/drop, sectioning, trimming, silhouettes and visibility curves. | Typed intersection results for points, curves, and overlaps, with correspondence and tolerances. Face queries and model-space/parameter-space trim APIs. | `TestSmIntersectors.cpp`, `TestSmBrepDistance.cpp`, `TestSmTrimmedSurfaces.cpp`. Reuse native analytic/advanced SSI, CCI, silhouette and section suites. | Compare solution class and multiplicity, curve/overlap coverage, residuals on both inputs, trim orientation and closest-point distance. Match geometry independently of result order. |
| **07. Boolean operations, stitching and healing** · 05, 06 | Classify and merge, manifold/nonmanifold and 2D Booleans, Boolean lists and trees, seam and gap repair, sewing, region and shell orientation. | `BrepBoolean`, Boolean operation and options types, `Stitch` and `Heal` with diagnostics and topology correspondence. | `smMergeTest.cpp`, `smHealTest.cpp`, `TestSmHeal.cpp`, `TestSmBooleanBoundsExample.cpp`. Run saved fixtures and exact primitive identities. | Compare defined/failed class, component counts, incidence and manifold validity, space classification, bounds and mass properties. Measure gaps against local tolerances. |
| **08. Sweeps, offsets and feature edits** · 03, 04, 05, 06, 07 | Linear, rotational, path, draft, pipe and skin sweeps, taper and repetition. Curve/surface/solid offset, shell and thickness, bend/twist/deformation, and feature removal. | Typed sweep/offset requests with frames, caps, path and thickness policies. Return bodies and validation diagnostics. | `smSweepTest.cpp`, `smOffsetTest.cpp`, `smFeatureTest.cpp` and the corresponding `TestSmSurfaces.cpp`/B-rep cases. | Compare profile correspondence, sweep frame outcomes, wall thickness, bounds, topology, volume and failure class. Detect lost regions and offset folds. |
| **09. Blends, fillets and chamfers** · 05, 06, 07, 08 | Constant and variable-radius blending, chamfer, setback/corner solving, feature removal, and surface/surface blending. | Explicit edge-use selections, blend radius laws, chamfer definitions and typed local operation results. | `smFilletTest.cpp`, `TestSmFillets.cpp`, native fillet and local-operation suites. Include corner combinations and removal round trips. | Check radius or distance, tangency, trim and corner continuity, preserved face incidence, and valid closed outputs. Record upstream failures with reproductions. |
| **10. Mesh output and measurements** · 02, 05, 06, 07 | Boundary/face tessellation, polygon operations and decimation, mesh Boolean variants, arc length, area, centroid, volume, inertia and per-region/material measurements. | Mesh data with source entity IDs, explicit tessellation options, mesh operations and mass-property results. | `smTessTest.cpp`, `TestSmPolygons.cpp`, `TestSmBrep.cpp`. Port measured and quadric decimation plus analytic shape measurements. | Compare chord/angle deviation, winding, provenance, and mesh topology invariants. Compare mass properties and volumes within method-specific budgets. |
| **11. Geometry persistence and assemblies** · 05, 07, 10 | Native SMLib model/part reads and writes, assembly instances and transforms, SLC model sections, remaining geometry translation inside the kernel boundary. | Stream-based geometry readers/writers, assembly instance graph, typed format options and diagnostics. | `TestSmImportExport.cpp`, `smTestBrep.cpp` and `TestFilesSmb`. Cover round trips, identity, placement, malformed input and unsupported records. | Cross-read/write where the format supports it. Compare canonical model structure, placements, analytic/spline geometry and physical properties. |

**Batches 00 and 01 are implemented.** Batch 01 reuses the univariate basis and ports
the tensor-product evaluation and rational partial derivatives from `NL_SrfNurb.cpp`.
Its native fixtures cover the upstream bicubic control net, a quarter-cylinder, and
a ruled surface with weights varying in both directions. The committed
[surface results](../../tests/Reference/surfaces.smlib.json) contain 723 UV samples.
The managed suite also covers the separate U/V knot-vector regression from
`my_test_bspline_surface_component_ctor`.

The next delivery is **Batch 02**, starting with the math and tolerance contracts
that curve operations and intersections will share. Start with double-precision
frames, transforms and interval bounds, each with direct SMLib and analytic
evidence. Extend the native probe for solver batches when the wheel lacks access
to their internal observables.

## What completes a capability

Record the exact upstream source and symbols, managed entry point, covered input domain,
and migrated regressions. Assert closed-form results or geometric invariants independently
of native output. For numeric comparisons, document the units, scale, and tolerances.
Match discrete statuses, topology, and failure semantics using canonicalized observables
where ordering is unspecified. A known divergence needs its own narrow test and
explanation. A native operation not exposed by the wheel requires an appropriate C++
reference path before claiming differential coverage.

Adapt useful SMLib documentation with its owning batch. The initial
[geometry model](../geometry-model.md) introduces parametric geometry, oriented uses,
trimming, meshing, and tolerance contracts. Later guides cover solver tolerances, B-rep
validity, booleans, sweeps, blends, and model I/O as those contracts are implemented.

## Versioning

| Identifier | Meaning |
| --- | --- |
| Geometry NuGet version | Independent SemVer from the project file. The `0.x` preview line describes C# API evolution and delivery maturity. The curve and surface preview is `0.1.0-alpha.2`. |
| SMLib source baseline | The upstream tag and exact commit in [smlib-pin.json](../../smlib-pin.json). This identifies the algorithms, inventory, and test corpus used by the port. |
| Native reference build | Official wheel version plus platform-specific SHA-256 in [requirements.txt](../../tests/Reference/requirements.txt). Snapshots record the wheel version, source revision, and input fingerprint. |
| Capability coverage | Each batch records the features that have managed and native evidence. A package version does not imply that every capability at the upstream baseline is implemented. |

An upstream update changes the baseline manifest, wheel hashes, source inventory and
reference results together. Review changed algorithms and compare affected cases before
accepting the update. Package releases follow managed API compatibility and feature
delivery, independently of that upstream update.
