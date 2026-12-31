---
name: use-tedtoolkit-geometry
description: >-
  Model, convert, query, operate on, and tessellate double-precision CAD B-rep geometry and
  sketch constraints with TedToolkit.Geometry. Use when a .NET project references
  TedToolkit.Geometry or its companion packages (.Record, .Convert, .Ops, .Tess, .Sketch).
---

# Use TedToolkit.Geometry

Keep each geometry responsibility in its matching package instead of mixing kernel B-reps,
portable records, operations, and mesh tessellation in ad-hoc helpers.

## Choose the right package

| Package | Responsibility |
| --- | --- |
| `TedToolkit.Geometry` | Kernel geometry, B-rep topology, evaluation, construction, and measurements (`BrepPrimitives`, `Frame3d`, `GetVolume`) |
| `TedToolkit.Geometry.Record` | Portable geometry, topology, and operation records |
| `TedToolkit.Geometry.Convert` | Kernel ↔ Record conversion (`BrepConverter.ToRecord`), legacy BREP, and STEP exchange |
| `TedToolkit.Geometry.Ops` | Record-based solid operations (`BrepOperations`: `Boolean`, `Shell`, `SweptVolume`, `OffsetFaces`, fillets/chamfers) |
| `TedToolkit.Geometry.Tess` | Indexed mesh generation from portable records (`BrepTessellator.Tessellate`) |
| `TedToolkit.Geometry.Sketch` | Geometric and dimensional constraints for 2D/3D sketches |

## Standard workflow

1. Construct or load kernel shapes in `TedToolkit.Geometry` (for example, `BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30)`).
2. Convert kernel shapes to portable records via `BrepConverter.ToRecord(box)` (`TedToolkit.Geometry.Convert`) before running record-based operations or tessellation.
3. Apply solid modeling operations via `BrepOperations` (`TedToolkit.Geometry.Ops`) when modifying solids (such as `BrepOperations.Boolean`, `Shell`, `SweptVolume`, or `OffsetFaces`).
4. Generate renderable triangle meshes via `BrepTessellator.Tessellate(record)` (`TedToolkit.Geometry.Tess`); host applications own viewport rendering and camera controls.

## Constraints and checks

- Target `.NET 10` (or compatible TFMs declared by the referenced package).
- Verify operation-specific input limits (such as convexity, face/edge limits, or axial alignment in `SweptVolume` / `Shell`) against `docs/capabilities.md` before assuming arbitrary topological input is supported.
- Never invent custom mesh or STEP serializers when `TedToolkit.Geometry.Tess` / `TedToolkit.Geometry.Convert` already provide them.
