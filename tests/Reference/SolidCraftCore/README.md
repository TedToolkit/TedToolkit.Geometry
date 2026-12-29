# SolidCraft reference probes

The current probes build against the SolidCraft submodule and the SolidCore revision recorded in the repository pin. Run them through the [reference tool](../../../build/Geometry.Reference) so captures carry the source tree and Rust toolchain.

From the Geometry root, check every registered probe with
`cargo check --locked --bins --manifest-path tests/Reference/SolidCraftCore/Cargo.toml`.
The [reference workflow](../../../.github/workflows/solidcore-reference.yml) lists the probes it recaptures for managed comparisons.

## Historical probes

The sources for the cases below remain in `src/` and the saved fixtures retain their original provenance. The current manifest omits them because their original native APIs were removed or moved into SolidCraft feature crates with different contracts. To recapture those cases, use the Geometry revision that authored the fixture and its pinned native source. For the final capture package before this repin, use Geometry `db8584138dc2cf762be8173e49439afd18c13afa` with SolidCraft `13a6beea21ffc0b256c746c4d794a2e9fa572c89`.

| Group | Historical probes |
| --- | --- |
| Experimental NURBS grid | `nurbs-mesh-extreme-weights` |
| Subdivision and facet topology | `catmull-clark`, `facet-shells` |
| Shaft splines and round-face features | `involute-flanks`, `involute-shafts`, `master-splines`, `portable-shaft-splines`, `round-face-ends`, `round-face-seats`, `shaft-spline-plans`, `straight-tooth-profiles`, `tooth-clearances`, `tooth-curve-bounds`, `tooth-fitting`, `tooth-outlines`, `tooth-sections`, `tooth-spline-curves` |
| Holes and bore placement | `bore-and-planar-boundaries`, `entry-rise`, `extended-levels-and-spacing`, `hole-stacks` |
| Frames and fabrication | `frame-gussets`, `member-paths`, `member-trim`, `section-and-cope`, `section-reach` |
| Sheet development and fabrication | `sheet-bead-forms`, `sheet-bead-relations`, `sheet-contour-offset`, `sheet-corner-tail`, `sheet-developed-beads`, `sheet-feature-sections`, `sheet-flat-contacts`, `sheet-folded-perforation`, `sheet-panel-geometry`, `sheet-perforation-cuts` |
| Other application features | `blend-transitions`, `mesh-edit-and-polyline-runs`, `planar-segment-clearance`, `scan-datums` |
