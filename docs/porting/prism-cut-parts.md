# Prism cut fragments

`BrepOperations.ClassifyPrismCutPart` applies the cap and section tests
from `solidcore-ops/src/cap.rs` to a fragment. Callers supply the fragment's
planar face planes, original prism levels and the fragment edges created
by the cut. The near cap is recognized in either orientation. With no near
cap the fragment is dropped. If the far cap survives, the fragment reaches
past the target. Otherwise it is kept only when a nonempty section lies
inside or on the boundary of the target face.

`BrepOperations.AreEdgesOnFace` accepts portable records or Kernel bodies.
It checks every selected edge over its original curve interval against
the surface and face trims. The complete selection and tolerance are
validated before geometric classification. An empty selection satisfies
this query, while the fragment classifier requires section evidence.

The [TUnit cases](../../tests/TedToolkit.Geometry.Tests/OpsTests/PrismCutPartTests.cs)
compare cylindrical incidence, a distant body, input validation and all
three classifications with [pinned Rust](../../tests/Reference/geometric_queries.solidcore.json).
