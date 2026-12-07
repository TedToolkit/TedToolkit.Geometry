# Surface tangent fields

`SurfaceTangentField3d` takes a `CurveOnSurface` trace and two
endpoint vectors. The field uses the natural parameter interval of
the UV spline. It returns the original endpoint vector within the
native endpoint tolerance and continues it beyond that endpoint.
Inside the interval it blends the two vectors with the cosine
interpolant and removes the component along the spline surface normal.
The projection uses the UV spline position and the left surface spans.
The trace's authored UV rectangle is retained in the archive.

`EvaluateWithDerivative` returns the vector and the forward
difference with a parameter step of `1e-8`. Use this method for
first-order evaluation. The spatial curve view interprets the field
vector as a point and rejects requests for a second derivative.

`CreateFromAdjacentCurves` samples the two meeting curves and verifies
their sampled positions against the boundary's endpoints. Each
source can reverse its tangent independently. The boundary supplies
the verification points, while the trace supplies the field's
surface and parameterization.

Legacy curve type `14050` stores the direction code, the two vectors,
and the surface trace body. The archive reader and writer retain all
three fields in text and both binary byte orders. The direction code
participates in equality and every stored code uses the same cosine
interpolation.

The [pinned Rust observations](../../tests/Reference/surface_tangent_field.solidcore.json)
cover regular planar and curved patches, endpoint continuation,
interior projection, forward differences, adjacent curve tangents,
equality, and archived record boundaries.
