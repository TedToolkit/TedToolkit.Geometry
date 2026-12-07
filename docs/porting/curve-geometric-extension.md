# Tangent and reflected curve extension

## Tangent extension

The extension appends a straight segment along the outward tangent and
elevates the segment to the original degree. For a rational curve the
shared endpoint keeps its weight and the new endpoint uses the weight
of the adjacent original control. The intermediate controls interpolate
these endpoints in homogeneous coordinates.

The pinned parameter rule uses the ratio of the parameter increment
to the width of the original endpoint span, multiplied by the end
control chord length. The distance rule sets the added length directly.
Its parameter increment is the distance times the span width divided by
the degree and the chord length, with the native minimum increment of
`1e-6` of the active width. The two rules give different parameter speeds
in general. Both produce tangent-direction continuity at a regular join.
If the endpoint is stationary, the first distinct endpoint control
supplies the limiting direction.

## Reflected extension

Reflection takes an end section, reverses its parameter order, and
reflects its controls across the plane through the endpoint normal to
the endpoint tangent. It preserves rational weights and the knots inside
the copied section. The joined curve shares one endpoint control and
has degree copies of the join parameter. At a regular join, reversal
and reflection preserve the first derivative and the curvature vector.

Parameter extension reflects the exact requested interval and requires
a regular join. Distance extension uses the limiting tangent when
available at a stationary endpoint, following the pinned distance
fallback. It solves for an end section of the requested length and
checks the length of the resulting reflected control net.
The relative overload scales the distance by the original active
curve length.

A requested reflection wider or longer than the available curve first
mirrors the full active curve and then continues from the new endpoint.
The native recursion divides long extensions at different join locations.
For raw unclamped inputs, the managed implementation first clamps the
selected active endpoint without changing the original parameterized
geometry. An interior positional break remains a break in its reflected
copy, with the sides reversed.

## Verification

Nine distance requests are checked independently with composite Simpson
integration to `1.3e-8` relative tolerance. Four reflected requests
choose a different endpoint parameter than the approximate native
distance routine. Two long straight-line cases have different knot
partitions and match geometrically. The replay also checks 160
generated clamped and unclamped cases through degree eight, including
the direction and curvature at regular joins. It verifies the
positions on the two sides of a reflected full-multiplicity break.

The pinned suite has no dedicated G1 or G2 extension test entry.
The existing `ExtensionTests` method corresponds to
`TestSmNLibExtendAtFullMultiplicityKnot` for maximum continuity.
The curve-interface regression retains its aggregate ownership.
