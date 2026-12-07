# Direct point-set refitting

`CurveRefitOptions.Endpoints` allows free endpoints or preserves both
positions, both positions and tangent directions, or both positions and
first derivatives. A stationary derivative remains zero in tangent mode.
For unclamped curves, the endpoint conditions use the active knot interval.
Each `CurveRefitConstraint` supplies a parameter, a target point index, or
both. A parameter alone retains the existing position. An index alone uses
the original curve's closest parameter and side. An explicit pair
interpolates the target at the specified parameter.

The fit uses the native curvature-dependent squared-distance model and
damped control updates. Fixed weights make the point constraints linear
in the control coordinates. The solver enforces those constraints together
with the endpoint mode throughout the fit. Polynomial cubics use separate
length and bending penalties with independent starting and ending values.
The length penalty defaults to zero and the bending penalty changes from
`0.0001` to `0.000008` over the first forty updates. The fit selects the
lowest sampled squared distance among its feasible iterates and computes
the returned distances against that curve.
