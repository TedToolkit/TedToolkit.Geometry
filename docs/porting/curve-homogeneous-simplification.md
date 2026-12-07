# Homogeneous multi-knot simplification

`HomogeneousBSplineCurve.RemoveKnots(tolerance, derivativeOrder, ends)`
removes eligible interior knot copies and returns the resulting curve and
removal count. It preserves the degree and active parameter interval. A
changed unclamped curve has clamped active endpoints. Zero removals return
the source instance. The default model-space tolerance is `5e-6`, shared
with [`BSplineCurve.RemoveKnots`](curve-knot-simplification.md).

Set `KnotRemovalEndConstraints.Start`, `End`, or `Both` to keep one-sided
derivatives through the specified order. Both endpoint positions are held
when the order is zero or `None` is selected. The protected homogeneous
controls and knot entries also preserve the endpoint representation at a
projection pole. An active endpoint clamp rounds its controls to double.

Candidates use the inverse knot insertion recurrence and are ranked by
their four-coordinate residual. For tied residuals, the earlier knot is
preferred. Ordinary joins use the native blend of the two reconstructed
controls. A full break uses the midpoint of its independent controls and
keeps the knot if that would change a required endpoint control or if the
shape cannot be verified. Each candidate is checked against the original
curve using the same [spanwise deviation bound](curve-homogeneous-reduction.md)
as single-knot removal. The tolerance applies to the whole simplification.
