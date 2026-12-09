namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static BSplineCurve? TryRegularizeBoundarySplitTrim(BrepFace owner, ICurve3d source, BrepEdge child,
        double bodyTolerance, CancellationToken cancellationToken)
    {
        if (owner.SurfaceLabel is not CylinderFaceLabel || owner.Plane is not null || owner.ProceduralBlend is not null ||
            owner.ProceduralSweep is not null || owner.DraftedSurface is not null || owner.OffsetDefinition is not null ||
            source is not BSplineCurve { Degree: 3 } master)
            return null;

        var interval = child.Interval;
        var limit = Math.Min(bodyTolerance, child.Tolerance);
        if (!(limit > 0 && double.IsFinite(limit) && master.DomainStart <= interval.Min && interval.Max <= master.DomainEnd))
            return null;

        cancellationToken.ThrowIfCancellationRequested();
        try
        {
            var knots = master.Knots;
            var first = knots[SplineBasis.FindSpan(knots, master.Degree, interval.Min) + 1];
            var last = knots[SplineBasis.FindSpan(knots, master.Degree, interval.Max, SplineKnotSide.Left)];
            var head = ((RoundedInterval)first).TightSubtract(interval.Min).High;
            var tail = ((RoundedInterval)interval.Max).TightSubtract(last).High;
            if (!(interval.Min < first && first < last && last < interval.Max &&
                head < TrimEndpointSlack(interval.Min) && tail < TrimEndpointSlack(interval.Max)))
                return null;

            // Native make_vertex_split_uv_trim_curve trims near authored knots, then restores
            // the spatial edge clock. This case has one regular span between two pole-sized ends.
            var core = new ParameterInterval(first, last);
            var regular = master.Extract(core);
            if (regular.ControlPoints.Length != master.Degree + 1)
                return null;
            var mapped = regular.Reparameterize(interval);
            var controls = mapped.ControlPoints.ToArray();
            var start = master.Evaluate(interval.Min, SplineKnotSide.Right);
            var end = master.Evaluate(interval.Max, SplineKnotSide.Left);
            controls[0] = start;
            controls[^1] = end;
            var candidate = BSplineCurve.FromControlNet(mapped.Degree, controls, mapped.Knots, mapped.Weights);
            if (candidate.Evaluate(interval.Min, SplineKnotSide.Right) != start ||
                candidate.Evaluate(interval.Max, SplineKnotSide.Left) != end ||
                candidate.FindFirstLowSpeed(cancellationToken) is not null)
                return null;

            // The affine core clock differs from the child clock by at most the larger end
            // shift. A speed bound accounts for that shift. Comparing the two single-span
            // nets then accounts for extraction, reparameterization, and endpoint placement.
            if (!master.TryGetDerivativeBounds(interval, out var speed, out _) ||
                !master.TryBoundCorrespondenceGap(core, candidate, interval, out var coreGap, cancellationToken: cancellationToken))
                return null;
            var chartGap = ((RoundedInterval)speed).TightMultiply(Math.Max(head, tail)).TightAdd(coreGap);
            if (!(chartGap.High <= SplineControlCoincidenceTolerance))
                return null;

            var form = owner.NurbsForm;
            var domain = owner.ModeledDomain ?? form.ActiveSurfaceBounds;
            if (!FitsLift(candidate, form, domain) || !ReferenceEquals(owner.Surface, form) &&
                !FitsLift(candidate, owner.Surface, owner.Surface.ActiveSurfaceBounds))
                return null;
            return candidate;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return null;
        }

        bool FitsLift(BSplineCurve candidate, BSplineSurface form, Bounds2d domain) =>
            CurveGapQueries.TryBoundLiftGapInDomain(child.Curve, candidate, form, domain, interval, limit,
                cancellationToken, out var gap) && gap <= limit;
    }
}
