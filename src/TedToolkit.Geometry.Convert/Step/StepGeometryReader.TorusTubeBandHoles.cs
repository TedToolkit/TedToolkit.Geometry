// Adapts the preserved nonrim bounds in solidcore-step/src/assembly/seams.rs::join_by_seam. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private static (LoopRecord Lower, LoopRecord Upper, LoopRecord Hole)? ReadIsolatedTorusTubeBand(
        SurfaceSplineForm form, TorusSurface3d torus, ParameterLoopUse[] lower, ParameterLoopUse[] upper,
        FaceBoundaryUse[] boundary, StepFaceTopology topology, double tolerance)
    {
        var box = form.ModeledDomain;
        var coordinateScale = Math.Max(1, Math.Max(Math.Max(Math.Abs(box.Min.X), Math.Abs(box.Max.X)),
            Math.Max(Math.Abs(box.Min.Y), Math.Abs(box.Max.Y))));
        var chartSnap = Math.Max(CertifiedGeometry.Gamma(1024) * coordinateScale,
            Math.Min(1e-8 * coordinateScale, tolerance / (64 * (torus.MajorRadius + torus.MinorRadius))));
        if (ReadRim(lower, box.Min.X, increasing: false) is not { } lowerRim ||
            ReadRim(upper, box.Max.X, increasing: true) is not { } upperRim ||
            boundary.Length != 4 || boundary.Select(use => use.Edge).Distinct().Count() != boundary.Length)
            return null;

        var vertices = boundary.Select(use =>
        {
            var edge = topology.Edges[use.Edge];
            return use.IsReversed ? edge.EndVertex : edge.StartVertex;
        }).ToArray();
        if (vertices.Any(vertex => !vertex.HasValue) || vertices.Distinct().Count() != boundary.Length)
            return null;

        var uses = boundary.Select(use => new ParameterLoopUse(use.Edge, use.IsReversed)).ToArray();
        // Reserve part of the lift budget for certifying the complete, normalized isoparametric curves.
        if (!BrepConverter.TryRecoverFittedParameterLoop(form.Spline, topology.Edges, uses, out var hole, tolerance / 16, box) ||
            hole.Trims.Length != uses.Length)
            return null;

        var sides = new (BSplineCurve2d Curve, bool FixedU, double Constant)[uses.Length];
        for (var i = 0; i < uses.Length; i++)
        {
            if (ReadGuide(hole.Trims[i], uses[i]) is not { } curve)
                return null;
            var first = curve.ControlPoints[0];
            var change = curve.ControlPoints[^1].OffsetFrom(first);
            var fixedU = Math.Abs(change.X) <= chartSnap;
            if (fixedU == (Math.Abs(change.Y) <= chartSnap))
                return null;
            sides[i] = (curve, fixedU, fixedU ? first.X : first.Y);
        }

        // Each corner is the intersection of successive exact isoparametric sides. Once the
        // four sides alternate and have positive length, this proves simplicity and orientation.
        var corners = new Point2d[uses.Length];
        for (var i = 0; i < corners.Length; i++)
        {
            var previous = sides[(i + corners.Length - 1) % corners.Length];
            var current = sides[i];
            if (previous.FixedU == current.FixedU)
                return null;
            corners[i] = current.FixedU ? new(current.Constant, previous.Constant) : new(previous.Constant, current.Constant);
        }
        if (!(corners[1].OffsetFrom(corners[0]).Cross(corners[2].OffsetFrom(corners[1])) < 0))
            return null;

        var domain = form.AnalyticChart.Domain;
        var marginU = 4 * tolerance / (torus.MajorRadius - torus.MinorRadius);
        var marginV = 4 * tolerance / torus.MinorRadius;
        var trims = ImmutableArray.CreateBuilder<TrimRecord>(uses.Length);
        for (var i = 0; i < uses.Length; i++)
        {
            var (curve, fixedU, constant) = sides[i];
            var use = uses[i];
            var start = corners[i];
            var end = corners[(i + 1) % corners.Length];
            if (use.IsReversed)
                (start, end) = (end, start);
            var (from, to) = fixedU ? (start.Y, end.Y) : (start.X, end.X);
            if (SnapIsoGuide(curve, fixedU, constant, from, to) is not { } rectangular)
                return null;
            foreach (var point in rectangular.ControlPoints)
            {
                if (!box.Contains(point))
                    return null;
                var angle = form.ToAnalyticParameters(point);
                if (!(angle.X > domain.Min.X + marginU && angle.X < domain.Max.X - marginU &&
                      angle.Y > domain.Min.Y + marginV && angle.Y < domain.Max.Y - marginV))
                    return null;
            }
            if (!HasWholeLift(rectangular, use.Edge))
                return null;
            trims.Add(WithGuide(hole.Trims[i], rectangular));
        }

        return (lowerRim, upperRim, hole with { Trims = trims.MoveToImmutable() });

        LoopRecord? ReadRim(ParameterLoopUse[] rim, double longitude, bool increasing)
        {
            if (rim is not [var use])
                return null;
            var edge = topology.Edges[use.Edge];
            if (edge.StartVertex is null || edge.EndVertex != edge.StartVertex ||
                (edge.CurveLabel is not CircleRecord && edge.Curve is not CircleRecord))
                return null;
            var (from, to) = increasing != use.IsReversed ? (box.Min.Y, box.Max.Y) : (box.Max.Y, box.Min.Y);
            var complete = new BSplineCurve2d(1, [new(longitude, from), new(longitude, to)],
                [edge.Start, edge.Start, edge.End, edge.End]);
            // The affine guide's lift is exactly this boundary isocurve with the edge's parameter.
            var spatial = topology.Modeled[use.Edge];
            var image = form.Spline.CreateIsoCurveAtU(longitude, box.V);
            if (from > to)
                image = image.Reverse();
            image = image.Reparameterize(spatial.Interval);
            if (!HasRimCorrespondence(spatial, image, tolerance / 2))
                return null;
            return new([new(use.Edge, null, use.IsReversed, UvCurveConverter.ToRecord(complete))]);
        }

        BSplineCurve2d? ReadGuide(TrimRecord trim, ParameterLoopUse use)
        {
            if (trim.Edge != use.Edge || trim.IsReversed != use.IsReversed || trim.ParameterCurve is not SplineCurve2dRecord record)
                return null;
            var interval = topology.Modeled[use.Edge].Interval;
            var curve = (BSplineCurve2d)UvCurveConverter.ReadCurve(record);
            if (curve.Degree < 1 || !interval.HasSameBounds(curve.Knots[0], curve.Knots[^1]) ||
                !interval.HasSameBounds(curve.DomainStart, curve.DomainEnd))
                return null;
            // A full interior knot break could jump across an untraced part of a side or rim.
            for (var i = curve.Degree + 1; i < curve.ControlPoints.Length; i++)
                if (curve.Knots[i] == curve.Knots[i - curve.Degree])
                    return null;
            return curve;
        }

        BSplineCurve2d? SnapIsoGuide(BSplineCurve2d curve, bool fixedU, double constant, double from, double to)
        {
            var controls = curve.ControlPoints;
            // Normalize only nearby controls, then certify the resulting exact iso lift.
            if (!(Math.Abs(to - from) > chartSnap && Math.Abs(Along(controls[0]) - from) <= chartSnap &&
                  Math.Abs(Along(controls[^1]) - to) <= chartSnap))
                return null;
            var points = new Point2d[controls.Length];
            var previous = from;
            for (var i = 0; i < controls.Length; i++)
            {
                var transverse = fixedU ? controls[i].X : controls[i].Y;
                if (!(Math.Abs(transverse - constant) <= chartSnap))
                    return null;
                var along = i == 0 ? from : i == controls.Length - 1 ? to : Along(controls[i]);
                if (i > 0 && (to > from ? along <= previous : along >= previous))
                    return null;
                points[i] = fixedU ? new(constant, along) : new(along, constant);
                previous = along;
            }
            return new(curve.Degree, points, curve.Knots);

            double Along(Point2d point) => fixedU ? point.Y : point.X;
        }

        bool HasWholeLift(BSplineCurve2d guide, int edge)
        {
            var spatial = topology.Modeled[edge];
            var limit = tolerance / 2;
            if (spatial.Curve.TryBoundLiftGap(guide.EmbeddedCurve, form.Spline, out var gap, spatial.Interval,
                resolution: tolerance / 8, sufficientBound: limit) && gap <= limit)
                return true;
            if (spatial.Curve is not HomogeneousBSplineCurve homogeneous || !homogeneous.TryToBSplineCurve(out var cartesian) ||
                !TryBoundHomogeneousControlGap(homogeneous, cartesian, out var conversion))
                return false;

            // A Cartesian lift proof can be tighter. Its budget still covers the replacement
            // of the original homogeneous carrier, and the polynomial UV basis stays identical.
            var remaining = Math.BitDecrement(limit - conversion);
            if (!(remaining > 0))
                return false;
            var controls = new Point3d[guide.ControlPoints.Length];
            for (var i = 0; i < controls.Length; i++)
                controls[i] = new(guide.ControlPoints[i].X, guide.ControlPoints[i].Y, 0);
            var parameters = new BSplineCurve(guide.Degree, controls, guide.Knots);
            return cartesian.TryBoundLiftGap(parameters, form.Spline, out gap, spatial.Interval,
                resolution: tolerance / 8, sufficientBound: remaining) && gap <= remaining;
        }

        static TrimRecord WithGuide(TrimRecord trim, BSplineCurve2d guide) =>
            trim with { ParameterCurve = UvCurveConverter.ToRecord(guide), ParameterInterval = null };
    }

    private static bool HasRimCorrespondence(SurfaceBoundaryEdge spatial, BSplineCurve image, double limit)
    {
        var homogeneous = spatial.Curve as HomogeneousBSplineCurve;
        if (homogeneous is not null && TryBoundHomogeneousControlGap(homogeneous, image, out var controlGap) && controlGap <= limit)
            return true;
        if (CurveGapQueries.TryBoundAlignedSplineControls(spatial.Curve, image, out var direct) && direct <= limit)
            return true;

        var range = spatial.Interval;
        var cuts = new SortedSet<double> { range.Min, range.Max };
        ReadOnlySpan<double> sourceKnots = spatial.Curve switch
        {
            HomogeneousBSplineCurve curve => curve.Knots,
            BSplineCurve curve => curve.Knots,
            _ => [],
        };
        if (sourceKnots.IsEmpty)
            return false;
        foreach (var knot in sourceKnots)
            if (range.Min < knot && knot < range.Max)
                cuts.Add(knot);
        foreach (var knot in image.Knots)
            if (range.Min < knot && knot < range.Max)
                cuts.Add(knot);
        var start = range.Min;
        foreach (var end in cuts.Skip(1))
        {
            var piece = new ParameterInterval(start, end);
            if (!spatial.Curve.TryBoundCorrespondenceGap(piece, image, piece, out var gap) || !(gap <= limit))
                return false;
            start = end;
        }
        return true;
    }

    private static bool TryBoundHomogeneousControlGap(HomogeneousBSplineCurve source, BSplineCurve target, out double gap)
    {
        gap = 0;
        if (source.Degree != target.Degree || !source.Knots.SequenceEqual(target.Knots) ||
            source.ControlPoints.Length != target.Weights.Length)
            return false;
        for (var i = 0; i < target.Weights.Length; i++)
        {
            var control = source.ControlPoints[i];
            if (!(control.Weight > 0 && control.Weight == target.Weights[i]))
                return false;
            // Identical positive rational basis functions enclose the entire difference by
            // the largest difference of projected controls. Round the projection outwards.
            var projected = new RoundedVector3d(control.Numerator) / control.Weight;
            gap = Math.Max(gap, (projected - new RoundedVector3d(target.ControlPoints[i])).ScaledLength().High);
        }
        return double.IsFinite(gap);
    }
}
