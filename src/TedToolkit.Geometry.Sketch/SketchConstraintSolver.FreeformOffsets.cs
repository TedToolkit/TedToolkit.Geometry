namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    internal static BSplineCurve? BuildFreeformOffsetSource(SketchSolveRequest2d request, SketchOffsetSource2d source,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var address = source.Curve;
        if (!ContainsCurve(request, address))
            throw new ArgumentOutOfRangeException(nameof(source), "The offset source address is outside the sketch.");

        var operands = FreeformOffsetPoints(request, address);
        foreach (var point in operands)
        {
            if ((uint)point >= (uint)request.Points.Length)
                throw new ArgumentOutOfRangeException(nameof(source), "The offset source refers to a missing point.");
            var position = request.Points[point].Position;
            if (!IsCoordinateValid(position.X) || !IsCoordinateValid(position.Y))
                throw new ArgumentOutOfRangeException(nameof(source), "An offset source coordinate is outside the sketch range.");
        }

        try
        {
            var curve = address.Kind switch
            {
                SketchCurveKind2d.Segment => OffsetSegment(request.Segments[address.Index], request.Points),
                SketchCurveKind2d.Circle => OffsetCircle(request.Circles[address.Index], request.Points),
                SketchCurveKind2d.Arc => OffsetArc(request.Arcs[address.Index], request.Points),
                SketchCurveKind2d.Conic => OffsetConic(request.Conics[address.Index], request.Points),
                SketchCurveKind2d.Ellipse => OffsetEllipse(request.Ellipses[address.Index], request.Points),
                SketchCurveKind2d.ControlSpline => OffsetControlSpline(request.ControlSplines[address.Index], request.Points),
                SketchCurveKind2d.FitSpline => OffsetFitSpline(request.FitSplines[address.Index], request.Points),
                _ => null,
            };
            return source.Forward ? curve : curve?.Reverse();
        }
        catch (Exception exception) when (exception is ArithmeticException or ArgumentException)
        {
            return null;
        }
    }

    private static int[] FreeformOffsetPoints(SketchSolveRequest2d request, SketchCurveRef2d address)
    {
        switch (address.Kind)
        {
            case SketchCurveKind2d.Segment:
                var line = request.Segments[address.Index];
                return [line.Start, line.End];
            case SketchCurveKind2d.Circle:
                return [request.Circles[address.Index].Center];
            case SketchCurveKind2d.Arc:
                var arc = request.Arcs[address.Index];
                return [arc.Center, arc.Start, arc.End];
            case SketchCurveKind2d.Conic:
                var conic = request.Conics[address.Index];
                return [conic.Start, conic.Apex, conic.End];
            case SketchCurveKind2d.Ellipse:
                var ellipse = request.Ellipses[address.Index];
                return [ellipse.Center, ellipse.MajorAxisEnd];
            case SketchCurveKind2d.ControlSpline:
                return [.. request.ControlSplines[address.Index].Points.AsSpan()];
            case SketchCurveKind2d.FitSpline:
                var fit = request.FitSplines[address.Index];
                return [.. fit.Points.AsSpan(), .. fit.TangentHandles.AsSpan()];
            default:
                throw new ArgumentOutOfRangeException(nameof(address), "The curve is not a supported offset source.");
        }
    }

    private static BSplineCurve OffsetSegment(SketchSegment2d segment, ReadOnlySpan<SketchPoint2d> points) =>
        new LineSegment3d(Lift(points[segment.Start].Position), Lift(points[segment.End].Position)).ToBSplineCurve();

    private static BSplineCurve? OffsetCircle(SketchCircle2d circle, ReadOnlySpan<SketchPoint2d> points) =>
        circle.Radius > ResidualTolerance ? MakeOffsetCircle(points[circle.Center].Position, circle.Radius).ToBSplineCurve() : null;

    private static BSplineCurve? OffsetArc(SketchArc2d arc, ReadOnlySpan<SketchPoint2d> points)
    {
        var center = points[arc.Center].Position;
        var from = points[arc.Start].Position.OffsetFrom(center);
        var to = points[arc.End].Position.OffsetFrom(center);
        var sweep = SketchArc2d.CounterclockwiseSweep(from, to);
        if (!(from.Length > ResidualTolerance) || !(sweep > ResidualTolerance) || Math.Abs(from.Length - to.Length) > 1e-7)
            return null;
        var start = Math.Atan2(from.Y, from.X);
        var curve = new CircularArc3d(MakeOffsetCircle(center, from.Length), start, start + sweep).ToBSplineCurve();
        return arc.IsReversed ? curve.Reverse() : curve;
    }

    private static Circle3d MakeOffsetCircle(Point2d center, double radius) =>
        new(Frame3d.Identity.Translate(new(center.X, center.Y, 0)), radius);

    private static BSplineCurve? OffsetConic(SketchConic2d binding, ReadOnlySpan<SketchPoint2d> points)
    {
        if (!(binding.Rho > 0 && binding.Rho < 1))
            return null;
        return new(2, [Lift(points[binding.Start].Position), Lift(points[binding.Apex].Position),
                Lift(points[binding.End].Position)], [0, 0, 0, 1, 1, 1], [1, SketchConicGeometry.Weight(binding.Rho), 1]);
    }

    private static BSplineCurve? OffsetEllipse(SketchEllipse2d binding, ReadOnlySpan<SketchPoint2d> points)
    {
        var center = points[binding.Center].Position;
        var axis = points[binding.MajorAxisEnd].Position.OffsetFrom(center);
        if (!IsCoordinateValid(binding.MinorRadius) || !(binding.MinorRadius > ResidualTolerance) ||
            !(axis.Length > ResidualTolerance) || !axis.TryUnitize(out var direction) ||
            !Frame3d.TryCreateOrthonormal(Lift(center), Spatial(direction),
                Spatial(SketchEllipseGeometry.Perpendicular(direction)), out var frame))
            return null;
        return new Ellipse3d(frame, axis.Length, binding.MinorRadius).ToBSplineCurve();
    }

    private static BSplineCurve? OffsetControlSpline(SketchControlSpline2d binding, ReadOnlySpan<SketchPoint2d> points)
    {
        var indices = binding.Points.AsSpan();
        if (indices.Length is < 2 or > MaximumControlPoints || binding.Degree is < 1 or > SketchControlSplineGeometry.MaximumDegree ||
            (binding.IsPeriodic && (binding.Degree < 3 || binding.Degree >= indices.Length || !binding.Knots.IsDefaultOrEmpty)) ||
            (!binding.Weights.IsDefaultOrEmpty && binding.Knots.IsDefaultOrEmpty))
            return null;

        Span<Point3d> controls = stackalloc Point3d[indices.Length];
        for (var index = 0; index < indices.Length; index++)
            controls[index] = Lift(points[indices[index]].Position);
        return SketchControlSplineGeometry.Build(binding, controls);
    }

    private static BSplineCurve? OffsetFitSpline(SketchFitSpline2d binding, ReadOnlySpan<SketchPoint2d> points)
    {
        var sites = binding.Points.AsSpan().Length;
        var handles = binding.TangentHandles.AsSpan().Length;
        if (sites > MaximumControlPoints || sites < (binding.IsPeriodic ? 4 : 2) ||
            (handles > 0 && handles != sites - (binding.IsPeriodic ? 1 : 0)))
            return null;
        return SketchFitSplineGeometry.Build(binding, points).Curve;
    }

    private static Point3d Lift(Point2d point) => new(point.X, point.Y, 0);

    internal static SketchSolveResult2d SolveFreeformOffsetAttachments(SketchSolveRequest2d request, ReadOnlySpan<SketchCurveRef2d> sources,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var heldPoints = new bool[request.Points.Length];
        var heldRadii = new bool[request.Circles.Length];
        SketchEllipse2d[]? fixedEllipses = null;
        foreach (var source in sources)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var point in FreeformOffsetPoints(request, source))
                heldPoints[point] = true;
            if (source.Kind == SketchCurveKind2d.Circle)
                heldRadii[source.Index] = true;
            if (source.Kind == SketchCurveKind2d.Ellipse && !request.Ellipses[source.Index].IsFixed)
            {
                fixedEllipses ??= request.Ellipses.ToArray();
                fixedEllipses[source.Index] = fixedEllipses[source.Index] with { IsFixed = true };
            }
        }

        var holds = new OffsetHolds(heldPoints, heldRadii, new bool[request.Arcs.Length]);
        var held = SolveCore(WithPose(request, request.Points, request.Circles, request.Arcs,
            fixedEllipses is null ? request.Ellipses : fixedEllipses.AsSpan()),
            nameof(SketchSolveRequest2d.PointConstraints), cancellationToken, analyzeRedundancy: false, offsetHolds: holds)!;
        if (!held.Succeeded)
            return Rejected(request, null, held.FailingConstraints, held.ExceededSolveBudget);

        // Keep the accepted pose but report freedom and redundancy under the caller's source flags.
        var result = SolveCore(WithPose(request, held.Points.AsSpan(), held.Circles.AsSpan(), held.Arcs.AsSpan(), request.Ellipses),
            nameof(SketchSolveRequest2d.PointConstraints), cancellationToken)!;
        if (!result.Succeeded)
            return Rejected(request, null, result.FailingConstraints, result.ExceededSolveBudget);
        for (var point = 0; point < heldPoints.Length; point++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (heldPoints[point] && result.Points[point].Position.DistanceTo(request.Points[point].Position) > ResidualTolerance)
                return Rejected(request, null, [], false);
        }
        foreach (var source in sources)
        {
            if (source.Kind == SketchCurveKind2d.Circle &&
                Math.Abs(result.Circles[source.Index].Radius - request.Circles[source.Index].Radius) > ResidualTolerance)
                return Rejected(request, null, [], false);
            if (source.Kind == SketchCurveKind2d.Ellipse &&
                Math.Abs(result.Ellipses[source.Index].MinorRadius - request.Ellipses[source.Index].MinorRadius) > ResidualTolerance)
                return Rejected(request, null, [], false);
        }
        return result;
    }
}
