using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

// Each retained segment is an outward enclosure of a homogeneous Bézier net with positive weights.
internal static partial class CertifiedCurveSegments
{
    private const int WeightRefinementDepth = 4;

    internal static bool TryGetPoint(ICurve3d curve, double parameter, SplineKnotSide side, out RoundedVector3d position)
    {
        position = default;
        var nets = new List<RoundedSplineControl[]>();
        if (!AppendPoint(curve, parameter, nets, side) || nets.Count == 0)
            return false;
        var point = nets[0][0];
        position = new RoundedVector3d(point.X, point.Y, point.Z);
        if (point.Weight != (Interval)1)
            position /= point.Weight;
        return position.IsFinite;
    }

    internal static bool TryReadProfile(ICurve3d curve, ParameterInterval range, out List<RoundedSplineControl[]> nets)
    {
        if (!TryRead(curve, range, reversed: false, subdivisionDepth: 0, out nets))
            return false;
        // At a composite joint or a full-multiplicity knot the value at the cut can differ from its limit.
        return range.Min == range.Max || AppendPoint(curve, range.Min, nets) && AppendPoint(curve, range.Max, nets);
    }

    internal static bool TryReadContinuedProfile(ICurve3d curve, ParameterInterval range, CancellationToken cancellationToken,
        out List<RoundedSplineControl[]> nets)
    {
        nets = [];
        return curve switch
        {
            HermiteCurve3d hermite => AppendHermite(hermite, range, 0, nets, SplineKnotSide.Right, cancellationToken),
            BSplineCurve spline => AppendCartesian(spline, range, 0, nets, SplineKnotSide.Right, cancellationToken),
            HomogeneousBSplineCurve spline => AppendHomogeneous(spline, range, 0, nets, SplineKnotSide.Right, cancellationToken),
            _ => false,
        };
    }

    internal static bool TryRead(ICurve3d curve, ParameterInterval range, bool reversed, int subdivisionDepth,
        out List<RoundedSplineControl[]> nets)
    {
        nets = [];
        var pending = new Stack<CurveSlice>();
        pending.Push(new(curve, range, reversed));
        while (pending.TryPop(out var slice))
        {
            var source = slice.Curve;
            if (slice.Range.Min == slice.Range.Max)
            {
                if (!AppendPoint(source, slice.Range.Min, nets))
                    return false;
                continue;
            }
            while (source is BoundedUvCurve bounded)
                source = bounded.Source;
            if (source is NormalizedCurveSpan normalized)
            {
                if (!(slice.Curve.DomainStart <= slice.Range.Min && slice.Range.Max <= slice.Curve.DomainEnd) ||
                    !AppendNormalizedLine(normalized, slice.Range, slice.Reversed, nets))
                    return false;
                continue;
            }
            if (source is MappedParameterCurve3d mapped)
            {
                if (!(mapped.DomainStart <= slice.Range.Min && slice.Range.Max <= mapped.DomainEnd))
                    return false;
                var sourceRange = new ParameterInterval(mapped.Map.ToSource(slice.Range.Min), mapped.Map.ToSource(slice.Range.Max));
                if (!(sourceRange.Length > 0))
                    return false;
                pending.Push(new(mapped.Source, sourceRange, slice.Reversed != mapped.Map.Reversed));
                continue;
            }
            if (source is CompositeCurve3d composite)
            {
                var children = composite.Segments;
                for (var position = children.Length - 1; position >= 0; position--)
                {
                    var index = slice.Reversed ? children.Length - 1 - position : position;
                    if (!composite.TryGetSlice(index, slice.Range, out _, out var childRange))
                        continue;
                    if (!(childRange.Length > 0))
                        return false;
                    var child = children[index];
                    pending.Push(new(child.Curve, childRange, slice.Reversed != child.Reversed));
                }
                continue;
            }

            var start = nets.Count;
            if (!AppendSource(source, slice.Range, subdivisionDepth, nets) || nets.Count == start)
                return false;
            if (slice.Reversed)
            {
                nets.Reverse(start, nets.Count - start);
                for (var i = start; i < nets.Count; i++)
                    Array.Reverse(nets[i]);
            }
        }
        return nets.Count != 0;
    }

    private static bool AppendNormalizedLine(NormalizedCurveSpan span, ParameterInterval range, bool reversed,
        List<RoundedSplineControl[]> nets)
    {
        ICurve3d source = span;
        while (true)
        {
            if (!(source.DomainStart <= range.Min && range.Max <= source.DomainEnd))
                return false;
            if (source is BoundedUvCurve bounded)
            {
                source = bounded.Source;
                continue;
            }
            if (source is not NormalizedCurveSpan normalized)
                break;
            if (range is not { Min: 0, Max: 1 } || normalized.ReadFullSourceClock() is not { } clock)
                return false;
            (source, range) = (clock.Curve, clock.Interval);
            reversed ^= clock.Reversed;
        }

        // The affine clock takes a single affine Bernstein cell to the same net on the
        // unit interval, with its coefficients in reverse order when the clock decreases.
        // Use the original clock for outward interval extraction of the authored controls.
        var index = nets.Count;
        if (source is not (LineSegment3d or BSplineCurve { Degree: 1 } or BSplineCurve2d { Degree: 1 } or
                HomogeneousBSplineCurve { Degree: 1 } or HomogeneousBSplineCurve2d { Degree: 1 }) ||
            !AppendSource(source, range, 0, nets) || nets.Count != index + 1 ||
            nets[index] is not [var first, var last] ||
            first.Weight != last.Weight || first.Weight.Low != first.Weight.High || !(first.Weight.Low > 0))
            return false;

        if (reversed)
            Array.Reverse(nets[index]);
        return true;
    }

    private static bool AppendPoint(ICurve3d curve, double parameter, List<RoundedSplineControl[]> nets,
        SplineKnotSide side = SplineKnotSide.Right)
    {
        while (true)
        {
            switch (curve)
            {
                case BoundedUvCurve bounded:
                    side = bounded.GetSide(parameter, side);
                    curve = bounded.Source;
                    break;
                case CompositeCurve3d composite:
                    var location = composite.Locate(parameter, side);
                    parameter = location.SegmentParameter;
                    side = location.Side;
                    curve = composite.Segments[location.SegmentIndex].Curve;
                    break;
                case MappedParameterCurve3d mapped:
                    side = mapped.GetSourceSide(parameter, side);
                    parameter = mapped.Map.ToSource(parameter);
                    curve = mapped.Source;
                    break;
                default:
                    return AppendSource(curve, new(parameter), 0, nets, side);
            }
        }
    }

    private static bool AppendSource(ICurve3d curve, ParameterInterval range, int depth, List<RoundedSplineControl[]> nets,
        SplineKnotSide side = SplineKnotSide.Right)
    {
        switch (curve)
        {
            case LineSegment3d line:
                var a = ReadPoint(line.Start);
                var b = ReadPoint(line.End);
                return AppendBezier([RoundedSplineControl.Blend(a, b, range.Min, 0, 1),
                    RoundedSplineControl.Blend(a, b, range.Max, 0, 1)], 0, nets);
            case Line3d line when double.IsFinite(range.Min) && double.IsFinite(range.Max):
                return AppendBezier([ReadLinePoint(line, range.Min), ReadLinePoint(line, range.Max)], 0, nets);
            case Circle3d circle:
                return AppendPeriodicConic(circle.Frame, circle.Radius, circle.Radius, range, depth, nets);
            case CircularArc3d arc:
                return AppendConic(arc.Circle.Frame, arc.Circle.Radius, arc.Circle.Radius, range, depth, nets);
            case Ellipse3d ellipse:
                return AppendPeriodicConic(ellipse.Frame, ellipse.XRadius, ellipse.YRadius, range, depth, nets);
            case EllipticalArc3d arc:
                return AppendEllipticalArc(arc, range, depth, nets);
            case Parabola3d parabola:
                return AppendParabola(parabola, range, depth, nets);
            case Hyperbola3d hyperbola:
                return AppendHyperbola(hyperbola, range, depth, nets);
            case HermiteCurve3d hermite:
                return AppendHermite(hermite, range, depth, nets, side);
            case BSplineCurve spline:
                return AppendCartesian(spline, range, depth, nets, side);
            case Polyline3d polyline:
                return AppendCartesian(polyline.ToBSplineCurve(), range, depth, nets, side);
            case BSplineCurve2d planar:
                return AppendHomogeneous(planar.EmbeddedCurve, range, depth, nets, side);
            case HomogeneousBSplineCurve2d rational:
                return AppendHomogeneous(rational.EmbeddedCurve, range, depth, nets, side);
            case HomogeneousBSplineCurve rational:
                return AppendHomogeneous(rational, range, depth, nets, side);
            case ProjectedCurve3d projected:
                return AppendProjected(projected, range, depth, nets, side);
            default:
                return false;
        }
    }

    private static bool AppendProjected(ProjectedCurve3d curve, ParameterInterval range, int depth,
        List<RoundedSplineControl[]> nets, SplineKnotSide side)
    {
        List<RoundedSplineControl[]> sourceNets;
        if (range.Min == range.Max)
        {
            sourceNets = [];
            if (!AppendPoint(curve.SourceCurve, range.Min, sourceNets, side))
                return false;
        }
        else if (!TryRead(curve.SourceCurve, range, reversed: false, subdivisionDepth: depth, out sourceNets))
            return false;

        foreach (var net in sourceNets)
        {
            var projected = Array.ConvertAll(net, curve.ProjectControl);
            if (projected.Any(control => !control.X.IsFinite || !control.Y.IsFinite || !control.Z.IsFinite ||
                                         !control.Weight.IsFinite) ||
                !AppendBezier(projected, 0, nets))
                return false;
        }
        return true;
    }

    private static RoundedSplineControl ReadPoint(Point3d point) => new(point.X, point.Y, point.Z, 1);

    private static RoundedSplineControl ReadLinePoint(Line3d line, double parameter) =>
        new(line.Origin.X + (Interval)parameter * line.Direction.X, line.Origin.Y + (Interval)parameter * line.Direction.Y,
            line.Origin.Z + (Interval)parameter * line.Direction.Z, 1);

    private static bool AppendHermite(HermiteCurve3d curve, ParameterInterval range, int depth, List<RoundedSplineControl[]> nets,
        SplineKnotSide side, CancellationToken? continuation = null)
    {
        var a = curve.Start;
        var b = curve.End;
        var da = curve.StartDerivative;
        var db = curve.EndDerivative;
        RoundedSplineControl[] controls = [
            ReadPoint(a),
            new(a.X + (Interval)da.X / 3, a.Y + (Interval)da.Y / 3, a.Z + (Interval)da.Z / 3, 1),
            new(b.X - (Interval)db.X / 3, b.Y - (Interval)db.Y / 3, b.Z - (Interval)db.Z / 3, 1),
            ReadPoint(b),
        ];
        return AppendSpline(controls, [0, 0, 0, 0, 1, 1, 1, 1], 3, range, depth, nets, side, continuation);
    }

    private static bool AppendCartesian(BSplineCurve spline, ParameterInterval range, int depth, List<RoundedSplineControl[]> nets,
        SplineKnotSide side, CancellationToken? continuation = null) =>
        AppendSpline(ReadCartesianControls(spline), spline.Knots, spline.Degree, range, depth, nets, side, continuation);

    internal static RoundedSplineControl[] ReadCartesianControls(BSplineCurve spline)
    {
        var controls = new RoundedSplineControl[spline.ControlPoints.Length];
        var weights = spline.Weights;
        var weightScale = 0d;
        foreach (var weight in weights)
            weightScale = Math.Max(weightScale, weight);
        for (var i = 0; i < controls.Length; i++)
        {
            var point = spline.ControlPoints[i];
            if (weights.IsEmpty)
                controls[i] = ReadPoint(point);
            else
            {
                var weight = (Interval)weights[i] / weightScale;
                controls[i] = new(point.X * weight, point.Y * weight, point.Z * weight, weight);
            }
        }
        return controls;
    }

    private static bool AppendHomogeneous(HomogeneousBSplineCurve curve, ParameterInterval range, int depth,
        List<RoundedSplineControl[]> nets, SplineKnotSide side, CancellationToken? continuation = null)
    {
        var source = curve.ControlPoints;
        var controls = new RoundedSplineControl[source.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var point = source[i];
            controls[i] = new(point.Numerator.X, point.Numerator.Y, point.Numerator.Z, point.Weight);
        }
        return AppendSpline(controls, curve.Knots, curve.Degree, range, depth, nets, side, continuation);
    }

    private static bool AppendSpline(RoundedSplineControl[] source, ReadOnlySpan<double> knots, int degree,
        ParameterInterval range, int depth, List<RoundedSplineControl[]> nets, SplineKnotSide side,
        CancellationToken? continuation = null)
    {
        if (continuation is { } token)
            return AppendContinuedSpline(source, knots, degree, range, nets, token);

        var arguments = new double[degree];
        var work = new RoundedSplineControl[degree + 1];
        var span = SplineBasis.FindSpan(knots, degree, range.Min, side);
        if (range.Length == 0)
        {
            arguments.AsSpan().Fill(range.Min);
            source.AsSpan(span - degree, degree + 1).CopyTo(work);
            return AppendBezier([SplineControlNet.Blossom<RoundedSplineControl>(knots, span - degree, arguments, work)], 0, nets);
        }
        for (; knots[span] < range.Max; span++)
        {
            var from = Math.Max(knots[span], range.Min);
            var to = Math.Min(knots[span + 1], range.Max);
            if (from >= to)
                continue;
            var controls = ExtractSpan(source, knots, span, from, to, arguments, work);
            if (!AppendBezier(controls, degree > 1 ? depth : 0, nets))
                return false;
        }
        return true;
    }

    internal static RoundedSplineControl[] ExtractSpan(RoundedSplineControl[] source, ReadOnlySpan<double> knots,
        int span, double from, double to, Span<double> arguments, Span<RoundedSplineControl> work)
    {
        var degree = arguments.Length;
        var controls = new RoundedSplineControl[degree + 1];
        for (var i = 0; i < controls.Length; i++)
        {
            arguments[..(degree - i)].Fill(from);
            arguments[(degree - i)..].Fill(to);
            source.AsSpan(span - degree, degree + 1).CopyTo(work);
            controls[i] = SplineControlNet.Blossom<RoundedSplineControl>(knots, span - degree, arguments, work);
        }
        return controls;
    }

    private static bool AppendBezier(RoundedSplineControl[] controls, int depth, List<RoundedSplineControl[]> nets,
        int weightDepth = WeightRefinementDepth)
    {
        if (depth == 0)
        {
            if (RoundedSplineControl.TryMakeWeightsPositive(controls))
            {
                nets.Add(controls);
                return true;
            }
            if (controls.Length == 1 || weightDepth == 0)
                return false;
            weightDepth--;
        }

        var (first, last) = BSplineSurface.BisectControlGrid(controls, controls.Length - 1, 0, alongU: true);
        var nextDepth = Math.Max(0, depth - 1);
        return AppendBezier(first, nextDepth, nets, weightDepth) && AppendBezier(last, nextDepth, nets, weightDepth);
    }

    private readonly record struct CurveSlice(ICurve3d Curve, ParameterInterval Range, bool Reversed);
}
