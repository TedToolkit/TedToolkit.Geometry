// Adapts pole classification from SolidCore's solidcore-tess/src/mesher/poles.rs. See NOTICE.

namespace TedToolkit.Geometry.Tess;

internal sealed class SurfaceChartPoles(BSplineSurface surface, PeriodicFaceChart periodic = default,
    double faceTolerance = 0, bool allowRoundoff = false)
{
    private readonly Bounds2d _domain = surface.ActiveSurfaceBounds;
    private readonly double _tolerance = double.IsFinite(faceTolerance) && faceTolerance > 0 ? faceTolerance : 0;
    private readonly Dictionary<(SurfaceParameterAxis Axis, long Parameter, long Reach), bool> _isoLines = [];

    internal Refusal? FirstRefusal { get; private set; }

    internal static Func<Point2d, SurfaceParameterAxis, bool> DirectionalClassifier(BSplineSurface surface, double chord,
        IReadOnlyList<(Point2d Parameters, double Tolerance)>? candidates, PeriodicFaceChart periodic = default) =>
        new SurfaceChartPoles(surface, periodic, allowRoundoff: true).BindReach(chord, candidates);

    internal Func<Point2d, SurfaceParameterAxis, bool> BindReach(double chord,
        IReadOnlyList<(Point2d Parameters, double Tolerance)>? candidates)
    {
        var reach = 0d;
        if (candidates is not null)
            foreach (var (uv, tolerance) in candidates)
            {
                var candidate = Math.Min(chord, tolerance);
                if (candidate > reach && (Collapsed(uv, SurfaceParameterAxis.U, candidate) ||
                                          Collapsed(uv, SurfaceParameterAxis.V, candidate)))
                    reach = candidate;
            }
        return (uv, axis) => Collapsed(uv, axis, reach);
    }

    internal bool TryClassify(Point2d uv, SurfaceParameterAxis axis, double reach, out bool collapsed)
    {
        collapsed = false;
        if (axis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V) || !(reach >= 0 && double.IsFinite(reach)))
            return Reject(uv, RefusalKind.InvalidQuery);
        if (!TryNormalize(uv, out var on))
            return false;
        var parameter = axis == SurfaceParameterAxis.U ? on.Y : on.X;
        var key = (axis, BitConverter.DoubleToInt64Bits(parameter), BitConverter.DoubleToInt64Bits(reach));
        if (_isoLines.TryGetValue(key, out collapsed))
            return true;
        try
        {
            if (!surface.TryClassifyCollapsedIsocurve(axis, parameter, out collapsed, reach: reach))
                return Reject(uv, RefusalKind.IndeterminateIsocurve);
        }
        catch (ArithmeticException)
        {
            return Reject(uv, RefusalKind.IndeterminateIsocurve);
        }
        _isoLines.Add(key, collapsed);
        return true;
    }

    internal bool TryNormalize(Point2d uv, out Point2d on)
    {
        on = default;
        if (!uv.IsFinite)
            return Reject(uv, RefusalKind.InvalidQuery);
        var wrapped = periodic.Wrap(uv, _domain);
        on = new(_domain.U.Clamp(wrapped.X), _domain.V.Clamp(wrapped.Y));
        var dx = Math.Abs(wrapped.X - on.X);
        var dy = Math.Abs(wrapped.Y - on.Y);
        if (wrapped == on || allowRoundoff && dx <= RoundingAllowance(_domain.U) && dy <= RoundingAllowance(_domain.V))
            return true;
        double off;
        try
        {
            var (point, du, dv) = surface.EvaluateWithDerivatives(on.X, on.Y);
            if (!point.IsFinite)
                return Reject(uv, RefusalKind.UnevaluableBoundary);
            off = (dx == 0 ? 0 : dx * du.Length) + (dy == 0 ? 0 : dy * dv.Length);
        }
        catch (ArithmeticException)
        {
            return Reject(uv, RefusalKind.UnevaluableBoundary);
        }
        return off <= _tolerance || Reject(uv, RefusalKind.OffRange, off);
    }

    internal bool TryNormalizeChart(Point2d uv, out Point2d chart)
    {
        if (!TryNormalize(uv, out var on))
        {
            chart = default;
            return false;
        }
        // Evaluation uses the wrapped value. Retain lifted copies for the face triangulation.
        chart = new(periodic.UPeriod > 0 ? uv.X : on.X, periodic.VPeriod > 0 ? uv.Y : on.Y);
        return true;
    }

    internal static double BoundaryTolerance(Brep body, BrepFace face)
    {
        var tolerance = 0d;
        foreach (var loop in face.Loops)
            foreach (var use in body.GetLoop(loop).Edges)
            {
                var edge = body.GetEdge(use.Edge);
                Include(edge.Tolerance);
                if (edge.StartVertex is { } start)
                    Include(body.GetVertex(start).Tolerance);
                if (edge.EndVertex is { } end)
                    Include(body.GetVertex(end).Tolerance);
            }
        return tolerance;

        void Include(double value)
        {
            if (double.IsFinite(value) && value > tolerance)
                tolerance = value;
        }
    }

    private bool Collapsed(Point2d uv, SurfaceParameterAxis axis, double reach) =>
        TryClassify(uv, axis, reach, out var collapsed) && collapsed;

    private bool Reject(Point2d uv, RefusalKind kind, double distance = 0)
    {
        FirstRefusal ??= new(uv, kind, distance, _tolerance);
        return false;
    }

    internal static Point2d ClampEndpointRoundoff(Point2d point, Bounds2d domain) =>
        new(Clamp(point.X, domain.U), Clamp(point.Y, domain.V));

    private static double Clamp(double parameter, ParameterInterval range)
    {
        var endpoint = range.Clamp(parameter);
        return Math.Abs(parameter - endpoint) <= BoundedEndpointRoundoff(range) ? endpoint : parameter;
    }

    internal static double BoundedEndpointRoundoff(ParameterInterval range, double scale = 1) =>
        range.Length > 0 && double.IsFinite(range.Length)
            ? Math.Min(scale * RoundingAllowance(range), Math.ScaleB(range.Length, -10))
            : 0;

    private static double RoundingAllowance(ParameterInterval range) =>
        16 * (double.BitIncrement(1) - 1) * Math.Max(range.Length, Math.Max(Math.Abs(range.Min), Math.Abs(range.Max)));

    internal enum RefusalKind { InvalidQuery, UnevaluableBoundary, OffRange, IndeterminateIsocurve }

    internal readonly record struct Refusal(Point2d Parameters, RefusalKind Kind, double Distance, double Tolerance)
    {
        internal string Message
        {
            get
            {
                var detail = Kind switch
                {
                    RefusalKind.InvalidQuery => "the parameters, axis, or reach are invalid",
                    RefusalKind.UnevaluableBoundary => "the surface cannot be evaluated at the nearest parameter boundary",
                    RefusalKind.OffRange => FormattableString.Invariant(
                        $"the node is about {Distance:E3} model units off the surface's parameter range, beyond the face tolerance of {Tolerance:E3}"),
                    _ => "the isocurve could not be classified",
                };
                return FormattableString.Invariant($"the surface's poles cannot be classified at ({Parameters.X:R}, {Parameters.Y:R}): {detail}");
            }
        }
    }
}
