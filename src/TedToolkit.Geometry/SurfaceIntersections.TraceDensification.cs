// Adapts SolidCore's crates/ssi/src/densify.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A point on a traced intersection with the chart used for each of its two UV witnesses.</summary>
/// <param name="Sample">The point and its two original UV coordinates.</param>
/// <param name="FirstPatch">The patch index on the first side.</param>
/// <param name="SecondPatch">The patch index on the second side.</param>
public readonly record struct SurfaceIntersectionTracePoint(SurfaceIntersectionSample Sample, int FirstPatch, int SecondPatch);

public static partial class SurfaceIntersections
{
    /// <summary>Inserts additional two-surface witnesses where a traced intersection turns.</summary>
    /// <param name="first">The spline patches on the first side of the intersection.</param>
    /// <param name="second">The spline patches on the second side of the intersection.</param>
    /// <param name="trace">Existing witnesses in traversal order. Supply the seam point of a closed trace once.</param>
    /// <param name="isClosed">Whether the last witness connects to the first.</param>
    /// <param name="maximumTurnRadians">The finite positive target turn between consecutive output points.</param>
    /// <returns>The original witnesses and any resolved insertions, in traversal order.</returns>
    /// <remarks>
    /// The turn of the end tangents determines the subdivision count. Inserted points are refined on both patches
    /// in planes perpendicular to the original chord. Across charts, the solver tries each endpoint's UV pair
    /// instead of interpolating across a seam. A segment may keep its original sampling when a normal is singular,
    /// the surfaces are tangent, the requested subdivision exceeds 1,000, or a candidate cannot be resolved.
    /// </remarks>
    /// <exception cref="ArgumentNullException">A patch list or referenced patch is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The turn is invalid.</exception>
    /// <exception cref="ArgumentException">A witness is nonfinite or references an invalid patch index.</exception>
    public static SurfaceIntersectionTracePoint[] DensifyTrace(IReadOnlyList<BSplineSurface> first,
        IReadOnlyList<BSplineSurface> second, ReadOnlySpan<SurfaceIntersectionTracePoint> trace, bool isClosed,
        double maximumTurnRadians)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        if (!(maximumTurnRadians > 0 && double.IsFinite(maximumTurnRadians)))
            throw new ArgumentOutOfRangeException(nameof(maximumTurnRadians));

        foreach (var point in trace)
        {
            if ((uint)point.FirstPatch >= (uint)first.Count || (uint)point.SecondPatch >= (uint)second.Count ||
                !point.Sample.Point.IsFinite || !TraceUvIsFinite(point.Sample.FirstParameters) || !TraceUvIsFinite(point.Sample.SecondParameters))
                throw new ArgumentException("Trace points must have finite coordinates and valid patch indices.", nameof(trace));
            ArgumentNullException.ThrowIfNull(first[point.FirstPatch], nameof(first));
            ArgumentNullException.ThrowIfNull(second[point.SecondPatch], nameof(second));
        }

        if (trace.Length < 2)
            return trace.ToArray();

        var result = new List<SurfaceIntersectionTracePoint>(trace.Length);
        var segments = isClosed ? trace.Length : trace.Length - 1;
        for (var i = 0; i < segments; i++)
        {
            var start = trace[i];
            var end = trace[(i + 1) % trace.Length];
            result.Add(start);
            var chord = end.Sample.Point.OffsetFrom(start.Sample.Point);
            if (!chord.TryGetLengthAndDirection(out var length, out var along) || !double.IsFinite(length) ||
                !TryTraceTangent(first, second, start, along, out var a) || !TryTraceTangent(first, second, end, along, out var b))
                continue;

            var turn = Math.Acos(Math.Clamp(a.Tangent.Dot(b.Tangent), -1, 1));
            var subdivisionCount = Math.Ceiling(turn / maximumTurnRadians);
            if (!(subdivisionCount is >= 2 and <= 1_000))
                continue;

            var interpolateUv = start.FirstPatch == end.FirstPatch && start.SecondPatch == end.SecondPatch &&
                TraceFollows(start.Sample.FirstParameters, end.Sample.FirstParameters, a.FirstVelocity, b.FirstVelocity, length) &&
                TraceFollows(start.Sample.SecondParameters, end.Sample.SecondParameters, a.SecondVelocity, b.SecondVelocity, length);
            for (var k = 1; k < (int)subdivisionCount; k++)
            {
                var t = k / subdivisionCount;
                var t2 = t * t;
                var t3 = t2 * t;
                var h01 = 3 * t2 - 2 * t3;
                var h10 = length * (t3 - 2 * t2 + t);
                var h11 = length * (t3 - t2);
                var target = start.Sample.Point.Along(chord.Scale(h01).Add(a.Tangent.Scale(h10)).Add(b.Tangent.Scale(h11)), 1);
                var gap = 1e-9 * length;
                if (interpolateUv)
                {
                    var seed = start with { Sample = new(target,
                        TraceHermiteUv(start.Sample.FirstParameters, end.Sample.FirstParameters, a.FirstVelocity, b.FirstVelocity, h01, h10, h11),
                        TraceHermiteUv(start.Sample.SecondParameters, end.Sample.SecondParameters, a.SecondVelocity, b.SecondVelocity, h01, h10, h11)) };
                    if (TrySettleTracePoint(first, second, seed, target, along, gap, out var point))
                        result.Add(point);
                    continue;
                }

                var (near, far) = t < .5 ? (start, end) : (end, start);
                if (TrySettleTracePoint(first, second, near, target, along, gap, out var settled) ||
                    TrySettleTracePoint(first, second, far, target, along, gap, out settled))
                    result.Add(settled);
            }
        }
        if (!isClosed)
            result.Add(trace[^1]);
        return result.ToArray();
    }

    private static bool TryTraceTangent(IReadOnlyList<BSplineSurface> first, IReadOnlyList<BSplineSurface> second,
        SurfaceIntersectionTracePoint point, Vector3d along, out TraceTangent tangent)
    {
        tangent = default;
        if (!TryReadTraceJet(first[point.FirstPatch], point.Sample.FirstParameters, allowContinuation: false, out var a) ||
            !TryReadTraceJet(second[point.SecondPatch], point.Sample.SecondParameters, allowContinuation: false, out var b))
            return false;

        var crossing = a.Normal.Cross(b.Normal);
        if (!(crossing.Length > 1e-6) || !crossing.TryNormalizeDirection(out var unit))
            return false;
        if (unit.Dot(along) < 0)
            unit = unit.Scale(-1);
        tangent = new(unit, TraceVelocity(a, unit), TraceVelocity(b, unit));
        return true;
    }

    private static Vector2d TraceVelocity(TraceJet jet, Vector3d tangent)
    {
        var scale = Math.Max(jet.U.MaximumMagnitude, jet.V.MaximumMagnitude);
        var u = jet.U.Divide(scale);
        var v = jet.V.Divide(scale);
        var uu = u.Dot(u);
        var vv = v.Dot(v);
        var uv = u.Dot(v);
        var damping = .5e-12 * (uu + vv);
        uu += damping;
        vv += damping;
        var det = uu * vv - uv * uv;
        var ru = u.Dot(tangent);
        var rv = v.Dot(tangent);
        return det > 0 ? new((ru * vv - rv * uv) / det / scale, (rv * uu - ru * uv) / det / scale) : default;
    }

    private static bool TrySettleTracePoint(IReadOnlyList<BSplineSurface> first, IReadOnlyList<BSplineSurface> second,
        SurfaceIntersectionTracePoint seed, Point3d target, Vector3d along, double gap, out SurfaceIntersectionTracePoint result)
    {
        result = default;
        var (firstSurface, secondSurface) = (first[seed.FirstPatch], second[seed.SecondPatch]);
        var (uv, st) = (seed.Sample.FirstParameters, seed.Sample.SecondParameters);
        Span<double> step = stackalloc double[4];
        for (var i = 0; i < 8; i++)
        {
            if (!TryReadTraceJet(firstSurface, uv, allowContinuation: true, out var a) ||
                !TryReadTraceJet(secondSurface, st, allowContinuation: true, out var b))
                return false;
            var delta = a.Point.OffsetFrom(b.Point);
            var plane = a.Point.OffsetFrom(target).Dot(along);
            if (delta.Length <= gap && Math.Abs(plane) <= Math.Max(gap, 1e-300) * 1e3)
            {
                if (TraceBoundaryExcess(firstSurface, uv) > 1e-9 || TraceBoundaryExcess(secondSurface, st) > 1e-9)
                    return false;
                result = seed with { Sample = new(b.Point.Along(delta, .5), uv, st) };
                return true;
            }

            var jacobian = new DenseMatrix(4, 4,
            [
                a.U.X, a.V.X, -b.U.X, -b.V.X,
                a.U.Y, a.V.Y, -b.U.Y, -b.V.Y,
                a.U.Z, a.V.Z, -b.U.Z, -b.V.Z,
                a.U.Dot(along), a.V.Dot(along), 0, 0,
            ]);
            if (jacobian.Solve([-delta.X, -delta.Y, -delta.Z, -plane], step) != LinearSolveStatus.Success)
                return false;
            uv = new(uv.X + step[0], uv.Y + step[1]);
            st = new(st.X + step[2], st.Y + step[3]);
        }
        return false;
    }

    private static bool TryReadTraceJet(BSplineSurface surface, Point2d uv, bool allowContinuation, out TraceJet jet,
        SplineKnotSide sideU = SplineKnotSide.Left, SplineKnotSide sideV = SplineKnotSide.Left, bool requireNormal = true)
    {
        jet = default;
        if (!TraceUvIsFinite(uv) || !allowContinuation && TraceBoundaryExcess(surface, uv) > 0)
            return false;
        Span<Vector3d> partials = stackalloc Vector3d[2];
        try
        {
            var point = surface.EvaluateContinuedEndSpans(uv.X, uv.Y, 1, partials, sideU, sideV);
            if (!point.IsFinite || !partials[0].IsFinite || !partials[1].IsFinite)
                return false;
            var normal = default(Vector3d);
            if (partials[1].TryNormalizeDirection(out var u) && partials[0].TryNormalizeDirection(out var v))
                u.Cross(v).TryNormalizeDirection(out normal);
            if (requireNormal && normal == default)
                return false;
            jet = new(point, partials[1], partials[0], normal);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static double TraceBoundaryExcess(BSplineSurface surface, Point2d uv) =>
        Excess(uv.X, surface.KnotsU, surface.DegreeU, surface.DomainU) +
        Excess(uv.Y, surface.KnotsV, surface.DegreeV, surface.DomainV);

    private static double Excess(double parameter, ReadOnlySpan<double> knots, int degree, (double Start, double End) domain)
    {
        if (domain.Start <= parameter && parameter <= domain.End)
            return 0;
        var boundary = parameter < domain.Start ? domain.Start : domain.End;
        var span = SplineBasis.FindSpan(knots, degree, boundary);
        return Math.Abs(parameter - boundary) / (knots[span + 1] - knots[span]);
    }

    private static bool TraceFollows(Point2d start, Point2d end, Vector2d a, Vector2d b, double length) =>
        TraceFollows(end.X - start.X, .5 * length * (a.X + b.X)) && TraceFollows(end.Y - start.Y, .5 * length * (a.Y + b.Y));

    private static bool TraceFollows(double actual, double predicted) =>
        Math.Abs(actual - predicted) <= .25 * Math.Max(Math.Abs(actual), Math.Abs(predicted)) + 1e-12;

    private static Point2d TraceHermiteUv(Point2d a, Point2d b, Vector2d da, Vector2d db, double h01, double h10, double h11) =>
        new(double.Lerp(a.X, b.X, h01) + h10 * da.X + h11 * db.X, double.Lerp(a.Y, b.Y, h01) + h10 * da.Y + h11 * db.Y);

    private static bool TraceUvIsFinite(Point2d uv) => double.IsFinite(uv.X) && double.IsFinite(uv.Y);

    private readonly record struct TraceJet(Point3d Point, Vector3d U, Vector3d V, Vector3d Normal);

    private readonly record struct TraceTangent(Vector3d Tangent, Vector2d FirstVelocity, Vector2d SecondVelocity);
}
