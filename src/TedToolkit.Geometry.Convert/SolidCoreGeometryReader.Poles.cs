// SolidCore's native edge loops can omit a span of the UV boundary when its entire lift is a vertex.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

internal sealed partial class SolidCoreGeometryReader
{
    private static ImmutableArray<EdgeRecord> CompletePoleTrims(ImmutableArray<VertexRecord> vertices, ImmutableArray<EdgeRecord> edges,
        ImmutableArray<FaceRecord> faces, List<LoopRecord> loops)
    {
        var remapped = new Dictionary<(int Face, int Loop), int[]>();
        for (var f = 0; f < faces.Length; f++)
        {
            var face = faces[f];
            if (face.Surface is not { } support || face.ModeledDomain is not { } domain)
                continue;
            BSplineSurface? spline = null;
            for (var l = 0; l < face.Loops.Length; l++)
            {
                var index = face.Loops[l];
                var loop = loops[index];
                if (loop.Trims.IsEmpty)
                    continue;
                var ends = loop.Trims.Select(ReadTrimEndpoints).ToArray();
                if ((loop.Trims.Length is 3 or 4) && ends.Any(end => !Inside(end.Start, domain) || !Inside(end.End, domain)))
                {
                    spline ??= SurfaceConverter.ReadSpline(support);
                    var complete = loop.Trims.Length == 4;
                    var heldRevolutionSeam = face.Loops.Length == 1 && spline is { DegreeU: 3, DegreeV: 2, ControlPointCountV: 9 } &&
                        loop.Trims.Where(trim => trim.Edge.HasValue).GroupBy(trim => trim.Edge)
                            .Any(uses => uses.Count() == 2 && uses.First().IsReversed != uses.Last().IsReversed);
                    if ((!complete || heldRevolutionSeam) && TryNormalizeRectangularTrims(loop, edges, spline, domain) is { } normalized)
                    {
                        if (complete)
                        {
                            loops[index] = normalized;
                            continue;
                        }
                        loop = normalized;
                        ends = loop.Trims.Select(ReadTrimEndpoints).ToArray();
                    }
                }
                List<TrimRecord>? completed = null;
                int[]? positions = null;
                for (var i = 0; i < loop.Trims.Length; i++)
                {
                    if (completed is not null)
                    {
                        positions![i] = completed.Count;
                        completed.Add(loop.Trims[i]);
                    }

                    var next = (i + 1) % ends.Length;
                    var (a, b) = (ends[i].End, ends[next].Start);
                    if (a == b || a.X != b.X && a.Y != b.Y || !Inside(a, domain) || !Inside(b, domain))
                        continue;
                    var first = loop.Trims[i];
                    var second = loop.Trims[next];
                    var edge = edges[first.Edge!.Value];
                    var after = edges[second.Edge!.Value];
                    var vertex = first.IsReversed ? edge.StartVertex!.Value : edge.EndVertex!.Value;
                    if (vertex != (second.IsReversed ? after.EndVertex!.Value : after.StartVertex!.Value))
                        continue;

                    spline ??= SurfaceConverter.ReadSpline(support);
                    var alongU = a.Y == b.Y;
                    var fixedParameter = alongU ? a.Y : a.X;
                    var fixedSide = fixedParameter == (alongU ? domain.VEnd : domain.UEnd) ? SplineKnotSide.Left : SplineKnotSide.Right;
                    var (p, q) = alongU ? (a.X, b.X) : (a.Y, b.Y);
                    var range = new ParameterInterval(Math.Min(p, q), Math.Max(p, q));
                    var axis = alongU ? SurfaceParameterAxis.U : SurfaceParameterAxis.V;
                    if (!spline.TryClassifyCollapsedIsocurve(axis, fixedParameter, out var collapsed, range, fixedSide: fixedSide) ||
                        !collapsed)
                        continue;
                    var pole = CoordinateConversion.Read(vertices[vertex].Point);
                    var lift = spline.EvaluateDerivatives(a.X, a.Y, 0, [],
                        alongU ? SplineKnotSide.Right : fixedSide, alongU ? fixedSide : SplineKnotSide.Right);
                    if (lift.OffsetFrom(pole).Length > vertices[vertex].Tolerance)
                        continue;

                    if (completed is null)
                    {
                        completed = [.. loop.Trims.Take(i + 1)];
                        positions = Enumerable.Range(0, loop.Trims.Length).ToArray();
                    }
                    completed.Add(new(null, vertex, false, new SplineCurve2dRecord(1, [a, b], [0, 0, 1, 1])));
                }
                if (completed is not null)
                {
                    loops[index] = loop with { Trims = [.. completed] };
                    remapped.Add((f, l), positions!);
                }
            }
        }
        if (remapped.Count == 0)
            return edges;
        return [.. edges.Select(edge => edge with
        {
            Uses = [.. edge.Uses!.Value.Select(use => remapped.TryGetValue((use.Face, use.LoopIndex), out var positions)
                ? use with { TrimIndex = positions[use.TrimIndex] } : use)],
        })];

        static bool Inside(Coordinate2 point, FaceDomainRecord box) =>
            box.UStart <= point.X && point.X <= box.UEnd && box.VStart <= point.Y && point.Y <= box.VEnd;
    }

    private static LoopRecord? TryNormalizeRectangularTrims(LoopRecord loop, ImmutableArray<EdgeRecord> edges, BSplineSurface support,
        FaceDomainRecord domain)
    {
        var bounds = support.ActiveSurfaceBounds;
        if (!bounds.U.HasSameBounds(domain.UStart, domain.UEnd) || !bounds.V.HasSameBounds(domain.VStart, domain.VEnd) ||
            !bounds.U.HasSameBounds(support.KnotsU[0], support.KnotsU[^1]) ||
            !bounds.V.HasSameBounds(support.KnotsV[0], support.KnotsV[^1]))
            return null;
        var trims = ImmutableArray.CreateBuilder<TrimRecord>(loop.Trims.Length);
        var sides = new HashSet<(bool FixedU, double Parameter)>();
        foreach (var trim in loop.Trims)
        {
            if (trim is not { Edge: { } id, ParameterInterval: null,
                    ParameterCurve: SplineCurve2dRecord { Degree: 1, Controls: [var first, var last], Knots: [var lo, var a, var b, var hi] } guide } ||
                a != lo || b != hi || !(lo < hi) ||
                !TryBoundary(first.X, bounds.U, out var u0) || !TryBoundary(last.X, bounds.U, out var u1) ||
                !TryBoundary(first.Y, bounds.V, out var v0) || !TryBoundary(last.Y, bounds.V, out var v1) ||
                (u0 == u1) == (v0 == v1))
                return null;

            var fixedU = u0 == u1;
            if (!sides.Add((fixedU, fixedU ? u0 : v0)))
                return null;
            var iso = fixedU ? support.CreateIsoCurveAtU(u0) : support.CreateIsoCurveAtV(v0);
            var reverse = fixedU ? v0 > v1 : u0 > u1;
            var edge = edges[id];
            if (!new ParameterInterval(lo, hi).HasSameBounds(edge.Start, edge.End) ||
                !new ParameterInterval(lo, hi).HasSameBounds(iso.DomainStart, iso.DomainEnd) ||
                !HasAlignedPoleLift(BrepConverter.ReadCurve(edge.Curve), iso, reverse, Math.Min(edge.Tolerance, 1e-8)))
                return null;
            trims.Add(trim with { ParameterCurve = guide with { Controls = [new(u0, v0), new(u1, v1)] } });
        }

        var normalized = trims.MoveToImmutable();
        var endpoints = normalized.Select(ReadTrimEndpoints).ToArray();
        var gaps = Enumerable.Range(0, endpoints.Length)
            .Count(i => endpoints[i].End != endpoints[(i + 1) % endpoints.Length].Start);
        // The caller still proves the omitted side collapses to the shared endpoint before retaining these trims.
        return gaps == 4 - normalized.Length ? loop with { Trims = normalized } : null;

        static bool TryBoundary(double value, ParameterInterval range, out double endpoint)
        {
            var scale = Math.Max(range.MaximumMagnitude, range.Length);
            var allowance = 4 * (Math.BitIncrement(scale) - scale);
            endpoint = Math.Abs(value - range.Min) < Math.Abs(value - range.Max) ? range.Min : range.Max;
            return double.IsFinite(allowance) && Math.Abs(value - endpoint) <= allowance;
        }
    }

    private static bool HasAlignedPoleLift(ICurve3d spatial, BSplineCurve iso, bool reverse, double reach)
    {
        if (spatial is not HomogeneousBSplineCurve homogeneous)
        {
            // A constant weight vector has the polynomial basis when the source curve has no weights.
            if (spatial is BSplineCurve { Weights.IsEmpty: true } && !iso.Weights.IsEmpty &&
                iso.Weights.ToArray().All(weight => weight == iso.Weights[0]))
                iso = new(iso.Degree, iso.ControlPoints, iso.Knots);
            return CurveGapQueries.TryBoundAlignedSplineControls(spatial, iso, out var gap,
                reverse ? new ParameterInterval(iso.DomainStart, iso.DomainEnd) : null) && gap <= reach;
        }

        if (homogeneous.Degree != iso.Degree || homogeneous.Knots.Length != iso.Knots.Length ||
            iso.Weights.Length != homogeneous.ControlPoints.Length)
            return false;
        var ends = FloatingPointExpansion.AddWithResidual(iso.DomainStart, iso.DomainEnd);
        for (var i = 0; i < iso.Knots.Length; i++)
            if (reverse ? FloatingPointExpansion.AddWithResidual(homogeneous.Knots[i], iso.Knots[^(i + 1)]) != ends :
                homogeneous.Knots[i] != iso.Knots[i])
                return false;
        for (var i = 0; i < iso.ControlPoints.Length; i++)
        {
            var original = homogeneous.ControlPoints[i];
            var match = reverse ? iso.ControlPoints.Length - 1 - i : i;
            if (!(original.Weight > 0) || original.Weight != iso.Weights[match] ||
                !((new RoundedVector3d(original.Numerator) / original.Weight - new RoundedVector3d(iso.ControlPoints[match]))
                    .ScaledLength().High <= reach))
                return false;
        }
        return true;
    }

    private static (Coordinate2 Start, Coordinate2 End) ReadTrimEndpoints(TrimRecord trim)
    {
        var curve = (UvCurveRecord)trim.ParameterCurve;
        Coordinate2 start, end;
        if (trim.ParameterInterval is { } active)
        {
            var evaluator = UvCurveConverter.ReadCurve(curve);
            var first = evaluator.Evaluate(active.Start, SplineKnotSide.Right);
            var last = evaluator.Evaluate(active.End, SplineKnotSide.Left);
            start = new(first.X, first.Y);
            end = new(last.X, last.Y);
        }
        else
        {
            start = Endpoint(curve, atEnd: false);
            end = Endpoint(curve, atEnd: true);
        }
        return trim.IsReversed ? (end, start) : (start, end);
    }

    private static Coordinate2 Endpoint(UvCurveRecord curve, bool atEnd)
    {
        var (knots, degree) = curve switch
        {
            SplineCurve2dRecord spline => (spline.Knots, spline.Degree),
            HomogeneousSplineCurve2dRecord rational => (rational.Knots, rational.Degree),
            _ => throw new InvalidDataException("The native pcurve kind is invalid."),
        };
        var clamped = atEnd ? knots[^1] == knots[knots.Length - degree - 1] : knots[0] == knots[degree];
        if (clamped)
        {
            if (curve is SplineCurve2dRecord spline)
                return spline.Controls[atEnd ? spline.Controls.Length - 1 : 0];
            var points = ((HomogeneousSplineCurve2dRecord)curve).Controls;
            var h = points[atEnd ? points.Length - 1 : 0];
            return new(h.Numerator.X / h.Weight, h.Numerator.Y / h.Weight);
        }
        var evaluator = UvCurveConverter.ReadCurve(curve);
        var point = evaluator.Evaluate(atEnd ? evaluator.DomainEnd : evaluator.DomainStart, atEnd ? SplineKnotSide.Left : SplineKnotSide.Right);
        return new(point.X, point.Y);
    }
}
