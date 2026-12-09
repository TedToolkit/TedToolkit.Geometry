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
