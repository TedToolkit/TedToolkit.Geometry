// Adapts split_at_poles and through_at in SolidCore's solidcore-step/src/assembly/seams.rs. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private static HashSet<int>? ReadPoleCuts(ISurface3d surface, StepFaceBounds bounds, StepFaceTopology topology,
        double tolerance, List<StepPoleCut> cuts)
    {
        Point3d[] poles = surface switch
        {
            SphereSurface3d sphere =>
            [
                sphere.Frame.Origin.Along(sphere.Frame.ZAxis, -sphere.Radius),
                sphere.Frame.Origin.Along(sphere.Frame.ZAxis, sphere.Radius),
            ],
            ConeSurface3d { HalfAngleRadians: not 0 } cone =>
                [cone.Frame.Origin.Along(cone.Frame.ZAxis, -cone.RadiusAtOrigin / Math.Tan(cone.HalfAngleRadians))],
            _ => [],
        };
        if (poles.Length == 0 || bounds.Edges.Count == 0)
            return null;

        var crossingEdges = new HashSet<int>();
        foreach (var edge in bounds.Edges.SelectMany(loop => loop).Select(use => use.Edge).Distinct())
        {
            var model = topology.Modeled[edge];
            var first = model.Curve.Evaluate(model.Interval.Min);
            var last = model.Curve.Evaluate(model.Interval.Max, SplineKnotSide.Left);
            foreach (var point in poles)
            {
                if (!point.IsFinite)
                    continue;
                if (first.OffsetFrom(point).Length <= tolerance || last.OffsetFrom(point).Length <= tolerance)
                    crossingEdges.Add(edge);
                else if (FindPoleCrossing(model, point, tolerance) is { } parameter)
                {
                    cuts.Add(new(new(edge, parameter), point));
                    crossingEdges.Add(edge);
                }
            }
        }
        if (crossingEdges.Count == 0)
            return null;
        return Enumerable.Range(0, bounds.Edges.Count)
            .Where(i => bounds.Edges[i].Any(use => crossingEdges.Contains(use.Edge))).ToHashSet();
    }

    private static double? FindPoleCrossing(SurfaceBoundaryEdge edge, Point3d pole, double reach)
    {
        const int samples = 16;
        const double golden = .6180339887498949;
        var best = double.PositiveInfinity;
        var station = 1;
        for (var i = 1; i < samples; i++)
        {
            var distance = Distance(AtStation(i));
            if (distance < best)
                (best, station) = (distance, i);
        }

        var parameter = AtStation(station);
        var low = AtStation(station - 1);
        var high = AtStation(station + 1);
        for (var i = 0; i < 100 && best > 0; i++)
        {
            var x = high - golden * (high - low);
            var y = low + golden * (high - low);
            if (x >= y)
                break;
            var dx = Distance(x);
            var dy = Distance(y);
            if (dx <= dy)
            {
                high = y;
                if (dx < best)
                    (best, parameter) = (dx, x);
            }
            else
            {
                low = x;
                if (dy < best)
                    (best, parameter) = (dy, y);
            }
        }
        return best <= reach && parameter > edge.Interval.Min && parameter < edge.Interval.Max ? parameter : null;

        double AtStation(int i) => edge.Interval.Evaluate(i / (double)samples);
        double Distance(double parameter) => edge.Curve.Evaluate(parameter,
            parameter == edge.Interval.Max ? SplineKnotSide.Left : SplineKnotSide.Right).OffsetFrom(pole).Length;
    }

    private static bool TryReadPolarHemisphere(SphereFaceLabel sphere, StepFaceBounds bounds, StepFaceTopology topology,
        double tolerance, out Bounds2d domain)
    {
        domain = default;
        if (bounds.Edges.Count != 1 || bounds.Edges[0] is not { Length: > 1 } rim ||
            rim[0].SourceEdge is not { } original || rim[0].UnsplitInterval is null ||
            rim.Any(use => use.SourceEdge != original || use.IsReversed != rim[0].IsReversed) ||
            topology.Edges[rim[0].Edge].CurveLabel is not CircleRecord circle ||
            Read(circle.Center).OffsetFrom(sphere.Frame.Origin).Length > tolerance ||
            Math.Abs(circle.Radius - sphere.Radius) > tolerance)
            return false;

        var normal = sphere.Frame.ToLocal(CoordinateConversion.ReadVector(circle.XAxis)
            .Cross(CoordinateConversion.ReadVector(circle.YAxis)));
        if (Math.Abs(normal.Z) * sphere.Radius > tolerance)
            return false;
        // At antipodal meridians either half-turn has the same width. The directed rim's
        // plane normal points into the hemisphere on the left of the natural boundary.
        var angle = rim[0].IsReversed ? Math.Atan2(-normal.Y, -normal.X) : Math.Atan2(normal.Y, normal.X);
        var start = PeriodicParameterMath.PositiveRemainder(angle - Math.PI / 2, Math.Tau);
        domain = new(start, -Math.PI / 2, start + Math.PI, Math.PI / 2);
        return true;
    }

    internal static LoopRecord JoinPoleTrims(BSplineSurface surface, LoopRecord loop, IReadOnlyList<EdgeRecord> edges)
    {
        var trims = ImmutableArray.CreateBuilder<TrimRecord>();
        for (var i = 0; i < loop.Trims.Length; i++)
        {
            var current = loop.Trims[i];
            var next = loop.Trims[(i + 1) % loop.Trims.Length];
            trims.Add(current);
            var end = TrimEnd(current, start: false);
            var start = TrimEnd(next, start: true);
            var edge = edges[current.Edge!.Value];
            var vertex = (current.IsReversed ? edge.StartVertex : edge.EndVertex)!.Value;
            var other = edges[next.Edge!.Value];
            if (vertex != (next.IsReversed ? other.EndVertex : other.StartVertex))
                continue;
            if (!TryJoinPole(SurfaceParameterAxis.U, end.X, start.X, end.Y, start.Y))
                TryJoinPole(SurfaceParameterAxis.V, end.Y, start.Y, end.X, start.X);

            bool TryJoinPole(SurfaceParameterAxis axis, double from, double to, double firstFixed, double lastFixed)
            {
                var chart = axis == SurfaceParameterAxis.U ? surface.DomainU : surface.DomainV;
                var fixedChart = axis == SurfaceParameterAxis.U ? surface.DomainV : surface.DomainU;
                if (Math.Abs(from - to) <= 1e-9 * (chart.End - chart.Start))
                    return false;
                var slack = 1e-9 * (fixedChart.End - fixedChart.Start);
                var coordinate = (firstFixed + lastFixed) / 2;
                if (Math.Abs(coordinate - fixedChart.Start) <= slack)
                    coordinate = fixedChart.Start;
                else if (Math.Abs(coordinate - fixedChart.End) <= slack)
                    coordinate = fixedChart.End;
                if (Math.Abs(firstFixed - coordinate) > slack || Math.Abs(lastFixed - coordinate) > slack ||
                    !surface.TryClassifyCollapsedIsocurve(axis, coordinate, out var collapsed) || !collapsed)
                    return false;
                trims.Add(PoleTrim(vertex, BandPoint(axis, from, coordinate), BandPoint(axis, to, coordinate)));
                return true;
            }
        }
        return trims.Count == loop.Trims.Length ? loop : new(trims.ToImmutable());
    }

    private readonly record struct StepPoleCut(StepBandHit Hit, Point3d Point);
}
