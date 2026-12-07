using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Operations on portable planar polylines.</summary>
public static class PlanarPolylineOperations
{
    /// <summary>Splits a polyline into ordered runs at sharp turns and merges adjacent points below the given distance.</summary>
    public static ImmutableArray<PlanarPolylineRunRecord> SplitAtTurns(ReadOnlySpan<Coordinate2> points, bool closed,
        double minimumStep, double smoothTurnCosine)
    {
        var path = new Point2d[points.Length];
        for (var i = 0; i < path.Length; i++)
            path[i] = new(points[i].X, points[i].Y);
        return [.. PlanarPolylineRuns.Split(path, closed, minimumStep, smoothTurnCosine).Select(run =>
            new PlanarPolylineRunRecord([.. run.Points.Select(point => new Coordinate2(point.X, point.Y))], run.Closed))];
    }
}
