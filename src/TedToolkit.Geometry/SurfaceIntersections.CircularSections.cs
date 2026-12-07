// Adapts the closed intersection clipping rules in SolidCore's surface/surface/exact_pieces.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private const double AngularRoundoff = 1.4210854715202004e-14;
    private readonly record struct CircleCut(double Angle, bool SplitsChart);
    private readonly record struct CircleSections(ParameterInterval[] Arcs, Point3d[] Points);

    private static CircleSections ClipCircle(Circle3d circle, List<CircleCut> boundaries, Func<Point3d, bool> contains) =>
        ClipPeriodicSection(circle.Evaluate, boundaries, contains);

    private static CircleSections ClipPeriodicSection(Func<double, Point3d> evaluate, List<CircleCut> boundaries,
        Func<Point3d, bool> contains)
    {
        var cuts = boundaries.Count == 0 ? [new(0, false)] : SortCircleCuts(boundaries);
        var inside = new bool[cuts.Length];
        for (var i = 0; i < cuts.Length; i++)
        {
            var end = i + 1 == cuts.Length ? cuts[0].Angle + Math.Tau : cuts[i + 1].Angle;
            inside[i] = contains(evaluate(cuts[i].Angle + .5 * (end - cuts[i].Angle)));
        }
        if (Array.TrueForAll(inside, value => value) && Array.TrueForAll(cuts, cut => !cut.SplitsChart))
            return new([new(0, Math.Tau)], []);

        var arcs = new List<ParameterInterval>();
        var points = new List<Point3d>();
        for (var i = 0; i < cuts.Length; i++)
        {
            var before = inside[(i + cuts.Length - 1) % cuts.Length];
            if (!inside[i])
            {
                var point = evaluate(cuts[i].Angle);
                if (!before && contains(point))
                    points.Add(point);
                continue;
            }
            if (before && !cuts[i].SplitsChart)
                continue;
            var next = (i + 1) % cuts.Length;
            while (next != i && inside[next] && !cuts[next].SplitsChart)
                next = (next + 1) % cuts.Length;
            var end = cuts[next].Angle + (next <= i ? Math.Tau : 0);
            arcs.Add(new(cuts[i].Angle, end));
        }
        return new(arcs.ToArray(), points.ToArray());
    }

    private static void AddCircleCuts(List<CircleCut> cuts, Circle3d circle, Plane3d plane, double pointRoundoff,
        bool seam = false, Func<Point3d, bool>? onSide = null)
    {
        Span<Point3d> points = stackalloc Point3d[2];
        if (!circle.TryIntersectPlane(plane, points, out var count, out _, pointRoundoff))
            throw new ArithmeticException("A circle boundary crossing cannot be represented.");
        foreach (var point in points[..count])
            if (onSide is null || onSide(point))
                cuts.Add(new(CircleAngle(circle, point), seam && count == 2));
    }

    private static double CircleAngle(Circle3d circle, Point3d point)
    {
        var local = circle.Frame.ToLocal(point);
        var angle = Math.Atan2(local.Y, local.X);
        return Math.Abs(angle) <= AngularRoundoff ? 0 : angle < 0 ? angle + Math.Tau : angle;
    }

    private static void AddCircularRoots(List<CircleCut> cuts, double right, double cosine, double sine, bool splitChart = false)
    {
        var amplitude = double.Hypot(cosine, sine);
        if (!double.IsFinite(amplitude) || double.IsNaN(right))
            throw new ArithmeticException("A circular clipping equation cannot be represented.");
        if (!(amplitude > 0))
            return;
        var distance = Math.Abs(right);
        if (distance - amplitude > AngularRoundoff * amplitude)
            return;
        var chord = distance < amplitude ? CircularLineIntersection.HalfChordLength(amplitude, distance) : 0;
        var phase = Math.Atan2(sine, cosine);
        var opening = Math.Atan2(chord, right);
        cuts.Add(new(NormalizeCircleCut(phase - opening), splitChart));
        if (chord > 0)
            cuts.Add(new(NormalizeCircleCut(phase + opening), splitChart));
    }

    private static double NormalizeCircleCut(double angle)
    {
        angle = angle < 0 ? angle + Math.Tau : angle;
        return angle <= AngularRoundoff || angle >= Math.Tau - AngularRoundoff ? 0 : angle;
    }

    private static CircleCut[] SortCircleCuts(List<CircleCut> cuts)
    {
        cuts.Sort(static (a, b) => a.Angle.CompareTo(b.Angle));
        var merged = new List<CircleCut>(cuts.Count);
        foreach (var cut in cuts)
        {
            if (merged.Count == 0 || cut.Angle - merged[^1].Angle > AngularRoundoff)
                merged.Add(cut);
            else if (cut.SplitsChart)
                merged[^1] = merged[^1] with { SplitsChart = true };
        }
        return merged.ToArray();
    }
}
