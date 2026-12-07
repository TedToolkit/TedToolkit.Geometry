using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private static void SelectSplineLoopBranches(ulong faceId, StepFaceTopology topology, PeriodicSplineSurface3d support,
        ParameterLoopUse[] uses, UvCurveRecord?[] alternatives, double tolerance)
    {
        var primary = new TrimEnds[uses.Length];
        var secondary = new TrimEnds?[uses.Length];
        for (var i = 0; i < uses.Length; i++)
        {
            var use = uses[i];
            if (use.AuthoredCurve is null)
            {
                var edge = topology.Modeled[use.Edge];
                if (!SurfaceParameterCurves.TryFit(support.Spline, edge, out var fitted, tolerance))
                    throw new StepGeometryException(faceId, "A neighboring trim cannot be fitted to place the spline seam.");
                use = use with { AuthoredCurve = UvCurveConverter.ToRecord(fitted) };
                uses[i] = use;
            }
            primary[i] = ReadEnds(use.AuthoredCurve, use.IsReversed);
            if (alternatives[i] is { } alternative)
                secondary[i] = ReadEnds(alternative, use.IsReversed);
        }

        // A seam can carry two author-provided curves that lift to exactly the same 3D edge.
        // Minimize the directed endpoint gaps around the whole loop in the authored chart.
        // There are at most two candidates at any position.
        var firstPass = FindPath(0);
        var selected = firstPass.Path;
        if (secondary[0] is not null)
        {
            var other = FindPath(1);
            if (other.Cost < firstPass.Cost)
                selected = other.Path;
        }
        for (var i = 0; i < uses.Length; i++)
            if (selected[i] == 1)
                uses[i] = uses[i] with { AuthoredCurve = alternatives[i] };

        (double Cost, byte[] Path) FindPath(byte first)
        {
            var previous = new (byte Primary, byte Secondary)[uses.Length];
            var primaryCost = first == 0 ? 0d : double.PositiveInfinity;
            var secondaryCost = first == 1 ? 0d : double.PositiveInfinity;
            for (var i = 1; i < uses.Length; i++)
            {
                var toPrimary = Advance(i, primary[i].Start, primaryCost, secondaryCost);
                var toSecondary = secondary[i] is { } other
                    ? Advance(i, other.Start, primaryCost, secondaryCost) : (0, double.PositiveInfinity);
                previous[i] = ((byte)toPrimary.Index, (byte)toSecondary.Item1);
                (primaryCost, secondaryCost) = (toPrimary.Cost, toSecondary.Item2);
            }
            var start = (first == 0 ? primary[0] : secondary[0]!.Value).Start;
            var closing = Advance(uses.Length, start, primaryCost, secondaryCost);
            var path = new byte[uses.Length];
            path[^1] = (byte)closing.Index;
            for (var i = path.Length - 1; i > 0; i--)
                path[i - 1] = path[i] == 0 ? previous[i].Primary : previous[i].Secondary;
            return (closing.Cost, path);
        }

        (int Index, double Cost) Advance(int index, Point2d start, double primaryCost, double secondaryCost)
        {
            var cost = primaryCost + Gap(primary[index - 1].End, start);
            var other = secondary[index - 1] is { } end
                ? secondaryCost + Gap(end.End, start)
                : double.PositiveInfinity;
            return other < cost ? (1, other) : (0, cost);
        }

        double Gap(Point2d end, Point2d start) =>
            Math.Abs(end.X - start.X) / support.DomainU.Length + Math.Abs(end.Y - start.Y) / support.DomainV.Length;
    }

    private static TrimEnds ReadEnds(UvCurveRecord record, bool reversed)
    {
        var curve = UvCurveConverter.ReadCurve(record);
        var first = curve.Evaluate(curve.DomainStart);
        var last = curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left);
        return reversed ? new(last, first) : new(first, last);
    }

    private readonly record struct TrimEnds(Point2d Start, Point2d End);
}
