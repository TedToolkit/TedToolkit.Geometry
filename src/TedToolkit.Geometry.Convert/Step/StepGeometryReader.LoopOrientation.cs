// Adapts loop_area, loop_area_integrated, and face_pcurves in solidcore-step/src/assembly.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private static FaceRecord RepairFaceLoops(FaceRecord face, List<LoopRecord> loops, bool outerIsMarked, StepFaceTopology topology,
        ulong faceId, StepImportTrace? trace = null)
    {
        var scale = face.ModeledDomain is { } domain
            ? new Vector2d(domain.UEnd - domain.UStart, domain.VEnd - domain.VStart)
            : new(face.Surface!.KnotsU[^1] - face.Surface.KnotsU[0], face.Surface.KnotsV[^1] - face.Surface.KnotsV[0]);
        if (!(scale.X > 0 && scale.Y > 0 && double.IsFinite(scale.X) && double.IsFinite(scale.Y)))
            return face;

        var boundaries = face.Loops.Where(index => !loops[index].Trims.IsEmpty).ToArray();
        if (boundaries.Length == 0)
            return face;
        var areas = boundaries.Select(index => ReadLoopArea(loops[index], scale)).ToArray();
        var allClosed = areas.All(area => area.HasValue);
        var outer = 0;
        if ((outerIsMarked ? areas[0].HasValue : allClosed) &&
            (!allClosed || face.Plane is not { } plane || !TryRankCircularLoops(plane, loops, boundaries, topology, outerIsMarked, out outer)))
            for (var i = 1; i < areas.Length; i++)
                if (Math.Abs(areas[i] ?? 0) > Math.Abs(areas[outer]!.Value))
                    outer = i;

        var clockwise = areas[outer] is < 0;
        var seamOnly = boundaries.All(index => IsSeamOnly(loops[index]));
        if (trace is not null && face.Plane is not null && !seamOnly && face.Loops.Length == 1 &&
            areas[0] is null && HasZeroLinearArea(loops[boundaries[0]], scale))
        {
            trace.FaceWithoutPlanarArea = faceId;
            throw new StepGeometryException(faceId, "The planar boundary encloses no UV area.");
        }
        for (var i = 0; i < boundaries.Length; i++)
        {
            var area = clockwise ? -areas[i] : areas[i];
            var reverseInner = allClosed && !seamOnly && i != outer && area is > 0;
            if (clockwise ^ reverseInner)
            {
                var index = boundaries[i];
                var reversed = loops[index].Trims.Reverse().Select(trim => trim with { IsReversed = !trim.IsReversed });
                loops[index] = new([.. reversed]);
                areas[i] = -areas[i];
            }
        }
        var loopOrder = face.Loops;
        if (outer != 0)
        {
            var index = boundaries[outer];
            loopOrder = [index, .. face.Loops.Where(loop => loop != index)];
        }
        var turned = clockwise && !seamOnly;
        var oriented = face with { Loops = loopOrder, FirstSideIsReversed = face.FirstSideIsReversed ^ turned };
        var repaired = JoinTouchingFaceLoops(oriented, loops, boundaries, outer, areas, topology, scale, faceId, trace);
        // assembly.rs::face_pcurves reports an outer-loop correction once per face.
        // Rewinding a hole or a double seam and orienting a shell do not change this count.
        if (trace is not null && turned)
            trace.TurnedFaceCount++;
        return repaired;
    }

    private static bool TryRankCircularLoops(PlanarSurfaceRecord plane, List<LoopRecord> loops, int[] boundaries,
        StepFaceTopology topology, bool outerIsMarked, out int outer)
    {
        outer = 0;
        if (boundaries.Length < 2)
            return false;
        var surface = SurfaceConverter.ReadPlane(plane);
        if (!surface.AxisU.Cross(surface.AxisV).TryNormalizeDirection(out var normal))
            return false;

        var largest = 0;
        var largestRadius = 0d;
        var runnerUpRadius = 0d;
        for (var i = 0; i < boundaries.Length; i++)
        {
            if (!TryReadCircularLoop(loops[boundaries[i]], topology, out var label))
                return false;
            var circle = (Circle3d)BrepConverter.ReadCurve(label);
            var projection = Math.Abs(circle.Frame.ZAxis.Dot(normal));
            if (!(projection >= 1 - 1e-12))
                return false;

            // The projected Green area is proportional to radius squared times the normal dot
            // product. Its square root omits the common plane scale and avoids squaring large radii.
            var radius = circle.Radius * Math.Sqrt(Math.Min(1, projection));
            if (!(radius > 0 && double.IsFinite(radius)))
                return false;
            if (radius >= largestRadius)
            {
                runnerUpRadius = largestRadius;
                (largest, largestRadius) = (i, radius);
            }
            else
                runnerUpRadius = Math.Max(runnerUpRadius, radius);
        }

        // A declaration resolves an uncertain comparison. Without one, use the largest
        // analytic magnitude, including when the two leading loops are within roundoff.
        var roundoff = 32 * (double.BitIncrement(1) - 1) * largestRadius;
        if (!outerIsMarked || largestRadius - runnerUpRadius > roundoff)
            outer = largest;
        return true;
    }

    private static bool TryReadCircularLoop(LoopRecord loop, StepFaceTopology topology,
        [NotNullWhen(true)] out CircleRecord? label)
    {
        label = null;
        var firstVertex = 0;
        var lastVertex = 0;
        var firstParameter = 0d;
        var lastParameter = 0d;
        var reversed = false;
        var sweep = new CompensatedSum();
        const double turn = 4;
        const double slack = ConicSplineForm.TurnSlack;
        foreach (var trim in loop.Trims)
        {
            if (trim.Edge is not int index || trim.ParameterCurve is not HomogeneousSplineCurve2dRecord { Degree: 2 } uv)
                return false;
            var edge = topology.Edges[index];
            if (edge is not { CurveLabel: CircleRecord current, Curve: HomogeneousSplineCurveRecord { Degree: 2 },
                    StartVertex: int start, EndVertex: int end })
                return false;
            var range = trim.ParameterInterval ?? new(uv.Knots[uv.Degree], uv.Knots[uv.Controls.Length]);
            var length = edge.End - edge.Start;
            if (range.Start != edge.Start || range.End != edge.End || !(length > 0 && length <= turn + slack))
                return false;

            var (from, to) = trim.IsReversed ? (end, start) : (start, end);
            var (entry, exit) = trim.IsReversed ? (edge.End, edge.Start) : (edge.Start, edge.End);
            if (label is null)
            {
                label = current;
                reversed = trim.IsReversed;
                firstVertex = from;
                firstParameter = entry;
            }
            else if (current != label || reversed != trim.IsReversed || from != lastVertex || !SamePhase(entry, lastParameter))
                return false;

            lastVertex = to;
            lastParameter = exit;
            sweep.Add(length);
        }

        // STEP's exact circle form uses four quarter-arc parameter units per turn.
        return label is not null && firstVertex == lastVertex && SamePhase(lastParameter, firstParameter) &&
            Math.Abs(sweep.Value - turn) <= slack;

        static bool SamePhase(double a, double b) => Math.Abs(Math.IEEERemainder(a - b, turn)) <= slack;
    }

    private static bool IsSeamOnly(LoopRecord loop) =>
        loop.Trims.Where(trim => trim.Edge.HasValue).GroupBy(trim => trim.Edge)
            .All(uses => uses.Count() == 2 && uses.First().IsReversed != uses.Last().IsReversed);

    private static bool HasZeroLinearArea(LoopRecord loop, Vector2d scale)
    {
        // Limit the exact expansion work to small loops with line segments in the authored chart.
        if (loop.Trims.Length is < 4 or > 128)
            return false;
        double[] area = [0];
        Coordinate2? first = null;
        Coordinate2 previous = default;
        foreach (var trim in loop.Trims)
        {
            if (trim.ParameterInterval is not null ||
                trim.ParameterCurve is not SplineCurve2dRecord { Degree: 1, Controls: [var start, var end] })
                return false;
            if (trim.IsReversed)
                (start, end) = (end, start);
            if (first is null)
                first = start;
            else if (!CloseJoin(previous, start))
                return false;
            if (!AddSide(start, end))
                return false;
            previous = end;
        }
        return first is { } head && CloseJoin(previous, head) && FloatingPointExpansion.IsZero(area);

        bool CloseJoin(Coordinate2 a, Coordinate2 b)
        {
            // The bound edge evaluator can round the same endpoint differently on adjacent lines.
            // Include the tiny closing segment in the exact area instead of moving either endpoint.
            const double rounding = 32 * 2.220446049250313e-16;
            return a == b ||
                Math.Abs(a.X - b.X) <= rounding * Math.Max(scale.X, Math.Max(Math.Abs(a.X), Math.Abs(b.X))) &&
                Math.Abs(a.Y - b.Y) <= rounding * Math.Max(scale.Y, Math.Max(Math.Abs(a.Y), Math.Abs(b.Y))) &&
                AddSide(a, b);
        }

        bool AddSide(Coordinate2 start, Coordinate2 end)
        {
            if (!FloatingPointExpansion.TryProduct(start.X, end.Y, out var positive) ||
                !FloatingPointExpansion.TryProduct(start.Y, end.X, out var negative))
                return false;
            area = FloatingPointExpansion.Add(area, FloatingPointExpansion.Subtract(positive, negative));
            return true;
        }
    }

    private static double? ReadLoopArea(LoopRecord loop, Vector2d scale)
    {
        const int samples = 16;
        var signed = new CompensatedSum();
        var magnitude = new CompensatedSum();
        Point2d? origin = null;
        var previous = default(Vector2d);
        foreach (var trim in loop.Trims)
        {
            var curve = UvCurveConverter.ToKernel((UvCurveRecord)trim.ParameterCurve);
            var range = trim.ParameterInterval is { } bounded ? new(bounded.Start, bounded.End) :
                new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            for (var i = 0; i <= samples; i++)
            {
                var station = trim.IsReversed ? samples - i : i;
                var point = curve.Evaluate(range.Evaluate(station / (double)samples),
                    station == samples ? SplineKnotSide.Left : SplineKnotSide.Right);
                origin ??= point;
                var current = new Vector2d((point.X - origin.Value.X) / scale.X, (point.Y - origin.Value.Y) / scale.Y);
                // A trim on an open chart needs a closed UV path for its area to select a side.
                if (i == 0 && !SamePlace(previous, current))
                    return null;
                var wedge = previous.X * current.Y - previous.Y * current.X;
                signed.Add(wedge);
                magnitude.Add(Math.Abs(wedge));
                previous = current;
            }
        }
        return SamePlace(previous, default) && Math.Abs(signed.Value) > 1e-9 * magnitude.Value ? signed.Value * .5 : null;

        static bool SamePlace(Vector2d first, Vector2d second) =>
            Math.Abs(first.X - second.X) <= 1e-6 && Math.Abs(first.Y - second.Y) <= 1e-6;
    }
}
