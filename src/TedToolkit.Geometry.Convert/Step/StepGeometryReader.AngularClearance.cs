// Adapts blocked_angles, Perpendicular::pieces, and Blocked in SolidCore's solidcore-step/src/assembly/seams.rs. See NOTICE.

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private const int MaximumHullHalvings = 4;

    private static AngularClearance ReadSeamClearance(StepFaceBounds bounds, Frame3d frame, StepFaceTopology topology,
        double tolerance, int firstRim, int secondRim, int poleBound = -1)
    {
        var blocked = new List<ParameterInterval>();
        for (var i = 0; i < bounds.Vertices.Count; i++)
        {
            if (i == poleBound)
                continue;
            Span<Point3d> point = [bounds.Vertices[i].Point];
            var arc = TryReadAngularHull(point, frame, tolerance, out var hull, out var padding)
                ? PadArc(hull, padding) : new(0, Math.Tau);
            if (arc.Length >= Math.Tau)
                return new([arc]);
            blocked.Add(arc);
        }
        for (var i = 0; i < bounds.Edges.Count; i++)
        {
            var pieces = new List<AngularPiece>();
            foreach (var use in bounds.Edges[i])
                ReadAngularPieces(topology.Modeled[use.Edge], use.IsReversed, frame, tolerance, pieces);
            var isRim = i == firstRim || i == secondRim;
            foreach (var piece in pieces)
            {
                if (!isRim || piece.Direction == 0)
                {
                    var arc = PadArc(piece.Arc, piece.Padding);
                    if (arc.Length >= Math.Tau)
                        return new([arc]);
                    blocked.Add(arc);
                }
            }
            if (isRim)
                AddOverlappingRimArcs(pieces, blocked);
        }
        return new(blocked);
    }

    private static void ReadAngularPieces(SurfaceBoundaryEdge edge, bool reversed, Frame3d frame, double tolerance,
        List<AngularPiece> destination, bool keepGeometry = false)
    {
        var start = destination.Count;
        var spline = BrepCurveGeometry.ToBoundedSpline(edge.Curve, edge.Interval, 0);
        var refined = spline.RefinePointQuerySpans(new(spline.DomainStart, spline.DomainEnd));
        var degree = refined.Degree;
        for (var i = degree; i < refined.ControlPoints.Length; i++)
        {
            if (refined.Knots[i] == refined.Knots[i + 1])
                continue;
            var controls = refined.ControlPoints.Slice(i - degree, degree + 1);
            var weights = refined.Weights.IsEmpty ? [] : refined.Weights.Slice(i - degree, degree + 1);
            AppendAngularPiece(controls, weights, new(refined.Knots[i], refined.Knots[i + 1]), frame, tolerance, depth: 0,
                destination, keepGeometry);
        }
        if (reversed)
        {
            destination.Reverse(start, destination.Count - start);
            for (var i = start; i < destination.Count; i++)
                destination[i] = destination[i] with { Direction = -destination[i].Direction };
        }
    }

    private static void AppendAngularPiece(ReadOnlySpan<Point3d> controls, ReadOnlySpan<double> weights, ParameterInterval range,
        Frame3d frame, double tolerance, int depth, List<AngularPiece> pieces, bool keepGeometry)
    {
        if (TryReadAngularHull(controls, frame, tolerance, out var arc, out var padding))
        {
            pieces.Add(new(arc, padding, AngularDirection(controls, weights, frame), keepGeometry ? CreateBezier(controls, weights, range) : null));
            return;
        }
        var middle = range.Midpoint;
        if (depth == MaximumHullHalvings || !(range.Min < middle && middle < range.Max))
        {
            pieces.Add(new(new(0, Math.Tau), 0, 0));
            return;
        }
        var (left, right) = CreateBezier(controls, weights, range).Split(middle);
        AppendAngularPiece(left.ControlPoints, left.Weights, new(range.Min, middle), frame, tolerance, depth + 1, pieces, keepGeometry);
        AppendAngularPiece(right.ControlPoints, right.Weights, new(middle, range.Max), frame, tolerance, depth + 1, pieces, keepGeometry);

        static BSplineCurve CreateBezier(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> weights, ParameterInterval domain)
        {
            var knots = new double[2 * points.Length];
            knots.AsSpan(0, points.Length).Fill(domain.Min);
            knots.AsSpan(points.Length).Fill(domain.Max);
            return new(points.Length - 1, points, knots, weights);
        }
    }

    private static bool TryReadAngularHull(ReadOnlySpan<Point3d> controls, Frame3d frame, double tolerance,
        out ParameterInterval arc, out double padding)
    {
        arc = default;
        padding = 0;
        var first = frame.ToLocal(controls[0]);
        var start = Math.Atan2(first.Y, first.X);
        var min = 0d;
        var max = 0d;
        var leastRadius = double.PositiveInfinity;
        var scale = 0d;
        foreach (var control in controls)
        {
            var local = frame.ToLocal(control);
            var radius = double.Hypot(local.X, local.Y);
            if (!(radius > 0 && local.IsFinite))
                return false;
            var angle = AngleDifference(Math.Atan2(local.Y, local.X), start);
            min = Math.Min(min, angle);
            max = Math.Max(max, angle);
            leastRadius = Math.Min(leastRadius, radius);
            scale = Math.Max(scale, local.OffsetFrom(default).Length / radius);
        }
        if (!(max - min < Math.PI))
            return false;
        // This wedge stays off the axis by at least this much, including throughout the control hull.
        var hullRadius = leastRadius * Math.Cos((max - min) / 2);
        // seams.rs::span declines a nearly antipodal hull whose radial
        // clearance is lost in tolerance. Let the caller halve that span.
        var reach = Math.Max(0, tolerance);
        if (!(hullRadius > reach))
            return false;
        padding = reach / hullRadius + Roundoff(16) * (Math.PI + scale);
        arc = new(start + min, start + max);
        return double.IsFinite(padding);
    }

    private static int AngularDirection(ReadOnlySpan<Point3d> controls, ReadOnlySpan<double> weights, Frame3d frame)
    {
        var degree = controls.Length - 1;
        if (degree == 0)
            return 0;
        var projected = new Vector2d[controls.Length];
        var maxWeight = weights.IsEmpty ? 1 : 0d;
        foreach (var weight in weights)
            maxWeight = Math.Max(maxWeight, weight);
        for (var i = 0; i < controls.Length; i++)
        {
            var p = frame.ToLocal(controls[i]);
            var weight = weights.IsEmpty ? 1 : weights[i] / maxWeight;
            projected[i] = new(p.X * weight, p.Y * weight);
        }

        // A positive weight leaves the angular speed's sign equal to that of A cross A' in the
        // projected homogeneous plane. Test every Bernstein coefficient against its roundoff.
        var factors = BinomialRow(degree);
        var derivative = BinomialRow(degree - 1);
        var product = BinomialRow(2 * degree - 1);
        var gamma = Roundoff(6 * degree + 8);
        var direction = 0;
        for (var k = 0; k < product.Length; k++)
        {
            var value = 0d;
            var magnitude = 0d;
            for (var i = Math.Max(0, k - degree + 1); i <= Math.Min(k, degree); i++)
            {
                var j = k - i;
                var a = projected[i];
                var before = projected[j];
                var after = projected[j + 1];
                var factor = factors[i] * derivative[j] / product[k];
                value += factor * (a.X * (after.Y - before.Y) - a.Y * (after.X - before.X));
                magnitude += factor * (Math.Abs(a.X) * (Math.Abs(after.Y) + Math.Abs(before.Y)) +
                    Math.Abs(a.Y) * (Math.Abs(after.X) + Math.Abs(before.X)));
            }
            var sign = value > gamma * magnitude ? 1 : value < -gamma * magnitude ? -1 : 0;
            if (sign == 0 || (direction != 0 && direction != sign))
                return 0;
            direction = sign;
        }
        return direction;

        static double[] BinomialRow(int degree)
        {
            var row = new double[degree + 1];
            row[0] = 1;
            for (var k = 1; k <= degree; k++)
                row[k] = row[k - 1] * (degree - k + 1) / k;
            return row;
        }
    }

    private static void AddOverlappingRimArcs(List<AngularPiece> pieces, List<ParameterInterval> blocked)
    {
        var linear = new List<(ParameterInterval Arc, int Piece)>();
        for (var i = 0; i < pieces.Count; i++)
        {
            foreach (var arc in UnrollArc(pieces[i].Arc))
                linear.Add((arc, i));
        }
        linear.Sort(static (a, b) => a.Arc.Min.CompareTo(b.Arc.Min));
        var active = new List<(ParameterInterval Arc, int Piece)>();
        foreach (var (arc, index) in linear)
        {
            active.RemoveAll(other => other.Arc.Max < arc.Min);
            foreach (var (other, previous) in active)
            {
                if (index == previous)
                    continue;
                var distance = Math.Abs(index - previous);
                var a = pieces[index];
                var b = pieces[previous];
                if ((distance == 1 || distance == pieces.Count - 1) && a.Direction != 0 && a.Direction == b.Direction)
                    continue;
                blocked.Add(PadArc(new(arc.Min, Math.Min(arc.Max, other.Max)), Math.Max(a.Padding, b.Padding)));
            }
            active.Add((arc, index));
        }
    }

    private static ParameterInterval PadArc(ParameterInterval arc, double padding) =>
        arc.Length + 2 * padding >= Math.Tau ? new(0, Math.Tau) : new(arc.Min - padding, arc.Max + padding);

    private static IEnumerable<ParameterInterval> UnrollArc(ParameterInterval arc)
    {
        if (arc.Length >= Math.Tau)
        {
            yield return new(0, Math.Tau);
            yield break;
        }
        var start = PeriodicParameterMath.PositiveRemainder(arc.Min, Math.Tau);
        var end = start + arc.Length;
        yield return new(start, Math.Min(end, Math.Tau));
        if (end >= Math.Tau)
            yield return new(0, end - Math.Tau);
    }

    private static double Roundoff(int count)
    {
        const double unitRoundoff = 1.1102230246251565e-16;
        var product = count * unitRoundoff;
        return product / (1 - product);
    }

    private readonly record struct AngularPiece(ParameterInterval Arc, double Padding, int Direction, BSplineCurve? Geometry = null);

    private sealed class AngularClearance
    {
        private readonly ParameterInterval[] _blocked;

        internal AngularClearance(List<ParameterInterval> blocked)
        {
            var sorted = blocked.SelectMany(UnrollArc).OrderBy(arc => arc.Min);
            var merged = new List<ParameterInterval>();
            foreach (var arc in sorted)
            {
                if (merged.Count == 0 || merged[^1].Max < arc.Min)
                    merged.Add(arc);
                else if (merged[^1].Max < arc.Max)
                    merged[^1] = new(merged[^1].Min, arc.Max);
            }
            _blocked = [.. merged];
        }

        internal bool IsClear(double angle)
        {
            var query = PeriodicParameterMath.PositiveRemainder(angle, Math.Tau);
            var low = 0;
            var high = _blocked.Length - 1;
            while (low <= high)
            {
                var i = low + (high - low) / 2;
                var arc = _blocked[i];
                if (query < arc.Min)
                    high = i - 1;
                else if (query > arc.Max)
                    low = i + 1;
                else
                    return false;
            }
            return true;
        }

        internal double? WidestClear() => WidestClear(out _);

        internal double? WidestClear(out double width)
        {
            width = 0;
            if (_blocked.Length == 0)
            {
                width = Math.Tau;
                return 0;
            }
            double? middle = null;
            for (var i = 0; i < _blocked.Length; i++)
            {
                var next = i + 1 < _blocked.Length ? _blocked[i + 1].Min : _blocked[0].Min + Math.Tau;
                var gap = next - _blocked[i].Max;
                if (gap > width)
                {
                    width = gap;
                    middle = _blocked[i].Max + gap / 2;
                }
            }
            return middle;
        }
    }
}
