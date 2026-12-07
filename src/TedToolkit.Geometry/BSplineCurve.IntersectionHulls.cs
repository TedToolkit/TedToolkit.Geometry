namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    private sealed class IntersectionSpan(BSplineCurve source, BSplineCurve piece, ParameterInterval domain,
        ParameterInterval query, SplineKnotSide pointSide)
    {
        public BSplineCurve Source { get; } = source;
        public IntersectionHull Hull { get; } = new(piece);
        public ParameterInterval Domain { get; } = domain;
        public bool IsPoint => Domain.Length == 0;
        public bool IsConstantRange => !IsPoint && Hull.Bounds.Min == Hull.Bounds.Max;
        public IntersectionSpan? Previous { get; set; }
        public IntersectionSpan? Next { get; set; }

        public SplineKnotSide Side(double local) => IsPoint ? pointSide : local == 1 ? SplineKnotSide.Left : SplineKnotSide.Right;

        public bool IsQueryBoundary(double local) => local == 0 && Domain.Min == query.Min || local == 1 && Domain.Max == query.Max;

        public IntersectionSpan? Across(double local) =>
            local == 0 && Domain.Min > query.Min ? Previous : local == 1 && Domain.Max < query.Max ? Next : null;
    }

    private sealed class IntersectionHull
    {
        public IntersectionHull(BSplineCurve curve)
        {
            Curve = curve;
            Domain = new(curve.DomainStart, curve.DomainEnd);
            var points = curve.ControlPoints;
            Start = points[0];
            End = points[^1];
            Chord = End.OffsetFrom(Start);
            Length = Chord.Length;
            Unit = Length > 0 ? Chord.Divide(Length) : default;
            var bounds = new Bounds3d(Start, End);
            var deviation = 0d;
            var previous = 0d;
            var ordered = true;
            foreach (var point in points[1..^1])
            {
                bounds = bounds.Include(point);
                var offset = point.OffsetFrom(Start);
                var chordFraction = Project(offset);
                deviation = Math.Max(deviation, offset.Subtract(Chord.Scale(chordFraction)).Length);
                ordered &= previous <= chordFraction;
                previous = chordFraction;
            }
            if (!double.IsFinite(Length) || !double.IsFinite(deviation) || !double.IsFinite(bounds.MaximumLength))
                throw new ArithmeticException("A curve intersection hull exceeds the finite coordinate range.");
            Bounds = bounds;
            Deviation = deviation;
            IsLinear = ordered && deviation <= 16 * PointQueryRoundoff * Length;
        }

        public BSplineCurve Curve { get; }
        public ParameterInterval Domain { get; }
        public Bounds3d Bounds { get; }
        public Point3d Start { get; }
        public Point3d End { get; }
        public Vector3d Chord { get; }
        public double Length { get; }
        public Vector3d Unit { get; }
        public double Deviation { get; }
        public bool IsLinear { get; }
        public double Rank => Math.Max(Deviation, Bounds.MaximumLength * .05);

        public double Project(Vector3d displacement) => Length == 0 ? 0 : Math.Clamp(displacement.Dot(Unit) / Length, 0, 1);

        public double FromChord(double fraction)
        {
            if (fraction is 0 or 1 || !IsLinear)
                return Domain.Evaluate(fraction);
            if (Curve.Degree != 1)
            {
                var lo = Domain.Min;
                var hi = Domain.Max;
                while (true)
                {
                    var mid = lo + (hi - lo) / 2;
                    if (!(lo < mid && mid < hi))
                        return mid;
                    var projected = Project(Curve.Evaluate(mid).OffsetFrom(Start));
                    if (projected == fraction)
                        return mid;
                    if (projected < fraction)
                        lo = mid;
                    else
                        hi = mid;
                }
            }
            if (Curve.Weights.IsEmpty)
                return Domain.Evaluate(fraction);
            var first = Curve.Weights[0];
            var last = Curve.Weights[1];
            var scale = Math.Max(first, last);
            var a = fraction * (first / scale);
            var b = (1 - fraction) * (last / scale);
            return Domain.Evaluate(a / (a + b));
        }

        public (IntersectionHull Left, IntersectionHull Right) Bisect()
        {
            var (left, right) = Curve.Split(Domain.Evaluate(.5));
            return (new(left), new(right));
        }
    }

    private static bool TryReadLinearOverlap(IntersectionSpan first, IntersectionSpan second, double gap, double roundoff,
        out SplineCurveOverlap overlap)
    {
        var a = first.Hull;
        var b = second.Hull;
        var p = a.Project(b.Start.OffsetFrom(a.Start));
        var q = a.Project(b.End.OffsetFrom(a.Start));
        var lo = Math.Min(p, q);
        var hi = Math.Max(p, q);
        var start = a.Start.Along(a.Chord, lo);
        var end = a.Start.Along(a.Chord, hi);
        var u0 = first.Domain.Evaluate(a.FromChord(lo));
        var u1 = first.Domain.Evaluate(a.FromChord(hi));
        var v0 = second.Domain.Evaluate(b.FromChord(b.Project(start.OffsetFrom(b.Start))));
        var v1 = second.Domain.Evaluate(b.FromChord(b.Project(end.OffsetFrom(b.Start))));
        if (u0 == u1 || v0 == v1)
        {
            if (a.Length * (hi - lo) <= roundoff)
            {
                overlap = default;
                return false;
            }
            throw new ArithmeticException("The overlap endpoints cannot be separated on the source parameter grid.");
        }
        overlap = new(new(u0, u1), v0, v1, gap);
        return true;
    }

    private static (double First, double Second, double Distance, bool IsRange) ClosestChords(IntersectionHull first, IntersectionHull second)
    {
        var between = second.Start.OffsetFrom(first.Start);
        if (!between.IsFinite)
            throw new ArithmeticException("The curve separation exceeds the finite coordinate range.");
        var best = double.PositiveInfinity;
        var bestFirst = 0d;
        var bestSecond = 0d;
        Test(first.Project(between), 0);
        Test(first.Project(second.End.OffsetFrom(first.Start)), 1);
        Test(0, second.Project(between.Scale(-1)));
        Test(1, second.Project(first.End.OffsetFrom(second.Start)));
        var normal = first.Unit.Cross(second.Unit);
        var sine = normal.Length;
        if (sine > 0)
        {
            normal = normal.Divide(sine);
            var x = between.Cross(second.Unit).Dot(normal) / sine / first.Length;
            var y = between.Cross(first.Unit).Dot(normal) / sine / second.Length;
            if (x >= 0 && x <= 1 && y >= 0 && y <= 1)
                Test(x, y);
        }
        var range = false;
        if (sine == 0 && first.Length > 0 && second.Length > 0)
        {
            var lo = between.Dot(first.Unit);
            var hi = second.End.OffsetFrom(first.Start).Dot(first.Unit);
            range = Math.Max(0, Math.Min(lo, hi)) < Math.Min(first.Length, Math.Max(lo, hi));
        }
        return (bestFirst, bestSecond, best, range);

        void Test(double x, double y)
        {
            var gap = first.Chord.Scale(x).Subtract(between).Subtract(second.Chord.Scale(y)).Length;
            if (gap < best)
            {
                best = gap;
                bestFirst = x;
                bestSecond = y;
            }
        }
    }
}
