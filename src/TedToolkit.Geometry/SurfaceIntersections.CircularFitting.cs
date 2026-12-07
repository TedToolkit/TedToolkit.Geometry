namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private readonly record struct CircularFit(BSplineCurve Curve, BSplineCurve FirstParameters,
        BSplineCurve? SecondParameters, double Bound);

    private static CircularFit FitCircularSection(Circle3d circle, ParameterInterval arc,
        SphereSectionChart first, SphereSectionChart? second, double tolerance,
        Func<ParameterInterval, BSplineCurve>? sectionSpan = null)
    {
        var angles = ReadFitAngles(circle, arc, first, second, includeCircleQuarters: sectionSpan is not null);
        var curvePoints = new List<Point3d>();
        var curveWeights = new List<double>();
        var firstPoints = new List<Point3d>();
        var secondPoints = second is null ? null : new List<Point3d>();
        var breaks = new List<double>();
        var bound = 0d;
        for (var i = 1; i < angles.Length; i++)
        {
            var a = angles[i - 1];
            var b = angles[i];
            var guide = circle.Evaluate(a + .5 * (b - a));
            var span = sectionSpan is null ? CreateArcSpan(a, b, guide, i == angles.Length - 1) : sectionSpan(new(a, b));
            if (breaks.Count == 0)
                breaks.Add(span.DomainStart);
            Append(span, first.NearbyLongitude(guide), second?.NearbyLongitude(guide) ?? 0, 0);
        }

        var leader = new BSplineCurve(2, curvePoints.ToArray(), ClampedKnots(breaks, 2), curveWeights.ToArray());
        var uvKnots = ClampedKnots(breaks, 3);
        var firstCurve = new BSplineCurve(3, firstPoints.ToArray(), uvKnots);
        var secondCurve = secondPoints is null ? null : new BSplineCurve(3, secondPoints.ToArray(), uvKnots);
        return new(leader, firstCurve, secondCurve, bound);

        BSplineCurve CreateArcSpan(double a, double b, Point3d guide, bool lastSpan)
        {
            var weight = Math.Cos(.5 * (b - a));
            var last = lastSpan && arc.Length >= Math.Tau - AngularRoundoff ? circle.Evaluate(arc.Min) : circle.Evaluate(b);
            return new(2, [circle.Evaluate(a), circle.Center.Along(guide.OffsetFrom(circle.Center), 1 / weight), last],
                [a, a, a, b, b, b], [1, weight, 1]);
        }

        void Append(BSplineCurve span, double nearFirst, double nearSecond, int depth)
        {
            var a = first.FitSpan(span, nearFirst, LastPoint(firstPoints));
            var b = second?.FitSpan(span, nearSecond, LastPoint(secondPoints!));
            var error = Math.Max(a.Bound, b?.Bound ?? 0);
            if (error <= tolerance)
            {
                var skip = curvePoints.Count == 0 ? 0 : 1;
                curvePoints.AddRange(span.ControlPoints[skip..]);
                curveWeights.AddRange(span.Weights[skip..]);
                AddTrim(firstPoints, a, skip);
                if (b is { } fit)
                    AddTrim(secondPoints!, fit, skip);
                breaks.Add(span.DomainEnd);
                bound = Math.Max(bound, error);
                return;
            }
            var mid = span.DomainStart + (span.DomainEnd - span.DomainStart) / 2;
            if (depth == 24 || !(span.DomainStart < mid && mid < span.DomainEnd))
                throw new ArithmeticException("A spherical parameter curve cannot be certified within tolerance.");
            var (left, right) = span.Split(mid);
            Append(left, nearFirst, nearSecond, depth + 1);
            Append(right, nearFirst, nearSecond, depth + 1);
        }

        static Point2d? LastPoint(List<Point3d> points) => points.Count == 0 ? null : new(points[^1].X, points[^1].Y);

        static void AddTrim(List<Point3d> points, SphereTrimSpan fit, int skip)
        {
            foreach (var uv in fit.Points.AsSpan(skip))
                points.Add(new(uv.X, uv.Y, 0));
        }
    }

    private static double[] ReadFitAngles(Circle3d circle, ParameterInterval arc, SphereSectionChart first,
        SphereSectionChart? second, bool includeCircleQuarters)
    {
        var patchCuts = new List<CircleCut>();
        first.AddPatchCuts(circle, patchCuts);
        second?.AddPatchCuts(circle, patchCuts);
        if (includeCircleQuarters)
        {
            for (var i = 0; i < patchCuts.Count; i++)
            {
                var angle = patchCuts[i].Angle;
                var quarter = Math.Round(angle / (Math.PI / 2)) * (Math.PI / 2);
                if (Math.Abs(angle - quarter) <= AngularRoundoff)
                    patchCuts[i] = new(quarter == Math.Tau ? 0 : quarter, false);
            }
            for (var quarter = 1; quarter <= 3; quarter++)
                patchCuts.Add(new(quarter * (Math.PI / 2), false));
        }
        var angles = new List<double> { arc.Min };
        foreach (var cut in SortCircleCuts(patchCuts))
        {
            var angle = cut.Angle > arc.Min + AngularRoundoff ? cut.Angle : cut.Angle + Math.Tau;
            if (angle < arc.Max - AngularRoundoff)
                angles.Add(angle);
        }
        angles.Add(arc.Max);
        angles.Sort();
        var knots = new List<double> { arc.Min };
        for (var i = 1; i < angles.Count; i++)
        {
            var a = angles[i - 1];
            var b = angles[i];
            var spans = Math.Max(1, (int)Math.Ceiling((b - a) / (Math.PI / 2)));
            for (var j = 1; j < spans; j++)
                knots.Add(a + (b - a) * j / spans);
            knots.Add(b);
        }
        return knots.ToArray();
    }

    internal static double[] ClampedKnots(List<double> breaks, int degree)
    {
        var knots = new double[checked(breaks.Count * degree + 2)];
        knots[0] = breaks[0];
        for (var i = 0; i < breaks.Count; i++)
            knots.AsSpan(1 + degree * i, degree).Fill(breaks[i]);
        knots[^1] = breaks[^1];
        return knots;
    }
}
