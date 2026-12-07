namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private static (BSplineCurve Curve, BSplineCurve Trim) BuildConeConic(BSplineCurve ring, Frame3d frame,
        Point3d center, double anchor, SectionHarmonic denominator, SectionHarmonic heightNumerator, double radialNumerator)
    {
        var controls = new List<Point3d>();
        var weights = new List<double>();
        var heights = new List<double>();
        var breaks = new List<double> { ring.DomainStart };
        var knots = ring.Knots.ToArray().Distinct().ToArray();
        var axis = frame.ZAxis;
        for (var i = 1; i < knots.Length; i++)
            Append(ring.Extract(new(knots[i - 1], knots[i])), 0);

        var spatial = new BSplineCurve(2, controls.ToArray(), ClampedKnots(breaks, 2), weights.ToArray());
        if (denominator.Cosine == 0 && denominator.Sine == 0 && heightNumerator.Cosine == 0 && heightNumerator.Sine == 0)
        {
            var first = breaks[0];
            var last = breaks[^1];
            var h = heights[0];
            return (spatial, new(1, [new(first, h, 0), new(last, h, 0)], [first, first, last, last]));
        }
        return (spatial, CreateAngularHeightTrim(breaks, heights.ToArray(), weights.ToArray()));

        void Append(BSplineCurve span, int depth)
        {
            var left = span.DomainStart;
            var right = span.DomainEnd;
            var mid = left + (right - left) / 2;
            var sign = Math.Sign(denominator.At(span.Evaluate(mid)));
            Span<Point3d> spatialPoints = stackalloc Point3d[3];
            Span<double> spanWeights = stackalloc double[3];
            Span<double> spanHeights = stackalloc double[3];
            var positive = sign != 0;
            for (var j = 0; positive && j < 3; j++)
            {
                var q = span.ControlPoints[j];
                var d = denominator.At(q);
                var weight = sign * d * span.Weights[j];
                var h = heightNumerator.At(q) / d;
                var r = radialNumerator / d;
                var point = center.Along(frame.XAxis, r * q.X).Along(frame.YAxis, r * q.Y).Along(axis, h);
                spanWeights[j] = weight;
                spanHeights[j] = anchor + h;
                spatialPoints[j] = point;
                positive = weight > 0 && double.IsFinite(weight) && point.IsFinite && double.IsFinite(spanHeights[j]);
            }
            if (!positive)
            {
                // The denominator can stay nonzero along a bounded arc even when one
                // middle Bernstein coefficient has the opposite sign.
                if (depth == 24 || !(left < mid && mid < right))
                    throw new ArithmeticException("The conic's finite positive weights cannot be represented.");
                var (first, last) = span.Split(mid);
                Append(first, depth + 1);
                Append(last, depth + 1);
                return;
            }
            var skip = controls.Count == 0 ? 0 : 1;
            controls.AddRange(spatialPoints[skip..]);
            weights.AddRange(spanWeights[skip..]);
            heights.AddRange(spanHeights[skip..]);
            breaks.Add(right);
        }
    }
}
