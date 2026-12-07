namespace TedToolkit.Geometry.Sketch;

internal static class SketchFitSplineGeometry
{
    internal static FitCurve Build(SketchFitSpline2d binding, ReadOnlySpan<SketchPoint2d> points)
    {
        Span<Point2d> sites = stackalloc Point2d[binding.Points.Length];
        Span<Point2d> handles = stackalloc Point2d[binding.TangentHandles.AsSpan().Length];
        for (var index = 0; index < sites.Length; index++)
            sites[index] = points[binding.Points[index]].Position;
        for (var index = 0; index < handles.Length; index++)
            handles[index] = points[binding.TangentHandles[index]].Position;
        return Build(sites, handles, binding.IsPeriodic, default);
    }

    internal static FitCurve Build(Span<Point2d> sites, ReadOnlySpan<Point2d> handles, bool periodic, Point2d origin)
    {
        if (periodic)
            sites[^1] = sites[0];
        var spans = PlanarSplineFits.FitBezierSpans(sites, periodic ? PlanarFitMode.Periodic : PlanarFitMode.Natural);
        if (!handles.IsEmpty)
            SetHandles(sites, handles, periodic, spans);

        var boundaries = new double[spans.Length + 1];
        for (var index = 0; index < spans.Length; index++)
        {
            boundaries[index + 1] = boundaries[index] + spans[index].ChordWidth;
            if (boundaries[index + 1] <= boundaries[index])
            {
                // Unit-width spans retain the shape if a short chord is lost to knot rounding.
                for (var knot = 1; knot < boundaries.Length; knot++)
                    boundaries[knot] = knot;
                break;
            }
        }

        var controls = new Point3d[3 * spans.Length + 1];
        var knots = new double[controls.Length + 4];
        controls[0] = Lift(spans[0].Start);
        var samples = new SketchControlSplineGeometry.SampleSpan[spans.Length];
        for (var index = 0; index < spans.Length; index++)
        {
            var first = 3 * index + 1;
            var span = spans[index];
            controls[first] = Lift(span.FirstControl);
            controls[first + 1] = Lift(span.SecondControl);
            controls[first + 2] = Lift(span.End);
            knots.AsSpan(first + 3, 3).Fill(boundaries[index + 1]);
            samples[index] = new(boundaries[index], boundaries[index + 1], 1, 1);
        }
        knots[^1] = boundaries[^1];
        return new(new BSplineCurve(3, controls, knots), samples);

        Point3d Lift(Point2d point) => new(point.X - origin.X, point.Y - origin.Y, 0);
    }

    private static void SetHandles(ReadOnlySpan<Point2d> sites, ReadOnlySpan<Point2d> handles, bool periodic,
        Span<PlanarFitSpan> spans)
    {
        // The handle stores derivative per unit chord times one third of the local mean chord.
        Span<Vector2d> tangents = stackalloc Vector2d[handles.Length];
        for (var index = 0; index < handles.Length; index++)
        {
            var displacement = handles[index].OffsetFrom(sites[index]);
            if (!periodic && index == handles.Length - 1)
                displacement = -displacement;
            var previous = index > 0 ? sites[index].DistanceTo(sites[index - 1]) :
                periodic ? sites[^1].DistanceTo(sites[^2]) : sites[0].DistanceTo(sites[1]);
            var next = index < spans.Length ? sites[index].DistanceTo(sites[index + 1]) : previous;
            var unit = Math.Max(1e-9, (previous + next) / 6);
            tangents[index] = displacement * (1 / unit);
        }

        for (var index = 0; index < spans.Length; index++)
        {
            var span = spans[index];
            var third = span.ChordWidth / 3;
            var first = SketchCurveMeasurements2d.Add(span.Start, tangents[index] * third);
            var second = SketchCurveMeasurements2d.Add(span.End, tangents[(index + 1) % tangents.Length] * -third);
            if (!(Math.Abs(first.X) <= 1e9 && Math.Abs(first.Y) <= 1e9 &&
                Math.Abs(second.X) <= 1e9 && Math.Abs(second.Y) <= 1e9))
                throw new ArithmeticException("The tangent handles produce controls outside the sketch range.");
            spans[index] = span with { FirstControl = first, SecondControl = second };
        }
    }

    internal sealed record FitCurve(BSplineCurve Curve, SketchControlSplineGeometry.SampleSpan[] Spans)
    {
        public Point3d AtFraction(double fraction, CancellationToken cancellationToken = default)
        {
            var (parameter, side) = SketchControlSplineGeometry.GetAlongParameter(Curve, Spans, fraction,
                cancellationToken: cancellationToken);
            return Curve.Evaluate(parameter, side);
        }

        public (int Index, double Share) Locate(double parameter, SplineKnotSide side)
        {
            var index = 0;
            while (index + 1 < Spans.Length &&
                (parameter > Spans[index].End || (parameter == Spans[index].End && side == SplineKnotSide.Right)))
                index++;
            var span = Spans[index];
            return (index, Math.Clamp((parameter - span.Start) / (span.End - span.Start), 0, 1));
        }

        public Point3d AtSpan(int index, double share) =>
            Curve.Evaluate(Spans[index].ParameterAt(share), share == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
    }
}
