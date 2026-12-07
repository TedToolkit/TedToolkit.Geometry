namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private sealed class FreeformTangencyEquation(BoundContactSpline source, BoundSegment? line, BoundRound? round,
        BoundContactSpline? other, SolveCoordinate[] columns, CancellationToken cancellationToken) : ICurveContactEquation
    {
        private const int SamplesPerSpan = 24;
        private const double StationaryTolerance = 1e-12;

        public double Evaluate(double[] values, ComponentJacobian? jacobian, int row, int residualIndex)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var origin = source.Points[0].At(values);
            if (!TryReadGeometry(values, origin, projected: null, out var spline, out var target) ||
                FindContact(spline, target) is not { } contact)
                return double.PositiveInfinity;

            var residual = contact.Gap.Row(residualIndex);
            // At an interior stationary contact the parameter can follow the motion to keep
            // its slope at zero. Only the signed gap contributes an independent row.
            if (jacobian is null || (residualIndex == 1 && contact.Stationary) ||
                (residualIndex == 2 && !contact.Gap.TargetEnd))
                return residual;

            var scale = 1e-9;
            foreach (var point in source.Points)
                scale = Math.Max(scale, point.At(values).DistanceTo(origin));
            scale = Math.Min(scale, target.Size);
            foreach (var coordinate in columns)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var center = coordinate.At(values);
                var step = Math.Max(6e-6 * scale, 8 * (Math.BitIncrement(center) - center));
                var plus = Measure(step, out var high);
                var minus = Measure(-step, out var low);
                if (plus is null)
                    high = center;
                if (minus is null)
                    low = center;
                if (high > low)
                    coordinate.AddDerivative(jacobian, row, ((plus ?? residual) - (minus ?? residual)) / (high - low));

                double? Measure(double increment, out double position)
                {
                    position = center;
                    var saved = values[coordinate.Column];
                    try
                    {
                        coordinate.Offset(values, increment);
                        position = coordinate.At(values);
                        if (!TryReadGeometry(values, origin, contact.Gap, out var moved, out var geometry))
                            return null;

                        // Freeze the local span coordinate while differentiating the gap.
                        var spans = SketchControlSplineGeometry.GetSamplingSpans(moved);
                        if ((uint)contact.Span >= (uint)spans.Length ||
                            ReadGap(moved, geometry, spans[contact.Span], contact.Share) is not { } gap)
                            return null;
                        return gap.Row(residualIndex);
                    }
                    catch (ArithmeticException)
                    {
                        return null;
                    }
                    finally
                    {
                        values[coordinate.Column] = saved;
                    }
                }
            }

            return residual;
        }

        private bool TryReadGeometry(double[] values, Point2d origin, TangentGap? projected,
            [System.Diagnostics.CodeAnalysis.NotNullWhen(true)] out BSplineCurve? spline, out TangentTarget target)
        {
            spline = null;
            target = default;
            if (line is { } straight)
            {
                var direction = straight.Direction(values);
                if (!direction.TryUnitize(out var unit))
                    return false;
                target = new(straight.Start.At(values).OffsetFrom(origin),
                    SketchEllipseGeometry.Perpendicular(unit), direction.Length, IsLine: true);
            }
            else if (round is { } circle)
            {
                var radius = circle.GetRadius(values);
                if (!(radius >= ResidualTolerance && double.IsFinite(radius)))
                    return false;
                target = new(circle.Center.At(values).OffsetFrom(origin), default, radius, IsLine: false);
            }
            try
            {
                if (other is { } second)
                {
                    if (second.Build(values, origin) is not { } secondSpline)
                        return false;
                    target = BindSplineTarget(secondSpline, projected?.TargetShare, projected?.TargetEnd ?? false);
                }
                spline = source.Build(values, origin);
                return spline is not null;
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException)
            {
                return false;
            }
        }

        private TangentWitness? FindContact(BSplineCurve spline, TangentTarget target)
        {
            TangentWitness? stationary = null;
            TangentWitness? boundary = null;
            var spanCount = 0;
            var closed = false;
            try
            {
                var spans = SketchControlSplineGeometry.GetSamplingSpans(spline);
                spanCount = spans.Length;
                closed = IsClosed(spline);
                for (var index = 0; index < spans.Length; index++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var span = spans[index];
                    var prior = ReadGap(spline, target, span, 0);
                    if (prior is { } first)
                        Offer(index, 0, first, atBoundary: true);
                    for (var sample = 1; sample <= SamplesPerSpan; sample++)
                    {
                        var share = (double)sample / SamplesPerSpan;
                        var current = ReadGap(spline, target, span, share);
                        if (current is { } gap)
                        {
                            Offer(index, share, gap, atBoundary: sample == SamplesPerSpan);
                            if (prior is { } last && Math.Abs(last.Slope) > StationaryTolerance &&
                                Math.Abs(gap.Slope) > StationaryTolerance && Math.Sign(last.Slope) != Math.Sign(gap.Slope))
                                Refine(spline, target, span, index, (double)(sample - 1) / SamplesPerSpan, share, last.Slope);
                        }
                        prior = current;
                    }
                }
            }
            catch (ArithmeticException)
            {
                return null;
            }

            return stationary ?? boundary;

            void Offer(int spanIndex, double share, TangentGap gap, bool atBoundary)
            {
                if (Math.Abs(gap.Slope) <= StationaryTolerance)
                {
                    if (stationary is null || Distance(gap) < Distance(stationary.Value.Gap))
                    {
                        var openEnd = !closed && ((spanIndex == 0 && share == 0) ||
                            (spanIndex == spanCount - 1 && share == 1));
                        stationary = new(spanIndex, share, gap, Stationary: !openEnd && !gap.TargetEnd);
                    }
                }
                else if ((atBoundary || target.Spline is not null) && (boundary is null || Score(gap) < Score(boundary.Value.Gap)))
                    boundary = new(spanIndex, share, gap, Stationary: false);
            }

            void Refine(BSplineCurve curve, TangentTarget analytic, SketchControlSplineGeometry.SampleSpan span,
                int spanIndex, double low, double high, double lowSlope)
            {
                for (var iteration = 0; iteration < 50; iteration++)
                {
                    var middle = low + (high - low) / 2;
                    if (middle == low || middle == high || ReadGap(curve, analytic, span, middle) is not { } gap)
                        break;
                    if (Math.Abs(gap.Slope) <= StationaryTolerance)
                    {
                        Offer(spanIndex, middle, gap, atBoundary: false);
                        break;
                    }
                    if (Math.Sign(gap.Slope) == Math.Sign(lowSlope))
                        low = middle;
                    else
                        high = middle;
                }
            }

            static double Distance(TangentGap gap) => double.Hypot(gap.Distance, gap.TargetEnd ? gap.Along : 0);
            double Score(TangentGap gap) => double.Hypot(Distance(gap), gap.Slope * target.Size);
        }

        private static TangentGap? ReadGap(BSplineCurve spline, TangentTarget target,
            SketchControlSplineGeometry.SampleSpan span, double share)
        {
            var (point, derivative) = spline.EvaluateWithDerivative(span.ParameterAt(share),
                share == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
            var offset = new Vector2d(point.X, point.Y) - target.Origin;
            if (!Planar(derivative).TryUnitize(out var tangent))
                return null;
            if (target.Spline is not null)
                return ReadSplineGap(point, tangent, target);
            if (target.IsLine)
                return new(offset.Dot(target.Normal), tangent.Dot(target.Normal));
            return offset.TryUnitize(out var radial) ? new(offset.Length - target.Size, tangent.Dot(radial)) : null;
        }

        private static TangentTarget BindSplineTarget(BSplineCurve spline, double? share, bool fixedEnd)
        {
            var closed = IsClosed(spline);
            var spanWidth = spline.DomainEnd - spline.DomainStart;
            var first = spline.ControlPoints[0];
            var size = 1e-9;
            foreach (var control in spline.ControlPoints)
                size = Math.Max(size, PlanarOffset(control, first).Length);
            if (share is { } fraction)
                return new(default, default, size, false, spline, Seed: spline.DomainStart + spanWidth * fraction,
                    Closed: closed, FixedEnd: fixedEnd);

            var spans = SketchControlSplineGeometry.GetSamplingSpans(spline);
            var chords = new SplineChord[spans.Length * SamplesPerSpan];
            var output = 0;
            foreach (var span in spans)
            {
                var parameter = span.Start;
                var start = spline.Evaluate(parameter);
                for (var sample = 1; sample <= SamplesPerSpan; sample++)
                {
                    var next = span.ParameterAt((double)sample / SamplesPerSpan);
                    var end = spline.Evaluate(next, sample == SamplesPerSpan ? SplineKnotSide.Left : SplineKnotSide.Right);
                    chords[output++] = new(parameter, next, new(start.X, start.Y), new(end.X, end.Y));
                    parameter = next;
                    start = end;
                }
            }
            return new(default, default, size, false, spline, chords, Closed: closed);
        }

        private static TangentGap? ReadSplineGap(Point3d point, Vector2d tangent, TangentTarget target)
        {
            var spline = target.Spline!;
            var seed = target.Seed ?? FindProjectionSeed(new(point.X, point.Y), target.Chords!, spline.DomainStart);
            var parameter = seed;
            if (!target.FixedEnd)
            {
                var search = spline.SearchClosestPointFrom(point, seed, Math.Min(1e-12, target.Size * 1e-13),
                    1e-12, maximumIterations: 20);
                if (search.Best is not { } best)
                    return null;
                parameter = best.Parameters.Min;
            }
            var (contact, derivative) = spline.EvaluateWithDerivative(parameter,
                parameter == spline.DomainEnd ? SplineKnotSide.Left : SplineKnotSide.Right);
            if (!Planar(derivative).TryUnitize(out var direction))
                return null;

            var offset = PlanarOffset(point, contact);
            var normal = SketchEllipseGeometry.Perpendicular(direction);
            var along = offset.Dot(direction);
            var bound = !target.Closed && (parameter == spline.DomainStart || parameter == spline.DomainEnd);
            // An interior projection must satisfy the closest-point equation. A clamped
            // endpoint instead exposes its along-tangent gap to the outer solve.
            if (!bound && Math.Abs(along) > 1e-8 * Math.Max(1, target.Size))
                return null;
            var share = (parameter - spline.DomainStart) / (spline.DomainEnd - spline.DomainStart);
            return new(offset.Dot(normal), tangent.Dot(normal), along, share, bound);
        }

        private static double FindProjectionSeed(Vector2d point, SplineChord[] chords, double firstParameter)
        {
            var parameter = firstParameter;
            var nearest = double.PositiveInfinity;
            foreach (var chord in chords)
            {
                var edge = chord.End - chord.Start;
                var offset = point - chord.Start;
                var length = edge.Length;
                var share = edge.TryUnitize(out var unit) ? Math.Clamp(offset.Dot(unit) / length, 0, 1) : 0;
                var distance = (offset - edge * share).Length;
                if (distance < nearest)
                {
                    nearest = distance;
                    parameter = chord.Minimum + (chord.Maximum - chord.Minimum) * share;
                }
            }
            return parameter;
        }

        private static bool IsClosed(BSplineCurve spline) =>
            PlanarOffset(spline.Evaluate(spline.DomainStart), spline.Evaluate(spline.DomainEnd, SplineKnotSide.Left))
                .Length <= ResidualTolerance;

        private static Vector2d PlanarOffset(Point3d point, Point3d origin) => new(point.X - origin.X, point.Y - origin.Y);

        private readonly record struct SplineChord(double Minimum, double Maximum, Vector2d Start, Vector2d End);

        private readonly record struct TangentTarget(Vector2d Origin, Vector2d Normal, double Size, bool IsLine,
            BSplineCurve? Spline = null, SplineChord[]? Chords = null, double? Seed = null, bool Closed = false,
            bool FixedEnd = false);

        private readonly record struct TangentGap(double Distance, double Slope, double Along = 0,
            double? TargetShare = null, bool TargetEnd = false)
        {
            public double Row(int index) => index switch
            {
                0 => Distance,
                1 => Slope * 10,
                _ => Along,
            };
        }

        private readonly record struct TangentWitness(int Span, double Share, TangentGap Gap, bool Stationary);
    }
}
