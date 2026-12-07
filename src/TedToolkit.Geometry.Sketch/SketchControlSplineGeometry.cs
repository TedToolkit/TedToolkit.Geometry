namespace TedToolkit.Geometry.Sketch;

internal static class SketchControlSplineGeometry
{
    internal const int MaximumDegree = 9;
    private const int SamplesPerSpan = 64;

    internal static BSplineCurve Build(SketchControlSpline2d binding, ReadOnlySpan<Point3d> points)
    {
        var degree = binding.Knots.IsDefaultOrEmpty ? Math.Min(binding.Degree, points.Length - 1) : binding.Degree;
        if (binding.IsPeriodic)
            return BSplineCurve.CreatePeriodicFromControlPoints(points, degree);
        if (!binding.Knots.IsDefaultOrEmpty)
            return new(degree, points, binding.Knots.AsSpan(), binding.Weights.AsSpan());

        var spans = points.Length - degree;
        var knots = new double[points.Length + degree + 1];
        for (var span = 1; span < spans; span++)
            knots[degree + span] = (double)span / spans;
        knots.AsSpan(points.Length).Fill(1);
        return new(degree, points, knots);
    }

    internal static int ReadBasis(BSplineCurve curve, double parameter, SplineKnotSide side, Span<double> basis)
    {
        var first = SplineKnots.EvaluateBasisDerivatives(curve.Knots, curve.Degree, parameter, basis, side);
        if (curve.Weights.IsEmpty)
            return first;

        var weights = curve.Weights.Slice(first, basis.Length);
        var scale = 0d;
        for (var index = 0; index < basis.Length; index++)
            if (basis[index] > 0)
                scale = Math.Max(scale, weights[index]);

        var total = 0d;
        for (var index = 0; index < basis.Length; index++)
        {
            if (basis[index] != 0)
                basis[index] *= weights[index] / scale;
            total += basis[index];
        }

        for (var index = 0; index < basis.Length; index++)
            basis[index] /= total;
        return first;
    }

    internal static SampleSpan[] GetSamplingSpans(BSplineCurve curve)
    {
        var weights = curve.Weights;
        var varies = false;
        for (var index = 1; index < weights.Length && !varies; index++)
            varies = weights[index] != weights[0];
        if (curve.Degree == 2 && varies)
        {
            // Native rational quadratic pieces have unit endpoint weights.
            // The Möbius map converts their samples back to the spline's original parameters.
            var spans = curve.GetBezierSpans();
            return Array.ConvertAll(spans, span => new SampleSpan(span.DomainStart, span.DomainEnd,
                Math.Sqrt(span.Weights[0]), Math.Sqrt(span.Weights[2])));
        }

        var intervals = new List<SampleSpan>();
        for (var index = curve.Degree; index < curve.ControlPoints.Length; index++)
            if (curve.Knots[index] < curve.Knots[index + 1])
                intervals.Add(new(curve.Knots[index], curve.Knots[index + 1], 1, 1));
        return [.. intervals];
    }

    internal static (double Parameter, SplineKnotSide Side) GetAlongParameter(BSplineCurve curve,
        SampleSpan[] spans, double fraction, Span<Vector2d> gradients = default,
        CancellationToken cancellationToken = default)
    {
        gradients.Clear();
        if (fraction == 0)
            return (curve.DomainStart, SplineKnotSide.Right);
        if (fraction == 1)
            return (curve.DomainEnd, SplineKnotSide.Left);

        var sampleCount = spans.Length * SamplesPerSpan + 1;
        Span<Point2d> samples = sampleCount <= 257 ? stackalloc Point2d[sampleCount] : new Point2d[sampleCount];
        Span<double> lengths = sampleCount <= 257 ? stackalloc double[sampleCount] : new double[sampleCount];
        var start = curve.Evaluate(curve.DomainStart);
        samples[0] = new(start.X, start.Y);
        lengths[0] = 0;
        for (var index = 1; index < samples.Length; index++)
        {
            if ((index - 1) % SamplesPerSpan == 0)
                cancellationToken.ThrowIfCancellationRequested();
            var (parameter, side) = SampleAt(spans, index);
            var at = curve.Evaluate(parameter, side);
            samples[index] = new(at.X, at.Y);
            lengths[index] = lengths[index - 1] + samples[index].DistanceTo(samples[index - 1]);
        }

        var total = lengths[^1];
        if (total <= 1e-12)
            return (curve.DomainStart, SplineKnotSide.Right);

        var travel = fraction * total;
        var upper = 1;
        while (upper < lengths.Length - 1 && travel > lengths[upper])
            upper++;
        var chordLength = lengths[upper] - lengths[upper - 1];
        var weight = chordLength > 1e-300 ? Math.Clamp((travel - lengths[upper - 1]) / chordLength, 0, 1) : 0;
        var span = spans[(upper - 1) / SamplesPerSpan];
        var share = ((upper - 1) % SamplesPerSpan + weight) / SamplesPerSpan;
        if (!gradients.IsEmpty && chordLength > 1e-300)
        {
            var scale = span.SpeedAt(share) / (SamplesPerSpan * chordLength);
            AccumulateGradients(curve, spans, samples, fraction, upper, weight, scale, gradients, cancellationToken);
        }

        return (span.ParameterAt(share), share == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
    }

    private static void AccumulateGradients(BSplineCurve curve, SampleSpan[] spans, ReadOnlySpan<Point2d> samples,
        double fraction, int upper, double weight, double scale, Span<Vector2d> gradients, CancellationToken cancellationToken)
    {
        Span<double> previous = stackalloc double[curve.Degree + 1];
        Span<double> current = stackalloc double[curve.Degree + 1];
        var previousStart = ReadBasis(curve, curve.DomainStart, SplineKnotSide.Right, previous);
        for (var index = 1; index < samples.Length; index++)
        {
            if ((index - 1) % SamplesPerSpan == 0)
                cancellationToken.ThrowIfCancellationRequested();
            var (parameter, side) = SampleAt(spans, index);
            var start = ReadBasis(curve, parameter, side, current);
            var chord = samples[index].OffsetFrom(samples[index - 1]);
            var length = chord.Length;
            if (length > 0)
            {
                var influence = fraction - (index < upper ? 1 : index == upper ? weight : 0);
                var term = new Vector2d(chord.X / length, chord.Y / length) * (influence * scale);
                for (var offset = 0; offset < current.Length; offset++)
                {
                    gradients[(start + offset) % gradients.Length] += term * current[offset];
                    gradients[(previousStart + offset) % gradients.Length] -= term * previous[offset];
                }
            }

            current.CopyTo(previous);
            previousStart = start;
        }
    }

    private static (double Parameter, SplineKnotSide Side) SampleAt(SampleSpan[] spans, int index)
    {
        var step = (index - 1) % SamplesPerSpan + 1;
        var span = spans[(index - 1) / SamplesPerSpan];
        return (span.ParameterAt(step / (double)SamplesPerSpan),
            step == SamplesPerSpan ? SplineKnotSide.Left : SplineKnotSide.Right);
    }

    internal readonly record struct SampleSpan(double Start, double End, double StartWeightRoot, double EndWeightRoot)
    {
        public double ParameterAt(double share)
        {
            if (share == 0)
                return Start;
            if (share == 1)
                return End;

            var numerator = share * StartWeightRoot;
            var local = numerator / (numerator + (1 - share) * EndWeightRoot);
            return Math.Clamp(Start + (End - Start) * local, Start, End);
        }

        public double SpeedAt(double share)
        {
            var scale = share * StartWeightRoot + (1 - share) * EndWeightRoot;
            return (End - Start) * (StartWeightRoot / scale) * (EndWeightRoot / scale);
        }
    }
}
