namespace TedToolkit.Geometry.Sketch;

internal static class SketchConicGeometry
{
    private const int AlongSamples = 64;

    internal static double Weight(double rho) => rho / (1 - rho);

    internal static BSplineCurve Create(Vector2d apex, Vector2d end, double weight, Vector2d start = default) =>
        new(2, [new(start.X, start.Y, 0), new(start.X + apex.X, start.Y + apex.Y, 0),
            new(start.X + end.X, start.Y + end.Y, 0)], [0, 0, 0, 1, 1, 1], [1, weight, 1]);

    internal static Vector3d Basis(double parameter, double weight)
    {
        var u = 1 - parameter;
        var first = u * u;
        var middle = 2 * u * parameter * weight;
        var last = parameter * parameter;
        var sum = first + middle + last;
        return new(first / sum, middle / sum, last / sum);
    }

    // SolidCraft's sketch/curves.rs locates a share on 64 chords and evaluates on the exact span.
    internal static double AlongParameter(BSplineCurve curve, double weight, double fraction,
        Span<Vector2d> parameterGradients = default)
    {
        parameterGradients.Clear();
        if (fraction is 0 or 1)
            return fraction;

        Span<Point2d> samples = stackalloc Point2d[AlongSamples + 1];
        Span<double> lengths = stackalloc double[AlongSamples + 1];
        var start = curve.Evaluate(0);
        samples[0] = new(start.X, start.Y);
        lengths[0] = 0;
        for (var index = 1; index <= AlongSamples; index++)
        {
            var sample = curve.Evaluate((double)index / AlongSamples);
            samples[index] = new(sample.X, sample.Y);
            lengths[index] = lengths[index - 1] + samples[index].DistanceTo(samples[index - 1]);
        }

        var totalLength = lengths[AlongSamples];
        if (totalLength <= 1e-12)
            return 0;

        var travel = totalLength * fraction;
        var upper = 1;
        while (upper < AlongSamples && travel > lengths[upper])
            upper++;

        var chordLength = lengths[upper] - lengths[upper - 1];
        var share = chordLength > 1e-300 ? Math.Clamp((travel - lengths[upper - 1]) / chordLength, 0, 1) : 0;
        if (!parameterGradients.IsEmpty && chordLength > 1e-300)
        {
            // The parameter depends on every chord length when one of the control points moves.
            var previous = Basis(0, weight);
            for (var index = 1; index <= AlongSamples; index++)
            {
                var basis = Basis((double)index / AlongSamples, weight);
                var chord = samples[index].OffsetFrom(samples[index - 1]);
                var length = chord.Length;
                if (length > 0)
                {
                    var contribution = fraction - (index < upper ? 1 : index == upper ? share : 0);
                    var unit = new Vector2d(chord.X / length, chord.Y / length);
                    var term = unit * (contribution / (AlongSamples * chordLength));
                    parameterGradients[0] += term * (basis.X - previous.X);
                    parameterGradients[1] += term * (basis.Y - previous.Y);
                    parameterGradients[2] += term * (basis.Z - previous.Z);
                }

                previous = basis;
            }
        }

        return (upper - 1 + share) / AlongSamples;
    }
}
