// Adapts the scalar B-spline fillet law in SolidCore's blend/fillet_executive/p1.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A polynomial or rational B-spline radius law along an edge with optional zero endpoints.</summary>
public sealed class SplineRadiusLaw
{
    private readonly BSplineCurve _curve;
    private readonly double[] _corners;

    /// <summary>Creates a radius law and copies the controls, knots, and weights.</summary>
    /// <param name="degree">The polynomial degree, at least one and less than the control count.</param>
    /// <param name="controlRadii">Finite control radii greater than 1e-12. Either endpoint may equal zero.</param>
    /// <param name="knots">The expanded knot vector with clamped ends and interior multiplicity at most the degree.</param>
    /// <param name="weights">One positive finite weight per radius, or empty for a polynomial law.</param>
    /// <remarks>The knot domain is mapped to the full edge interval, preserving the relative span lengths.</remarks>
    /// <exception cref="ArgumentException">A degree, control radius, knot, or weight is invalid.</exception>
    /// <exception cref="ArithmeticException">The normalized knots or weights exceed double-precision resolution.</exception>
    public SplineRadiusLaw(int degree, ReadOnlySpan<double> controlRadii, ReadOnlySpan<double> knots, ReadOnlySpan<double> weights = default)
    {
        var controls = new Point3d[controlRadii.Length];
        var minimum = double.PositiveInfinity;
        var maximum = 0d;
        for (var i = 0; i < controlRadii.Length; i++)
        {
            var radius = controlRadii[i];
            var endpoint = i == 0 || i == controlRadii.Length - 1;
            if (!(endpoint && radius == 0) && !(radius > 1e-12 && double.IsFinite(radius)))
                throw new ArgumentOutOfRangeException(nameof(controlRadii), "Only an endpoint control radius may be zero.");
            controls[i] = new(radius, 0, 0);
            if (radius > 0)
                minimum = Math.Min(minimum, radius);
            maximum = Math.Max(maximum, radius);
        }

        var curve = new BSplineCurve(degree, controls, knots, weights);
        if (maximum == 0)
            throw new ArgumentException("At least one control radius must be positive.", nameof(controlRadii));
        if (knots[..(degree + 1)].IndexOfAnyExcept(knots[degree]) >= 0 ||
            knots[^(degree + 1)..].IndexOfAnyExcept(knots[^(degree + 1)]) >= 0)
            throw new ArgumentException("Both endpoints must be clamped.", nameof(knots));
        _curve = curve.Reparameterize(new(0, 1));
        _corners = ReadCorners(_curve);
        MinimumPositive = minimum;
        Maximum = maximum;

        // Carry the scalar numerator and denominator as two coordinates of a polynomial spline.
        // This uses the existing knot refinement and end-span continuation for both at once.
        var scale = 1d;
        if (!weights.IsEmpty)
        {
            scale = weights[0];
            foreach (var weight in weights[1..])
                scale = Math.Max(scale, weight);
        }
        for (var i = 0; i < controls.Length; i++)
        {
            var weight = weights.IsEmpty ? 1 : weights[i] / scale;
            var numerator = controls[i].X * weight;
            if (!(weight > 0) || (numerator == 0 && controls[i].X > 0))
                throw new ArithmeticException("The projective radius weights exceed the finite range.");
            controls[i] = new(numerator, weight, 0);
        }
        ProjectiveCurve = new(degree, controls, _curve.Knots);
    }

    /// <summary>Gets the radius at the start of the edge.</summary>
    public double Start => _curve.ControlPoints[0].X;

    /// <summary>Gets the radius at the end of the edge.</summary>
    public double End => _curve.ControlPoints[^1].X;

    /// <summary>Gets the normalized interior stations where the radius derivative jumps.</summary>
    public ReadOnlySpan<double> CornerFractions => _corners;

    /// <summary>Reverses the edge traversal, so the returned law evaluates at <c>1 - fraction</c> of this law.</summary>
    public SplineRadiusLaw Reverse()
    {
        var reversed = _curve.Reverse();
        var radii = new double[reversed.ControlPoints.Length];
        for (var i = 0; i < radii.Length; i++)
            radii[i] = reversed.ControlPoints[i].X;
        return new(reversed.Degree, radii, reversed.Knots, reversed.Weights);
    }

    internal double MinimumPositive { get; }
    internal double Maximum { get; }
    internal BSplineCurve ProjectiveCurve { get; }

    /// <summary>Evaluates the radius and its derivative with respect to normalized edge position.</summary>
    /// <param name="fraction">The edge fraction in [0, 1].</param>
    /// <exception cref="ArgumentOutOfRangeException">The fraction lies outside the closed interval or is nonfinite.</exception>
    /// <exception cref="ArithmeticException">A result is outside the finite range.</exception>
    public (double Radius, double Derivative) EvaluateWithDerivative(double fraction) =>
        EvaluateWithDerivative(fraction, SplineKnotSide.Right);

    /// <summary>Evaluates the radius and the one-sided derivative at an interior station.</summary>
    /// <param name="fraction">The edge fraction in [0, 1].</param>
    /// <param name="side">The chosen side at an interior knot. Endpoints use their in-domain side.</param>
    /// <exception cref="ArgumentOutOfRangeException">The fraction or the side is invalid.</exception>
    /// <exception cref="ArithmeticException">A result is outside the finite range.</exception>
    public (double Radius, double Derivative) EvaluateWithDerivative(double fraction, SplineKnotSide side)
    {
        var (point, derivative) = _curve.EvaluateWithDerivative(fraction, side);
        return (point.X, derivative.X);
    }

    internal RoundedInterval EncloseRadius(double fraction)
    {
        var degree = _curve.Degree;
        var knots = _curve.Knots;
        var span = SplineBasis.FindSpan(knots, degree, fraction);
        var radii = _curve.ControlPoints.Slice(span - degree, degree + 1);
        var weights = _curve.Weights;
        var activeWeights = weights.IsEmpty ? weights : weights.Slice(span - degree, degree + 1);
        var scale = 1d;
        if (!activeWeights.IsEmpty)
        {
            scale = activeWeights[0];
            foreach (var weight in activeWeights[1..])
                scale = Math.Max(scale, weight);
        }
        Span<RoundedInterval> numerator = stackalloc RoundedInterval[degree + 1];
        Span<RoundedInterval> denominator = stackalloc RoundedInterval[degree + 1];
        for (var i = 0; i <= degree; i++)
        {
            denominator[i] = activeWeights.IsEmpty ? 1 : ((RoundedInterval)activeWeights[i]).TightDivide(scale);
            numerator[i] = ((RoundedInterval)radii[i].X).TightMultiply(denominator[i]);
        }
        for (var level = 1; level <= degree; level++)
            for (var i = degree; i >= level; i--)
            {
                var j = span - degree + i;
                var left = (RoundedInterval)knots[j];
                var t = ((RoundedInterval)fraction).TightSubtract(left).TightDivide(
                    ((RoundedInterval)knots[j + degree - level + 1]).TightSubtract(left));
                numerator[i] = RoundedInterval.InterpolateConvex(numerator[i - 1], numerator[i], t);
                denominator[i] = RoundedInterval.InterpolateConvex(denominator[i - 1], denominator[i], t);
            }
        return numerator[degree].TightDivide(denominator[degree]);
    }

    private static double[] ReadCorners(BSplineCurve curve)
    {
        var corners = new List<double>();
        var knots = curve.Knots;
        var degree = curve.Degree;
        for (var i = degree + 1; i < curve.ControlPoints.Length;)
        {
            var first = i++;
            var knot = knots[first];
            while (knots[i] == knot)
                i++;
            if (i - first != degree)
                continue;
            var before = curve.EvaluateWithDerivative(knot, SplineKnotSide.Left).Derivative.X;
            var after = curve.EvaluateWithDerivative(knot, SplineKnotSide.Right).Derivative.X;
            var roundoff = 1e-12 + 1e-12 * Math.Abs(before) + 1e-12 * Math.Abs(after);
            if (Math.Abs(before - after) > roundoff)
                corners.Add(knot);
        }
        return corners.ToArray();
    }

    internal RadiusLawStation[]? ReadLinearStations()
    {
        var curve = ProjectiveCurve;
        var degree = curve.Degree;
        var stations = new List<RadiusLawStation> { new(0, Start) };
        var knots = curve.Knots;
        for (var i = degree; i < curve.ControlPoints.Length; i++)
        {
            var a = knots[i];
            var b = knots[i + 1];
            if (!(a < b))
                continue;
            var segment = curve.Extract(new(a, b));
            var controls = segment.ControlPoints;
            var first = controls[0].X / controls[0].Y;
            var last = controls[^1].X / controls[^1].Y;
            var epsilon = 64 * (Math.BitIncrement(1) - 1) * Math.Max(first, last);
            // Compare the degree-elevated numerator with the product of the
            // denominator and the affine law across this knot interval.
            for (var j = 1; j <= degree; j++)
            {
                var t = j / (degree + 1d);
                var next = controls[j];
                var previous = controls[j - 1];
                var residual = (1 - t) * (next.X - first * next.Y) + t * (previous.X - last * previous.Y);
                var weight = (1 - t) * next.Y + t * previous.Y;
                if (!(Math.Abs(residual) <= epsilon * weight))
                    return null;
            }
            stations.Add(new(b, b == 1 ? End : last));
        }
        return stations.ToArray();
    }
}
