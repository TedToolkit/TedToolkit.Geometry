namespace TedToolkit.Geometry;

/// <summary>A cubic B-spline radius law with a continuous first derivative and optional zero endpoints.</summary>
public sealed class CubicBSplineRadiusLaw
{
    private readonly BSplineCurve _curve;
    private readonly RadiusBezierSpan[] _bezierSpans;

    /// <summary>Creates a radius law and copies the control radii and knots.</summary>
    /// <param name="controlRadii">At least four finite control radii greater than 1e-12. Either endpoint may equal zero.</param>
    /// <param name="knots">The expanded cubic knot vector. Endpoints each occur four times and interior knots at most twice.</param>
    /// <remarks>The knot domain is mapped to the full edge interval, preserving the relative span lengths.</remarks>
    /// <exception cref="ArgumentException">The controls or knot vector are invalid.</exception>
    /// <exception cref="ArithmeticException">The normalized knots or radius rate exceed double-precision resolution.</exception>
    public CubicBSplineRadiusLaw(ReadOnlySpan<double> controlRadii, ReadOnlySpan<double> knots)
    {
        if (controlRadii.Length < 4)
            throw new ArgumentException("A cubic law needs at least four control radii.", nameof(controlRadii));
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
                minimum = Math.Min(radius, minimum);
            maximum = Math.Max(radius, maximum);
        }

        var curve = new BSplineCurve(3, controls, knots);
        if (knots[..4].IndexOfAnyExcept(knots[3]) >= 0 || knots[^4..].IndexOfAnyExcept(knots[^4]) >= 0)
            throw new ArgumentException("Both endpoints must be clamped.", nameof(knots));
        var interior = knots[4..^4];
        for (var i = 2; i < interior.Length; i++)
            if (interior[i] == interior[i - 2])
                throw new ArgumentException("An interior knot can occur at most twice.", nameof(knots));
        _curve = curve.Reparameterize(new(0, 1));
        _bezierSpans = RefineSpans(_curve);
        MinimumPositive = minimum;
        Maximum = maximum;
    }

    /// <summary>Gets the radius at the start of the edge.</summary>
    public double Start => _curve.ControlPoints[0].X;

    /// <summary>Gets the radius at the end of the edge.</summary>
    public double End => _curve.ControlPoints[^1].X;

    internal double MinimumPositive { get; }
    internal double Maximum { get; }
    internal ReadOnlySpan<RadiusBezierSpan> BezierSpans => _bezierSpans;

    /// <summary>Evaluates the radius and its derivative with respect to normalized edge position.</summary>
    /// <param name="fraction">The fraction of the edge length in the closed interval [0, 1].</param>
    /// <exception cref="ArgumentOutOfRangeException">The fraction lies outside the closed interval or is nonfinite.</exception>
    /// <exception cref="ArithmeticException">A result is outside the finite range.</exception>
    public (double Radius, double Derivative) EvaluateWithDerivative(double fraction)
    {
        var (point, derivative) = _curve.EvaluateWithDerivative(fraction);
        return (point.X, derivative.X);
    }

    private static RadiusBezierSpan[] RefineSpans(BSplineCurve radiusCurve)
    {
        var insertions = new List<double>();
        var rateInsertions = new List<double>();
        var knots = radiusCurve.Knots;
        for (var i = 4; i < knots.Length - 4;)
        {
            var index = i++;
            if (knots[index] == knots[i])
                i++;
            for (var copies = i - index; copies < 3; copies++)
            {
                if (copies < 2)
                    rateInsertions.Add(knots[index]);
                insertions.Add(knots[index]);
            }
        }
        // Differentiate before knot insertion. Differencing refined radii on a
        // very short span would amplify the rounding in its almost equal controls.
        var radii = radiusCurve.ControlPoints;
        var derivatives = new Point3d[radii.Length - 1];
        for (var i = 0; i < derivatives.Length; i++)
        {
            var rate = 3 * ((radii[i + 1].X - radii[i].X) / (knots[i + 4] - knots[i + 1]));
            if (!double.IsFinite(rate))
                throw new ArithmeticException("The normalized radius rate exceeds the finite range.");
            derivatives[i] = new(rate, 0, 0);
        }
        var rateCurve = new BSplineCurve(2, derivatives, knots[1..^1]).InsertKnots(rateInsertions.ToArray());
        var rates = rateCurve.ControlPoints;
        var bezier = radiusCurve.InsertKnots(insertions.ToArray());
        var controls = bezier.ControlPoints;
        var spans = new RadiusBezierSpan[(controls.Length - 1) / 3];
        for (var i = 0; i < spans.Length; i++)
        {
            var j = 3 * i;
            var k = 2 * i;
            spans[i] = new(bezier.Knots[j + 3], bezier.Knots[j + 4],
                new(controls[j].X, controls[j + 1].X, controls[j + 2].X, controls[j + 3].X),
                (rates[k].X, rates[k + 1].X, rates[k + 2].X));
        }
        return spans;
    }
}

internal readonly record struct RadiusBezierSpan(double Start, double End, CubicRadiusLaw Law,
    (double Start, double Middle, double End) Derivative)
{
    internal RadiusBezierSpan(CubicRadiusLaw law) : this(0, 1, law, (3 * (law.FirstControl - law.Start),
        3 * (law.SecondControl - law.FirstControl), 3 * (law.End - law.SecondControl))) { }
}
