// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Space and embed in SolidCore's geom/spline_space.rs.

using ProjectiveControl = TedToolkit.Geometry.HomogeneousBSplineCurve.ProjectiveControl;

namespace TedToolkit.Geometry;

/// <summary>A finite clamped B-spline space independent of its control values.</summary>
public sealed class SplineSpace
{
    /// <summary>The largest supported degree.</summary>
    public const int MaximumDegree = 16;

    /// <summary>The largest supported number of basis functions.</summary>
    public const int MaximumControlCount = 2048;

    private readonly double[] _knots;

    /// <summary>Creates a space from an expanded knot vector with clamped ends.</summary>
    /// <exception cref="ArgumentException">The degree, knot vector, or control count is invalid.</exception>
    public SplineSpace(int degree, ReadOnlySpan<double> knots)
    {
        ValidateDegree(degree);
        var count = knots.Length - degree - 1;
        if (count <= degree || count > MaximumControlCount)
            throw new ArgumentException("The knot vector must define between degree plus one and 2048 controls.", nameof(knots));
        SplineBasis.ValidateKnots(knots, degree, count, nameof(knots));
        Degree = degree;
        _knots = knots.ToArray();
    }

    /// <summary>Gets the polynomial degree.</summary>
    public int Degree { get; }

    /// <summary>Gets the expanded knots including endpoint multiplicities.</summary>
    public ReadOnlySpan<double> Knots => _knots;

    /// <summary>Gets the number of basis functions and control values.</summary>
    public int ControlCount => _knots.Length - Degree - 1;

    /// <summary>Gets the closed parameter domain.</summary>
    public (double Start, double End) Domain => (_knots[0], _knots[^1]);

    /// <summary>Creates the space of a single Bézier polynomial of the requested degree.</summary>
    /// <exception cref="ArgumentException">The degree or parameter domain is invalid.</exception>
    public static SplineSpace Polynomial(int degree, double start, double end) => WithBreaks(degree, [start, end]);

    /// <summary>Creates a clamped space with a simple knot at each supplied interior break.</summary>
    /// <param name="degree">The polynomial degree.</param>
    /// <param name="breaks">Strictly increasing parameters, including both domain endpoints.</param>
    /// <exception cref="ArgumentException">The degree, breaks, or resulting control count is invalid.</exception>
    public static SplineSpace WithBreaks(int degree, ReadOnlySpan<double> breaks)
    {
        ValidateDegree(degree);
        if (breaks.Length < 2 || breaks.Length > MaximumControlCount - degree + 1)
            throw new ArgumentException("The breaks must include both endpoints and fit the space dimension limit.", nameof(breaks));
        for (var i = 1; i < breaks.Length; i++)
            if (!(breaks[i - 1] < breaks[i]))
                throw new ArgumentException("The breaks must increase strictly.", nameof(breaks));

        var knots = new double[breaks.Length + 2 * degree];
        knots.AsSpan(0, degree).Fill(breaks[0]);
        breaks.CopyTo(knots.AsSpan(degree));
        knots.AsSpan(knots.Length - degree).Fill(breaks[^1]);
        return new(degree, knots);
    }

    /// <summary>Adds distinct simple breaks in the open domain, retaining existing multiplicities.</summary>
    /// <exception cref="ArgumentException">The break count or resulting control count exceeds the dimension limit.</exception>
    public SplineSpace Refine(ReadOnlySpan<double> breaks)
    {
        if (breaks.Length > MaximumControlCount)
            throw new ArgumentException("The break count exceeds the space dimension limit.", nameof(breaks));
        var (start, end) = Domain;
        var added = new SortedSet<double>();
        foreach (var knot in breaks)
            if (knot > start && knot < end && Knots.BinarySearch(knot) < 0)
                added.Add(knot);
        if (added.Count == 0)
            return this;
        if (ControlCount + added.Count > MaximumControlCount)
            throw new ArgumentException("The refined space would exceed the dimension limit.", nameof(breaks));
        var knots = new double[_knots.Length + added.Count];
        Knots.CopyTo(knots);
        added.CopyTo(knots, _knots.Length);
        Array.Sort(knots);
        return new(Degree, knots);
    }

    /// <summary>Writes one derivative row of the active basis functions and returns its first global index.</summary>
    /// <param name="parameter">A finite parameter, clamped to the domain before evaluation.</param>
    /// <param name="derivativeOrder">Zero for values. Orders above the degree write zeros.</param>
    /// <param name="destination">Room for degree plus one entries.</param>
    /// <param name="side">The side used at an interior knot. Either endpoint uses its in-domain limit.</param>
    /// <exception cref="ArgumentException">A parameter, derivative order, destination, or knot side is invalid.</exception>
    /// <exception cref="ArithmeticException">A basis derivative exceeds the finite range.</exception>
    public int EvaluateBasis(double parameter, int derivativeOrder, Span<double> destination, SplineKnotSide side = SplineKnotSide.Right)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(derivativeOrder);
        if (!double.IsFinite(parameter))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (side is not (SplineKnotSide.Right or SplineKnotSide.Left))
            throw new ArgumentOutOfRangeException(nameof(side));
        var width = Degree + 1;
        if (destination.Length < width)
            throw new ArgumentException("Provide room for one full active basis row.", nameof(destination));

        parameter = Math.Clamp(parameter, _knots[0], _knots[^1]);
        var span = SplineBasis.FindSpan(_knots, Degree, parameter, side);
        if (derivativeOrder > Degree)
        {
            destination[..width].Clear();
            return span - Degree;
        }
        Span<ScaledNumber> series = stackalloc ScaledNumber[(derivativeOrder + 1) * width];
        SplineBasis.EvaluateTaylor(_knots, Degree, span, parameter, derivativeOrder, series);
        var factorial = ScaledNumber.From(1);
        for (var i = 2; i <= derivativeOrder; i++)
            factorial = factorial.Multiply(ScaledNumber.From(i));
        var row = series[(derivativeOrder * width)..];
        for (var i = 0; i < width; i++)
            destination[i] = SplineBasis.ToFiniteFunctionValue(row[i].Multiply(factorial));
        return span - Degree;
    }

    /// <summary>Evaluates a scalar spline or its specified derivative with clamped parameter evaluation.</summary>
    /// <exception cref="ArgumentException">The control count, parameter, or derivative order is invalid.</exception>
    /// <exception cref="ArithmeticException">The active values or result are nonfinite.</exception>
    public double Evaluate(ReadOnlySpan<double> controls, double parameter, int derivativeOrder = 0,
        SplineKnotSide side = SplineKnotSide.Right)
    {
        ValidateCount(controls.Length);
        Span<double> basis = stackalloc double[Degree + 1];
        var first = EvaluateBasis(parameter, derivativeOrder, basis, side);
        var result = 0d;
        for (var i = 0; i < basis.Length; i++)
            result += controls[first + i] * basis[i];
        return double.IsFinite(result) ? result : throw new ArithmeticException("The scalar spline result is nonfinite.");
    }

    /// <summary>Evaluates four independent spline components without projecting homogeneous coordinates.</summary>
    /// <exception cref="ArgumentException">The control count, parameter, or derivative order is invalid.</exception>
    /// <exception cref="ArithmeticException">The active values or result are nonfinite.</exception>
    public HomogeneousPoint3d Evaluate(ReadOnlySpan<HomogeneousPoint3d> controls, double parameter, int derivativeOrder = 0,
        SplineKnotSide side = SplineKnotSide.Right)
    {
        ValidateCount(controls.Length);
        Span<double> basis = stackalloc double[Degree + 1];
        var first = EvaluateBasis(parameter, derivativeOrder, basis, side);
        var result = default(HomogeneousPoint3d);
        for (var i = 0; i < basis.Length; i++)
            result = AddScaled(result, controls[first + i], basis[i]);
        ValidateFinite(result);
        return result;
    }

    /// <summary>Evaluates a raw tensor-product control net or one of its mixed partials.</summary>
    /// <param name="along">The space on the first axis.</param>
    /// <param name="across">The space on the second axis.</param>
    /// <param name="controls">A rectangular net with the second index changing fastest.</param>
    /// <param name="u">The first parameter, clamped to its domain.</param>
    /// <param name="v">The second parameter, clamped to its domain.</param>
    /// <param name="derivativeU">The derivative order in the first parameter.</param>
    /// <param name="derivativeV">The derivative order in the second parameter.</param>
    /// <exception cref="ArgumentException">The control count, parameters, or derivative orders are invalid.</exception>
    /// <exception cref="ArithmeticException">An active coefficient or evaluated component is nonfinite.</exception>
    public static HomogeneousPoint3d EvaluateTensor(SplineSpace along, SplineSpace across,
        ReadOnlySpan<HomogeneousPoint3d> controls, double u, double v, int derivativeU = 0, int derivativeV = 0)
    {
        ArgumentNullException.ThrowIfNull(along);
        ArgumentNullException.ThrowIfNull(across);
        if (controls.Length != along.ControlCount * across.ControlCount)
            throw new ArgumentException("Supply one control per pair of basis functions.", nameof(controls));

        Span<double> nu = stackalloc double[along.Degree + 1];
        Span<double> nv = stackalloc double[across.Degree + 1];
        var firstU = along.EvaluateBasis(u, derivativeU, nu);
        var firstV = across.EvaluateBasis(v, derivativeV, nv);
        var result = default(HomogeneousPoint3d);
        for (var i = 0; i < nu.Length; i++)
        for (var j = 0; j < nv.Length; j++)
            result = AddScaled(result, controls[(firstU + i) * across.ControlCount + firstV + j], nu[i] * nv[j]);
        ValidateFinite(result);
        return result;
    }

    /// <summary>Embeds raw control values exactly into a containing space on the same domain.</summary>
    /// <remarks>Degree elevation applies to a single Bézier piece. Insertion uses the separate knot differences.</remarks>
    /// <exception cref="ArgumentException">The control count is incorrect or the target does not contain the source.</exception>
    /// <exception cref="NotSupportedException">The request raises the degree of a space with multiple pieces.</exception>
    /// <exception cref="ArithmeticException">A control or resulting coefficient is nonfinite.</exception>
    public HomogeneousPoint3d[] Embed(ReadOnlySpan<HomogeneousPoint3d> controls, SplineSpace target)
    {
        ArgumentNullException.ThrowIfNull(target);
        ValidateCount(controls.Length);
        if (Domain != target.Domain || Degree > target.Degree)
            throw new ArgumentException("The target must have the same domain and at least the source degree.", nameof(target));
        if (Degree < target.Degree && ControlCount != Degree + 1)
            throw new NotSupportedException("Degree elevation requires a single Bézier source piece.");
        foreach (var control in controls)
            ValidateFinite(control);

        var points = controls.ToArray();
        var knots = _knots;
        if (Degree < target.Degree)
        {
            var (start, end) = Domain;
            knots = Polynomial(target.Degree, start, end)._knots;
            var source = Array.ConvertAll(points, ProjectiveControl.From);
            var elevated = new ProjectiveControl[target.Degree + 1];
            SplineDegreeElevation.ElevateSection(_knots, source, knots, elevated, new ProjectiveControl[Degree + 1],
                new ProjectiveControl[Degree], new ProjectiveControl[elevated.Length]);
            points = Array.ConvertAll(elevated, static p => p.ToPoint());
        }

        var insertions = new List<double>();
        var index = 0;
        foreach (var knot in target.Knots)
        {
            if (index < knots.Length && knots[index] == knot)
                index++;
            else
                insertions.Add(knot);
        }
        if (index != knots.Length)
            throw new ArgumentException("The target must contain the source knot multiplicities.", nameof(target));
        if (insertions.Count == 0)
            return points;

        var result = new HomogeneousPoint3d[target.ControlCount];
        SplineKnots.RefineCurve(knots, target.Degree, insertions.ToArray(),
            new HomogeneousBSplineCurve.HomogeneousRefinementControls(points, result));
        return result;
    }

    internal static HomogeneousPoint3d AddScaled(HomogeneousPoint3d sum, HomogeneousPoint3d value, double factor) =>
        new(sum.Numerator.Add(value.Numerator.Scale(factor)), sum.Weight + factor * value.Weight);

    internal static void ValidateFinite(HomogeneousPoint3d value)
    {
        if (!value.Numerator.IsFinite || !double.IsFinite(value.Weight))
            throw new ArithmeticException("A spline coefficient exceeds the finite range.");
    }

    private void ValidateCount(int count)
    {
        if (count != ControlCount)
            throw new ArgumentException("Provide one control value per basis function.", "controls");
    }

    private static void ValidateDegree(int degree)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(degree, 1);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(degree, MaximumDegree);
    }
}
