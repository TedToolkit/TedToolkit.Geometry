// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts create_canonical and ExpandedKnots in SolidCore's nurbs/b_spline_curve/p1.rs
// and nurbs/b_spline_surface/p1.rs. See NOTICE.

namespace TedToolkit.Geometry.Convert;

/// <summary>A view of spline knots and their multiplicities before expansion.</summary>
public readonly ref struct SplineKnotRuns
{
    /// <summary>Associates each knot with a nonnegative multiplicity.</summary>
    /// <param name="knots">The knots in nondecreasing order. A zero multiplicity omits that knot.</param>
    /// <param name="multiplicities">The multiplicity of each knot.</param>
    /// <exception cref="ArgumentException">The multiplicity count differs from the knot count.</exception>
    public SplineKnotRuns(ReadOnlySpan<double> knots, ReadOnlySpan<int> multiplicities)
    {
        if (knots.Length != multiplicities.Length)
            throw new ArgumentException("Supply one multiplicity per knot.", nameof(multiplicities));
        Knots = knots;
        Multiplicities = multiplicities;
    }

    /// <summary>Gets the supplied knot values in order.</summary>
    public ReadOnlySpan<double> Knots { get; }

    /// <summary>Gets the number of times each knot occurs in the expansion.</summary>
    public ReadOnlySpan<int> Multiplicities { get; }

    /// <summary>Gets the total expanded knot count without allocating the expansion.</summary>
    /// <exception cref="ArgumentException">A multiplicity is negative.</exception>
    public long ExpandedCount
    {
        get
        {
            var count = 0L;
            foreach (var multiplicity in Multiplicities)
            {
                if (multiplicity < 0)
                    throw new ArgumentException("Knot multiplicities must be nonnegative.", nameof(Multiplicities));
                count += multiplicity;
            }
            return count;
        }
    }

    internal double At(long index)
    {
        for (var i = 0; i < Knots.Length && index >= 0; i++)
        {
            index -= Multiplicities[i];
            if (index < 0)
                return Knots[i];
        }
        throw new ArgumentException("The expanded knot index is outside the supplied runs.");
    }

    internal double[] ExpandPrefix(long count)
    {
        if (count > ExpandedCount || count > Array.MaxLength)
            throw new ArgumentException("The knot runs cannot supply the required expanded knot count.");
        var result = new double[(int)count];
        var used = 0;
        for (var i = 0; i < Knots.Length && used < result.Length; i++)
        {
            var copies = Math.Min(Multiplicities[i], result.Length - used);
            result.AsSpan(used, copies).Fill(Knots[i]);
            used += copies;
        }
        return result;
    }
}

/// <summary>Builds clamped spline geometry from Euclidean controls and knot multiplicities.</summary>
public static class CanonicalSplineConverter
{
    private const double UnitWeightTolerance = 1e-12;

    /// <summary>Constructs a clamped spatial curve from canonical spline data.</summary>
    /// <param name="degree">The degree, from one through seventeen.</param>
    /// <param name="controlPoints">The finite Euclidean controls in parameter order.</param>
    /// <param name="knots">The knot runs. The control count bounds how many knots are materialized.</param>
    /// <param name="trim">The optional trim interval. Defaults to the natural bounds of the expanded runs.</param>
    /// <param name="weights">One weight per control or an empty span for a polynomial spline.</param>
    /// <returns>The spline with its bounds clamped and excess knot multiplicities corrected.</returns>
    /// <exception cref="ArgumentException">The basis, controls, weights, or trim interval are invalid.</exception>
    /// <exception cref="ArithmeticException">The clamped geometry cannot be represented.</exception>
    public static BSplineCurve CreateCurve(int degree, ReadOnlySpan<Point3d> controlPoints, SplineKnotRuns knots,
        ParameterInterval? trim = null, ReadOnlySpan<double> weights = default)
    {
        var (expanded, bounds) = ReadCurveAxis(degree, controlPoints.Length, knots, trim);
        return IgesSplineConverter.ImportCurve(degree, controlPoints, expanded, bounds, weights);
    }

    /// <summary>Constructs a clamped planar curve from canonical spline data.</summary>
    /// <inheritdoc cref="CreateCurve" path="/param|/returns|/exception"/>
    public static ICurve2d CreateCurve2d(int degree, ReadOnlySpan<Point2d> controlPoints, SplineKnotRuns knots,
        ParameterInterval? trim = null, ReadOnlySpan<double> weights = default)
    {
        var (expanded, bounds) = ReadCurveAxis(degree, controlPoints.Length, knots, trim);
        return IgesSplineConverter.ImportCurve2d(degree, controlPoints, expanded, bounds, weights);
    }

    /// <summary>Constructs a clamped surface from canonical spline data.</summary>
    /// <param name="degreeU">The U degree, from one through seventeen.</param>
    /// <param name="degreeV">The V degree, from one through seventeen.</param>
    /// <param name="controlPoints">The finite Euclidean controls in U-major order, with V varying fastest.</param>
    /// <param name="knotsU">The U knot runs, which determine the number of control rows.</param>
    /// <param name="knotsV">The V knot runs, which determine the length of each control row.</param>
    /// <param name="domain">The optional authored domain. Null uses the active bounds of both knot vectors.</param>
    /// <param name="weights">One weight per control or an empty span. Weights within 1e-12 of one in the
    /// whole grid are stored as polynomial controls.</param>
    /// <returns>The surface with both axes clamped and excess knot multiplicities corrected.</returns>
    /// <exception cref="ArgumentException">The basis, controls, weights, or domain are invalid.</exception>
    /// <exception cref="ArithmeticException">The clamped geometry cannot be represented.</exception>
    public static BSplineSurface CreateSurface(int degreeU, int degreeV, ReadOnlySpan<Point3d> controlPoints,
        SplineKnotRuns knotsU, SplineKnotRuns knotsV, Bounds2d? domain = null, ReadOnlySpan<double> weights = default)
    {
        ValidateDegree(degreeU, nameof(degreeU));
        ValidateDegree(degreeV, nameof(degreeV));
        var countU = knotsU.ExpandedCount - degreeU - 1;
        var countV = knotsV.ExpandedCount - degreeV - 1;
        if (countU <= degreeU || countV <= degreeV || countU > controlPoints.Length || countV > controlPoints.Length ||
            countU * countV != controlPoints.Length)
            throw new ArgumentException("The control grid dimensions must match the expanded knots.", nameof(controlPoints));
        if (!weights.IsEmpty && weights.Length != controlPoints.Length)
            throw new ArgumentException("Supply one weight per control.", nameof(weights));
        var useWeights = false;
        foreach (var weight in weights)
        {
            if (!double.IsFinite(weight))
                throw new ArgumentException("Weights must be finite.", nameof(weights));
            useWeights |= Math.Abs(weight - 1) > UnitWeightTolerance;
        }

        var u = knotsU.ExpandPrefix(knotsU.ExpandedCount);
        var v = knotsV.ExpandPrefix(knotsV.ExpandedCount);
        var boundsU = domain is { } trimU ? (trimU.Min.X, trimU.Max.X) : (u[degreeU], u[(int)countU]);
        var boundsV = domain is { } trimV ? (trimV.Min.Y, trimV.Max.Y) : (v[degreeV], v[(int)countV]);
        return IgesSplineConverter.ImportSurface(degreeU, degreeV, (int)countU, (int)countV, controlPoints,
            u, v, boundsU, boundsV, useWeights ? weights : []);
    }

    private static (double[] Knots, (double Start, double End) Bounds) ReadCurveAxis(int degree, int controlCount,
        SplineKnotRuns knots, ParameterInterval? trim)
    {
        ValidateDegree(degree, nameof(degree));
        if (controlCount <= degree)
            throw new ArgumentException("The spline has too few controls for the degree.", "controlPoints");
        var expected = (long)controlCount + degree + 1;
        var expanded = knots.ExpandPrefix(expected);
        var bounds = trim is { } interval ? (interval.Min, interval.Max)
            : (knots.At(degree), knots.At(knots.ExpandedCount - degree - 1));
        return (expanded, bounds);
    }

    private static void ValidateDegree(int degree, string name)
    {
        if (degree is < 1 or > IgesSplineConverter.MaximumDegree)
            throw new ArgumentOutOfRangeException(name);
    }
}
