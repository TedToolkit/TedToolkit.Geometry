// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmBSplineSurface::ApproximateRationalSurface and N_ApproxNurbsWithNonRatSrf,
// with derivative sampling from NL_SrfAdv.cpp and NL_CrvAdv.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const int DensePatchSubdivisions = 1_000;

    /// <summary>Approximates a rational spline surface with a polynomial bicubic B-spline.</summary>
    /// <param name="tolerance">A finite positive model-space tolerance for sampling and knot removal.</param>
    /// <returns>A clamped bicubic surface over the same active UV rectangle.</returns>
    /// <remarks>
    /// The fit inherits the source parameters and estimates sample density from second derivatives.
    /// Its error between samples is estimated. A whole degree-one axis uses a linear blend of the two
    /// approximated boundary curves. Unbalanced rational weights along that axis can produce a different
    /// parameterization of the rulings and cause larger errors at identical UV coordinates.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is not finite and positive.</exception>
    /// <exception cref="InvalidOperationException">The source has no rational weights.</exception>
    /// <exception cref="ArithmeticException">The sampling grid or fit cannot be represented.</exception>
    public BSplineSurface ApproximateAsPolynomial(double tolerance)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (_weights.Length == 0)
            throw new InvalidOperationException("Polynomial approximation requires a rational surface.");

        var source = Extract(ActiveSurfaceBounds);
        var density = Math.Pow(1 / tolerance, .34);
        if (source.DegreeV == 1 && source.ControlPointCountV == 2)
            return source.FitPolynomialRulings(density, alongU: false).SimplifyBicubicFit(tolerance);
        if (source.DegreeU == 1 && source.ControlPointCountU == 2)
            return source.FitPolynomialRulings(density, alongU: true).SimplifyBicubicFit(tolerance);
        return source.FitPolynomialPatches(density, tolerance).SimplifyBicubicFit(tolerance);
    }

    private BSplineSurface FitPolynomialPatches(double density, double tolerance)
    {
        var bounds = ActiveSurfaceBounds;
        var u = ReadSpans(_knotsU, DegreeU, bounds.U);
        var v = ReadSpans(_knotsV, DegreeV, bounds.V);
        var subdivisionsU = new int[u.Length];
        var subdivisionsV = new int[v.Length];
        for (var i = 0; i < u.Length; i++)
            for (var j = 0; j < v.Length; j++)
            {
                var rangeU = u[i].Interval;
                var rangeV = v[j].Interval;
                var model = SamplePolynomialPatch(rangeU, rangeV);
                var count = Math.Ceiling(density * Math.Max(BicubicDegree, model));
                if (count >= DensePatchSubdivisions)
                {
                    var patch = Extract(new Bounds2d(rangeU, rangeV));
                    var area = patch.MeasureControlPolygons(true).Longest
                        .Multiply(patch.MeasureControlPolygons(false).Longest);
                    var estimated = area.Divide(ScaledNumber.From(tolerance)).SquareRoot().ToDouble();
                    count = Math.Min(count, Math.Ceiling(estimated));
                }
                var subdivisions = ReadPolynomialSubdivisionCount(count);
                subdivisionsU[i] = Math.Max(subdivisionsU[i], subdivisions);
                subdivisionsV[j] = Math.Max(subdivisionsV[j], subdivisions);
            }
        EnsureSubdivisionCount(subdivisionsU, BicubicDegree);
        EnsureSubdivisionCount(subdivisionsV, BicubicDegree);
        return InterpolatePolynomialSamples(u, v, subdivisionsU, subdivisionsV, BicubicDegree, BicubicDegree);
    }

    private double SamplePolynomialPatch(ParameterInterval u, ParameterInterval v)
    {
        Span<SurfaceTaylorControl> partials = stackalloc SurfaceTaylorControl[5];
        var grid = new SurfaceDerivativeGrid(2, 2, TotalOrder: true);
        var maxUU = default(ScaledNumber);
        var maxUV = default(ScaledNumber);
        var maxVV = default(ScaledNumber);
        for (var i = 0; i <= DegreeU; i++)
            for (var j = 0; j <= DegreeV; j++)
            {
                var a = i == DegreeU ? u.Max : u.Min + i * (u.Length / DegreeU);
                var b = j == DegreeV ? v.Max : v.Min + j * (v.Length / DegreeV);
                EvaluateDerivativeGridCore(a, b, grid,
                    i == DegreeU ? SplineKnotSide.Left : SplineKnotSide.Right,
                    j == DegreeV ? SplineKnotSide.Left : SplineKnotSide.Right, [], partials);
                maxUU = MaxPolynomialPartial(maxUU, partials[grid.Index(2, 0) - 1].Coordinates.Length);
                maxUV = MaxPolynomialPartial(maxUV, partials[grid.Index(1, 1) - 1].Coordinates.Length);
                maxVV = MaxPolynomialPartial(maxVV, partials[grid.Index(0, 2) - 1].Coordinates.Length);
            }

        // The native estimator measures derivatives after mapping each patch to the unit square.
        var widthU = ScaledNumber.From(u.Length);
        var widthV = ScaledNumber.From(v.Length);
        var uu = maxUU.Multiply(widthU.Multiply(widthU));
        var uv = maxUV.Multiply(widthU.Multiply(widthV));
        var vv = maxVV.Multiply(widthV.Multiply(widthV));
        return uu.Add(vv).Multiply(ScaledNumber.From(.125))
            .Add(uv.Multiply(ScaledNumber.From(.25))).SquareRoot().ToDouble();
    }

    private BSplineSurface FitPolynomialRulings(double density, bool alongU)
    {
        var bounds = ActiveSurfaceBounds;
        var u = ReadSpans(_knotsU, DegreeU, bounds.U);
        var v = ReadSpans(_knotsV, DegreeV, bounds.V);
        var start = alongU ? CreateIsoCurveAtU(bounds.Min.X) : CreateIsoCurveAtV(bounds.Min.Y);
        var end = alongU ? CreateIsoCurveAtU(bounds.Max.X) : CreateIsoCurveAtV(bounds.Max.Y);
        var spans = alongU ? v : u;
        var counts = new int[spans.Length];
        for (var i = 0; i < counts.Length; i++)
        {
            var interval = spans[i].Interval;
            var startMagnitude = SamplePolynomialBoundary(start, interval);
            var endMagnitude = SamplePolynomialBoundary(end, interval);
            var growth = Math.Sqrt(.125 * Math.Max(startMagnitude, endMagnitude));
            counts[i] = ReadPolynomialSubdivisionCount(Math.Ceiling(density * Math.Max(BicubicDegree, growth)));
        }
        EnsureSubdivisionCount(counts, BicubicDegree);
        var fitted = alongU
            ? InterpolatePolynomialSamples(u, v, [1], counts, 1, BicubicDegree)
            : InterpolatePolynomialSamples(u, v, counts, [1], BicubicDegree, 1);
        return alongU ? fitted.ElevateDegreeU(BicubicDegree) : fitted.ElevateDegreeV(BicubicDegree);
    }

    private static double SamplePolynomialBoundary(BSplineCurve curve, ParameterInterval interval)
    {
        var segment = curve.Extract(interval).Reparameterize(new(0, 1));
        Span<Vector3d> derivatives = stackalloc Vector3d[2];
        var maximum = 0d;
        for (var i = 0; i <= curve.Degree; i++)
        {
            segment.EvaluateDerivatives(i / (double)curve.Degree, derivatives,
                i == curve.Degree ? SplineKnotSide.Left : SplineKnotSide.Right);
            maximum = Math.Max(maximum, derivatives[1].Length);
        }
        return maximum;
    }

    private BSplineSurface InterpolatePolynomialSamples(
        ReadOnlySpan<(ParameterInterval Interval, int Span)> u, ReadOnlySpan<(ParameterInterval Interval, int Span)> v,
        int[] subdivisionsU, int[] subdivisionsV, int degreeU, int degreeV)
    {
        var countU = 1L;
        var countV = 1L;
        foreach (var count in subdivisionsU)
            countU += count;
        foreach (var count in subdivisionsV)
            countV += count;
        if (countU > Array.MaxLength || countV > Array.MaxLength || countU * countV > Array.MaxLength)
            throw new ArithmeticException("The polynomial approximation grid exceeds the supported size.");
        var sitesU = BuildSubdivisionSites(u, subdivisionsU);
        var sitesV = BuildSubdivisionSites(v, subdivisionsV);
        var points = new Point3d[(int)(countU * countV)];
        for (var i = 0; i < sitesU.Length; i++)
            for (var j = 0; j < sitesV.Length; j++)
                points[i * sitesV.Length + j] = Evaluate(sitesU[i], sitesV[j]);
        return InterpolateGrid(points, sitesU, sitesV, degreeU, degreeV);
    }

    private static ScaledNumber MaxPolynomialPartial(ScaledNumber first, ScaledNumber second) =>
        second.Significand > 0 && !second.MagnitudeWithin(first) ? second : first;

    private static int ReadPolynomialSubdivisionCount(double count)
    {
        if (!double.IsFinite(count) || count >= Array.MaxLength)
            throw new ArithmeticException("The polynomial subdivision count exceeds the supported size.");
        return Math.Max(1, (int)count);
    }
}
