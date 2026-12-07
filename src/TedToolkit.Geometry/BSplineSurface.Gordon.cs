// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_CreateGordonSrf and N_MakeSrfsCompatibleUV in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Selects the degrees and parameterization for a prepared Gordon curve network.</summary>
/// <param name="LoftDegreeU">The degree for the loft advancing through the V-directed curves.</param>
/// <param name="LoftDegreeV">The degree for the loft advancing through the U-directed curves.</param>
/// <param name="IntersectionDegreeU">The U degree of the intersection patch.</param>
/// <param name="IntersectionDegreeV">The V degree of the intersection patch.</param>
/// <param name="PreserveIntersectionParameters">Use the supplied sites for all three surfaces. False assigns chord-length sites in each fit.</param>
public sealed record GordonSurfaceOptions(int LoftDegreeU = 3, int LoftDegreeV = 3,
    int IntersectionDegreeU = 3, int IntersectionDegreeV = 3, bool PreserveIntersectionParameters = true);

public sealed partial class BSplineSurface
{
    /// <summary>Builds a Gordon surface from two prepared families of polynomial splines.</summary>
    /// <param name="curvesAlongU">U-directed splines in increasing V order, sharing degree and expanded knots.</param>
    /// <param name="curvesAlongV">V-directed splines in increasing U order, sharing degree and expanded knots.</param>
    /// <param name="parametersU">A common, strictly increasing crossing parameter on the U-directed curves for each V-directed curve.</param>
    /// <param name="parametersV">A common, strictly increasing crossing parameter on the V-directed curves for each U-directed curve.</param>
    /// <param name="options">The interpolation degrees and choice of fitting sites. Degrees are limited by the corresponding sample count.</param>
    /// <returns>The polynomial surface obtained by adding the two directional lofts and subtracting the intersection patch.</returns>
    /// <remarks>
    /// Corresponding curve evaluations are averaged at each crossing. To preserve the parameterization and
    /// interpolate the full network, provide matching crossings, sites covering the curve domains, and equal
    /// loft and intersection degrees on each axis.
    /// </remarks>
    /// <exception cref="ArgumentException">A family, crossing parameter, or degree is invalid.</exception>
    /// <exception cref="ArithmeticException">The fitted control net cannot be represented.</exception>
    public static BSplineSurface CreateGordonSurface(ReadOnlySpan<BSplineCurve> curvesAlongU,
        ReadOnlySpan<BSplineCurve> curvesAlongV, ReadOnlySpan<double> parametersU, ReadOnlySpan<double> parametersV,
        GordonSurfaceOptions? options = null)
    {
        options ??= new();
        if (curvesAlongU.Length < 2 || curvesAlongV.Length < 2 || parametersU.Length != curvesAlongV.Length ||
            parametersV.Length != curvesAlongU.Length || (long)parametersU.Length * parametersV.Length > Array.MaxLength)
            throw new ArgumentException("Provide a rectangular network of at least two curves per direction with one crossing site per curve.");
        if (options.LoftDegreeU < 1 || options.LoftDegreeV < 1 ||
            options.IntersectionDegreeU < 1 || options.IntersectionDegreeV < 1)
            throw new ArgumentOutOfRangeException(nameof(options), "Gordon interpolation degrees must be positive.");
        ValidateGridParameters(parametersU, nameof(parametersU));
        ValidateGridParameters(parametersV, nameof(parametersV));
        ValidateGordonFamily(curvesAlongU, parametersU, nameof(curvesAlongU));
        ValidateGordonFamily(curvesAlongV, parametersV, nameof(curvesAlongV));

        var intersections = new Point3d[parametersU.Length * parametersV.Length];
        for (var i = 0; i < parametersU.Length; i++)
            for (var j = 0; j < parametersV.Length; j++)
            {
                var alongU = curvesAlongU[j].Evaluate(parametersU[i]);
                var alongV = curvesAlongV[i].Evaluate(parametersV[j]);
                intersections[i * parametersV.Length + j] = alongU.Midpoint(alongV);
            }

        return FitPreparedGordon(curvesAlongU, curvesAlongV, parametersU, parametersV, intersections, options);
    }

    private static BSplineSurface FitPreparedGordon(ReadOnlySpan<BSplineCurve> curvesAlongU, ReadOnlySpan<BSplineCurve> curvesAlongV,
        ReadOnlySpan<double> parametersU, ReadOnlySpan<double> parametersV, ReadOnlySpan<Point3d> intersections, GordonSurfaceOptions options)
    {
        var fitU = options.PreserveIntersectionParameters ? parametersU : default;
        var fitV = options.PreserveIntersectionParameters ? parametersV : default;
        var uLoft = CreateLoft(curvesAlongV, new(SurfaceParameterAxis.U, options.LoftDegreeU, AssumeCompatibleSections: true),
            fitU).Surface;
        var vLoft = CreateLoft(curvesAlongU, new(SurfaceParameterAxis.V, options.LoftDegreeV, AssumeCompatibleSections: true),
            fitV).Surface;
        var degreeU = Math.Min(options.IntersectionDegreeU, parametersU.Length - 1);
        var degreeV = Math.Min(options.IntersectionDegreeV, parametersV.Length - 1);
        var tensor = options.PreserveIntersectionParameters
            ? InterpolateGrid(intersections, parametersU, parametersV, degreeU, degreeV)
            : InterpolateGrid(intersections, parametersU.Length, parametersV.Length, degreeU, degreeV);
        return CombinePolynomialSurfaceBlends(uLoft, vLoft, tensor);
    }

    private static void ValidateGordonFamily(ReadOnlySpan<BSplineCurve> curves, ReadOnlySpan<double> sites, string name)
    {
        var first = curves[0] ?? throw new ArgumentException("Every network curve must be non-null.", name);
        if (sites[0] < first.DomainStart || sites[^1] > first.DomainEnd)
            throw new ArgumentException("The crossing sites must lie in the curve family's domain.", name);
        foreach (var curve in curves)
            if (curve is null || !curve.Weights.IsEmpty || curve.Degree != first.Degree || !curve.Knots.SequenceEqual(first.Knots))
                throw new ArgumentException("Prepared network curves in one family must be polynomial and have the same basis.", name);
    }

    private static BSplineSurface CombinePolynomialSurfaceBlends(BSplineSurface uLoft, BSplineSurface vLoft,
        BSplineSurface tensor, double knotTolerance = 1e-8)
    {
        BSplineSurface[] patches = [uLoft, vLoft, tensor];
        var u = uLoft.DomainU == vLoft.DomainU && uLoft.DomainU == tensor.DomainU ? uLoft.DomainU : (0d, 1d);
        var v = uLoft.DomainV == vLoft.DomainV && uLoft.DomainV == tensor.DomainV ? uLoft.DomainV : (0d, 1d);
        var degreeU = Math.Max(uLoft.DegreeU, Math.Max(vLoft.DegreeU, tensor.DegreeU));
        var degreeV = Math.Max(uLoft.DegreeV, Math.Max(vLoft.DegreeV, tensor.DegreeV));
        for (var i = 0; i < patches.Length; i++)
        {
            var patch = patches[i];
            if (patch.DomainU != u || patch.DomainV != v)
                patch = patch.Reparameterize(new(u.Item1, v.Item1, u.Item2, v.Item2));
            patches[i] = patch.Extract(new(u.Item1, v.Item1, u.Item2, v.Item2))
                .ElevateDegreeU(degreeU).ElevateDegreeV(degreeV);
        }
        AlignSurfaceBases(patches, alongU: true, degreeU, knotTolerance);
        AlignSurfaceBases(patches, alongU: false, degreeV, knotTolerance);

        var points = new Point3d[patches[0]._controlPoints.Length];
        for (var i = 0; i < points.Length; i++)
        {
            var a = patches[0]._controlPoints[i];
            var b = patches[1]._controlPoints[i];
            var c = patches[2]._controlPoints[i];
            points[i] = a.Along(b.OffsetFrom(c), 1);
            if (!points[i].IsFinite)
                throw new ArithmeticException("The blended control coordinates exceed the finite range.");
        }
        return new(degreeU, degreeV, points, patches[0]._knotsU, patches[0]._knotsV);
    }
}
