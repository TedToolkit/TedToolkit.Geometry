// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_FitSrfInterpBoundary and the boundary route of SmBSplineSurface::InterpolatePoints, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Four oriented curves prescribing the edges of a tensor-product surface.</summary>
/// <param name="MinimumU">The edge at minimum U, traversed toward increasing V.</param>
/// <param name="MaximumU">The edge at maximum U, traversed toward increasing V.</param>
/// <param name="MinimumV">The edge at minimum V, traversed toward increasing U.</param>
/// <param name="MaximumV">The edge at maximum V, traversed toward increasing U.</param>
public readonly record struct SurfaceBoundaryCurves(BSplineCurve MinimumU, BSplineCurve MaximumU,
    BSplineCurve MinimumV, BSplineCurve MaximumV);

public sealed partial class BSplineSurface
{
    /// <summary>Fits a polynomial surface to rectangular samples and four prescribed boundary curves.</summary>
    /// <param name="points">The finite grid samples with V varying fastest.</param>
    /// <param name="countU">The number of U samples, at least two.</param>
    /// <param name="countV">The number of V samples, at least two.</param>
    /// <param name="boundaries">The four polynomial edges, oriented toward increasing parameter with matching corners.</param>
    /// <param name="parametersU">The optional increasing U sample sites, rescaled to the compatible U edge domain.</param>
    /// <param name="parametersV">The optional increasing V sample sites, rescaled to the compatible V edge domain.</param>
    /// <param name="parameterization">
    /// Grid spacing when both site arrays are empty. Null estimates sites on each omitted axis by projecting
    /// the boundary samples onto the corresponding edges. With a grid spacing rule, supply both site arrays or neither.
    /// </param>
    /// <returns>A clamped spline using the compatible edge degrees and domains.</returns>
    /// <remarks>
    /// Each pair of opposite edges is made compatible before fitting. Interior curves use the edge knots as suggestions,
    /// and the completed surface preserves the compatible edges when their corners and the boundary samples agree.
    /// </remarks>
    /// <exception cref="ArgumentException">The samples, boundaries, or supplied sites are invalid.</exception>
    /// <exception cref="ArithmeticException">The projections, interpolation, or result cannot be represented.</exception>
    public static BSplineSurface InterpolateGridWithBoundaries(ReadOnlySpan<Point3d> points, int countU, int countV,
        SurfaceBoundaryCurves boundaries, ReadOnlySpan<double> parametersU = default, ReadOnlySpan<double> parametersV = default,
        SplineInterpolationParameterization? parameterization = SplineInterpolationParameterization.ChordLength)
    {
        ValidateGridSamples(points, countU, countV);
        if (parameterization is { } spacing)
        {
            if (spacing is not (SplineInterpolationParameterization.Uniform or SplineInterpolationParameterization.ChordLength
                or SplineInterpolationParameterization.Centripetal))
                throw new ArgumentOutOfRangeException(nameof(parameterization));
            if (parametersU.IsEmpty != parametersV.IsEmpty)
                throw new ArgumentException("Supply both sample site arrays when selecting grid spacing.");
            if (parametersU.IsEmpty)
            {
                var (u, v) = GetGridParameters(points, countU, countV, spacing);
                parametersU = u;
                parametersV = v;
            }
        }
        ValidateBoundaryCurve(boundaries.MinimumU);
        ValidateBoundaryCurve(boundaries.MaximumU);
        ValidateBoundaryCurve(boundaries.MinimumV);
        ValidateBoundaryCurve(boundaries.MaximumV);
        var uEdges = BSplineCurve.MakeCompatible([boundaries.MinimumV, boundaries.MaximumV], knotTolerance: null);
        var vEdges = BSplineCurve.MakeCompatible([boundaries.MinimumU, boundaries.MaximumU], knotTolerance: null);

        var uSites = GetBoundarySites(points, countU, countV, countV - 1, parametersU, uEdges, nameof(parametersU));
        var vSites = GetBoundarySites(points, countV, 1, (countU - 1) * countV, parametersV, vEdges, nameof(parametersV));
        var vCurves = new BSplineCurve[countU];
        vCurves[0] = vEdges[0];
        vCurves[^1] = vEdges[1];
        var vParameters = new double[countV];
        ReadOnlySpan<double> vSuggestion = vEdges[0].Knots;
        for (var i = 1; i < countU - 1; i++)
        {
            BlendBoundarySites(vSites, vParameters, i, countU - 1);
            var fit = BSplineCurve.InterpolateWithEndpointConstraints(points.Slice(i * countV, countV),
                degree: vEdges[0].Degree, parameters: vParameters, suggestedKnots: vSuggestion, knotSelectionFraction: .8);
            vCurves[i] = fit.Curve;
            vSuggestion = fit.UpdatedKnots;
        }
        vCurves = BSplineCurve.MakeCompatible(vCurves, knotTolerance: null);

        var controlCountV = vCurves[0].ControlPoints.Length;
        var uCurves = new BSplineCurve[controlCountV];
        uCurves[0] = uEdges[0];
        uCurves[^1] = uEdges[1];
        var uParameters = new double[countU];
        var column = new Point3d[countU];
        ReadOnlySpan<double> uSuggestion = uEdges[0].Knots;
        for (var j = 1; j < controlCountV - 1; j++)
        {
            for (var i = 0; i < countU; i++)
                column[i] = vCurves[i].ControlPoints[j];
            BlendBoundarySites(uSites, uParameters, j, controlCountV - 1);
            var fit = BSplineCurve.InterpolateWithEndpointConstraints(column,
                degree: uEdges[0].Degree, parameters: uParameters, suggestedKnots: uSuggestion, knotSelectionFraction: .8);
            uCurves[j] = fit.Curve;
            uSuggestion = fit.UpdatedKnots;
        }
        uCurves = BSplineCurve.MakeCompatible(uCurves, knotTolerance: null);

        var controlCountU = uCurves[0].ControlPoints.Length;
        if ((long)controlCountU * controlCountV > Array.MaxLength)
            throw new ArgumentException("The fitted surface control net would exceed the supported array size.", nameof(points));
        var controls = new Point3d[controlCountU * controlCountV];
        for (var j = 0; j < controlCountV; j++)
            for (var i = 0; i < controlCountU; i++)
                controls[i * controlCountV + j] = uCurves[j].ControlPoints[i];
        return new BSplineSurface(uCurves[0].Degree, vCurves[0].Degree, controls, uCurves[0].Knots, vCurves[0].Knots);
    }

    private static void ValidateBoundaryCurve(BSplineCurve curve)
    {
        if (curve is null || !curve.Weights.IsEmpty)
            throw new ArgumentException("Supply four polynomial B-spline boundary curves.", "boundaries");
    }

    private static (double[] Minimum, double[] Maximum) GetBoundarySites(ReadOnlySpan<Point3d> points, int count,
        int stride, int lastEdgeStart, ReadOnlySpan<double> sites, BSplineCurve[] edges, string name)
    {
        if (!sites.IsEmpty)
        {
            if (sites.Length != count)
                throw new ArgumentException("Supply one parameter per sample site.", name);
            ValidateGridParameters(sites, name);
            var mapped = sites.ToArray();
            var start = edges[0].DomainStart;
            var end = edges[0].DomainEnd;
            if (start != sites[0] || end != sites[^1])
            {
                var scale = (end - start) / (sites[^1] - sites[0]);
                for (var i = 1; i < count - 1; i++)
                    mapped[i] = start + scale * (sites[i] - sites[0]);
                mapped[0] = start;
                mapped[^1] = end;
            }
            return (mapped, mapped);
        }
        return (ProjectBoundarySites(points, count, stride, 0, edges[0]),
            ProjectBoundarySites(points, count, stride, lastEdgeStart, edges[1]));
    }

    private static double[] ProjectBoundarySites(ReadOnlySpan<Point3d> points, int count, int stride, int start, BSplineCurve edge)
    {
        var samples = new Point3d[count];
        for (var i = 0; i < count; i++)
            samples[i] = points[start + i * stride];
        var projected = edge.ProjectOrderedPointsToPolyline(samples);
        var sites = new double[count];
        for (var i = 0; i < count; i++)
            sites[i] = projected[i].Parameter;
        return sites;
    }

    private static void BlendBoundarySites((double[] Minimum, double[] Maximum) sites, Span<double> blended, int index, int last)
    {
        if (ReferenceEquals(sites.Minimum, sites.Maximum))
        {
            sites.Minimum.AsSpan().CopyTo(blended);
            return;
        }
        var fraction = index * (1d / last);
        for (var i = 0; i < blended.Length; i++)
        {
            var minimum = sites.Minimum[i];
            var maximum = sites.Maximum[i];
            // Keep shared endpoints exact on translated domains.
            blended[i] = minimum == maximum ? minimum : (1 - fraction) * minimum + fraction * maximum;
        }
    }
}
