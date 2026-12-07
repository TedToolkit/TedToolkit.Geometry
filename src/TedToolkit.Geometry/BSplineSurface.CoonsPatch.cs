// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the bilinear N_CreateCoonsSrf and SmBSplineSurface::CreateCoonsPatch routes, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Blends four compatible boundary curves into a bilinear Coons patch.</summary>
    /// <param name="uAtMinimumV">The boundary in increasing U at the minimum V.</param>
    /// <param name="uAtMaximumV">The boundary in increasing U at the maximum V.</param>
    /// <param name="vAtMinimumU">The boundary in increasing V at the minimum U.</param>
    /// <param name="vAtMaximumU">The boundary in increasing V at the maximum U.</param>
    /// <param name="cornerTolerance">The largest model-space separation allowed between matching boundary endpoints.</param>
    /// <param name="knotTolerance">
    /// The tolerance for merging near knots on opposite boundaries. Zero preserves distinct knots.
    /// Null uses the domain-scaled SMLib rule.
    /// </param>
    /// <returns>A polynomial or rational tensor-product patch in the prepared boundary parameters.</returns>
    /// <remarks>
    /// Each pair of opposite boundaries keeps its common domain, or maps each curve affinely to [0, 1]
    /// when the domains differ. Corners within tolerance use the average of the two boundary endpoints.
    /// With rational boundaries, endpoint weights are equalized by a projective reparameterization
    /// that preserves the curve traces and endpoint parameters. The result can refine its exact
    /// spline basis to represent a positive denominator with positive control weights.
    /// </remarks>
    /// <exception cref="ArgumentException">The boundary curves cannot be joined at a corresponding corner.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The corner or knot tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A boundary reparameterization or positive-weight control net cannot be represented.</exception>
    public static BSplineSurface CreateCoonsPatch(BSplineCurve uAtMinimumV, BSplineCurve uAtMaximumV,
        BSplineCurve vAtMinimumU, BSplineCurve vAtMaximumU, double cornerTolerance = LoftModelTolerance,
        double? knotTolerance = 0)
    {
        ArgumentNullException.ThrowIfNull(uAtMinimumV);
        ArgumentNullException.ThrowIfNull(uAtMaximumV);
        ArgumentNullException.ThrowIfNull(vAtMinimumU);
        ArgumentNullException.ThrowIfNull(vAtMaximumU);
        if (!(cornerTolerance >= 0 && double.IsFinite(cornerTolerance)))
            throw new ArgumentOutOfRangeException(nameof(cornerTolerance));
        if (knotTolerance is double tolerance && !(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(knotTolerance));

        BSplineCurve[] boundaries = [uAtMinimumV, uAtMaximumV, vAtMinimumU, vAtMaximumU];
        for (var i = 0; i < boundaries.Length; i++)
        {
            var edge = boundaries[i];
            boundaries[i] = edge.Extract(new(edge.DomainStart, edge.DomainEnd));
        }
        Point3d[] corners =
        [
            CoonsCorner(boundaries[0].ControlPoints[0], boundaries[2].ControlPoints[0], cornerTolerance),
            CoonsCorner(boundaries[0].ControlPoints[^1], boundaries[3].ControlPoints[0], cornerTolerance),
            CoonsCorner(boundaries[1].ControlPoints[0], boundaries[2].ControlPoints[^1], cornerTolerance),
            CoonsCorner(boundaries[1].ControlPoints[^1], boundaries[3].ControlPoints[^1], cornerTolerance),
        ];

        var rational = Array.Exists(boundaries, static edge => !edge.Weights.IsEmpty);
        var cornerWeight = ScaledNumber.From(1);
        if (rational)
        {
            var sum = default(ScaledNumber);
            foreach (var edge in boundaries)
                sum = sum.Add(ScaledNumber.From(LoftControlWeight(edge, 0)))
                    .Add(ScaledNumber.From(LoftControlWeight(edge, edge.ControlPoints.Length - 1)));
            cornerWeight = sum.Multiply(ScaledNumber.From(.125));
            for (var i = 0; i < boundaries.Length; i++)
                boundaries[i] = EqualizeCoonsEdgeWeights(boundaries[i], cornerWeight);
        }
        var u = BSplineCurve.MakeCompatible(boundaries.AsSpan(0, 2), knotTolerance);
        var v = BSplineCurve.MakeCompatible(boundaries.AsSpan(2, 2), knotTolerance);
        var splitsU = new SortedSet<double>();
        var splitsV = new SortedSet<double>();
        for (var pass = 0; pass <= MaxDeviationSubdivisions; pass++)
        {
            var patch = BlendCoonsBoundaries(u, v, corners, cornerWeight, rational, splitsU, splitsV);
            if (patch is not null)
                return patch;
            if (pass == MaxDeviationSubdivisions || splitsU.Count == 0 && splitsV.Count == 0)
                break;
            RefineCoonsBoundaryPair(u, splitsU);
            RefineCoonsBoundaryPair(v, splitsV);
        }
        throw new ArithmeticException("The Coons denominator cannot be represented by positive control weights.");
    }

    private static Point3d CoonsCorner(Point3d first, Point3d second, double tolerance)
    {
        if (first.OffsetFrom(second).Length > tolerance)
            throw new ArgumentException("The Coons boundary endpoints must meet within the corner tolerance.");
        return first.Midpoint(second);
    }

    private static BSplineCurve EqualizeCoonsEdgeWeights(BSplineCurve curve, ScaledNumber target)
    {
        var controls = curve.ControlPoints;
        var knots = curve.Knots.ToArray();
        var factors = new ScaledNumber[knots.Length];
        var weights = new double[controls.Length];
        var start = curve.DomainStart;
        var end = curve.DomainEnd;
        var width = ScaledNumber.From(end - start);
        var exponent = 1d / curve.Degree;
        var firstWeight = LoftControlWeight(curve, 0);
        var lastWeight = LoftControlWeight(curve, controls.Length - 1);
        var firstRoot = ScaledNumber.From(Math.Pow(firstWeight, exponent));
        var lastRoot = ScaledNumber.From(Math.Pow(lastWeight, exponent));
        for (var i = 0; i < knots.Length; i++)
        {
            var knot = knots[i];
            if (firstWeight == lastWeight)
            {
                factors[i] = firstRoot;
                continue;
            }
            var left = firstRoot.Multiply(ScaledNumber.From(end - knot));
            var right = lastRoot.Multiply(ScaledNumber.From(knot - start));
            var total = left.Add(right);
            factors[i] = total.Divide(width);
            if (knot > start && knot < end)
                knots[i] = double.Lerp(start, end, right.Divide(total).ToDouble());
            if (i != 0 && curve.Knots[i - 1] < curve.Knots[i] && !(knots[i - 1] < knots[i]))
                throw new ArithmeticException("The projective Coons map merges distinct knots.");
        }
        weights[0] = weights[^1] = target.ToDouble();
        for (var i = 1; i < weights.Length - 1; i++)
        {
            // The inverse projective map contributes one linear denominator factor per knot in the control tuple.
            var weight = target.Multiply(ScaledNumber.From(LoftControlWeight(curve, i)));
            for (var j = 1; j <= curve.Degree; j++)
                weight = weight.Divide(factors[i + j]);
            weights[i] = weight.ToDouble();
            if (!(weights[i] > 0 && double.IsFinite(weights[i])))
                throw new ArithmeticException("A reparameterized Coons weight exceeds the positive finite range.");
        }
        return new(curve.Degree, controls, knots, weights);
    }

    private static BSplineSurface? BlendCoonsBoundaries(BSplineCurve[] u, BSplineCurve[] v, Point3d[] corners,
        ScaledNumber cornerWeight, bool rational, SortedSet<double> splitsU, SortedSet<double> splitsV)
    {
        var uSites = GetGrevilleSites(u[0]);
        var vSites = GetGrevilleSites(v[0]);
        var nu = uSites.Length;
        var nv = vSites.Length;
        if ((long)nu * nv > Array.MaxLength)
            throw new ArgumentException("The Coons control grid exceeds the supported array size.");
        var uMin = CoonsEdgeControls(u[0]);
        var uMax = CoonsEdgeControls(u[1]);
        var vMin = CoonsEdgeControls(v[0]);
        var vMax = CoonsEdgeControls(v[1]);
        var c00 = CreateWeightedTaylorControl(corners[0], cornerWeight);
        var c10 = CreateWeightedTaylorControl(corners[1], cornerWeight);
        var c01 = CreateWeightedTaylorControl(corners[2], cornerWeight);
        var c11 = CreateWeightedTaylorControl(corners[3], cornerWeight);
        var points = new Point3d[nu * nv];
        var weights = rational ? new double[points.Length] : [];
        var uWidth = u[0].DomainEnd - u[0].DomainStart;
        var vWidth = v[0].DomainEnd - v[0].DomainStart;
        var positive = true;
        for (var i = 0; i < nu; i++)
        {
            // A linear function is represented by its values at the Greville sites of the common basis.
            var s = (uSites[i] - u[0].DomainStart) / uWidth;
            var bottom = SurfaceTaylorControl.Blend(c00, c10, s);
            var top = SurfaceTaylorControl.Blend(c01, c11, s);
            for (var j = 0; j < nv; j++)
            {
                var t = (vSites[j] - v[0].DomainStart) / vWidth;
                var acrossU = SurfaceTaylorControl.Blend(vMin[j], vMax[j], s);
                var acrossV = SurfaceTaylorControl.Blend(uMin[i], uMax[i], t);
                var cornerPatch = SurfaceTaylorControl.Blend(bottom, top, t);
                // Cancel the corner interpolant before adding the incident edge's control.
                SurfaceTaylorControl control;
                if (j == 0 || j == nv - 1)
                    control = acrossU.Subtract(cornerPatch).Add(acrossV);
                else if (i == 0 || i == nu - 1)
                    control = acrossV.Subtract(cornerPatch).Add(acrossU);
                else
                    control = acrossU.Add(acrossV).Subtract(cornerPatch);
                var index = i * nv + j;
                if (!rational)
                {
                    points[index] = control.ToVector().AsPoint();
                    continue;
                }
                if (control.Weight.Significand <= 0)
                {
                    positive = false;
                    var evaluated = BlendCoonsWeight(EvaluateCoonsEdgeWeight(v[0], vSites[j]), EvaluateCoonsEdgeWeight(v[1], vSites[j]), s)
                        .Add(BlendCoonsWeight(EvaluateCoonsEdgeWeight(u[0], uSites[i]), EvaluateCoonsEdgeWeight(u[1], uSites[i]), t))
                        .Subtract(cornerWeight);
                    if (evaluated.Significand <= 0)
                        throw new ArithmeticException("The Coons denominator reaches zero inside the patch.");
                    AddCoonsSupportSplits(u[0], i, splitsU);
                    AddCoonsSupportSplits(v[0], j, splitsV);
                    continue;
                }
                var weight = control.Weight.ToDouble();
                if (!(weight > 0 && double.IsFinite(weight)))
                    throw new ArithmeticException("A blended Coons weight exceeds the positive finite range.");
                weights[index] = weight;
                points[index] = control.Project(ScaledNumber.From(1).Divide(control.Weight)).ToVector().AsPoint();
            }
        }
        return positive ? new(u[0].Degree, v[0].Degree, points, u[0].Knots, v[0].Knots, weights) : null;
    }

    private static ScaledNumber EvaluateCoonsEdgeWeight(BSplineCurve edge, double site)
    {
        var size = edge.Degree + 1;
        Span<double> basis = size <= 64 ? stackalloc double[size] : new double[size];
        var first = SplineBasis.Evaluate(edge.Knots, site, basis, []);
        var weight = default(ScaledNumber);
        for (var i = 0; i < size; i++)
            weight = weight.Add(ScaledNumber.From(edge.Weights[first + i]).Multiply(ScaledNumber.From(basis[i])));
        return weight;
    }

    private static ScaledNumber BlendCoonsWeight(ScaledNumber first, ScaledNumber last, double fraction) =>
        first.Multiply(ScaledNumber.From(1 - fraction)).Add(last.Multiply(ScaledNumber.From(fraction)));

    private static void AddCoonsSupportSplits(BSplineCurve curve, int control, SortedSet<double> splits)
    {
        for (var i = control; i <= control + curve.Degree; i++)
        {
            var a = curve.Knots[i];
            var b = curve.Knots[i + 1];
            var middle = a + .5 * (b - a);
            if (a < middle && middle < b)
                splits.Add(middle);
        }
    }

    private static void RefineCoonsBoundaryPair(BSplineCurve[] curves, SortedSet<double> splits)
    {
        if (splits.Count == 0)
            return;
        var knots = splits.ToArray();
        curves[0] = curves[0].InsertKnots(knots);
        curves[1] = curves[1].InsertKnots(knots);
        splits.Clear();
    }

    private static SurfaceTaylorControl[] CoonsEdgeControls(BSplineCurve edge)
    {
        var controls = new SurfaceTaylorControl[edge.ControlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = CreateWeightedTaylorControl(edge.ControlPoints[i], ScaledNumber.From(LoftControlWeight(edge, i)));
        return controls;
    }
}
