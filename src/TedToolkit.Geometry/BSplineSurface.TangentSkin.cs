// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the common denominator and quadratic end-tangent patch in solidcore/src/sweep/skin_planar_g1.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Builds a quadratic skin between two bounded profiles with one prescribed end derivative.</summary>
    /// <param name="first">The section at the minimum V parameter.</param>
    /// <param name="last">The section at the maximum V parameter.</param>
    /// <param name="tangentEnd">The section where the derivative is prescribed.</param>
    /// <param name="derivative">The finite nonzero derivative in the direction of increasing V.</param>
    /// <returns>The surface with both section intervals mapped to unit U and the run in unit V.</returns>
    /// <remarks>A common rational denominator makes the quadratic blend act on Cartesian points at each U.</remarks>
    /// <exception cref="ArgumentNullException">A section is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The endpoint or derivative is invalid.</exception>
    /// <exception cref="ArgumentException">The common spline basis exceeds the supported degree or control count.</exception>
    /// <exception cref="ArithmeticException">A common rational basis or the quadratic surface cannot be represented.</exception>
    public static BSplineSurface CreateTangentSkinPatch(BSplineCurve first, BSplineCurve last, CurveEnd tangentEnd, Vector3d derivative)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(last);
        if (tangentEnd is not (CurveEnd.Start or CurveEnd.End))
            throw new ArgumentOutOfRangeException(nameof(tangentEnd));
        if (!derivative.IsFinite || derivative == default)
            throw new ArgumentOutOfRangeException(nameof(derivative));

        var (a, b) = ReadTangentSkinRims(first, last);
        return MakeTangentSkinPatch(a, b, tangentEnd, derivative);
    }

    internal static (BSplineCurve First, BSplineCurve Last) ReadTangentSkinRims(BSplineCurve first, BSplineCurve last)
    {
        first = first.Reparameterize(new(0, 1));
        last = last.Reparameterize(new(0, 1));
        var firstWeighted = !first.Weights.IsEmpty;
        var lastWeighted = !last.Weights.IsEmpty;
        if (firstWeighted && lastWeighted && !(first.Degree == last.Degree &&
                first.Knots.SequenceEqual(last.Knots) && first.Weights.SequenceEqual(last.Weights)))
        {
            var a = MultiplyByWeights(first, last);
            last = MultiplyByWeights(last, first);
            first = a;
        }
        else if (!firstWeighted && lastWeighted)
            first = MultiplyByWeights(first, last);
        else if (firstWeighted && !lastWeighted)
            last = MultiplyByWeights(last, first);

        var aligned = BSplineCurve.MakeCompatible([first, last], knotTolerance: 0);
        var aWeights = aligned[0].Weights;
        var bWeights = aligned[1].Weights;
        if (!(aWeights.IsEmpty && bWeights.IsEmpty))
        {
            var ratio = ScaledNumber.From(bWeights.IsEmpty ? 1 : bWeights[0])
                .Divide(ScaledNumber.From(aWeights.IsEmpty ? 1 : aWeights[0]));
            for (var i = 0; i < aligned[0].ControlPoints.Length; i++)
            {
                var a = ScaledNumber.From(aWeights.IsEmpty ? 1 : aWeights[i]);
                var b = ScaledNumber.From(bWeights.IsEmpty ? 1 : bWeights[i]).Divide(ratio);
                if (!a.Subtract(b).Divide(a).MagnitudeWithin(ScaledNumber.From(CertifiedGeometry.Gamma(512))))
                    throw new ArithmeticException("The profiles did not produce proportional denominator coefficients.");
            }
            aligned[1] = BSplineCurve.FromControlNet(aligned[0].Degree, aligned[1].ControlPoints, aligned[0].Knots, aWeights);
        }
        return (aligned[0], aligned[1]);

        static BSplineCurve MultiplyByWeights(BSplineCurve curve, BSplineCurve weights)
        {
            var scalar = new BSplineCurveFunction(weights.Degree, weights.Weights, weights.Knots);
            return scalar.MultiplyHomogeneous(HomogeneousBSplineCurve.FromCartesianCurve(curve)).TryToBSplineCurve(out var product)
                ? product : throw new ArithmeticException("The product curve has no finite positive rational form.");
        }
    }

    internal static BSplineSurface MakeTangentSkinPatch(BSplineCurve first, BSplineCurve last, CurveEnd end, Vector3d derivative)
    {
        var count = first.ControlPoints.Length;
        if (count > Array.MaxLength / 3)
            throw new ArithmeticException("The tangent skin exceeds the available control grid.");
        var controlPoints = new Point3d[count * 3];
        var weights = first.Weights.IsEmpty ? [] : new double[controlPoints.Length];
        var tangent = end == CurveEnd.Start ? first.ControlPoints : last.ControlPoints;
        var shift = end == CurveEnd.Start ? .5 : -.5;
        for (var i = 0; i < count; i++)
        {
            var index = i * 3;
            controlPoints[index] = first.ControlPoints[i];
            controlPoints[index + 1] = tangent[i].Along(derivative, shift);
            controlPoints[index + 2] = last.ControlPoints[i];
            if (!controlPoints[index + 1].IsFinite)
                throw new ArithmeticException("The prescribed end derivative overflows the middle control row.");
            if (weights.Length > 0)
                weights[index] = weights[index + 1] = weights[index + 2] = first.Weights[i];
        }
        return CreateUnclamped(first.Degree, 2, controlPoints, first.Knots, [0, 0, 0, 1, 1, 1], weights);
    }
}
