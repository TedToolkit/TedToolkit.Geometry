// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts basis2, starred and across in SolidCore's query/tangent_edge.rs.

namespace TedToolkit.Geometry;

internal readonly record struct SurfaceBendBounds(RoundedVector3d Normal, RoundedVector3d Numerator, RoundedInterval Denominator)
{
    internal bool TryGetCurvature(out RoundedInterval curvature)
    {
        curvature = default;
        var length = Normal.Length();
        if (!(length.Low > 0 && Denominator.Low > 0))
            return false;
        curvature = Normal.Dot(Numerator) / (length * Denominator);
        return double.IsFinite(curvature.Low) && double.IsFinite(curvature.High);
    }
}

public static partial class SurfaceCertification
{
    internal static bool TryReadSurfaceBends(BSplineSurface spline, RoundedInterval u, RoundedInterval v,
        RoundedInterval du, RoundedInterval dv, bool reversed, List<SurfaceBendBounds> bends)
    {
        var knotsU = spline.KnotsU;
        var knotsV = spline.KnotsV;
        var firstU = SplineBasis.FindSpan(knotsU, spline.DegreeU, u.Low, SplineKnotSide.Left);
        var firstV = SplineBasis.FindSpan(knotsV, spline.DegreeV, v.Low, SplineKnotSide.Left);
        var lastU = SplineBasis.FindSpan(knotsU, spline.DegreeU, u.High, SplineKnotSide.Right);
        var lastV = SplineBasis.FindSpan(knotsV, spline.DegreeV, v.High, SplineKnotSide.Right);
        for (var i = firstU; i <= lastU; i++)
        {
            if (knotsU[i] >= knotsU[i + 1])
                continue;
            var pieceU = new RoundedInterval(Math.Max(u.Low, knotsU[i]), Math.Min(u.High, knotsU[i + 1]));
            for (var j = firstV; j <= lastV; j++)
            {
                if (knotsV[j] >= knotsV[j + 1])
                    continue;
                var pieceV = new RoundedInterval(Math.Max(v.Low, knotsV[j]), Math.Min(v.High, knotsV[j + 1]));
                if (!TryReadJet(knotsU, knotsV, spline.DegreeU, spline.DegreeV, spline.ControlPoints, spline.Weights,
                        [], pieceU, pieceV, i, j, firstPartials: true, out var jet, secondPartials: true))
                    return false;
                var bend = EncloseBend(jet, du, dv, reversed);
                if (!(bend.Normal.IsFinite && bend.Numerator.IsFinite && double.IsFinite(bend.Denominator.High)))
                    return false;
                bends.Add(bend);
            }
        }
        return bends.Count != 0;
    }

    private static SurfaceBendBounds EncloseBend(NetJet jet, RoundedInterval du, RoundedInterval dv, bool reversed)
    {
        var su = jet.Tangent(jet.U);
        var sv = jet.Tangent(jet.V);
        var suu = StarredSecond(jet.UU, jet.U, jet.U);
        var suv = StarredSecond(jet.UV, jet.U, jet.V);
        var svv = StarredSecond(jet.VV, jet.V, jet.V);
        return EncloseBend(new(su, sv, suu, suv, svv), du, dv, reversed, jet.Rational ? jet.Point.Weight : 1);

        // For rational supports these are W^3 times the Cartesian second partials.
        RoundedVector3d StarredSecond(RoundedSplineControl mixed, RoundedSplineControl x, RoundedSplineControl y)
        {
            if (!jet.Rational)
                return ReadVector(mixed);
            var a = ReadVector(jet.Point);
            var w = jet.Point.Weight;
            var middle = ReadVector(x) * y.Weight + ReadVector(y) * x.Weight + a * mixed.Weight;
            return ReadVector(mixed) * w.Square() - middle * w + a * (x.Weight * y.Weight * 2);
        }
    }

    internal static SurfaceBendBounds EncloseBend(BlendPartialBounds partials, RoundedInterval du, RoundedInterval dv,
        bool reversed, RoundedInterval weight)
    {
        var (su, sv, suu, suv, svv) = partials;
        var e = su.LengthSquared();
        var f = su.Dot(sv);
        var g = sv.LengthSquared();
        var normal = partials.Normal(reversed);
        var tangent = su * du + sv * dv;
        var n2 = normal.LengthSquared();
        var t2 = tangent.LengthSquared();
        var shape = svv * e - suv * (f * 2) + suu * g;
        var along = suu * du.Square() + suv * (du * dv * 2) + svv * dv.Square();
        var numerator = shape * t2 - along * n2;
        if (weight != (RoundedInterval)1)
            numerator *= weight;
        return new(normal, numerator, n2 * t2);
    }

    private static bool TryReadSecondBasis(ReadOnlySpan<double> knots, int span, RoundedInterval parameter,
        Span<RoundedInterval> second)
    {
        var degree = second.Length - 1;
        if (degree < 2)
            return true;
        var lowerBasis = new RoundedInterval[degree];
        var lowerDerivative = new RoundedInterval[degree];
        if (!TryReadBasis(knots, span, parameter, lowerBasis, lowerDerivative, out var first))
            return false;
        for (var i = 0; i < degree; i++)
        {
            var width = (RoundedInterval)knots[span + i + 1] - knots[first + i];
            if (width.Low <= 0)
                return false;
            var contribution = lowerDerivative[i] * degree / width;
            second[i] -= contribution;
            second[i + 1] += contribution;
        }
        return true;
    }
}
