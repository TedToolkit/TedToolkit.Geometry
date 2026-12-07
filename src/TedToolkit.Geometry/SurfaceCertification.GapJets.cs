// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the curve derivative and surface partial enclosures in SolidCore's curve_surface_gap.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceCertification
{
    private static ReadOnlySpan<double> ConstantKnots => [0, 1];

    internal static bool TryReadGapCurveJet(ICurve3d curve, RoundedInterval t, int order,
        SplineKnotSide side, out GapCurveJet result)
    {
        result = default;
        return curve switch
        {
            BSplineCurve spline => TryReadGapCurveJet(spline.Knots, spline.Degree, spline.ControlPoints,
                spline.Weights, [], t, order, side, out result),
            HomogeneousBSplineCurve spline => TryReadGapCurveJet(spline.Knots, spline.Degree, [], [],
                spline.ControlPoints, t, order, side, out result),
            _ => false,
        };
    }

    private static bool TryReadGapCurveJet(ReadOnlySpan<double> knots, int degree, ReadOnlySpan<Point3d> points,
        ReadOnlySpan<double> weights, ReadOnlySpan<HomogeneousPoint3d> homogeneous, RoundedInterval t, int order,
        SplineKnotSide side, out GapCurveJet result)
    {
        result = default;
        var span = SplineBasis.FindSpan(knots, degree, t.Low, side);
        // A curve is the same rational jet calculation with a constant second axis.
        if (!TryReadJet(knots, ConstantKnots, degree, 0, points, weights, homogeneous,
                t, default, span, 0, order > 0, out var jet, secondPartials: order == 2, allowSignedWeights: true))
            return false;
        var partials = ReadGapSurfaceJet(jet, order);
        result = new(partials.Position, partials.U, partials.UU);
        return result.Position.IsFinite && result.First.IsFinite && result.Second.IsFinite;
    }

    internal static bool TryReadGapSurfaceJet(BSplineSurface surface, RoundedInterval u, RoundedInterval v,
        int order, out GapSurfaceJet result, bool useDifferenceNets = false)
    {
        result = default;
        var ku = surface.KnotsU;
        var kv = surface.KnotsV;
        var du = surface.DegreeU;
        var dv = surface.DegreeV;
        if (order == 2 && (CrossesFirstDerivativeBreak(ku, du, u) || CrossesFirstDerivativeBreak(kv, dv, v)))
            return false;

        var firstU = SplineBasis.FindSpan(ku, du, u.Low);
        var firstV = SplineBasis.FindSpan(kv, dv, v.Low);
        var lastU = SplineBasis.FindSpan(ku, du, u.High, SplineKnotSide.Left);
        var lastV = SplineBasis.FindSpan(kv, dv, v.High, SplineKnotSide.Left);
        lastU = Math.Max(lastU, firstU);
        lastV = Math.Max(lastV, firstV);
        var any = false;
        for (var i = firstU; i <= lastU; i++)
        {
            if (ku[i] == ku[i + 1])
                continue;
            var partU = new RoundedInterval(Math.Max(u.Low, ku[i]), Math.Min(u.High, ku[i + 1]));
            for (var j = firstV; j <= lastV; j++)
            {
                if (kv[j] == kv[j + 1])
                    continue;
                var partV = new RoundedInterval(Math.Max(v.Low, kv[j]), Math.Min(v.High, kv[j + 1]));
                if (!(useDifferenceNets && surface.Weights.IsEmpty &&
                    TryReadPolynomialGapJet(surface, partU, partV, i, j, order, out var part)))
                {
                    if (!TryReadJet(ku, kv, du, dv, surface.ControlPoints, surface.Weights, [], partU, partV, i, j,
                            order != 0, out var jet, secondPartials: order == 2))
                        return false;
                    part = ReadGapSurfaceJet(jet, order);
                }
                if (!part.IsFinite)
                    return false;
                result = any ? result.Union(part) : part;
                any = true;
            }
        }
        return any;
    }

    internal static bool TryReadGapCurveJetAcrossSpans(BSplineCurve curve, RoundedInterval t, int order, out GapCurveJet result)
    {
        result = default;
        var knots = curve.Knots;
        var degree = curve.Degree;
        if (order == 2 && CrossesFirstDerivativeBreak(knots, degree, t))
            return false;
        var first = SplineBasis.FindSpan(knots, degree, t.Low);
        var last = Math.Max(first, SplineBasis.FindSpan(knots, degree, t.High, SplineKnotSide.Left));
        var any = false;
        for (var i = first; i <= last; i++)
        {
            if (knots[i] == knots[i + 1])
                continue;
            var local = new RoundedInterval(Math.Max(t.Low, knots[i]), Math.Min(t.High, knots[i + 1]));
            if (!TryReadGapCurveJet(curve, local, order, SplineKnotSide.Right, out var piece))
                return false;
            result = any ? new(Hull(result.Position, piece.Position), Hull(result.First, piece.First),
                Hull(result.Second, piece.Second)) : piece;
            any = true;
        }
        return any;
    }

    internal static bool CrossesFirstDerivativeBreak(ReadOnlySpan<double> knots, int degree, RoundedInterval range)
    {
        var i = SplineBasis.FindSpan(knots, degree, range.Low) + 1;
        while (i < knots.Length - degree - 1 && knots[i] < range.High)
        {
            var next = i + 1;
            while (next < knots.Length && knots[next] == knots[i])
                next++;
            if (next - i >= degree)
                return true;
            i = next;
        }
        return false;
    }

    private static GapSurfaceJet ReadGapSurfaceJet(NetJet jet, int order)
    {
        var weight = jet.Rational ? jet.Point.Weight : (RoundedInterval)1;
        var local = jet.Rational ? ReadVector(jet.Point) / weight : ReadVector(jet.Point);
        if (order == 0)
            return new(jet.Origin + local, default, default, default, default, default);
        var u = First(jet.U);
        var v = First(jet.V);
        if (order == 1)
            return new(jet.Origin + local, u, v, default, default, default);
        return new(jet.Origin + local, u, v, Second(jet.UU, u, u, jet.U.Weight, jet.U.Weight),
            Second(jet.UV, u, v, jet.U.Weight, jet.V.Weight), Second(jet.VV, v, v, jet.V.Weight, jet.V.Weight));

        RoundedVector3d First(RoundedSplineControl d) => jet.Rational ? (ReadVector(d) - local * d.Weight) / weight : ReadVector(d);

        RoundedVector3d Second(RoundedSplineControl d, RoundedVector3d a, RoundedVector3d b, RoundedInterval wa, RoundedInterval wb) =>
            jet.Rational ? (ReadVector(d) - (local * d.Weight + a * wb + b * wa)) / weight : ReadVector(d);
    }

    internal readonly record struct GapCurveJet(RoundedVector3d Position, RoundedVector3d First, RoundedVector3d Second);

    internal readonly record struct GapSurfaceJet(RoundedVector3d Position, RoundedVector3d U, RoundedVector3d V,
        RoundedVector3d UU, RoundedVector3d UV, RoundedVector3d VV)
    {
        internal bool IsFinite => Position.IsFinite && U.IsFinite && V.IsFinite && UU.IsFinite && UV.IsFinite && VV.IsFinite;

        internal GapSurfaceJet Union(GapSurfaceJet other) => new(Hull(Position, other.Position), Hull(U, other.U),
            Hull(V, other.V), Hull(UU, other.UU), Hull(UV, other.UV), Hull(VV, other.VV));
    }
}
