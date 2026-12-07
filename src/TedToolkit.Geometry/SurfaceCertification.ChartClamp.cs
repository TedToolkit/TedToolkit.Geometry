// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the displacement check in SolidCore's query/tangent_edge.rs::Use::uv_box.

namespace TedToolkit.Geometry;

internal enum SplineChartClamp
{
    WithinTolerance,
    BeyondTolerance,
    Undecided,
}

public static partial class SurfaceCertification
{
    internal static SplineChartClamp CertifyChartClamp(BSplineSurface surface, RoundedInterval u, RoundedInterval v,
        double tolerance, out RoundedInterval clampedU, out RoundedInterval clampedV)
    {
        var domain = surface.ActiveSurfaceBounds;
        clampedU = Clamp(u, domain.U);
        clampedV = Clamp(v, domain.V);
        if (u == clampedU && v == clampedV)
            return SplineChartClamp.WithinTolerance;

        // Integrate the displacement along U first, then V. Using the same parameter in each
        // partial's enclosure preserves a narrow bound when the trim runs along a chart edge.
        if (TryEncloseShift(surface, u, v, alongU: true, out var shiftU) &&
            TryEncloseShift(surface, v, clampedU, alongU: false, out var shiftV))
        {
            var result = Decide((shiftU + shiftV).Length(), tolerance);
            if (result != SplineChartClamp.Undecided)
                return result;
        }

        // A cut inside the natural net may cross a discontinuity. Compare the two
        // point enclosures there instead of integrating across a jump.
        return TryEncloseChartJet(surface, u, v, ChartJet.Point, out var continued) &&
            TryEncloseChartJet(surface, clampedU, clampedV, ChartJet.Point, out var clamped)
            ? Decide((continued - clamped).Length(), tolerance) : SplineChartClamp.Undecided;

        static RoundedInterval Clamp(RoundedInterval r, ParameterInterval axis) =>
            new(axis.Clamp(r.Low), axis.Clamp(r.High));

        static SplineChartClamp Decide(RoundedInterval distance, double limit) =>
            distance.High <= limit ? SplineChartClamp.WithinTolerance :
            distance.Low > limit ? SplineChartClamp.BeyondTolerance : SplineChartClamp.Undecided;
    }

    internal enum ChartJet { Point, PartialU, PartialV }

    private static bool TryEncloseShift(BSplineSurface surface, RoundedInterval parameter, RoundedInterval other,
        bool alongU, out RoundedVector3d displacement)
    {
        displacement = default;
        var domain = surface.ActiveSurfaceBounds;
        var axis = alongU ? domain.U : domain.V;
        var knots = alongU ? surface.KnotsU : surface.KnotsV;
        var degree = alongU ? surface.DegreeU : surface.DegreeV;
        var mode = alongU ? ChartJet.PartialU : ChartJet.PartialV;
        var hasLower = parameter.Low < axis.Min;
        var hasUpper = parameter.High > axis.Max;
        if (hasLower)
        {
            var outside = new RoundedInterval(parameter.Low, Math.Min(parameter.High, axis.Min));
            if (axis.Min != knots[degree] || !TryReadPartial(outside.Hull(axis.Min), out var derivative))
                return false;
            displacement = derivative * (outside - axis.Min);
        }
        if (hasUpper)
        {
            var outside = new RoundedInterval(Math.Max(parameter.Low, axis.Max), parameter.High);
            if (axis.Max != knots[knots.Length - degree - 1] || !TryReadPartial(outside.Hull(axis.Max), out var derivative))
                return false;
            var shift = derivative * (outside - axis.Max);
            displacement = hasLower ? Hull(displacement, shift) : shift;
        }
        return displacement.IsFinite;

        bool TryReadPartial(RoundedInterval span, out RoundedVector3d derivative) =>
            TryEncloseChartJet(surface, alongU ? span : other, alongU ? other : span, mode, out derivative);
    }

    internal static bool TryEncloseChartJet(BSplineSurface surface, RoundedInterval u, RoundedInterval v,
        ChartJet component, out RoundedVector3d enclosure)
    {
        enclosure = default;
        var ku = surface.KnotsU;
        var kv = surface.KnotsV;
        var degreeU = surface.DegreeU;
        var degreeV = surface.DegreeV;
        var firstU = SplineBasis.FindSpan(ku, degreeU, u.Low, SplineKnotSide.Left);
        var lastU = SplineBasis.FindSpan(ku, degreeU, u.High, SplineKnotSide.Right);
        var firstV = SplineBasis.FindSpan(kv, degreeV, v.Low, SplineKnotSide.Left);
        var lastV = SplineBasis.FindSpan(kv, degreeV, v.High, SplineKnotSide.Right);
        var found = false;
        for (var i = firstU; i <= lastU; i++)
        {
            if (ku[i] >= ku[i + 1])
                continue;
            var partU = ClipWithContinuation(ku, degreeU, i, u);
            for (var j = firstV; j <= lastV; j++)
            {
                if (kv[j] >= kv[j + 1])
                    continue;
                var partV = ClipWithContinuation(kv, degreeV, j, v);
                if (!TryReadJet(ku, kv, degreeU, degreeV, surface.ControlPoints, surface.Weights, [],
                        partU, partV, i, j, component != ChartJet.Point, out var jet, continueOuter: true))
                    return false;

                RoundedVector3d value;
                if (component == ChartJet.Point)
                    value = jet.Origin + (jet.Rational ? ReadVector(jet.Point) / jet.Point.Weight : ReadVector(jet.Point));
                else
                {
                    value = jet.Tangent(component == ChartJet.PartialU ? jet.U : jet.V);
                    if (jet.Rational)
                        value /= jet.Point.Weight.Square();
                }
                if (!value.IsFinite)
                    return false;
                enclosure = found ? Hull(enclosure, value) : value;
                found = true;
            }
        }
        return found;

        static RoundedInterval ClipWithContinuation(ReadOnlySpan<double> knots, int degree, int span, RoundedInterval range) =>
            new(span == degree ? range.Low : Math.Max(range.Low, knots[span]),
                span == knots.Length - degree - 2 ? range.High : Math.Min(range.High, knots[span + 1]));
    }

    private static RoundedVector3d Hull(RoundedVector3d first, RoundedVector3d last) =>
        new(first.X.Hull(last.X), first.Y.Hull(last.Y), first.Z.Hull(last.Z));
}
