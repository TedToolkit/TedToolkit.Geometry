// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmSurface::EvaluateNormal and spline tangent recovery in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const double SurfaceNormalLimit = 1e-8;
    private const double SurfaceEffectiveZero = 1e-12;
    private const double SurfaceNeighborhoodTolerance = 1e-5;

    /// <summary>Evaluates the oriented unit normal, with limiting-direction recovery at a degenerate parameter.</summary>
    /// <param name="u">A finite parameter in the active U domain.</param>
    /// <param name="v">A finite parameter in the active V domain.</param>
    /// <param name="normal">The unit direction of the U partial crossed with the V partial, or the zero vector if the operation fails.</param>
    /// <param name="sideU">The side of an interior U knot. Endpoints use the in-domain side.</param>
    /// <param name="sideV">The side of an interior V knot. Endpoints use the in-domain side.</param>
    /// <returns>Whether a unit normal could be determined.</returns>
    /// <remarks>Degenerate evaluations try higher partials and nearby sample directions. At a pole the result can vary along the collapsed boundary.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is outside its domain or a side is invalid.</exception>
    public bool TryEvaluateNormal(
        double u, double v, out Vector3d normal,
        SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
    {
        ValidateDerivativeLocation(u, v, sideU, sideV);
        return TryEvaluateNormalCore(u, v, sideU, sideV, out normal);
    }

    /// <summary>Evaluates the average unit normal near a pole or the unit normal at a regular parameter.</summary>
    /// <param name="u">A finite parameter in the active U domain.</param>
    /// <param name="v">A finite parameter in the active V domain.</param>
    /// <param name="normal">The unit normal, or the zero vector if the operation fails.</param>
    /// <param name="distanceTolerance">The finite, nonnegative model-space distance used to recognize a nearby pole.</param>
    /// <returns>Whether a unit normal could be determined.</returns>
    /// <remarks>
    /// At a pole, 17 normals along a nearby isoparametric curve contribute to the average.
    /// The average may differ from the local direction returned by <see cref="TryEvaluateNormal"/>.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is outside its domain or the tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The pole classification exceeds the available numerical range.</exception>
    public bool TryEvaluateNormalAtSingularity(double u, double v, out Vector3d normal, double distanceTolerance = SurfaceEffectiveZero)
    {
        ValidatePoleTolerance(distanceTolerance, nameof(distanceTolerance));
        const SplineKnotSide right = SplineKnotSide.Right;
        ValidateDerivativeLocation(u, v, right, right);
        var bounds = ActiveSurfaceBounds;
        var singularity = ClassifySingularityCore(u, v, bounds, distanceTolerance, derivativesOnly: false);
        if (singularity == SurfaceSingularDirections.None)
        {
            var sideU = u < Midpoint(bounds.U) ? right : SplineKnotSide.Left;
            var sideV = v < Midpoint(bounds.V) ? right : SplineKnotSide.Left;
            return TryEvaluateNormalCore(u, v, sideU, sideV, out normal);
        }

        normal = default;
        if (singularity == SurfaceSingularDirections.Both)
            return false;

        var singularU = singularity == SurfaceSingularDirections.U;
        var steppedU = singularU ? u : StepOffPole(u, bounds.U);
        var steppedV = singularU ? StepOffPole(v, bounds.V) : v;
        var sum = new Vector3d();
        for (var i = 0; i < 17; i++)
        {
            var sampleU = singularU ? bounds.U.Evaluate(i / 17d) : steppedU;
            var sampleV = singularU ? steppedV : bounds.V.Evaluate(i / 17d);
            if (TryEvaluateNormalCore(sampleU, sampleV, right, right, out var sample))
                sum = sum.Add(sample);
        }

        // Match the native effective-zero check before normalizing the sum.
        return sum.Length >= SurfaceEffectiveZero && sum.TryNormalizeDirection(out normal);

        static double StepOffPole(double value, ParameterInterval range)
        {
            var delta = range.Length / 100;
            var stepped = value + delta;
            stepped = stepped <= range.Max ? stepped : value - delta;
            if (stepped == value)
                stepped = value == range.Max ? Math.BitDecrement(value) : Math.BitIncrement(value);
            return Math.Clamp(stepped, range.Min, range.Max);
        }
    }

    private bool TryEvaluateNormalCore(
        double u, double v, SplineKnotSide sideU, SplineKnotSide sideV, out Vector3d normal)
    {
        var point = ReadScaledSurfaceTangents(u, v, sideU, sideV, out var du, out var dv);
        var minimum = ScaledNumber.From(10 * SurfaceEffectiveZero * (1 + point.MaximumMagnitude));
        if (TryTangentCross(du, dv, minimum, SurfaceNormalLimit, acceptRawCross: true, out normal))
            return true;

        var rawU = du;
        var rawV = dv;
        var bounds = ActiveSurfaceBounds;
        var partials = ReadNormalSecondPartials(u, v, sideU, sideV);
        if (TryRecoverNormalTangents(u, v, sideU, sideV, bounds, minimum, partials, ref du, ref dv) &&
            TryTangentCross(du, dv, minimum, SurfaceNormalLimit, acceptRawCross: true, out normal))
            return true;

        var hasU = TangentIsLongEnough(du, minimum);
        var hasV = TangentIsLongEnough(dv, minimum);
        if (hasU && hasV && TryExtrapolateNormal(u, v, sideU, sideV, bounds, minimum, out normal))
            return true;

        return TryNormalFromSecondPartials(
                hasU ? du : rawU, hasV ? dv : rawV, partials,
                InwardDirection(u, bounds.U), InwardDirection(v, bounds.V), minimum, out normal) ||
            TrySampleNearbyNormal(u, v, sideU, sideV, bounds, minimum, out normal);
    }

    private bool TryRecoverNormalTangents(
        double u, double v, SplineKnotSide sideU, SplineKnotSide sideV, Bounds2d bounds,
        ScaledNumber minimum, (SurfaceTaylorControl UU, SurfaceTaylorControl UV, SurfaceTaylorControl VV) second,
        ref SurfaceTaylorControl du, ref SurfaceTaylorControl dv)
    {
        var lengthU = TangentLength(du);
        var lengthV = TangentLength(dv);
        var shortU = IsShorter(lengthU, minimum);
        var shortV = IsShorter(lengthV, minimum);
        if (!shortU && !shortV)
            return true;

        var signU = InwardDirection(u, bounds.U);
        var signV = InwardDirection(v, bounds.V);
        var replacementU = !shortU ? du : PickReplacement(second.UV, signV, second.UU, signU, minimum);
        var replacementV = !shortV ? dv : PickReplacement(second.UV, signU, second.VV, signV, minimum);
        if (TangentIsLongEnough(replacementU, minimum) && TangentIsLongEnough(replacementV, minimum))
        {
            du = replacementU;
            dv = replacementV;
            return true;
        }

        // If the second partials give no direction, use the nearest usable
        // tangent pair, starting by moving along the better-conditioned axis.
        var preferV = IsShorter(lengthU, lengthV);
        ReadOnlySpan<(double U, double V)> diagonal = [(1, 1), (-1, -1), (-1, 1), (1, -1)];
        for (var step = SurfaceNeighborhoodTolerance; step <= .1; step *= 10)
        {
            for (var i = -1; i < diagonal.Length; i++)
            {
                var (moveU, moveV) = i >= 0 ? diagonal[i] : preferV ? (0, signV) : (signU, 0);
                var testU = Math.Clamp(u + moveU * step, bounds.Min.X, bounds.Max.X);
                var testV = Math.Clamp(v + moveV * step, bounds.Min.Y, bounds.Max.Y);
                if (testU == u && testV == v)
                    continue;
                ReadScaledSurfaceTangents(testU, testV, sideU, sideV, out var sampleU, out var sampleV);
                if (!TangentIsLongEnough(sampleU, minimum) || !TangentIsLongEnough(sampleV, minimum))
                    continue;
                var replacementLength = minimum.Multiply(ScaledNumber.From(1.1));
                if (shortU)
                    du = sampleU.Scale(replacementLength.Divide(TangentLength(sampleU)));
                if (shortV)
                    dv = sampleV.Scale(replacementLength.Divide(TangentLength(sampleV)));
                return true;
            }
        }
        return false;

        static SurfaceTaylorControl PickReplacement(
            SurfaceTaylorControl mixed, double mixedSign, SurfaceTaylorControl pure, double pureSign, ScaledNumber limit)
        {
            if (TryDirection(mixed, mixedSign, limit, out var result) ||
                TryDirection(pure, pureSign, limit, out result))
                return result;
            return default;
        }

        static bool TryDirection(SurfaceTaylorControl candidate, double sign, ScaledNumber limit, out SurfaceTaylorControl result)
        {
            var length = TangentLength(candidate);
            if (length.MagnitudeWithin(limit))
            {
                result = default;
                return false;
            }
            result = candidate.Scale(limit.Multiply(ScaledNumber.From(sign * 1.1)).Divide(length));
            return true;
        }
    }

    private bool TryExtrapolateNormal(
        double u, double v, SplineKnotSide sideU, SplineKnotSide sideV,
        Bounds2d bounds, ScaledNumber minimum, out Vector3d normal)
    {
        var stepU = BoundaryStep(u, bounds.U);
        var stepV = BoundaryStep(v, bounds.V);
        if (stepU == 0 && stepV == 0)
        {
            stepU = (u < Midpoint(bounds.U) ? 1 : -1) * bounds.U.Length;
            stepV = (v < Midpoint(bounds.V) ? 1 : -1) * bounds.V.Length;
        }

        // For parallel first partials, take two samples in the same direction
        // and extrapolate the unit direction back to the requested parameter.
        for (var step = 1e-8; step < .1; step *= 10)
        {
            if (!TrySampleCross(u + step * stepU, v + step * stepV, bounds, sideU, sideV, minimum, out var first))
                continue;
            normal = first;
            if (TrySampleCross(u + 2 * step * stepU, v + 2 * step * stepV, bounds, sideU, sideV, minimum, out var second) &&
                first.Scale(2).Subtract(second).TryNormalizeDirection(out var extrapolated))
                normal = extrapolated;
            return true;
        }
        normal = default;
        return false;

        static double BoundaryStep(double value, ParameterInterval range) =>
            value < range.Min + range.Length / 20 ? range.Length :
            value > range.Max - range.Length / 20 ? -range.Length : 0;
    }

    private static bool TryNormalFromSecondPartials(
        SurfaceTaylorControl du, SurfaceTaylorControl dv,
        (SurfaceTaylorControl UU, SurfaceTaylorControl UV, SurfaceTaylorControl VV) second,
        double signU, double signV, ScaledNumber minimum, out Vector3d normal)
    {
        var (duu, duv, dvv) = second;
        var largeAngle = SurfaceNormalLimit * 1000;
        var mixedU = duv.Scale(ScaledNumber.From(signU));
        var mixedV = duv.Scale(ScaledNumber.From(signV));
        var pureU = duu.Scale(ScaledNumber.From(signU));
        var pureV = dvv.Scale(ScaledNumber.From(signV));
        return TryTangentCross(mixedV, dv, minimum, largeAngle, acceptRawCross: false, out normal) ||
            TryTangentCross(du, mixedU, minimum, largeAngle, acceptRawCross: false, out normal) ||
            TryTangentCross(pureU, dv, minimum, largeAngle, acceptRawCross: false, out normal) ||
            TryTangentCross(du, pureV, minimum, largeAngle, acceptRawCross: false, out normal) ||
            TryTangentCross(duu, duv, minimum, largeAngle, acceptRawCross: false, out normal) ||
            TryTangentCross(duv, dvv, minimum, largeAngle, acceptRawCross: false, out normal) ||
            TryTangentCross(pureU, pureV, minimum, largeAngle, acceptRawCross: false, out normal);
    }

    private bool TrySampleNearbyNormal(
        double u, double v, SplineKnotSide sideU, SplineKnotSide sideV,
        Bounds2d bounds, ScaledNumber minimum, out Vector3d normal)
    {
        var preferred = (sideU == SplineKnotSide.Right ? 1d : -1d, sideV == SplineKnotSide.Right ? 1d : -1d);
        ReadOnlySpan<(double U, double V)> directions = [preferred, (1, 1), (-1, -1), (-1, 1), (1, -1)];
        for (var step = 1e-8; step < .1; step *= 10)
            foreach (var (signU, signV) in directions)
                if (TrySampleCross(u + signU * step * bounds.U.Length, v + signV * step * bounds.V.Length,
                    bounds, sideU, sideV, minimum, out normal))
                    return true;
        normal = default;
        return false;
    }

    private bool TrySampleCross(
        double u, double v, Bounds2d bounds, SplineKnotSide sideU, SplineKnotSide sideV,
        ScaledNumber minimum, out Vector3d normal)
    {
        ReadScaledSurfaceTangents(Math.Clamp(u, bounds.Min.X, bounds.Max.X), Math.Clamp(v, bounds.Min.Y, bounds.Max.Y),
            sideU, sideV, out var du, out var dv);
        return TryTangentCross(du, dv, minimum, SurfaceNormalLimit, acceptRawCross: false, out normal);
    }

    private (SurfaceTaylorControl UU, SurfaceTaylorControl UV, SurfaceTaylorControl VV) ReadNormalSecondPartials(
        double u, double v, SplineKnotSide sideU, SplineKnotSide sideV)
    {
        Span<SurfaceTaylorControl> second = stackalloc SurfaceTaylorControl[5];
        EvaluateDerivativeGridCore(u, v, new(2, 2, true), sideU, sideV, [], second);
        return (second[4], second[3], second[1]);
    }

    private static bool TryTangentCross(
        SurfaceTaylorControl du, SurfaceTaylorControl dv, ScaledNumber minimum,
        double crossLimit, bool acceptRawCross, out Vector3d unit)
    {
        var cross = new SurfaceTaylorControl(
            du.Y.Multiply(dv.Z).Subtract(du.Z.Multiply(dv.Y)),
            du.Z.Multiply(dv.X).Subtract(du.X.Multiply(dv.Z)),
            du.X.Multiply(dv.Y).Subtract(du.Y.Multiply(dv.X)), default);
        var length = TangentLength(cross);
        var limit = ScaledNumber.From(crossLimit);
        if (!acceptRawCross || length.MagnitudeWithin(limit))
        {
            var lengthU = TangentLength(du);
            var lengthV = TangentLength(dv);
            if (!lengthU.MagnitudeWithin(minimum))
                limit = limit.Multiply(lengthU);
            if (!lengthV.MagnitudeWithin(minimum))
                limit = limit.Multiply(lengthV);
            if (length.MagnitudeWithin(limit))
            {
                unit = default;
                return false;
            }
        }

        // Keep both product exponents until the cross product has unit length.
        // A normal can be finite even with nonrepresentable raw partials.
        unit = cross.Scale(ScaledNumber.From(1).Divide(length)).ToVector();
        return true;
    }

    private static ScaledNumber TangentLength(SurfaceTaylorControl tangent) => ScaledLength(tangent.X, tangent.Y, tangent.Z);

    private static bool TangentIsLongEnough(SurfaceTaylorControl tangent, ScaledNumber minimum) =>
        !IsShorter(TangentLength(tangent), minimum);

    private static bool IsShorter(ScaledNumber length, ScaledNumber limit) => !limit.MagnitudeWithin(length);

    internal Bounds2d ActiveSurfaceBounds => new(DomainU.Start, DomainV.Start, DomainU.End, DomainV.End);

    private static double Midpoint(ParameterInterval range) => range.Min + .5 * range.Length;

    private static double InwardDirection(double parameter, ParameterInterval range) => parameter > Midpoint(range) ? -1 : 1;
}
