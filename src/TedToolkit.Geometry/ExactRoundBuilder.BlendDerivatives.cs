// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic station and section derivatives in blend/fillet_section/definition.rs and station.rs.

using static TedToolkit.Geometry.CertifiedSplinePartials;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryEvaluateBlendJet(ProceduralBlendDefinition3d definition, double u, double v,
        SplineKnotSide side, bool continueSection, out SurfaceDerivatives3d jet)
    {
        side = ReadRoundDefinitionSide(definition.Domain, u, continueSection && double.IsFinite(v) ? Math.Clamp(v, 0, 1) : v, side);
        jet = default;
        if (definition is ChamferSurface3d { PlanarChart: { } chamfer })
        {
            var (point, du, dv) = chamfer.Evaluate(u, v);
            jet = new(point, du, dv, default, default, default);
            return true;
        }
        if (definition.PlanarRound is { } planar)
            return planar.TryEvaluateJet(u, v, out jet);
        if (definition is HighOrderRoundSurface3d { CoaxialRound: { } coaxial })
            return coaxial.TryEvaluate(u, v, side, 2, out jet);

        var guide = definition.Leader.EvaluateJet(u, side);
        if (!guide.Position.IsFinite || !guide.FirstDerivative.TryNormalizeDirection(out var tangent) ||
            guide.ThirdDerivative is not { IsFinite: true } jerk)
            return false;
        if (definition is HighOrderRoundSurface3d high)
            return TryEvaluateHighOrderJet(high, u, v, side, guide, tangent, jerk, out jet);
        if (definition is not (CircularRoundSurface3d or ChamferSurface3d))
            return false;
        var varying = definition is CircularRoundSurface3d { RadiusLaw: not null };
        var order = varying ? 3 : 2;
        Span<double> scalarsA = [definition.First.SignedOffset, 0, 0, 0];
        Span<double> scalarsB = [definition.Second.SignedOffset, 0, 0, 0];
        if (definition is CircularRoundSurface3d { RadiusLaw: { } law } circular)
        {
            Span<Vector3d> lawDerivatives = stackalloc Vector3d[3];
            var radius = law.EvaluateDerivatives(u, lawDerivatives, side).X;
            if (!(radius > 0 && double.IsFinite(radius)))
                return false;
            var firstSign = Math.Sign(scalarsA[0]);
            var secondSign = Math.Sign(scalarsB[0]);
            ReadOnlySpan<double> lawCoefficients = [radius, lawDerivatives[0].X, lawDerivatives[1].X / 2, lawDerivatives[2].X / 6];
            if (circular.CylindricalSpine is { } cylinder &&
                CylindricalRadiusLawChart.TryEvaluateJet(cylinder, firstSign, secondSign, u, v, ReadScalar(lawCoefficients), out jet))
                return true;
            for (var i = 0; i <= order; i++)
            {
                scalarsA[i] = firstSign * lawCoefficients[i];
                scalarsB[i] = secondSign * lawCoefficients[i];
            }
        }
        var fourth = default(Vector3d);
        if (varying && !TryReadFourthGuideDerivative(definition.Leader, u, side, out fourth))
            return false;

        var first = ReadDefinitionSeed(definition.First with { SignedOffset = scalarsA[0] }, definition.FirstSeed, u, side, order + 1);
        var second = ReadDefinitionSeed(definition.Second with { SignedOffset = scalarsB[0] }, definition.SecondSeed, u, side, order + 1);
        Span<Vector3d> a = stackalloc Vector3d[StationCount];
        Span<Vector3d> b = stackalloc Vector3d[StationCount];
        if (!TrySolveStationContacts(first, second, guide.Position, tangent, definition.Tolerance, order + 1, a, b,
            out _, out _, out var system))
            return false;

        ReadOnlySpan<Vector3d> leaderCoefficients = [default, guide.FirstDerivative, guide.SecondDerivative.Scale(.5), jerk.Divide(6)];
        // The station plane may use an unnormalized tangent series with constant scale.
        ReadOnlySpan<Vector3d> tangentCoefficients = [tangent, ScaleStationTangentDerivative(guide.FirstDerivative, guide.SecondDerivative),
            ScaleStationTangentDerivative(guide.FirstDerivative, jerk).Scale(.5),
            ScaleStationTangentDerivative(guide.FirstDerivative, fourth).Divide(6)];
        var origin = guide.Position.OffsetFrom(default);
        Span<StationScalar> uA = [0, 0, 0, 0], vA = [0, 0, 0, 0], uB = [0, 0, 0, 0], vB = [0, 0, 0, 0];
        Span<StationVector> feetA = stackalloc StationVector[4], feetB = stackalloc StationVector[4];
        Span<StationVector> normalsA = stackalloc StationVector[4], normalsB = stackalloc StationVector[4];
        Span<double> correction = stackalloc double[4];
        for (var k = 1; k <= order; k++)
        {
            if (!TryComposeFootAndNormal(a, uA, vA, k, false, feetA, normalsA) ||
                !TryComposeFootAndNormal(b, uB, vB, k, false, feetB, normalsB))
                return false;
            var currentA = CenterCoefficient(feetA, normalsA, scalarsA, k);
            var currentB = CenterCoefficient(feetB, normalsB, scalarsB, k);
            var plane = system.First.Center.Dot(tangentCoefficients[k]) +
                currentA.Subtract(leaderCoefficients[k]).Dot(tangent);
            for (var j = 1; j < k; j++)
                plane += CenterCoefficient(feetA, normalsA, scalarsA, j).Subtract(leaderCoefficients[j]).Dot(tangentCoefficients[k - j]);
            if (!system.TrySolve(currentA.Subtract(currentB), plane, correction))
                return false;
            uA[k] = correction[0];
            vA[k] = correction[1];
            uB[k] = correction[2];
            vB[k] = correction[3];
        }

        if (!TryComposeFootAndNormal(a, uA, vA, order, false, feetA, normalsA) ||
            !TryComposeFootAndNormal(b, uB, vB, order, false, feetB, normalsB))
            return false;
        var footA = ReadVector(feetA[..(order + 1)], origin);
        var footB = ReadVector(feetB[..(order + 1)], origin);
        if (definition is ChamferSurface3d)
        {
            ReadOnlySpan<HomogeneousTaylorControl> chord = [new(footA, (Interval)1), new(footB, (Interval)1)];
            return BlendDefinitionCertificate.TryEvaluateSection(guide.Position, chord, v, out jet);
        }
        var normalA = ReadVector(normalsA[..(order + 1)]);
        var normalB = ReadVector(normalsB[..(order + 1)]);
        var deltaA = normalA * (ReadScalar(scalarsA) * -1);
        var deltaB = normalB * (ReadScalar(scalarsB) * -1);
        var center = footA - deltaA;
        HomogeneousRoundSection section;
        if (varying)
        {
            if (!HomogeneousRoundSection.TryCreateEnvelope(center, footA, footB, deltaA, deltaB, out section))
                return false;
        }
        else
        {
            var half = (normalA * -Math.Sign(scalarsA[0]) + normalB * -Math.Sign(scalarsB[0])) * .5;
            var squaredWeight = half.SquaredLength();
            if (!(squaredWeight[0].Low > 0))
                return false;
            var weight = squaredWeight.Sqrt();
            section = new(footA, center * weight + (deltaA + deltaB) / (weight * 2), footB, weight);
        }
        Span<HomogeneousTaylorControl> controls = stackalloc HomogeneousTaylorControl[3];
        section.CopyTo(controls);
        return BlendDefinitionCertificate.TryEvaluateSection(guide.Position, controls, v, out jet);
    }

    private static bool TryEvaluateHighOrderJet(HighOrderRoundSurface3d definition, double u, double v,
        SplineKnotSide side, CurveDerivatives3d guide, Vector3d tangent, Vector3d jerk, out SurfaceDerivatives3d jet)
    {
        jet = default;
        var first = ReadDefinitionSeed(definition.First, definition.FirstSeed, u, side, 2, out var firstDirection);
        var second = ReadDefinitionSeed(definition.Second, definition.SecondSeed, u, side, 2, out var secondDirection);
        Span<Vector3d> partialsA = stackalloc Vector3d[StationCount], partialsB = stackalloc Vector3d[StationCount];
        if (!TrySolveStationContacts(first, second, guide.Position, tangent, definition.Tolerance, 2, partialsA, partialsB,
            out var pointA, out var pointB, out _))
            return false;
        var a = ReadDefinitionContact(definition.First, pointA, firstDirection, definition.Order + 2);
        var b = ReadDefinitionContact(definition.Second, pointB, secondDirection, definition.Order + 2);
        var patchA = ReadPatch(a, true);
        var patchB = ReadPatch(b, false);
        if (patchA is null || patchB is null)
            return false;

        var r1 = definition.First.SignedOffset;
        var r2 = definition.Second.SignedOffset;
        var proof = new BlendStationProof(patchA, patchB, Math.Sign(r1), Math.Sign(r2), varying: false);
        var velocity = ScaleStationTangentDerivative(guide.FirstDerivative, guide.SecondDerivative);
        var acceleration = ScaleStationTangentDerivative(guide.FirstDerivative, jerk).Scale(.5);
        var motion = new BlendStationProof.Motion(ReadTaylor(default, guide.FirstDerivative, guide.SecondDerivative.Scale(.5)),
            ReadTaylor(tangent, velocity, acceleration), (Interval)Math.Abs(r1), (Interval)Math.Abs(r2));
        ReadOnlySpan<Interval> guess = [pointA.X, pointA.Y, pointB.X, pointB.Y];
        Span<Interval> tube = stackalloc Interval[4], root = stackalloc Interval[4];
        if (!proof.TryEnclose(motion, guess, [], tube, root, out var inverse))
            return false;
        var basis = definition.Thumbweight is { } weight ? new HighOrderSectionBasis(definition.Order, weight) : null;
        var equalArea = basis is null ? new EqualAreaRoundWeight(definition.Order) : null;
        Span<HomogeneousTaylorControl> controls = stackalloc HomogeneousTaylorControl[3 * definition.Order + 2];
        return proof.TryReadHighOrderSection(motion, root, inverse, 2, definition.Order, basis, equalArea, controls, pointJet: true) &&
            BlendDefinitionCertificate.TryEvaluateSection(guide.Position, controls, v, out jet);

        BlendSupportPatch? ReadPatch(RoundStationSupport contact, bool onFirst) => BlendSupportPatch.CreateForDefinition(
            contact.Support, contact.Seed, guide.Position, 0,
            contact.SideU is { } su ? new SupportKnotSide(onFirst, true, contact.Seed.X, su) : null,
            contact.SideV is { } sv ? new SupportKnotSide(onFirst, false, contact.Seed.Y, sv) : null);

        static IntervalTaylorVector ReadTaylor(Vector3d value, Vector3d rate, Vector3d quadratic) =>
            new(ReadScalar([value.X, rate.X, quadratic.X]), ReadScalar([value.Y, rate.Y, quadratic.Y]),
                ReadScalar([value.Z, rate.Z, quadratic.Z]));
    }

    private static Vector3d CenterCoefficient(ReadOnlySpan<StationVector> foot, ReadOnlySpan<StationVector> normal,
        ReadOnlySpan<double> distance, int order)
    {
        var center = foot[order].Value;
        for (var j = 0; j <= order; j++)
            center = center.Add(normal[order - j].Value.Scale(distance[j]));
        return center;
    }

    private static IntervalTaylor ReadScalar(ReadOnlySpan<double> coefficients)
    {
        IntervalTaylor result = default;
        for (var i = 0; i < coefficients.Length; i++)
            result[i] = coefficients[i];
        return result;
    }

    private static IntervalTaylorVector ReadVector(ReadOnlySpan<StationVector> coefficients, Vector3d origin = default)
    {
        IntervalTaylor x = default, y = default, z = default;
        for (var i = 0; i < coefficients.Length; i++)
        {
            var value = i == 0 ? coefficients[i].Value.Subtract(origin) : coefficients[i].Value;
            (x[i], y[i], z[i]) = (value.X, value.Y, value.Z);
        }
        return new(x, y, z);
    }

    private static bool TryReadFourthGuideDerivative(ICurve3d guide, double parameter, SplineKnotSide side, out Vector3d fourth)
    {
        Span<Vector3d> derivatives = stackalloc Vector3d[4];
        switch (guide)
        {
            case BSplineCurve spline:
                spline.EvaluateDerivatives(parameter, derivatives, side);
                break;
            case HomogeneousBSplineCurve spline:
                spline.EvaluateDerivatives(parameter, derivatives, side);
                break;
            case Circle3d or CircularArc3d or Ellipse3d:
                fourth = guide.EvaluateJet(parameter, side).SecondDerivative.Scale(-1);
                return fourth.IsFinite;
            case Line3d or LineSegment3d:
                fourth = default;
                return true;
            default:
                fourth = default;
                return false;
        }
        fourth = derivatives[3];
        return fourth.IsFinite;
    }
}
