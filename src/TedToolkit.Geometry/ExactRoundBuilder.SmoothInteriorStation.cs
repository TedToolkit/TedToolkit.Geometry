// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the point-station path used by smooth_interior_plan.rs.

using System.Collections.Immutable;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static SmoothInteriorStationSections? ReadSmoothInteriorStationSections(HighOrderRoundSurface3d definition, double station)
    {
        if (definition.Order != 2 || definition.Leader is not LineSegment3d ||
            !(definition.Domain.U.Min < station && station < definition.Domain.U.Max))
            return null;

        const int controlCount = 3 * 2 + 2;
        var before = new HomogeneousTaylorControl[controlCount];
        var after = new HomogeneousTaylorControl[controlCount];
        try
        {
            if (!TryReadSmoothInteriorStationSection(definition, station, SplineKnotSide.Left, before, out var beforeOrigin, out var beforePin) ||
                !TryReadSmoothInteriorStationSection(definition, station, SplineKnotSide.Right, after, out var afterOrigin, out var afterPin) ||
                beforePin.OnFirst != afterPin.OnFirst || beforePin.AlongU != afterPin.AlongU ||
                beforePin.Knot != afterPin.Knot || beforePin.Side == afterPin.Side)
                return null;
            return new(beforeOrigin, ImmutableArray.CreateRange(before), afterOrigin, ImmutableArray.CreateRange(after));
        }
        catch (ArithmeticException)
        {
            return null;
        }
    }

    private static bool TryReadSmoothInteriorStationSection(HighOrderRoundSurface3d definition, double station, SplineKnotSide side,
        Span<HomogeneousTaylorControl> controls, out Point3d origin, out SupportKnotSide pin)
    {
        pin = default;
        var guide = definition.Leader.EvaluateJet(station, side);
        origin = guide.Position;
        Span<Vector2d> rates = stackalloc Vector2d[2];
        if (!origin.IsFinite || !guide.FirstDerivative.TryNormalizeDirection(out var tangent) ||
            guide.ThirdDerivative is not { IsFinite: true } jerk ||
            !TryFindCertificateContacts(definition, station, side, out var first, out var second, rates) ||
            !TryReadSmoothInteriorKnot(definition, first, second, rates, side, out pin))
            return false;

        // Resolve the contact again on the authored knot's actual span. The recovered coordinate
        // can differ from the exact knot by one ULP and does not identify that span by itself.
        if (!TryFindCertificateContacts(definition, station, side, out first, out second, pin))
            return false;
        var a = ReadPatch(definition.First, first, origin, pin.OnFirst ? pin : null);
        var b = ReadPatch(definition.Second, second, origin, pin.OnFirst ? null : pin);
        if (a is null || b is null)
            return false;

        var r1 = definition.First.SignedOffset;
        var r2 = definition.Second.SignedOffset;
        var proof = new BlendStationProof(a, b, Math.Sign(r1), Math.Sign(r2), varying: false);
        var velocity = ScaleStationTangentDerivative(guide.FirstDerivative, guide.SecondDerivative);
        var acceleration = ScaleStationTangentDerivative(guide.FirstDerivative, jerk).Scale(.5);
        var motion = new BlendStationProof.Motion(Taylor(default, guide.FirstDerivative, guide.SecondDerivative.Scale(.5)),
            Taylor(tangent, velocity, acceleration), (Interval)Math.Abs(r1), (Interval)Math.Abs(r2));
        ReadOnlySpan<Interval> guess = [first.X, first.Y, second.X, second.Y];
        Span<Interval> tube = stackalloc Interval[4], root = stackalloc Interval[4];
        if (!proof.TryEnclose(motion, guess, [], tube, root, out var inverse))
            return false;
        var axis = (pin.OnFirst ? 0 : 2) + (pin.AlongU ? 0 : 1);
        var increasing = (pin.Side == SplineKnotSide.Right) == (side == SplineKnotSide.Right);
        // The root encloses the authored knot at this nominal station. The signed rate
        // certifies which support piece the contact follows on the requested station side.
        if (pin.Knot < root[axis].Low || pin.Knot > root[axis].High ||
            !ContainsOnlySmoothInteriorKnot(definition.First.Surface, root[0], root[1], true, pin) ||
            !ContainsOnlySmoothInteriorKnot(definition.Second.Surface, root[2], root[3], false, pin) ||
            !proof.TryReadStationRate(motion, root, inverse, axis, out var rate) || !(increasing ? rate.Low > 0 : rate.High < 0))
            return false;

        var basis = definition.Thumbweight is { } weight ? new HighOrderSectionBasis(2, weight) : null;
        var equalArea = basis is null ? new EqualAreaRoundWeight(2) : null;
        return proof.TryReadHighOrderSection(motion, root, inverse, 2, 2, basis, equalArea, controls, pointJet: true);


        static BlendSupportPatch? ReadPatch(RollingBallSupport support, Point2d contact, Point3d origin, SupportKnotSide? side) =>
            BlendSupportPatch.CreateForDefinition(support, contact, origin, 0,
                side is { AlongU: true } ? side : null, side is { AlongU: false } ? side : null);

        static IntervalTaylorVector Taylor(Vector3d value, Vector3d rate, Vector3d quadratic)
        {
            IntervalTaylor x = (Interval)value.X, y = (Interval)value.Y, z = (Interval)value.Z;
            (x[1], y[1], z[1]) = (rate.X, rate.Y, rate.Z);
            (x[2], y[2], z[2]) = (quadratic.X, quadratic.Y, quadratic.Z);
            return new(x, y, z);
        }
    }

    private static bool TryReadSmoothInteriorKnot(HighOrderRoundSurface3d definition, Point2d first, Point2d second,
        ReadOnlySpan<Vector2d> rates, SplineKnotSide side, out SupportKnotSide knot)
    {
        SupportKnotSide? found = null;
        var compatible = Read(definition.First.Surface, first, rates[0], onFirst: true) &&
            Read(definition.Second.Surface, second, rates[1], onFirst: false);
        knot = found.GetValueOrDefault();
        return compatible && found.HasValue;

        bool Read(ISurface3d support, Point2d contact, Vector2d rate, bool onFirst)
        {
            // Native sided evaluation consumes up to five support partials for this station.
            foreach (var (alongU, parameter, continuity) in BlendSupportPatch.ReadStationKnots(support, required: -1, maximum: 5))
            {
                var coordinate = alongU ? contact.X : contact.Y;
                if (Math.Abs(coordinate - parameter) > 1e-9 * (1 + Math.Abs(parameter)))
                    continue;
                var velocity = alongU ? rate.X : rate.Y;
                if (found is not null || continuity != 2 || velocity == 0 || !double.IsFinite(velocity))
                    return false;
                var crossesRight = (velocity > 0) == (side == SplineKnotSide.Right);
                found = new(onFirst, alongU, parameter, crossesRight ? SplineKnotSide.Right : SplineKnotSide.Left);
            }
            return true;
        }
    }

    private static bool ContainsOnlySmoothInteriorKnot(ISurface3d support, Interval u, Interval v, bool onFirst, SupportKnotSide pin)
    {
        foreach (var (alongU, parameter, _) in BlendSupportPatch.ReadStationKnots(support, required: -1, maximum: 5))
        {
            if (pin.OnFirst == onFirst && pin.AlongU == alongU && pin.Knot == parameter)
                continue;
            var range = alongU ? u : v;
            if (range.Low <= parameter && parameter <= range.High)
                return false;
        }
        return true;
    }
}
