// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts smgu_ClassifyTolerantIntersection in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>The local contact established by two curve evaluations.</summary>
public enum CurveIntersectionContactKind
{
    /// <summary>The positions are farther apart than the intersection tolerance.</summary>
    Disjoint,
    /// <summary>The positions meet within tolerance and no shared tangent was established.</summary>
    Crossing,
    /// <summary>The positions and tangent lines agree within tolerance.</summary>
    Tangent,
    /// <summary>The tangent evaluations also have coincident osculating geometry within tolerance.</summary>
    OsculatingCoincidence,
}

/// <summary>The contact classification and local gap properties of two curve evaluations.</summary>
/// <param name="Kind">The local contact kind.</param>
/// <param name="IsTolerant">Whether the position gap exceeds coordinate-scaled numerical zero.</param>
/// <param name="IsGapStationary">Whether the gap is numerically zero or perpendicular to all available tangents.</param>
public readonly record struct CurveIntersectionContact(
    CurveIntersectionContactKind Kind, bool IsTolerant, bool IsGapStationary)
{
    /// <summary>Classifies the local contact of two curve evaluations at given positions.</summary>
    /// <param name="first">The first evaluation, with its first and second derivatives.</param>
    /// <param name="second">The second evaluation, with its first and second derivatives.</param>
    /// <param name="tolerance">The nonnegative spatial tolerance for position and osculating-geometry comparisons.</param>
    /// <param name="contact">The contact classification and gap flags.</param>
    /// <returns>False for invalid input or a non-finite intermediate needed for classification.</returns>
    /// <remarks>Osculating coincidence applies to the two local approximations. Tilted osculating circles use a sampled gap.</remarks>
    public static bool TryClassify(CurveDerivatives3d first, CurveDerivatives3d second, double tolerance,
        out CurveIntersectionContact contact)
    {
        contact = default;
        if (!double.IsFinite(tolerance) || tolerance < 0 || !first.Position.IsFinite || !second.Position.IsFinite ||
            !first.FirstDerivative.IsFinite || !second.FirstDerivative.IsFinite ||
            !first.SecondDerivative.IsFinite || !second.SecondDerivative.IsFinite)
            return false;

        var gap = second.Position.OffsetFrom(first.Position);
        var distance = gap.Length;
        if (!double.IsFinite(distance))
            return false;

        var firstRegular = first.FirstDerivative.TryNormalizeDirection(out var firstTangent);
        var secondRegular = second.FirstDerivative.TryNormalizeDirection(out var secondTangent);
        var numericalZero = Line3d.EffectiveZero * first.Position.MaximumMagnitude +
            Line3d.EffectiveZero * (1 + second.Position.MaximumMagnitude);
        var tolerant = distance > numericalZero;
        var gapUnit = tolerant ? gap.Divide(distance) : default;
        var stationary = !tolerant || (Math.Abs(gapUnit.Dot(firstTangent)) <= Line3d.EffectiveZero &&
            Math.Abs(gapUnit.Dot(secondTangent)) <= Line3d.EffectiveZero);
        var kind = distance <= tolerance ? CurveIntersectionContactKind.Crossing : CurveIntersectionContactKind.Disjoint;
        if (kind == CurveIntersectionContactKind.Crossing && firstRegular && secondRegular)
        {
            var angle = LineAngle(firstTangent, secondTangent);
            if (angle <= Math.Atan(tolerance / 5))
            {
                if (!TryCompareOsculatingGeometry(first, second, gap, angle, tolerance, out var same))
                    return false;
                kind = same ? CurveIntersectionContactKind.OsculatingCoincidence : CurveIntersectionContactKind.Tangent;
            }
        }

        contact = new(kind, tolerant, stationary);
        return true;
    }

    private static bool TryCompareOsculatingGeometry(CurveDerivatives3d first, CurveDerivatives3d second,
        Vector3d gap, double angle, double tolerance, out bool coincident)
    {
        coincident = false;
        if (!(first with { Position = default, ThirdDerivative = null }).TryGetFrenetFrame(out var a) ||
            !(second with { Position = gap.AsPoint(), ThirdDerivative = null }).TryGetFrenetFrame(out var b))
            return false;

        var firstStraight = a.Curvature < Line3d.EffectiveZero;
        var secondStraight = b.Curvature < Line3d.EffectiveZero;
        if (firstStraight || secondStraight)
        {
            coincident = firstStraight && secondStraight && angle <= Line3d.EffectiveZero;
            return true;
        }

        if (!TryCreateOsculatingCircle(a, out var firstCircle) || !TryCreateOsculatingCircle(b, out var secondCircle))
            return false;

        const double roundoff = 8 * 2.220446049250313e-16;
        var limit = tolerance + roundoff * Math.Max(firstCircle.Radius, secondCircle.Radius);
        var firstNormal = firstCircle.Frame.ZAxis;
        var secondNormal = secondCircle.Frame.ZAxis;
        if (firstNormal.Cross(secondNormal) == default)
        {
            var centers = secondCircle.Center.OffsetFrom(firstCircle.Center);
            var planar = centers.Cross(firstNormal).Length + Math.Abs(firstCircle.Radius - secondCircle.Radius);
            coincident = double.Hypot(planar, centers.Dot(firstNormal)) <= limit;
            return true;
        }

        if (!firstCircle.TryEstimateMaximumGapTo(secondCircle, out var forward) ||
            !secondCircle.TryEstimateMaximumGapTo(firstCircle, out var reverse))
            return false;
        coincident = Math.Max(forward.Distance, reverse.Distance) <= limit;
        return true;
    }

    private static bool TryCreateOsculatingCircle(FrenetFrame3d frame, out Circle3d circle)
    {
        circle = default;
        if (frame.Normal is not { } normal)
            return false;
        var radius = 1 / frame.Curvature;
        var center = frame.Position.Along(normal, radius);
        if (!Frame3d.TryCreateFromStep(center, frame.Tangent.Cross(normal), normal.Scale(-1), out var placement))
            return false;
        circle = new(placement, radius);
        return true;
    }

    private static double LineAngle(Vector3d a, Vector3d b) =>
        Math.Atan2(a.Cross(b).Length, Math.Abs(a.Dot(b)));
}
