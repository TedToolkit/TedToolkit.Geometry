// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts coincidence_bound in solidcore/src/boolean/api_brep.rs. See NOTICE.

namespace TedToolkit.Geometry;

public static partial class CurveProximity
{
    /// <summary>Tries to bound the two-way distance between bounded curves for a coincidence test.</summary>
    /// <param name="first">The first curve.</param>
    /// <param name="firstRange">A finite active interval of positive length on the first curve.</param>
    /// <param name="second">The second curve.</param>
    /// <param name="secondRange">A finite active interval of positive length on the second curve.</param>
    /// <param name="upperBound">The certified bound in model units on success.</param>
    /// <returns>True when the available enclosures prove a finite upper bound.</returns>
    /// <remarks>
    /// Line pairs use the better of the two endpoint pairings. Polynomial splines require a common parameter interval.
    /// A conic with another conic or spline can use a shared open half-turn on a reference circle.
    /// </remarks>
    /// <exception cref="ArgumentNullException">A curve is null.</exception>
    public static bool TryGetCoincidenceBound(ICurve3d first, ParameterInterval firstRange, ICurve3d second,
        ParameterInterval secondRange, out double upperBound)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        upperBound = 0;
        if (!IsCoincidenceInterval(first, firstRange) || !IsCoincidenceInterval(second, secondRange))
            return false;

        try
        {
            if (first is Line3d or LineSegment3d && second is Line3d or LineSegment3d)
                return TryBoundLinePair(first, firstRange, second, secondRange, out upperBound);
            if (first is BSplineCurve a && second is BSplineCurve b)
            {
                upperBound = a.GetCertifiedHausdorffBound(b, firstRange, secondRange);
                return true;
            }
            var reference = ReadCoincidenceCircle(first) ?? ReadCoincidenceCircle(second);
            return reference is { } circle && TryGetCircularRunBound(first, firstRange, second, secondRange, circle, out upperBound);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            return false;
        }
    }

    private static bool IsCoincidenceInterval(ICurve3d curve, ParameterInterval range) =>
        range.Length > 0 && double.IsFinite(range.Length) && curve.DomainStart <= range.Min && range.Max <= curve.DomainEnd;

    private static Circle3d? ReadCoincidenceCircle(ICurve3d curve) => curve switch
    {
        Ellipse3d { XRadius: > 0, YRadius: > 0 } ellipse => new(ellipse.Frame, ellipse.XRadius),
        EllipticalArc3d { Ellipse: { XRadius: > 0, YRadius: > 0 } support } => new(support.Frame, support.XRadius),
        _ => ReadCircularReference(curve),
    };

    private static bool TryBoundLinePair(ICurve3d first, ParameterInterval firstRange, ICurve3d second,
        ParameterInterval secondRange, out double upperBound)
    {
        upperBound = 0;
        if (!CertifiedCurveSegments.TryGetPoint(first, firstRange.Min, SplineKnotSide.Right, out var a0) ||
            !CertifiedCurveSegments.TryGetPoint(first, firstRange.Max, SplineKnotSide.Left, out var a1) ||
            !CertifiedCurveSegments.TryGetPoint(second, secondRange.Min, SplineKnotSide.Right, out var b0) ||
            !CertifiedCurveSegments.TryGetPoint(second, secondRange.Max, SplineKnotSide.Left, out var b1))
            return false;

        var forward = Math.Max((a0 - b0).ScaledLength().High, (a1 - b1).ScaledLength().High);
        var reverse = Math.Max((a0 - b1).ScaledLength().High, (a1 - b0).ScaledLength().High);
        var bound = Math.Min(forward, reverse);
        if (!double.IsFinite(bound))
            return false;
        upperBound = bound;
        return true;
    }
}
