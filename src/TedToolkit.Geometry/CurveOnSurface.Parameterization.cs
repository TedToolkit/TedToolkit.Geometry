// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the parameter edits in SmCrvOnSurf.cpp, USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class CurveOnSurface
{
    /// <summary>Extracts the portion of the curve over the given interval.</summary>
    /// <param name="interval">A finite interval of positive width within the curve domain.</param>
    /// <returns>A trace on the same surface and clipping rectangle with the original parameterization.</returns>
    /// <remarks>Both new endpoints use their in-domain limits. Cut parameters are used exactly.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The interval is empty, degenerate, or outside the curve domain.</exception>
    /// <exception cref="ArithmeticException">The split cannot be represented with finite controls and positive weights.</exception>
    public CurveOnSurface Extract(ParameterInterval interval) =>
        new(Surface, ParameterCurve.Extract(interval), SurfaceDomain, _continueEndSpans, _useStoredUv);

    /// <summary>Resolves the trim interval on the UV spline without editing it.</summary>
    /// <inheritdoc cref="BSplineCurve.GetTrimInterval" path="/param | /returns | /exception"/>
    public ParameterInterval GetTrimInterval(ParameterInterval interval, double zoneTolerance = SplineTrim.DefaultZoneTolerance) =>
        ParameterCurve.ResolveTrim(interval, zoneTolerance, planar: true).Interval;

    /// <summary>Trims the UV spline using the supplied zone tolerance.</summary>
    /// <param name="interval">The requested finite interval of positive width.</param>
    /// <param name="zoneTolerance">The finite, nonnegative tolerance to apply to the UV spline.</param>
    /// <param name="preserveShortUvSpans">Keeps short UV spans unless an end span collapses to a pole.</param>
    /// <returns>A trace with the trimmed parameters, or this instance when the request covers the domain.</returns>
    /// <exception cref="ArgumentOutOfRangeException">An endpoint is beyond its snap allowance, or a value is invalid.</exception>
    /// <exception cref="ArithmeticException">The trim cannot be represented in the available range.</exception>
    public CurveOnSurface Trim(ParameterInterval interval, double zoneTolerance = SplineTrim.DefaultZoneTolerance,
        bool preserveShortUvSpans = false)
    {
        var curve = ParameterCurve.Trim(interval, zoneTolerance, planar: true, preserveShortSpans: preserveShortUvSpans);
        return ReferenceEquals(curve, ParameterCurve) ? this : new(Surface, curve, SurfaceDomain, _continueEndSpans, _useStoredUv);
    }

    /// <summary>Reverses the traversal of the curve on the same surface and clipping rectangle.</summary>
    /// <remarks>
    /// Source parameter t maps to a + b - t, where a and b are the outermost UV spline knots.
    /// An unclamped curve's active domain is reflected by the same map.
    /// </remarks>
    /// <exception cref="ArithmeticException">Two distinct UV knots would coincide after rounding.</exception>
    public CurveOnSurface Reverse() =>
        new(Surface, ParameterCurve.Reverse(), SurfaceDomain, _continueEndSpans, _useStoredUv);

    /// <summary>Reverses the curve and reflects an interval in its parameterization by the same map.</summary>
    /// <param name="interval">An interval with finite, ordered endpoints.</param>
    /// <returns>The reversed curve and the reflected interval in increasing order.</returns>
    /// <exception cref="ArgumentException">The interval endpoints are invalid.</exception>
    /// <exception cref="ArithmeticException">The reflection cannot preserve distinct knots or finite interval endpoints.</exception>
    public (CurveOnSurface Curve, ParameterInterval Interval) Reverse(ParameterInterval interval)
    {
        var (curve, mapped) = ParameterCurve.Reverse(interval);
        return (new(Surface, curve, SurfaceDomain, _continueEndSpans, _useStoredUv), mapped);
    }

    /// <summary>Affinely maps the active curve domain to a new interval on the same surface and clipping rectangle.</summary>
    /// <param name="domain">The new interval with finite endpoints and finite positive width.</param>
    /// <returns>The reparameterized trace, or this instance when the domains are exactly equal.</returns>
    /// <remarks>The n-th derivative is scaled by the n-th power of the old width divided by the new width.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The new domain is invalid.</exception>
    /// <exception cref="ArithmeticException">The map would merge distinct UV knots or exceed the finite knot range.</exception>
    public CurveOnSurface Reparameterize(ParameterInterval domain)
    {
        var curve = ParameterCurve.Reparameterize(domain);
        return ReferenceEquals(curve, ParameterCurve) ? this : new(Surface, curve, SurfaceDomain, _continueEndSpans, _useStoredUv);
    }
}
