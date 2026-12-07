// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts trim_rail_curves_resolved and snap_rail_end_to_knot in blend/fillet_geom/p5.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A trimmed blend rail and its two synchronized parameter curves.</summary>
/// <param name="Curve">The spatial rail over its retained parameter interval.</param>
/// <param name="SupportParameters">The original support's UV curve, when supplied, embedded in XY.</param>
/// <param name="BlendParameters">The blend's isoparametric UV curve embedded in XY.</param>
public sealed record TrimmedBlendRail(BSplineCurve Curve, BSplineCurve? SupportParameters, BSplineCurve BlendParameters);

public static partial class ExactRoundBuilder
{
    /// <summary>Trims a rail and its parameter curves to the usable section endpoints.</summary>
    /// <param name="blend">The blend surface, with U along the rail and the rail at either V boundary.</param>
    /// <param name="rail">The spatial rail in the blend's U parameterization.</param>
    /// <param name="supportParameters">The original support's UV curve aligned with the rail, or null when unavailable.</param>
    /// <param name="start">The desired start point, or null to retain the current start.</param>
    /// <param name="end">The desired end point, or null to retain the current end.</param>
    /// <param name="maximumGap">The positive finite model-space allowance for the rail lift and endpoint projections.</param>
    /// <param name="zoneTolerance">The nonnegative finite arc-length limit for discarding a short end span.</param>
    /// <param name="trimmed">The spatial rail and synchronized UV curves on success.</param>
    /// <param name="cancellationToken">Cancels the length checks.</param>
    /// <returns>True when the blend side and a usable retained interval can be determined.</returns>
    /// <remarks>
    /// A cut may move inward to the next knot if the intervening arc length can be bounded by the zone tolerance.
    /// <see cref="Brep.TryReconnectTrimmedBlendRail"/> installs the result and reconnects the neighboring trims
    /// on an existing two-face rail.
    /// Coincident requested endpoints keep closed or collapsed rails intact. An open rail with one isolated
    /// self-intersection retains the span between its two visits.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The blend or rail is null.</exception>
    /// <exception cref="ArgumentException">An endpoint or the support parameter domain is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryTrimBlendRail(BSplineSurface blend, BSplineCurve rail, BSplineCurve? supportParameters,
        Point3d? start, Point3d? end, double maximumGap, double zoneTolerance,
        [NotNullWhen(true)] out TrimmedBlendRail? trimmed, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(blend);
        ArgumentNullException.ThrowIfNull(rail);
        if (start is { IsFinite: false } || end is { IsFinite: false })
            throw new ArgumentException("The requested endpoints must be finite.");
        if (!(maximumGap > 0 && double.IsFinite(maximumGap)))
            throw new ArgumentOutOfRangeException(nameof(maximumGap));
        if (!(zoneTolerance >= 0 && double.IsFinite(zoneTolerance)))
            throw new ArgumentOutOfRangeException(nameof(zoneTolerance));
        var domain = new ParameterInterval(rail.DomainStart, rail.DomainEnd);
        if (supportParameters is { } support && (support.DomainStart > domain.Min || support.DomainEnd < domain.Max))
            throw new ArgumentException("The support parameter curve must cover the rail.", nameof(supportParameters));

        trimmed = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (domain.Min < blend.DomainU.Start || domain.Max > blend.DomainU.End)
            return false;

        try
        {
            var side = blend.DomainV.Start;
            if (!rail.FitsAlignedCurve(blend.CreateIsoCurveAtV(side, domain), maximumGap))
            {
                side = blend.DomainV.End;
                if (!rail.FitsAlignedCurve(blend.CreateIsoCurveAtV(side, domain), maximumGap))
                    return false;
            }

            var lo = domain.Min;
            var hi = domain.Max;
            if (start is { } a && end is { } b && a.OffsetFrom(b).Length <= maximumGap)
            {
                if (rail.Evaluate(lo).OffsetFrom(rail.Evaluate(hi, SplineKnotSide.Left)).Length > maximumGap)
                {
                    var crossings = rail.IntersectSelf(maximumGap, domain);
                    if (crossings is { Points: [{ } hit], LinearOverlaps.Length: 0, CurvedOverlaps.Length: 0 })
                        (lo, hi) = (hit.FirstParameter, hit.SecondParameter);
                }
            }
            else
            {
                if (start is { } from)
                {
                    if (!TryReadRailCut(from, domain, out lo))
                        return false;
                    lo = SnapBlendRailCut(rail, domain, lo, fromStart: true, zoneTolerance, cancellationToken);
                }
                if (end is { } to)
                {
                    if (!TryReadRailCut(to, new(lo, hi), out hi))
                        return false;
                    hi = SnapBlendRailCut(rail, new(lo, domain.Max), hi, fromStart: false, zoneTolerance, cancellationToken);
                }
            }

            if (!(lo < hi))
                return false;
            var retained = new ParameterInterval(lo, hi);
            var uv = new BSplineCurve(1, [new(lo, side, 0), new(hi, side, 0)], [lo, lo, hi, hi]);
            trimmed = new(Trim(rail), supportParameters is { } original ? Trim(original) : null, uv);
            return true;

            BSplineCurve Trim(BSplineCurve curve) => lo == curve.DomainStart && hi == curve.DomainEnd ? curve : curve.Extract(retained);
        }
        catch (ArithmeticException)
        {
            return false;
        }

        bool TryReadRailCut(Point3d target, ParameterInterval search, out double parameter)
        {
            var choices = rail.SolvePoint(target, new(SingleResult: true, DistanceLimit: maximumGap), search);
            parameter = choices.Length == 1 ? choices[0].Parameters.Min : default;
            return choices.Length == 1 && choices[0].Distance <= maximumGap && !choices[0].IsRange;
        }
    }

    private static double SnapBlendRailCut(BSplineCurve rail, ParameterInterval domain, double parameter, bool fromStart,
        double tolerance, CancellationToken cancellationToken)
    {
        if (tolerance == 0)
            return parameter;

        var knots = rail.Knots;
        var index = knots.BinarySearch(parameter);
        if (index < 0)
            index = fromStart ? ~index : ~index - 1;
        else
        {
            do
                index += fromStart ? 1 : -1;
            while ((uint)index < (uint)knots.Length && knots[index] == parameter);
        }
        if ((uint)index >= (uint)knots.Length || !(domain.Min < knots[index] && knots[index] < domain.Max))
            return parameter;

        return rail.TryGetLengthBounds(new(parameter, knots[index]), tolerance / 100, out var bounds, cancellationToken) &&
            bounds.Upper <= tolerance ? knots[index] : parameter;
    }
}
