// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmCrvOnSurf::GetKnots, GetNumberNaturalKnots, and CalculateContinuities in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Represents a potential continuity change along a curve on a surface.</summary>
/// <param name="Parameter">The location in the UV curve's parameter domain.</param>
/// <param name="UvKnotMultiplicity">The multiplicity in the UV spline, or zero for a surface contact alone.</param>
/// <param name="CubicMultiplicity">The nominal cubic knot multiplicity used by the native break convention.</param>
public readonly record struct CurveOnSurfaceBreak(double Parameter, int UvKnotMultiplicity, int CubicMultiplicity);

/// <summary>Represents the two-sided spatial continuity at a curve-on-surface break.</summary>
/// <param name="Break">The source parameter and break multiplicities.</param>
/// <param name="Continuity">The parametric and geometric orders. The natural endpoints are marked discontinuous.</param>
public readonly record struct CurveOnSurfaceBreakContinuity(CurveOnSurfaceBreak Break, CurveContinuity Continuity);

public sealed partial class CurveOnSurface
{
    private BreakSite[]? _breakSites;

    /// <summary>Gets the distinct active UV knots and surface knot-line contacts in ascending curve parameter order.</summary>
    /// <param name="interval">The optional closed subinterval of the curve's natural domain.</param>
    /// <returns>The original breaks in the interval, including either natural endpoint when selected.</returns>
    /// <remarks>
    /// Contacts include isolated touches and the ends of overlaps. The clipping rectangle's edges also
    /// contribute contacts. A subinterval filters the natural list without adding artificial breaks.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The interval lies outside the curve's natural domain or is invalid.</exception>
    /// <exception cref="ArithmeticException">A knot-line intersection exceeds the available precision.</exception>
    public CurveOnSurfaceBreak[] GetBreaks(ParameterInterval? interval = null)
    {
        var range = ValidateBreakInterval(interval);
        return ReadBreakSites().Where(site => Includes(range, site.Break.Parameter)).Select(site => site.Break).ToArray();
    }

    /// <summary>Gets the sum of the nominal cubic multiplicities of the natural breaks.</summary>
    /// <returns>The knot count under the same cubic convention as <see cref="GetBreaks"/>.</returns>
    /// <exception cref="ArithmeticException">A knot-line intersection or the sum exceeds the available range.</exception>
    public int GetCubicKnotCount() => ReadBreakSites().Sum(site => site.Break.CubicMultiplicity);

    /// <summary>Classifies the spatial continuity at each selected break.</summary>
    /// <param name="interval">The optional closed subinterval of the curve's natural domain.</param>
    /// <param name="angleToleranceRadians">The angular tolerance for tangent and principal normal comparisons, from zero to π.</param>
    /// <returns>The componentwise minimum at selected interior breaks, or null if there are none, and the classified breaks.</returns>
    /// <remarks>An interior break at either query boundary retains its two natural curve limits.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The interval or angle tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The intersections or derivatives cannot be classified in the available range.</exception>
    public (CurveContinuity? MinimumInterior, CurveOnSurfaceBreakContinuity[] Breaks) GetBreakContinuities(
        ParameterInterval? interval = null, double angleToleranceRadians = Math.PI / 360)
    {
        var range = ValidateBreakInterval(interval);
        if (!(0 <= angleToleranceRadians && angleToleranceRadians <= Math.PI))
            throw new ArgumentOutOfRangeException(nameof(angleToleranceRadians));

        CurveContinuity? minimum = null;
        var result = new List<CurveOnSurfaceBreakContinuity>();
        foreach (var site in ReadBreakSites())
        {
            var parameter = site.Break.Parameter;
            if (!Includes(range, parameter))
                continue;
            var continuity = default(CurveContinuity);
            if (DomainStart < parameter && parameter < DomainEnd)
            {
                var left = EvaluateJetAtLimit(parameter, SplineKnotSide.Left, site.Left);
                var right = EvaluateJetAtLimit(parameter, SplineKnotSide.Right, site.Right);
                if (!CurveContinuity.TryCompare(left, right, out continuity, angleToleranceRadians))
                    throw new ArithmeticException("The curve-on-surface limits cannot be classified in the available range.");
                minimum = minimum is { } previous
                    ? new(previous.Parametric < continuity.Parametric ? previous.Parametric : continuity.Parametric,
                        previous.Geometric < continuity.Geometric ? previous.Geometric : continuity.Geometric)
                    : continuity;
            }
            result.Add(new(site.Break, continuity));
        }
        return (minimum, result.ToArray());
    }

    private BreakSite[] ReadBreakSites() =>
        Volatile.Read(ref _breakSites) ?? LazyInitializer.EnsureInitialized(ref _breakSites, BuildBreakSites);

    private bool TryGetBreakSite(double parameter, out BreakSite site)
    {
        var sites = ReadBreakSites();
        var lower = 0;
        var upper = sites.Length - 1;
        while (lower <= upper)
        {
            var mid = lower + (upper - lower) / 2;
            site = sites[mid];
            if (parameter < site.Break.Parameter)
                upper = mid - 1;
            else if (parameter > site.Break.Parameter)
                lower = mid + 1;
            else
                return true;
        }
        site = default;
        return false;
    }

    private BreakSite[] BuildBreakSites()
    {
        var sites = new SortedDictionary<double, BreakSite>();
        var knots = ParameterCurve.Knots;
        for (var first = 0; first < knots.Length;)
        {
            var parameter = knots[first];
            var next = first + 1;
            while (next < knots.Length && knots[next] == parameter)
                next++;
            if (DomainStart <= parameter && parameter <= DomainEnd)
            {
                var count = next - first;
                var cubic = parameter == DomainStart || parameter == DomainEnd ? 4 : Math.Max(1, count + 3 - ParameterCurve.Degree);
                sites.Add(parameter, new(new(parameter, count, cubic), default, default));
            }
            first = next;
        }

        AddAxisContacts(Surface.KnotsU, SurfaceDomain.Min.X, SurfaceDomain.Max.X, alongU: true);
        AddAxisContacts(Surface.KnotsV, SurfaceDomain.Min.Y, SurfaceDomain.Max.Y, alongU: false);
        return sites.Values.ToArray();

        void AddAxisContacts(ReadOnlySpan<double> surfaceKnots, double minimum, double maximum, bool alongU)
        {
            AddLine(minimum, alongU);
            var previous = minimum;
            foreach (var knot in surfaceKnots)
            {
                if (!(previous < knot && knot < maximum))
                    continue;
                AddLine(knot, alongU);
                previous = knot;
            }
            AddLine(maximum, alongU);
        }

        void AddLine(double knot, bool alongU)
        {
            var plane = alongU ? new Plane3d(new(knot, 0, 0), new(1, 0, 0)) : new Plane3d(new(0, knot, 0), new(0, 1, 0));
            var (contacts, regions) = ParameterCurve.AnalyzePlane(plane, null, 0);
            var index = 0;
            foreach (var contact in contacts)
            {
                AddContact(contact.Parameters.Min, contact.Side);
                if (contact.IsRange)
                    AddContact(contact.Parameters.Max, SplineKnotSide.Left);
            }

            void AddContact(double parameter, SplineKnotSide witnessSide)
            {
                if (!(DomainStart < parameter && parameter < DomainEnd))
                    return;
                if (!sites.TryGetValue(parameter, out var site))
                    site = new(new(parameter, 0, 2), default, default);
                while (index < regions.Count && regions[index].Parameters.Max < parameter)
                    index++;
                var left = index < regions.Count && regions[index].Parameters.Max == parameter
                    ? regions[index].Side : (CurvePlaneSide?)null;
                var next = left.HasValue ? index + 1 : index;
                var right = next < regions.Count && regions[next].Parameters.Min == parameter
                    ? regions[next].Side : (CurvePlaneSide?)null;
                var positionJump = ParameterCurve.HasPointQueryBreak(parameter);
                if (!positionJump || witnessSide == SplineKnotSide.Left)
                    site = site with { Left = WithContact(site.Left, alongU, new(knot, left)) };
                if (!positionJump || witnessSide == SplineKnotSide.Right)
                    site = site with { Right = WithContact(site.Right, alongU, new(knot, right)) };
                sites[parameter] = site;
            }
        }
    }

    private ParameterInterval ValidateBreakInterval(ParameterInterval? interval)
    {
        var range = interval ?? new ParameterInterval(DomainStart, DomainEnd);
        if (!(DomainStart <= range.Min && range.Min <= range.Max && range.Max <= DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(interval));
        return range;
    }

    private static bool Includes(ParameterInterval interval, double parameter) =>
        interval.Min <= parameter && parameter <= interval.Max;

    private static BreakLimit WithContact(BreakLimit limit, bool alongU, BreakAxis axis) =>
        alongU ? limit with { U = axis } : limit with { V = axis };

    private readonly record struct BreakSite(CurveOnSurfaceBreak Break, BreakLimit Left, BreakLimit Right);
    private readonly record struct BreakLimit(BreakAxis U, BreakAxis V);
    private readonly record struct BreakAxis(double? Knot, CurvePlaneSide? Approach);
}
