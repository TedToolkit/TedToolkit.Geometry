// Adapts the circular section skin in SolidCore's blend/fillet_standard_solver/{p1,p2}.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Skins circular sections between rebuilt round rails and makes their boundary edges and end sections.</summary>
    /// <param name="rails">The centerline and two spatial rails with a common parameter interval.</param>
    /// <param name="maximumDeviation">The finite positive model-space tolerance for sampled section checks and boundary joins.</param>
    /// <param name="sheet">The open B-rep face on success.</param>
    /// <param name="closeSeam">Whether to share one end-section edge when both ends of the skin join.</param>
    /// <param name="cancellationToken">Cancels section construction and skin refinement.</param>
    /// <returns>True when the circular sections and corresponding boundary topology can be made.</returns>
    /// <remarks>
    /// U uses the rebuilt curves' parameter and V crosses from the first rail to the second.
    /// Nondegenerate ends become isoparametric edges. Nearly coincident rail ends are joined at their midpoint
    /// and represented by a singular trim. The skin keeps its two boundary rails, including any endpoint joins.
    /// This construction uses rational minor arcs for equal-radius contacts and keeps both endpoints when the fitted
    /// radii differ slightly. It checks interstitial sections at sampled parameters.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The rail set or a required spatial curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The deviation is invalid.</exception>
    /// <exception cref="ArgumentException">The three spatial curves have different active intervals.</exception>
    /// <exception cref="OperationCanceledException">The token was canceled.</exception>
    public static bool TryCreateRebuiltRoundSheet(RebuiltRoundRails rails, double maximumDeviation,
        [NotNullWhen(true)] out Brep? sheet, bool closeSeam = false, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(rails);
        ArgumentNullException.ThrowIfNull(rails.Centerline);
        ArgumentNullException.ThrowIfNull(rails.FirstRail);
        ArgumentNullException.ThrowIfNull(rails.SecondRail);
        if (!(maximumDeviation > 0 && double.IsFinite(maximumDeviation)))
            throw new ArgumentOutOfRangeException(nameof(maximumDeviation));
        cancellationToken.ThrowIfCancellationRequested();

        var center = rails.Centerline;
        var u = new ParameterInterval(center.DomainStart, center.DomainEnd);
        if (rails.FirstRail.DomainStart != u.Min || rails.FirstRail.DomainEnd != u.Max ||
            rails.SecondRail.DomainStart != u.Min || rails.SecondRail.DomainEnd != u.Max)
            throw new ArgumentException("The three spatial curves must have the same active interval.", nameof(rails));

        sheet = null;
        try
        {
            var first = rails.FirstRail.Extract(u);
            var second = rails.SecondRail.Extract(u);
            var startA = first.Evaluate(u.Min);
            var startB = second.Evaluate(u.Min);
            var endA = first.Evaluate(u.Max);
            var endB = second.Evaluate(u.Max);
            var tipStart = startA.OffsetFrom(startB).Length < maximumDeviation;
            var tipEnd = endA.OffsetFrom(endB).Length < maximumDeviation;

            if (closeSeam)
            {
                if (tipStart || tipEnd || endA.OffsetFrom(startA).Length > maximumDeviation / 4 ||
                    endB.OffsetFrom(startB).Length > maximumDeviation / 4 ||
                    center.Evaluate(u.Max).OffsetFrom(center.Evaluate(u.Min)).Length > maximumDeviation / 4)
                    return false;
                first = WithRoundSkinEndpoints(first, startA, startA);
                second = WithRoundSkinEndpoints(second, startB, startB);
            }
            else if (tipStart || tipEnd)
            {
                var start = startA.Along(startB.OffsetFrom(startA), .5);
                var end = endA.Along(endB.OffsetFrom(endA), .5);
                first = WithRoundSkinEndpoints(first, tipStart ? start : startA, tipEnd ? end : endA);
                second = WithRoundSkinEndpoints(second, tipStart ? start : startB, tipEnd ? end : endB);
            }

            var sites = new SortedSet<double>();
            AddKnots(center.Knots);
            AddKnots(first.Knots);
            AddKnots(second.Knots);
            sites.Add(u.Min);
            sites.Add(u.Max);
            for (var i = 1; sites.Count < 4 && i < 4; i++)
                sites.Add(u.Evaluate(i / 4d));

            var sections = new Dictionary<double, BSplineCurve>();
            var startWeight = 1d;
            var endWeight = 1d;
            if ((tipStart && !ReadTipWeight(fromStart: true, out startWeight)) ||
                (tipEnd && !ReadTipWeight(fromStart: false, out endWeight)))
                return false;

            var parameters = sites.ToArray();
            var pieces = new List<BSplineSurface>(parameters.Length - 1);
            for (var i = 1; i < parameters.Length; i++)
                if (!AppendPiece(new(parameters[i - 1], parameters[i]), 0))
                    return false;

            var surface = pieces.Count == 1 ? pieces[0] : BSplineSurface.JoinSweepPatches(pieces.ToArray(), preserveParameters: true);
            if (closeSeam && !SplineClosure.GetClosedAxes(surface).U)
                return false;
            if (tipStart || tipEnd)
                surface = CollapseRoundSkinTipRows(surface, tipStart, tipEnd, maximumDeviation / 4);
            sheet = closeSeam ? BrepPrimitives.CreateCircularRoundSheet(surface, null)
                : BrepPrimitives.CreateRoundEnvelopeSheet(surface, null);
            return true;

            bool AppendPiece(ParameterInterval interval, int depth)
            {
                const int maximumRefinements = 10;
                cancellationToken.ThrowIfCancellationRequested();
                Span<double> stations = [interval.Min, interval.Evaluate(1d / 3), interval.Evaluate(2d / 3), interval.Max];
                if (!(stations[0] < stations[1] && stations[1] < stations[2] && stations[2] < stations[3]))
                    return false;
                var profiles = new BSplineCurve[4];
                for (var i = 0; i < stations.Length; i++)
                {
                    if (!ReadSection(stations[i], out var profile))
                        return false;
                    profiles[i] = profile;
                }

                var piece = BSplineSurface.CreateLoftWithRails(profiles, stations, first.Extract(interval), second.Extract(interval),
                    degree: 3, intersectionTolerance: maximumDeviation / 4);
                for (var i = 1; i <= 3; i++)
                {
                    var t = interval.Evaluate(i / 4d);
                    if (!ReadSection(t, out var section))
                        return false;
                    if (!RoundSkinSectionFits(piece, t, section, maximumDeviation))
                    {
                        var middle = interval.Evaluate(.5);
                        return depth < maximumRefinements && AppendPiece(new(interval.Min, middle), depth + 1) &&
                            AppendPiece(new(middle, interval.Max), depth + 1);
                    }
                }
                pieces.Add(piece);
                return true;
            }

            void AddKnots(ReadOnlySpan<double> knots)
            {
                foreach (var knot in knots)
                    if (knot > u.Min && knot < u.Max)
                        sites.Add(knot);
            }

            bool ReadTipWeight(bool fromStart, out double weight)
            {
                var basis = fromStart ? sites : sites.Reverse();
                var firstSite = fromStart ? u.Min : u.Max;
                foreach (var knot in basis)
                {
                    if (knot == firstSite || knot == (fromStart ? u.Max : u.Min))
                        continue;
                    if (!TryReadRoundSkinSection(center.Evaluate(knot), first.Evaluate(knot), second.Evaluate(knot), out var section))
                        break;
                    weight = section.Weights[1];
                    return true;
                }
                weight = default;
                return false;
            }

            bool ReadSection(double t, [NotNullWhen(true)] out BSplineCurve? profile)
            {
                if (closeSeam && t == u.Max)
                    t = u.Min;
                if (sections.TryGetValue(t, out profile))
                    return true;
                var a = first.Evaluate(t);
                if ((tipStart && t == u.Min) || (tipEnd && t == u.Max))
                    profile = new(2, [a, a, a], [0, 0, 0, 1, 1, 1], [1, t == u.Min ? startWeight : endWeight, 1]);
                else if (!TryReadRoundSkinSection(center.Evaluate(t), a, second.Evaluate(t), out profile))
                    return false;
                sections.Add(t, profile);
                return true;
            }
        }
        catch (ArithmeticException)
        {
            return false;
        }
        catch (ArgumentException)
        {
            // The knot synchronization or the topology may reject a numerically degenerate skin.
            return false;
        }
    }

    internal static bool TryReadRoundSkinSection(Point3d center, Point3d first, Point3d second,
        [NotNullWhen(true)] out BSplineCurve? section)
    {
        section = null;
        var a = first.OffsetFrom(center);
        var b = second.OffsetFrom(center);
        if (!a.TryGetLengthAndDirection(out var firstRadius, out var x) ||
            !b.TryGetLengthAndDirection(out var secondRadius, out var y) ||
            !(firstRadius >= 1e-12 && secondRadius >= 1e-12) || Math.Abs(firstRadius - secondRadius) > firstRadius / 10)
            return false;
        var angle = Math.Atan2(x.Cross(y).Length, x.Dot(y));
        if (!(angle >= 1e-6 && angle <= Math.PI - 1e-6))
            return false;

        var weight = Math.Cos(angle / 2);
        var averageRadius = firstRadius + .5 * (secondRadius - firstRadius);
        var middle = center.Along(x.Add(y), averageRadius / (2 * weight * weight));
        if (!middle.IsFinite)
            return false;
        section = new(2, [first, middle, second], [0, 0, 0, 1, 1, 1], [1, weight, 1]);
        return true;
    }

    private static BSplineCurve WithRoundSkinEndpoints(BSplineCurve rail, Point3d start, Point3d end)
    {
        var controls = rail.ControlPoints.ToArray();
        controls[0] = start;
        controls[^1] = end;
        return new(rail.Degree, controls, rail.Knots, rail.Weights);
    }

    private static BSplineSurface CollapseRoundSkinTipRows(BSplineSurface surface, bool start, bool end, double tolerance)
    {
        var points = surface.ControlPoints.ToArray();
        var count = surface.ControlPointCountV;
        if (start)
            Collapse(points.AsSpan(0, count));
        if (end)
            Collapse(points.AsSpan(points.Length - count));
        return new(surface.DegreeU, surface.DegreeV, points, surface.KnotsU, surface.KnotsV, surface.Weights);

        void Collapse(Span<Point3d> row)
        {
            foreach (var point in row)
                if (point.OffsetFrom(row[0]).Length > tolerance)
                    throw new ArithmeticException("The computed round tip has no common point within tolerance.");
            row.Fill(row[0]);
        }
    }

    private static bool RoundSkinSectionFits(BSplineSurface surface, double parameter, BSplineCurve section, double tolerance)
    {
        for (var i = 1; i <= 3; i++)
        {
            var v = i / 4d;
            if (surface.Evaluate(parameter, v).OffsetFrom(section.Evaluate(v)).Length > tolerance)
                return false;
        }
        return true;
    }
}
