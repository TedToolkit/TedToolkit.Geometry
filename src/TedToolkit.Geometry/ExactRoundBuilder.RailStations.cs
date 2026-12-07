// Adapts SolidCore's blend/fillet_geom/p3.rs rail-end projection and seam ordering. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A processed rail end used to place a section along a round guide.</summary>
/// <param name="Point">The point to project, in model coordinates or in the XY plane of <paramref name="ParameterCurve"/>.</param>
/// <param name="IsStart">True for a rail start in the direction of increasing guide parameter.</param>
/// <param name="IsPrimaryRail">True for a primary rail, with false for a rail split off it.</param>
/// <param name="ParameterCurve">The optional parameter-space guide for this rail. It shares the spatial guide's parameter interval.</param>
public readonly record struct RoundRailEnd(Point3d Point, bool IsStart, bool IsPrimaryRail, ICurve3d? ParameterCurve = null);

/// <summary>A retained rail end and its place in the round's section traversal.</summary>
/// <param name="EndIndex">The index of the corresponding rail end in the supplied input.</param>
/// <param name="GuideParameter">The projected guide parameter, including any extension along a guide endpoint tangent.</param>
/// <param name="IsPastSeam">True when this parameter follows the guide's upper seam in the traversal.</param>
public readonly record struct RoundRailStation(int EndIndex, double GuideParameter, bool IsPastSeam);

/// <summary>The ordered stations to use when preparing sections of a round.</summary>
public sealed class RoundRailStationPlan
{
    internal RoundRailStationPlan(RoundRailStation[] stations, bool guideIsClosed, bool crossesSeam)
    {
        Stations = stations;
        GuideIsClosed = guideIsClosed;
        CrossesSeam = crossesSeam;
    }

    /// <summary>Gets the retained rail ends in traversal order.</summary>
    public ReadOnlyMemory<RoundRailStation> Stations { get; }

    /// <summary>Gets whether the spatial guide was treated as closed.</summary>
    public bool GuideIsClosed { get; }

    /// <summary>Gets whether a rail end lies before the first primary start on the closed guide.</summary>
    public bool CrossesSeam { get; }
}

public static partial class ExactRoundBuilder
{
    /// <summary>Projects processed rail ends onto a round guide and determines the order of their sections.</summary>
    /// <param name="guide">The spatial guide, used by rail ends that have no parameter-space guide.</param>
    /// <param name="guideDomain">A bounded increasing interval shared by the spatial and parameter-space guides.</param>
    /// <param name="guideIsClosed">Whether the endpoints of <paramref name="guideDomain"/> represent the same seam.</param>
    /// <param name="ends">Processed rail ends in the order in which the rails were visited.</param>
    /// <param name="plan">The retained stations on success.</param>
    /// <returns>True when all the supplied rail ends could be projected and at least one station was retained.</returns>
    /// <remarks>
    /// Ends less than one millionth of the guide interval apart keep the first encountered representative.
    /// All projections, including duplicates and split-off rails, contribute to detecting a seam crossing.
    /// A terminal rail end projected at the seam in model space uses the upper endpoint.
    /// Parameter-space ends keep their authored seam side.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The guide is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The guide interval is invalid for one of the guides.</exception>
    /// <exception cref="ArgumentException">A rail-end point is nonfinite.</exception>
    /// <exception cref="NotSupportedException">A guide is unsupported by the point projection.</exception>
    /// <exception cref="ArithmeticException">A projection cannot be evaluated at the available precision.</exception>
    public static bool TryPlanRoundRailStations(ICurve3d guide, ParameterInterval guideDomain, bool guideIsClosed,
        ReadOnlySpan<RoundRailEnd> ends, [NotNullWhen(true)] out RoundRailStationPlan? plan)
    {
        const double boundaryTolerance = 1e-12;
        ArgumentNullException.ThrowIfNull(guide);
        if (!guideDomain.IsBounded || !(guideDomain.Length > 0) || !double.IsFinite(guideDomain.Length) ||
            !(guideDomain.Min >= guide.DomainStart && guideDomain.Max <= guide.DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(guideDomain));

        plan = null;
        if (ends.IsEmpty)
            return false;

        var mergeTolerance = 1e-6 * guideDomain.Length;
        var stations = new List<RoundRailStation>(ends.Length);
        var firstPrimaryStart = double.PositiveInfinity;
        var firstEnd = double.PositiveInfinity;
        for (var i = 0; i < ends.Length; i++)
        {
            var end = ends[i];
            var projectionCurve = end.ParameterCurve ?? guide;
            var drop = projectionCurve.DropPoint(end.Point, new(DistanceTolerance: boundaryTolerance), guideDomain).Solution;
            if (drop is not { } projection)
                return false;

            var parameter = projection.Parameters.Min;
            if (OnBoundary(parameter))
            {
                var jet = projectionCurve.EvaluateJet(parameter, projection.Side);
                var speed = jet.FirstDerivative.Length;
                if (speed >= boundaryTolerance)
                    parameter += end.Point.OffsetFrom(jet.Position).Dot(jet.FirstDerivative.Divide(speed)) / speed;
            }
            if (!double.IsFinite(parameter))
                return false;

            if (guideIsClosed && !end.IsStart && end.ParameterCurve is null && OnBoundary(parameter))
                parameter = guideDomain.Max;
            if (!end.IsStart)
                firstEnd = Math.Min(firstEnd, parameter);
            else if (end.IsPrimaryRail)
                firstPrimaryStart = Math.Min(firstPrimaryStart, parameter);

            var index = 0;
            while (index < stations.Count && stations[index].GuideParameter < parameter &&
                   parameter - stations[index].GuideParameter >= mergeTolerance)
                index++;
            if (index == stations.Count || !(Math.Abs(stations[index].GuideParameter - parameter) < mergeTolerance))
                stations.Insert(index, new(i, parameter, false));
        }

        var crossesSeam = guideIsClosed && double.IsFinite(firstPrimaryStart) && firstEnd < firstPrimaryStart;
        if (crossesSeam)
        {
            // A split-off rail can end before the primary start in the same chart and after it on the guide.
            var first = 0;
            while (first < stations.Count && stations[first].GuideParameter < firstPrimaryStart)
                first++;
            var ordered = new RoundRailStation[stations.Count];
            stations.CopyTo(first, ordered, 0, stations.Count - first);
            for (var i = 0; i < first; i++)
                ordered[stations.Count - first + i] = stations[i] with { IsPastSeam = true };
            plan = new(ordered, guideIsClosed, true);
        }
        else
            plan = new(stations.ToArray(), guideIsClosed, false);

        return true;

        bool OnBoundary(double parameter) => Math.Abs(parameter - guideDomain.Min) < boundaryTolerance ||
            Math.Abs(parameter - guideDomain.Max) < boundaryTolerance;
    }
}
