// Adapts the seam retries in SolidCore's blend/fillet_geom/{p1,p3,p6}.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>The natural parameters of a round's offset support and its closed directions.</summary>
/// <param name="Domain">The bounded natural rectangle of the support.</param>
/// <param name="Seams">The directions whose opposite sides give the same locations.</param>
public readonly record struct RoundSectionChart(Bounds2d Domain, SurfaceSeamDirections Seams);

/// <summary>The center and tangent of a section with parameters on both offset supports.</summary>
/// <param name="Sample">The section center and both offset parameters.</param>
/// <param name="Tangent">The spatial tangent used to order points on an open guide.</param>
public readonly record struct RoundSectionWitness(SurfaceIntersectionSample Sample, Vector3d Tangent);

/// <summary>Attempts to trace a round through the supplied ordered section witnesses.</summary>
/// <param name="stations">The witnesses in trace order. The attempt may update each witness in place.</param>
/// <returns>True if the trace uses every witness successfully.</returns>
public delegate bool RoundSectionTraceAttempt(Span<RoundSectionWitness> stations);

public static partial class ExactRoundBuilder
{
    /// <summary>Runs a trace through planned stations and tries alternate endpoint seam representatives as needed.</summary>
    /// <param name="plan">The projected order of the rail ends.</param>
    /// <param name="railEnds">The witnesses in the original rail-end order used to create the plan.</param>
    /// <param name="first">The first offset support's chart.</param>
    /// <param name="second">The second offset support's chart.</param>
    /// <param name="attempt">The tracing operation. False requests another seam attempt when available.</param>
    /// <param name="stations">The possibly updated witnesses in the successful trace order, or null on failure.</param>
    /// <param name="seamTolerance">The finite positive parameter tolerance for recognizing seam endpoints.</param>
    /// <returns>True if an attempt succeeded.</returns>
    /// <remarks>
    /// Before the first trace, a UV outside a closed axis by more than 1e-12 moves one period toward the rectangle.
    /// Retries consider the start and end on the first support, then the start and end on the second support.
    /// An open guide may move a seam witness to the other end when the first tangent points away from the final witness.
    /// A closed guide preserves the order from its station plan. Updates made by a failed attempt seed the next attempt.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The plan or tracing operation is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance or chart is invalid.</exception>
    /// <exception cref="ArgumentException">A planned witness is missing or nonfinite.</exception>
    public static bool TryTraceRoundThroughStations(RoundRailStationPlan plan, ReadOnlySpan<RoundSectionWitness> railEnds,
        RoundSectionChart first, RoundSectionChart second, RoundSectionTraceAttempt attempt,
        [NotNullWhen(true)] out RoundSectionWitness[]? stations, double seamTolerance = 1e-8)
    {
        ArgumentNullException.ThrowIfNull(plan);
        ArgumentNullException.ThrowIfNull(attempt);
        if (!(seamTolerance > 0 && double.IsFinite(seamTolerance)))
            throw new ArgumentOutOfRangeException(nameof(seamTolerance));
        ValidateRoundSectionChart(first, nameof(first));
        ValidateRoundSectionChart(second, nameof(second));

        stations = null;
        var order = plan.Stations.Span;
        var working = new RoundSectionWitness[order.Length];
        for (var i = 0; i < order.Length; i++)
        {
            if ((uint)order[i].EndIndex >= (uint)railEnds.Length)
                throw new ArgumentException("The rail-end witnesses must match the station plan.", nameof(railEnds));
            var witness = railEnds[order[i].EndIndex];
            var sample = witness.Sample;
            if (!sample.Point.IsFinite || !witness.Tangent.IsFinite || !IsRoundUvFinite(sample.FirstParameters) ||
                !IsRoundUvFinite(sample.SecondParameters))
                throw new ArgumentException("Section witnesses must have finite positions and tangents.", nameof(railEnds));
            working[i] = witness with { Sample = sample with
            {
                FirstParameters = AdjustRoundSeam(first, sample.FirstParameters, 1e-12, alternate: false),
                SecondParameters = AdjustRoundSeam(second, sample.SecondParameters, 1e-12, alternate: false),
            } };
        }

        if (attempt(working))
        {
            stations = working;
            return true;
        }

        for (var retry = 0; retry < 4; retry++)
        {
            var (from, to) = (retry & 1) == 0 ? (0, working.Length - 1) : (working.Length - 1, 0);
            var onFirst = retry < 2;
            var witness = working[from];
            var sample = witness.Sample;
            var original = onFirst ? sample.FirstParameters : sample.SecondParameters;
            var alternate = AdjustRoundSeam(onFirst ? first : second, original, seamTolerance, alternate: true);
            if (alternate == original)
                continue;

            var adjusted = witness with { Sample = onFirst ? sample with { FirstParameters = alternate } : sample with { SecondParameters = alternate } };
            working[from] = adjusted;
            if (!plan.GuideIsClosed && from != to &&
                !(working[^1].Sample.Point.OffsetFrom(working[0].Sample.Point).Dot(working[0].Tangent) > 0))
            {
                // As in the native retry, move just the corrected endpoint. The interior order is retained.
                if (from == 0)
                    working.AsSpan(1).CopyTo(working);
                else
                    working.AsSpan(0, from).CopyTo(working.AsSpan(1));
                working[to] = adjusted;
            }
            if (attempt(working))
            {
                stations = working;
                return true;
            }
        }
        return false;
    }

    private static void ValidateRoundSectionChart(RoundSectionChart chart, string name)
    {
        if (!chart.Domain.IsBounded || !(chart.Domain.Width > 0 && chart.Domain.Height > 0) ||
            !double.IsFinite(chart.Domain.Width) || !double.IsFinite(chart.Domain.Height) ||
            (chart.Seams & ~SurfaceSeamDirections.Both) != 0)
            throw new ArgumentOutOfRangeException(name);
    }

    private static Point2d AdjustRoundSeam(RoundSectionChart chart, Point2d uv, double tolerance, bool alternate) => new(
        (chart.Seams & SurfaceSeamDirections.U) == 0 ? uv.X : AdjustAxis(uv.X, chart.Domain.U, tolerance, alternate),
        (chart.Seams & SurfaceSeamDirections.V) == 0 ? uv.Y : AdjustAxis(uv.Y, chart.Domain.V, tolerance, alternate));

    private static double AdjustAxis(double parameter, ParameterInterval range, double tolerance, bool alternate)
    {
        if (alternate)
        {
            if (Math.Abs(parameter - range.Min) < tolerance)
                return range.Max;
            return Math.Abs(parameter - range.Max) < tolerance ? range.Min : parameter;
        }
        if (parameter < range.Min - tolerance)
            return parameter + range.Length;
        return parameter > range.Max + tolerance ? parameter - range.Length : parameter;
    }

    private static bool IsRoundUvFinite(Point2d point) => double.IsFinite(point.X) && double.IsFinite(point.Y);
}
