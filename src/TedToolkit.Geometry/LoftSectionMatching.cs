// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts winding and circle resampling in solidcore/src/sweep/loft_sections.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A closed loft profile and its oriented plane in model space.</summary>
public sealed record PlanarLoftSection(Frame3d Plane, PlanarProfileLoop Loop);

/// <summary>A planar loft section and the joints inside its original drawn curves.</summary>
/// <param name="Section">The profile and its plane.</param>
/// <param name="ContinuesPrevious">Whether a segment comes from the same drawn curve as the preceding segment.
/// The first entry refers to the last segment of the closed profile. A missing entry is false.</param>
public sealed record PlanarLoftRunSection(PlanarLoftSection Section, ImmutableArray<bool> ContinuesPrevious = default);

/// <summary>A matched profile and the authored segment indices covered by each resulting segment.</summary>
public sealed record MatchedLoftSection(PlanarProfileLoop Loop, ImmutableArray<ImmutableArray<int>> SourceSegments)
{
    /// <summary>Gets the continuation flags shared by all sections produced by run-aware matching.</summary>
    public ImmutableArray<bool> ContinuesPrevious { get; init; }
}

/// <summary>Aligns ordered planar loft profiles at corresponding vertices.</summary>
public static partial class LoftSectionMatching
{
    private const double CircleAngleTolerance = 1e-9;

    /// <summary>Matches circular sections to a common sequence of vertices.</summary>
    /// <param name="sections">Closed sections in loft order. Up to one may be a noncircular reference loop.</param>
    /// <param name="maxSegments">The largest number of segments allowed in a matched section.</param>
    /// <param name="cancellationToken">Cancels matching and construction of the resulting loops.</param>
    /// <returns>The matched loops in their original planes, or null when the match exceeds the segment limit.</returns>
    /// <remarks>A circle follows the preceding matched section. Leading circles follow the noncircular reference,
    /// when present, or the last circle with the most authored segments. A circle uses the followed loop's perimeter
    /// fractions when the projected directions do not make an ordered turn.</remarks>
    /// <exception cref="ArgumentException">A section is invalid or more than one noncircular loop is supplied.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The segment limit is negative.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static ImmutableArray<MatchedLoftSection>? MatchCircular(ReadOnlySpan<PlanarLoftSection> sections, int maxSegments,
        CancellationToken cancellationToken = default) => MatchCore(sections, [], maxSegments, circularOnly: true, cancellationToken);

    /// <summary>Matches closed planar sections to a common winding and sequence of vertices.</summary>
    /// <param name="sections">The sections in loft order, with each loop expressed in its own plane.</param>
    /// <param name="maxSegments">The maximum resulting segment count per section.</param>
    /// <param name="cancellationToken">Cancels section measurement, correspondence, or construction of the resulting loops.</param>
    /// <returns>The matched loops and original segment indices, or <see langword="null"/> if the segment or search limit is exceeded.</returns>
    /// <exception cref="ArgumentException">A section has an invalid plane or profile.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The segment limit is negative.</exception>
    /// <exception cref="ArithmeticException">An ordered correspondence or one of its cuts cannot be represented.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static ImmutableArray<MatchedLoftSection>? Match(ReadOnlySpan<PlanarLoftSection> sections, int maxSegments,
        CancellationToken cancellationToken = default) => MatchCore(sections, [], maxSegments, circularOnly: false, cancellationToken);

    /// <summary>Matches closed loft profiles while retaining subdivisions of an original drawn curve.</summary>
    /// <param name="sections">The closed profiles with their authored continuation flags.</param>
    /// <param name="maxSegments">The maximum resulting segment count per section.</param>
    /// <param name="cancellationToken">Cancels section measurement, correspondence, or construction.</param>
    /// <returns>The matched profiles, original segment indices and shared continuation flags, or null when a limit is exceeded.</returns>
    /// <remarks>A smooth continuation inside one drawn curve adds a cut to the other sections.
    /// A true corner or a boundary between authored curves remains a run boundary.</remarks>
    /// <inheritdoc cref="Match" path="/exception"/>
    public static ImmutableArray<MatchedLoftSection>? MatchRuns(ReadOnlySpan<PlanarLoftRunSection> sections, int maxSegments,
        CancellationToken cancellationToken = default)
    {
        var profiles = new PlanarLoftSection[sections.Length];
        var joins = new ImmutableArray<bool>[sections.Length];
        for (var i = 0; i < profiles.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var section = sections[i] ?? throw new ArgumentException("A loft section is null.", nameof(sections));
            profiles[i] = section.Section;
            joins[i] = section.ContinuesPrevious;
        }
        return MatchCore(profiles, joins, maxSegments, circularOnly: false, cancellationToken);
    }

    private static ImmutableArray<MatchedLoftSection>? MatchCore(ReadOnlySpan<PlanarLoftSection> sections,
        ReadOnlySpan<ImmutableArray<bool>> joins, int maxSegments,
        bool circularOnly, CancellationToken cancellationToken)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(maxSegments);
        if (sections.IsEmpty)
            throw new ArgumentException("Supply at least one loft section.", nameof(sections));

        var wound = new WoundLoftSection[sections.Length];
        var lead = -1;
        var largest = 0;
        var previousNormal = default(Vector3d);
        var previousCenter = default(Point3d);
        var carryAxis = default(Vector3d);
        for (var i = 0; i < sections.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var section = sections[i];
            ArgumentNullException.ThrowIfNull(section);
            ArgumentNullException.ThrowIfNull(section.Loop);
            if (!section.Plane.Origin.IsFinite || section.Plane.CheckAxes() != FrameAxisIssues.None || section.Loop.Segments.IsEmpty)
                throw new ArgumentException("Every loft section requires a finite orthonormal plane and a nonempty loop.", nameof(sections));
            var circle = ReadFullCircle(section.Loop.Segments);
            if (circle is null)
            {
                if (lead >= 0 && circularOnly)
                    throw new ArgumentException("Circular matching accepts at most one noncircular reference section.", nameof(sections));
                if (!section.Loop.IsClosed(Brep.DefaultTolerance))
                    throw new ArgumentException("The noncircular reference section must be closed.", nameof(sections));
                if (lead < 0)
                    lead = i;
            }
            if (i == 0 || section.Loop.Segments.Length >= sections[largest].Loop.Segments.Length)
                largest = i;

            var traced = ReadLoftTrace(section.Loop, circle, out var center, out var clockwise, out var scale, cancellationToken);
            if (!joins.IsEmpty)
                MarkLoftFeatures(traced, joins[i], cancellationToken);
            var normal = section.Plane.ZAxis;
            var middle = section.Plane.EvaluatePlane(center);
            if (!middle.IsFinite)
                throw new ArgumentException("The loft section center is outside the finite coordinate range.", nameof(sections));
            var back = i != 0 && Plane3d.SectionsFaceBack(previousNormal, previousCenter, normal, middle);
            var facing = back ? normal.Scale(-1) : normal;
            carryAxis = i == 0 ? section.Plane.XAxis : CarryLoftAxis(carryAxis, previousNormal, facing);
            var pairing = new LoftPairFrame(center, scale, Components(carryAxis), Components(facing.Cross(carryAxis)));
            previousNormal = facing;
            previousCenter = middle;
            wound[i] = new(section.Plane, center, OrientLoftTrace(traced, clockwise, back), circle, back, pairing);

            Vector2d Components(Vector3d vector) => new(vector.Dot(section.Plane.XAxis), vector.Dot(section.Plane.YAxis));
        }

        var matchRuns = !joins.IsEmpty;
        var reference = wound[lead >= 0 ? lead : largest];
        if (lead < 0)
        {
            var back = reference.Plane.ZAxis.Dot(wound[0].Plane.ZAxis) < 0;
            reference = reference with { Pieces = OrientLoftTrace(reference.Pieces, reference.Back, back), Back = back };
        }
        else
        {
            if (!MatchNoncircularLoftSections(wound, maxSegments, matchRuns, out var leader, cancellationToken))
                return null;
            reference = wound[leader];
        }
        if (reference.Pieces.Length > maxSegments)
            return null;

        var matched = new LoftTracePiece[sections.Length][];
        for (var i = 0; i < wound.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var target = wound[i];
            if (target.Circle is { } circle)
                target = target with { Pieces = ResampleLoftCircle(reference, target, circle, matchRuns, cancellationToken) };
            matched[i] = target.Pieces;
            reference = target;
        }
        var result = ImmutableArray.CreateBuilder<MatchedLoftSection>(sections.Length);
        var (start, continuations) = matchRuns ? ReadMatchedLoftFeatures(matched) : (0, default(ImmutableArray<bool>));
        foreach (var pieces in matched)
        {
            var ordered = RotateLoftTrace(pieces, start);
            result.Add(new(new([.. ordered.Select(piece => piece.Segment)]), [.. ordered.Select(piece => piece.From)])
            {
                ContinuesPrevious = continuations,
            });
        }
        return result.MoveToImmutable();
    }

    private sealed record WoundLoftSection(Frame3d Plane, Point2d Center, LoftTracePiece[] Pieces, ProfileArc? Circle,
        bool Back, LoftPairFrame Pairing);

    private readonly record struct LoftTracePiece(PlanarProfileSegment Segment, double Length, ImmutableArray<int> From, bool IsFeature = true);

    private static ProfileArc? ReadFullCircle(ImmutableArray<PlanarProfileSegment> segments)
    {
        if (segments[0] is not ProfileArc first)
            return null;
        var turn = 0d;
        var previous = first.StartAngleRadians;
        foreach (var segment in segments)
        {
            if (segment is not ProfileArc arc)
                return null;
            if (!double.IsFinite(arc.Radius) || arc.Radius <= 0 || !double.IsFinite(arc.Center.X) ||
                !double.IsFinite(arc.Center.Y) || !double.IsFinite(arc.StartAngleRadians) || !double.IsFinite(arc.SweepRadians))
                throw new ArgumentException("A circular loft segment has a nonfinite definition or nonpositive radius.");
            var gap = PositiveTurn(arc.StartAngleRadians - previous);
            if (!(arc.Center.DistanceTo(first.Center) < CircleAngleTolerance && Math.Abs(arc.Radius - first.Radius) < CircleAngleTolerance &&
                arc.SweepRadians * first.SweepRadians > 0 && Math.Min(gap, Math.Tau - gap) < CircleAngleTolerance))
                return null;
            turn += arc.SweepRadians;
            previous = arc.StartAngleRadians + arc.SweepRadians;
        }
        return Math.Abs(Math.Abs(turn) - Math.Tau) < CircleAngleTolerance ? first : null;
    }

    private static LoftTracePiece[] OrientLoftTrace(LoftTracePiece[] pieces, bool clockwise, bool wantClockwise)
    {
        if (clockwise == wantClockwise)
            return pieces;
        var oriented = new LoftTracePiece[pieces.Length];
        for (var i = 0; i < pieces.Length; i++)
        {
            var index = pieces.Length - 1 - i;
            var piece = pieces[index];
            oriented[i] = piece with { Segment = piece.Segment.Reverse(), IsFeature = pieces[(index + 1) % pieces.Length].IsFeature };
        }
        return oriented;
    }

    private static LoftTracePiece[] RemoveStationaryLoftPieces(LoftTracePiece[] trace)
    {
        var start = Array.FindIndex(trace, piece => piece.Length > 0);
        if (start < 0)
            throw new ArgumentException("The loft section has no length.");
        var pieces = new List<LoftTracePiece>(trace.Length);
        var feature = false;
        for (var i = 0; i < trace.Length; i++)
        {
            var piece = trace[(start + i) % trace.Length];
            if (piece.Length > 0)
            {
                pieces.Add(piece with { IsFeature = piece.IsFeature || feature });
                feature = false;
            }
            else
            {
                pieces[^1] = pieces[^1] with { From = [.. pieces[^1].From.Concat(piece.From).Order()] };
                feature |= piece.IsFeature;
            }
        }
        if (feature)
            pieces[0] = pieces[0] with { IsFeature = true };
        return pieces.ToArray();
    }

    private static LoftTracePiece[] ResampleLoftCircle(WoundLoftSection previous, WoundLoftSection target, ProfileArc circle,
        bool matchRuns, CancellationToken cancellationToken)
    {
        var count = previous.Pieces.Length;
        var directions = new Vector2d[count];
        var angles = new double[count];
        var fractions = new double[count];
        var total = previous.Pieces.Sum(piece => piece.Length);
        if (!(total > 0 && double.IsFinite(total)))
            throw new ArgumentException("A loft reference section requires finite perimeter.");
        var length = 0d;
        for (var i = 0; i < count; i++)
        {
            var piece = previous.Pieces[i];
            var q = piece.Segment.Start.OffsetFrom(previous.Center);
            var world = previous.Plane.ToWorld(new Vector3d(q.X, q.Y, 0));
            directions[i] = new(world.Dot(target.Plane.XAxis), world.Dot(target.Plane.YAxis));
            angles[i] = Math.Atan2(directions[i].Y, directions[i].X);
            fractions[i] = length / total;
            length += piece.Length;
        }
        var breaks = CircleBreaks(angles, fractions, target.Back);
        var pieces = new LoftTracePiece[count];
        for (var i = 0; i < count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var start = breaks[i];
            var end = i + 1 < count ? breaks[i + 1] : breaks[0] + Math.Tau;
            var sweep = end - start;
            var arc = new ProfileArc(circle.Center, circle.Radius, start, sweep);
            var source = target.Pieces.Where(piece => ArcOverlap(arc, (ProfileArc)piece.Segment)).SelectMany(piece => piece.From);
            pieces[i] = new(arc, circle.Radius * sweep, [.. source.Distinct().Order()]);
        }

        pieces = OrientLoftTrace(pieces, clockwise: false, target.Back);
        var offsets = pieces.Select(piece => piece.Segment.Start.OffsetFrom(circle.Center)).ToArray();
        var best = double.NegativeInfinity;
        var first = 0;
        for (var shift = 0; shift < count; shift++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var fit = 0d;
            for (var i = 0; i < count; i++)
                fit += directions[i].Dot(offsets[(i + shift) % count]);
            if (fit > best)
                (best, first) = (fit, shift);
        }
        var result = RotateLoftTrace(pieces, first);
        if (matchRuns)
            for (var i = 0; i < count; i++)
                result[i] = result[i] with { IsFeature = previous.Pieces[i].IsFeature };
        return result;
    }

    private static double[] CircleBreaks(double[] angles, double[] fractions, bool clockwise)
    {
        var sign = clockwise ? -1 : 1;
        var breaks = new double[angles.Length];
        breaks[0] = sign * angles[0];
        var oneTurn = double.IsFinite(breaks[0]);
        for (var i = 1; oneTurn && i < angles.Length; i++)
        {
            var step = PositiveTurn(sign * angles[i] - breaks[i - 1]);
            breaks[i] = breaks[i - 1] + step;
            oneTurn = step > CircleAngleTolerance && breaks[i] - breaks[0] < Math.Tau - CircleAngleTolerance;
        }
        if (!oneTurn)
        {
            var start = double.IsFinite(breaks[0]) ? breaks[0] : 0;
            var usable = Math.Abs(fractions[0]) < CircleAngleTolerance && fractions[^1] < 1 - CircleAngleTolerance;
            for (var i = 1; usable && i < fractions.Length; i++)
                usable = fractions[i] - fractions[i - 1] > CircleAngleTolerance;
            for (var i = 0; i < breaks.Length; i++)
                breaks[i] = start + Math.Tau * (usable ? fractions[i] : (double)i / breaks.Length);
        }
        if (clockwise)
        {
            for (var i = 0; i < breaks.Length; i++)
                breaks[i] = -breaks[i];
            Array.Reverse(breaks);
        }
        return breaks;
    }

    private static double PositiveTurn(double angle)
    {
        var remainder = angle % Math.Tau;
        return remainder < 0 ? remainder + Math.Tau : remainder;
    }

    private static bool ArcOverlap(ProfileArc piece, ProfileArc original)
    {
        var start = original.SweepRadians < 0 ? original.StartAngleRadians + original.SweepRadians : original.StartAngleRadians;
        var width = Math.Abs(original.SweepRadians);
        var advance = PositiveTurn(start - piece.StartAngleRadians);
        return advance < piece.SweepRadians - CircleAngleTolerance || advance + width > Math.Tau + CircleAngleTolerance ||
            width >= Math.Tau - CircleAngleTolerance;
    }
}
