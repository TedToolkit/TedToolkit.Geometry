// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts feature-frames/src/joint_plate.rs::outline, edge_runs, overhang_runs,
// contact_area, packer_region, trim_packer, hole_loops and plate_region.
// Shares cad-geom/src/plate_layout.rs::any_pair_within and circle_loops with both callers.

using System.Collections.Immutable;
using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

/// <summary>Successive portions of the plate perimeter supported by one or more members.</summary>
public sealed record JointPlateEdgeRun(ImmutableArray<PlanarProfileSegment> Segments, double Length, bool Closed);

/// <summary>Continuous supported runs and edge lengths attributed to each member, in input order.</summary>
public sealed record JointPlateEdgeRuns(ImmutableArray<JointPlateEdgeRun> Runs, ImmutableArray<double> PerMember);

public static partial class JointPlateLayout
{
    private const double MaximumReach = 1500;
    private const double MinimumHole = 1;
    private const double SimpleTolerance = 1e-6;
    private const int MaximumSegments = 8192;
    private const double MinimumPacker = .5;

    /// <summary>Constructs a plate from two to six members using the joint plate limits and corner rules.</summary>
    /// <param name="members">Measured members in priority order. Each reach spans at least its width and at most 1500 mm.</param>
    /// <param name="arc">Requests a common circle for covered gaps. The result records any fallback to lines.</param>
    /// <param name="setback">Inset at the open edges, less than half the narrowest member's width.</param>
    /// <param name="cutback">Corner cut depth. A cut under 1e−6 mm is ignored.</param>
    /// <exception cref="ArgumentException">The members or cuts are invalid or leave no simple plate.</exception>
    public static JointPlateOutline CreateOutline(ReadOnlySpan<JointPlateMember> members, bool arc = false,
        double setback = 0, double cutback = 0)
    {
        ValidateMembers(members);
        if (!(setback >= 0 && double.IsFinite(setback) && cutback >= 0 && double.IsFinite(cutback)))
            throw new ArgumentException("Setback and cutback must be finite and nonnegative.");
        var arms = new JointPlateArm[members.Length];
        for (var i = 0; i < members.Length; i++)
        {
            var member = members[i];
            if (setback >= .5 * member.Width)
                throw new ArgumentOutOfRangeException(nameof(setback));
            arms[i] = new(member.Strip, member.Reach);
        }
        var cut = new JointPlateCornerCut(cutback < SimpleTolerance ? 0 : cutback, 170 * Math.PI / 180, .45);
        var limits = new JointPlateOutlineLimits(MaximumReach, .5, Math.PI - 1e-6, Math.PI / 180);
        if (!TryCreateOutline(arms, new(arc, setback, cut), limits, out var result, out var refusal))
            throw new ArgumentException($"The member ends cannot enclose a plate ({refusal}).", nameof(members));
        if (result.Boundary.HasSelfIntersections(SimpleTolerance) != false)
            throw new ArgumentException("The member offsets produce an invalid plate outline.", nameof(members));
        return result;
    }

    /// <summary>Groups supported edges across the start of the loop. The first member owns a shared length.</summary>
    public static JointPlateEdgeRuns GetEdgeRuns(ReadOnlySpan<JointPlateMember> members, PlanarProfileLoop boundary)
    {
        ValidateMembers(members);
        ValidateBoundary(boundary);
        var lengths = new double[members.Length];
        var pieces = BoundaryRuns(GetStrips(members), boundary);
        foreach (var (segment, member) in pieces)
            if (member is { } owner)
                lengths[owner] += SegmentLength(segment);

        // Begin at the first unsupported piece so even a run across the join is emitted once.
        var firstGap = Array.FindIndex(pieces, p => p.Member is null);
        var runs = ImmutableArray.CreateBuilder<JointPlateEdgeRun>();
        var current = ImmutableArray.CreateBuilder<PlanarProfileSegment>();
        var start = Math.Max(firstGap, 0);
        var length = 0d;
        for (var k = 0; k < pieces.Length; k++)
        {
            var (segment, member) = pieces[(start + k) % pieces.Length];
            if (member.HasValue)
            {
                current.Add(segment);
                length += SegmentLength(segment);
            }
            else if (current.Count > 0)
            {
                runs.Add(new(current.ToImmutable(), length, false));
                current.Clear();
                length = 0;
            }
        }
        if (current.Count > 0)
            runs.Add(new(current.ToImmutable(), length, firstGap < 0));
        return new(runs.ToImmutable(), [.. lengths]);
    }

    /// <summary>Lists exposed member sides beneath the plate with over 0.5 mm clearance, left side first.</summary>
    public static (int Member, ProfileLine Segment, double Length)[] GetOverhangRuns(
        ReadOnlySpan<JointPlateMember> members, PlanarProfileLoop boundary)
    {
        ValidateMembers(members);
        ValidateBoundary(boundary);
        Span<double> reaches = stackalloc double[members.Length];
        for (var i = 0; i < members.Length; i++)
            reaches[i] = members[i].Reach;
        return OverhangPieces(GetStrips(members), reaches, boundary, .5);
    }

    /// <summary>Gets the unsigned area over one member before subtracting competing members or holes.</summary>
    public static double GetContactArea(ReadOnlySpan<JointPlateMember> members, int index, PlanarProfileLoop boundary)
    {
        ValidateMembers(members);
        ValidateBoundary(boundary);
        ArgumentOutOfRangeException.ThrowIfNegative(index);
        ArgumentOutOfRangeException.ThrowIfGreaterThanOrEqual(index, members.Length);
        return Math.Abs(PlateSignedArea(StripContact(boundary, members[index].Strip)));
    }

    /// <summary>Finds the disjoint packer pieces on a member. The smaller gap takes the overlap, then the lower index.</summary>
    /// <remarks>A gap under 0.5 mm needs no packer. Call <see cref="TrimPacker"/> on each piece before extrusion.</remarks>
    public static PlanarProfileLoop[] GetPackerRegion(ReadOnlySpan<JointPlateMember> members, int index,
        ReadOnlySpan<double> gaps, PlanarProfileLoop boundary)
    {
        ValidateMembers(members);
        ValidateBoundary(boundary);
        if (gaps.Length != members.Length)
            throw new ArgumentException("Supply one gap per member.", nameof(gaps));
        foreach (var value in gaps)
            if (!(double.IsFinite(value) && value >= 0))
                throw new ArgumentException("Gaps must be finite and nonnegative.", nameof(gaps));
        ArgumentOutOfRangeException.ThrowIfNegative(index);
        ArgumentOutOfRangeException.ThrowIfGreaterThanOrEqual(index, members.Length);
        var gap = gaps[index];
        if (gap < MinimumPacker)
            return [];
        Span<JointPlateStrip> nearer = stackalloc JointPlateStrip[members.Length - 1];
        var count = 0;
        for (var j = 0; j < members.Length; j++)
            if (gaps[j] < gap || gaps[j] == gap && j < index)
                nearer[count++] = members[j].Strip;
        return PackerPieces(boundary, members[index].Strip, nearer[..count]);
    }

    /// <summary>Stops a packer at the end of a branch or both ends of a through member. Returns null for no material.</summary>
    /// <exception cref="NotSupportedException">The clipped material cannot be extruded as one simple loop.</exception>
    public static PlanarProfileLoop? TrimPacker(PlanarProfileLoop piece, JointPlateMember member)
    {
        if (!member.HasBodyEnds)
            throw new ArgumentException("Trimming a packer requires the measured body ends.", nameof(member));
        var result = ClipMemberEnd(piece, member.Direction, member.End);
        if (member.Through && !result.Segments.IsEmpty)
            result = ClipMemberEnd(result, -member.Direction, -member.Start);
        if (result.Segments.IsEmpty)
            return null;
        if (result.HasSelfIntersections(SimpleTolerance) != false)
            throw new NotSupportedException("The packer must be a single simple loop.");
        return result;

        static PlanarProfileLoop ClipMemberEnd(PlanarProfileLoop loop, Vector2d normal, double distance)
        {
            var point = normal * distance;
            return ClipPlate(loop, new(point.X, point.Y), normal);
        }
    }

    /// <summary>Clips a line and arc outline to the half-plane opposite the supplied normal.</summary>
    /// <exception cref="ArgumentException">The clipping line or the profile is invalid.</exception>
    public static PlanarProfileLoop ClipPlate(PlanarProfileLoop boundary, Point2d origin, Vector2d normal)
    {
        if (!(origin.IsFinite && double.IsFinite(normal.Length) && normal.Length > 0))
            throw new ArgumentException("The clipping line must have a finite origin and a finite nonzero normal.");
        ValidateBoundary(boundary);
        return ClipHalfPlane(boundary, origin, normal);
    }

    /// <summary>Tests whether any two distinct input positions lie within the given distance.</summary>
    /// <param name="points">The positions in plate coordinates, in any order.</param>
    /// <param name="distance">Inclusive distance threshold in the same units as the coordinates.</param>
    /// <returns>True for any qualifying pair, including two coincident entries at distance zero.
    /// A negative or NaN threshold, or fewer than two positions, gives false.</returns>
    internal static bool AnyPairWithin(ReadOnlySpan<Point2d> points, double distance) =>
        AnyPairWithin(points, distance, static p => p);

    /// <summary>Creates one clockwise circle from angle zero per supplied centre, in input order.</summary>
    /// <param name="centers">The authored centres. No spacing or plate bounds are imposed.</param>
    /// <param name="radius">Radius of all the circles, in the units of the centres.</param>
    /// <returns>One full circular arc per loop, or no loops if the radius is nonpositive or nonfinite.</returns>
    internal static PlanarProfileLoop[] CreateCircleLoops(ReadOnlySpan<Point2d> centers, double radius) =>
        CreateCircleLoops(centers, radius, static p => p);

    // Both point and hole spans are read in place. The row cap limits
    // typical inputs. Stop at the first hit without allocating a spatial index.
    private static bool AnyPairWithin<T>(ReadOnlySpan<T> items, double distance, Func<T, Point2d> position)
    {
        if (!(distance >= 0))
            return false;
        for (var i = 0; i < items.Length - 1; i++)
        {
            var a = position(items[i]);
            foreach (var later in items[(i + 1)..])
                if (a.DistanceTo(position(later)) <= distance)
                    return true;
        }
        return false;
    }

    private static PlanarProfileLoop[] CreateCircleLoops<T>(ReadOnlySpan<T> items, double radius, Func<T, Point2d> position)
    {
        if (!(radius > 0 && double.IsFinite(radius)))
            return [];
        var loops = new PlanarProfileLoop[items.Length];
        for (var i = 0; i < items.Length; i++)
            loops[i] = new([new ProfileArc(position(items[i]), radius, 0, -Math.Tau)]);
        return loops;
    }

    /// <summary>Draws one clockwise circle per hole, preserving input order. Diameter is in millimetres.</summary>
    /// <exception cref="ArgumentException">The diameter or a centre is outside the finite plate coordinate range.</exception>
    public static PlanarProfileLoop[] CreateHoleLoops(ReadOnlySpan<JointPlateHole> holes, double diameter)
    {
        ValidateHoleCircles(holes, diameter);
        return CreateCircleLoops(holes, .5 * diameter, static h => h.Center);
    }

    private static void ValidateHoleCircles(ReadOnlySpan<JointPlateHole> holes, double diameter)
    {
        if (!(diameter is >= MinimumHole and <= MaximumCoordinate))
            throw new ArgumentOutOfRangeException(nameof(diameter));
        foreach (var hole in holes)
            if (!(Math.Abs(hole.Center.X) <= MaximumCoordinate && Math.Abs(hole.Center.Y) <= MaximumCoordinate))
                throw new ArgumentException("The hole centre lies outside the finite plate range.", nameof(holes));
    }

    /// <summary>Builds a plate with clockwise bores strictly clear of its counterclockwise outline and each other.</summary>
    /// <remarks>Hole placement checks individual sites. This step checks actual hole circles with 1e−6 mm clearance.</remarks>
    /// <exception cref="ArgumentException">The outline, diameter or centres are invalid, or a circle touches another loop.</exception>
    public static PlanarProfileRegion CreatePlateRegion(PlanarProfileLoop boundary, ReadOnlySpan<JointPlateHole> holes,
        double diameter)
    {
        ValidateBoundary(boundary);
        if (!(PlateSignedArea(boundary) > 0))
            throw new ArgumentException("The plate outline must run counterclockwise.", nameof(boundary));
        ValidateHoleCircles(holes, diameter);
        foreach (var hole in holes)
        {
            if (!InsidePlate(boundary, hole.Center))
                throw new ArgumentException("A hole centre lies outside the plate.", nameof(holes));
            foreach (var segment in boundary.Segments)
                if (SegmentDistance(segment, hole.Center) <= .5 * diameter + SimpleTolerance)
                    throw new ArgumentException("A hole touches the plate edge.", nameof(holes));
        }

        if (AnyPairWithin(holes, diameter + SimpleTolerance, static h => h.Center))
            throw new ArgumentException("Two holes touch or overlap.", nameof(holes));

        // Construct the loop array only after all clearances pass. Ownership
        // transfers here; the mutable array is never returned to the caller.
        var loops = CreateCircleLoops(holes, .5 * diameter, static h => h.Center);
        return new(boundary, ImmutableCollectionsMarshal.AsImmutableArray(loops));
    }

    private static JointPlateStrip[] GetStrips(ReadOnlySpan<JointPlateMember> members)
    {
        var strips = new JointPlateStrip[members.Length];
        for (var i = 0; i < members.Length; i++)
            strips[i] = members[i].Strip;
        return strips;
    }

    private static void ValidateMembers(ReadOnlySpan<JointPlateMember> members)
    {
        if (members.Length is < 2 or > 6)
            throw new ArgumentException("A plate joins two to six members.", nameof(members));
        foreach (var member in members)
        {
            if (member.HasBodyEnds && !(double.IsFinite(member.Start) && double.IsFinite(member.End) && member.Start <= member.End))
                throw new ArgumentException("Measured body ends must be finite and ordered.", nameof(members));
            if (!(Math.Abs(member.Direction.Length - 1) < 1e-9))
                throw new ArgumentException("Each member needs a unit direction.", nameof(members));
            if (!(member.Width > 0 && member.Flat >= 0 && member.Flat <= member.Width))
                throw new ArgumentException("The flat must lie within a positive member width.", nameof(members));
            if (!(member.Reach >= member.Width && member.Reach <= MaximumReach &&
                Math.Abs(member.Side) <= MaximumReach && Math.Abs(member.SupportStart) <= MaximumReach))
                throw new ArgumentException("The member reach, offset or start is outside the plate limits.", nameof(members));
        }
    }

    private static void ValidateBoundary(PlanarProfileLoop boundary)
    {
        ArgumentNullException.ThrowIfNull(boundary);
        if (boundary.Segments.Length > MaximumSegments)
            throw new ArgumentException("A plate boundary supports at most 8192 segments.", nameof(boundary));
        foreach (var segment in boundary.Segments)
        {
            var valid = segment switch
            {
                ProfileLine line => line.Start.IsFinite && line.End.IsFinite,
                ProfileArc arc => arc.Center.IsFinite && arc.Radius > 0 && double.IsFinite(arc.Radius) &&
                    double.IsFinite(arc.StartAngleRadians) && Math.Abs(arc.SweepRadians) <= Math.Tau + DistanceEpsilon,
                _ => throw new NotSupportedException("Plate boundaries allow only lines and circular arcs."),
            };
            if (!valid)
                throw new ArgumentException("A plate segment is invalid or sweeps more than a turn.", nameof(boundary));
        }
    }
}
