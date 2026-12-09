// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the channel section, wall clipping and closures in prism/fill.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A completed planar section between two channel walls.</summary>
/// <param name="Region">The counterclockwise filled section.</param>
/// <param name="ChannelDepth">The maximum depth along the selected depth direction.</param>
/// <param name="IsThrough">Whether the original channel has separate far wall ends.</param>
public sealed record PlanarChannelFill(PlanarProfileRegion Region, double ChannelDepth, bool IsThrough)
{
    /// <summary>Gets the depth of the full channel or the depth at which both walls were cut.</summary>
    public double FilledDepth => CutDepth ?? ChannelDepth;

    /// <summary>Gets the opening or closed-channel depth exceeded by the request, when the request passed that limit.</summary>
    public double? ExceededDepthLimit { get; private init; }

    /// <summary>Gets whether the requested near height or dip was at or below tolerance and the closure was built flat.</summary>
    public bool NearBuiltFlat { get; private init; }

    /// <summary>Gets whether the requested far height or dip was at or below tolerance and the closure was built flat.</summary>
    public bool FarBuiltFlat { get; private init; }

    /// <summary>Gets the dip of the near closure when it was built as a concave arc.</summary>
    public PlanarChannelDip? NearDip { get; private init; }

    /// <summary>Gets the dip of the far closure when it was built as a concave arc.</summary>
    public PlanarChannelDip? FarDip { get; private init; }

    /// <summary>Gets the near sharp-toe fallback when the requested overlap was within tolerance.</summary>
    public PlanarChannelSharpToes? NearSharpToes { get; private init; }

    /// <summary>Gets the far sharp-toe fallback when the requested overlap was within tolerance.</summary>
    public PlanarChannelSharpToes? FarSharpToes { get; private init; }

    private double? CutDepth { get; init; }

    /// <summary>Closes both ends of a planar channel with flat faces and fills it to its full depth.</summary>
    /// <param name="left">The left wall, in segment order from the near end toward the far end.</param>
    /// <param name="right">The right wall, in segment order from the near end toward the far end.</param>
    /// <param name="fill">The filled region and depth when the operation succeeds.</param>
    /// <param name="depthNormal">The optional normal pointing out of the near face. The near chord supplies the default normal.</param>
    /// <param name="tolerance">The positive finite tolerance for planar profile construction.</param>
    /// <param name="cancellationToken">Cancels wall preparation and boundary validation.</param>
    /// <returns>True when the connected walls and their flat closures enclose positive material.</returns>
    /// <exception cref="ArgumentException">The depth normal or a wall is invalid, or the walls exceed the segment limit.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryCreateFlat(ReadOnlySpan<PlanarProfileSegment> left, ReadOnlySpan<PlanarProfileSegment> right,
        [NotNullWhen(true)] out PlanarChannelFill? fill, Vector2d? depthNormal = null,
        double tolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default) =>
        TryBuild(left, right, default, out fill, out _, depthNormal, tolerance, cancellationToken);

    /// <summary>Fills a planar channel with a flat face and closes it across the first wall intersections at the requested depth.</summary>
    /// <param name="left">The left wall, in segment order from the near end toward the far end.</param>
    /// <param name="right">The right wall, in segment order from the near end toward the far end.</param>
    /// <param name="depth">The positive finite distance into the channel, measured from the deeper near endpoint along the depth normal.</param>
    /// <param name="fill">The filled region and depth when the operation succeeds.</param>
    /// <param name="depthNormal">The optional normal pointing out of the near face. The near chord supplies the default normal.</param>
    /// <param name="tolerance">The positive finite tolerance for planar profile construction.</param>
    /// <param name="cancellationToken">Cancels wall preparation and boundary validation.</param>
    /// <returns>True when the walls and their closures enclose positive material. A depth at or past the opening or closed-channel limit fills the whole section.</returns>
    /// <exception cref="ArgumentException">The depth normal or a wall is invalid, or the walls exceed the segment limit.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The depth or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryCreateFlat(ReadOnlySpan<PlanarProfileSegment> left, ReadOnlySpan<PlanarProfileSegment> right,
        double depth, [NotNullWhen(true)] out PlanarChannelFill? fill, Vector2d? depthNormal = null,
        double tolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        if (!(depth > 0 && double.IsFinite(depth)))
            throw new ArgumentOutOfRangeException(nameof(depth));
        return TryBuild(left, right, new(Depth: depth), out fill, out _, depthNormal, tolerance, cancellationToken);
    }

    /// <summary>Fills a planar channel with the requested depth and end closures.</summary>
    /// <param name="left">The left wall, in segment order from the near end toward the far end.</param>
    /// <param name="right">The right wall, in segment order from the near end toward the far end.</param>
    /// <param name="options">The requested closures and depth. The default fills the entire channel with flat closures.</param>
    /// <param name="fill">The filled region and depth when the operation succeeds.</param>
    /// <param name="refusal">The failure and any corrective height or depth when the operation fails.</param>
    /// <param name="depthNormal">The optional normal pointing out of the near face. The near chord supplies the default normal.</param>
    /// <param name="tolerance">The positive finite tolerance for planar profile construction.</param>
    /// <param name="cancellationToken">Cancels wall preparation and boundary validation.</param>
    /// <returns>True when the walls and closures enclose positive material.</returns>
    /// <exception cref="ArgumentException">The depth normal or a wall is invalid, or the walls exceed the segment limit.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The requested depth or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryCreate(ReadOnlySpan<PlanarProfileSegment> left, ReadOnlySpan<PlanarProfileSegment> right,
        PlanarChannelFillOptions options, [NotNullWhen(true)] out PlanarChannelFill? fill, out PlanarChannelFillRefusal refusal,
        Vector2d? depthNormal = null, double tolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        if (options.Depth is { } depth && !(depth > 0 && double.IsFinite(depth)))
            throw new ArgumentOutOfRangeException(nameof(options), "The requested depth must be finite and positive.");
        return TryBuild(left, right, options, out fill, out refusal, depthNormal, tolerance, cancellationToken);
    }

    private static bool TryBuild(ReadOnlySpan<PlanarProfileSegment> left, ReadOnlySpan<PlanarProfileSegment> right,
        PlanarChannelFillOptions options, [NotNullWhen(true)] out PlanarChannelFill? fill, out PlanarChannelFillRefusal refusal,
        Vector2d? depthNormal,
        double tolerance, CancellationToken cancellationToken)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (left.IsEmpty || right.IsEmpty)
            throw new ArgumentException("Supply two nonempty walls.");
        cancellationToken.ThrowIfCancellationRequested();
        var a = InspectWall(left, nameof(left), cancellationToken);
        var b = InspectWall(right, nameof(right), cancellationToken);
        var allowance = 1e-9 * Math.Max(1, Math.Max(a.Extent, b.Extent));
        CheckJoins(a, 10 * allowance, nameof(left));
        CheckJoins(b, 10 * allowance, nameof(right));
        if (!options.Depth.HasValue)
            CheckProfileBudget(left.Length + (long)right.Length + 1);
        fill = null;
        refusal = new(PlanarChannelFillFailure.InvalidSection);

        var chord = b.Start.OffsetFrom(a.Start);
        var width = chord.Length;
        if (!(width > allowance && double.IsFinite(width)))
            return false;
        var chordNormal = new Vector2d(-chord.Y / width, chord.X / width);
        var leftEnd = a.End;
        var rightEnd = b.End;
        if (leftEnd.OffsetFrom(a.Start).Dot(chordNormal) >= -allowance ||
            rightEnd.OffsetFrom(a.Start).Dot(chordNormal) >= -allowance)
            return false;

        var normal = chordNormal;
        if (depthNormal is { } specified)
        {
            var scale = Math.Max(Math.Abs(specified.X), Math.Abs(specified.Y));
            if (!(scale > 0 && double.IsFinite(scale)) ||
                !new Vector2d(specified.X / scale, specified.Y / scale).TryUnitize(out normal) || normal.Dot(chordNormal) <= 0)
                throw new ArgumentException("The depth normal must be finite and directed out of the channel.", nameof(depthNormal));
        }
        var origin = depthNormal.HasValue && a.Start.OffsetFrom(b.Start).Dot(normal) > 0 ? b.Start : a.Start;
        var down = normal * -1;
        var depth = Math.Max(Deepest(left, origin, down, cancellationToken), Deepest(right, origin, down, cancellationToken));
        if (!(depth > allowance && double.IsFinite(depth)))
            return false;

        var through = leftEnd.DistanceTo(rightEnd) > allowance;
        var fullDepth = through ? Math.Min(leftEnd.OffsetFrom(origin).Dot(down), rightEnd.OffsetFrom(origin).Dot(down)) : depth;
        double? cutDepth = null;
        double? exceededDepthLimit = null;
        var retainedLeft = new WallCut(left.Length, null);
        var retainedRight = new WallCut(right.Length, null);
        if (options.Depth is { } requested)
        {
            if (requested < fullDepth - allowance)
            {
                if (FindWallCut(left, requested, origin, down, allowance, cancellationToken) is not { } leftCut ||
                    FindWallCut(right, requested, origin, down, allowance, cancellationToken) is not { } rightCut)
                    return false;
                retainedLeft = leftCut;
                retainedRight = rightCut;
                leftEnd = leftCut.GetEnd(left);
                rightEnd = rightCut.GetEnd(right);
                cutDepth = requested;
            }
            else if (requested > fullDepth + allowance)
                exceededDepthLimit = fullDepth;
        }

        var leftToe = a.Start;
        var rightToe = b.Start;
        var hasFar = leftEnd.DistanceTo(rightEnd) > allowance;
        var farClosure = hasFar && !cutDepth.HasValue ? options.Far : PlanarChannelClosure.Flat;
        var nearSlots = ClosureSegmentCount(options.Near, tolerance);
        var farSlots = hasFar ? ClosureSegmentCount(farClosure, tolerance) : 0;
        if (!depthNormal.HasValue && (nearSlots == 5 || farSlots == 5))
        {
            refusal = new(PlanarChannelFillFailure.BlendedToesOffChord,
                nearSlots == 5 ? PlanarChannelFillSide.Near : PlanarChannelFillSide.Far);
            return false;
        }
        // Both walls must reach the cut before the retained outline is budgeted or either prefix is copied.
        var segmentCount = CheckProfileBudget(retainedLeft.Count + (long)retainedRight.Count + nearSlots + farSlots);
        if (cutDepth.HasValue)
        {
            left = retainedLeft.CopyFrom(left);
            right = retainedRight.CopyFrom(right);
        }
        Vector2d? outward = depthNormal.HasValue ? normal : null;
        var near = Close(rightToe, leftToe, options.Near, PlanarChannelFillSide.Near, outward, allowance, tolerance);
        if (near.Parts is null && options.Near.Sagitta >= 0)
        {
            refusal = near.Refusal;
            return false;
        }
        ClosurePath far = default;
        if (hasFar)
        {
            far = Close(leftEnd, rightEnd, farClosure, PlanarChannelFillSide.Far, depthNormal.HasValue ? down : null,
                allowance, tolerance);
            if (far.Parts is null && farClosure.Sagitta >= 0)
            {
                refusal = far.Refusal;
                return false;
            }
        }
        var nearDip = -options.Near.Sagitta;
        var farDip = -farClosure.Sagitta;
        if (nearDip > tolerance || farDip > tolerance)
        {
            var oppositeCount = Math.Max(near.Parts?.Length ?? 1, far.Parts?.Length ?? 1);
            var walls = new CellGridPiece[left.Length + right.Length + oppositeCount];
            var count = 0;
            foreach (var wall in left)
                walls[count++] = PlanarChannelBridge.ReadWall(wall, nameof(left));
            foreach (var wall in right)
                walls[count++] = PlanarChannelBridge.ReadWall(wall, nameof(right));

            if (nearDip > tolerance)
            {
                var added = hasFar ? CopyOpposite(far, leftEnd, rightEnd, walls.AsSpan(count)) : 0;
                if (CheckConcave(leftToe, rightToe, nearDip, PlanarChannelFillSide.Near,
                        walls.AsSpan(0, count + added), allowance, tolerance, cancellationToken) is { } failure)
                {
                    refusal = failure;
                    return false;
                }
            }
            if (farDip > tolerance)
            {
                var added = CopyOpposite(near, rightToe, leftToe, walls.AsSpan(count));
                if (CheckConcave(rightEnd, leftEnd, farDip, PlanarChannelFillSide.Far, walls.AsSpan(0, count + added),
                        allowance, tolerance, cancellationToken) is { } failure)
                {
                    refusal = failure;
                    return false;
                }
            }
        }
        if (near.Parts is not { } nearParts || hasFar && far.Parts is null)
        {
            refusal = near.Parts is null ? near.Refusal : far.Refusal;
            return false;
        }
        var farParts = far.Parts ?? [];
        var boundary = new List<PlanarProfileSegment>(segmentCount);
        foreach (var wall in left)
            boundary.Add(wall);
        boundary.AddRange(farParts);
        for (var i = right.Length - 1; i >= 0; i--)
            boundary.Add(right[i].Reverse());
        boundary.AddRange(nearParts);
        var loop = new PlanarProfileLoop([.. boundary]);
        var region = new PlanarProfileRegion(loop, []);
        int[] groups = [];
        if (nearParts.Length > 1 || farParts.Length > 1)
        {
            groups = new int[segmentCount];
            if (farParts.Length > 1)
                Array.Fill(groups, 1, left.Length, farParts.Length);
            if (nearParts.Length > 1)
                Array.Fill(groups, 2, segmentCount - nearParts.Length, nearParts.Length);
        }
        if (loop.HasSelfIntersections(100 * allowance, groups, cancellationToken) is not false ||
            PlanarProfileTopology.GetRefusal([region], allowance, tolerance).HasValue)
            return false;
        var area = loop.GetSignedArea();
        if (area.Value <= area.ErrorBound)
            return false;
        fill = new(region, depth, through)
        {
            CutDepth = cutDepth,
            ExceededDepthLimit = exceededDepthLimit,
            NearBuiltFlat = near.BuiltFlat,
            FarBuiltFlat = far.BuiltFlat,
            NearDip = MeasureDip(nearParts[0], nearDip, depth, leftToe, rightToe, depthNormal.HasValue ? down : null),
            FarDip = MeasureDip(far.Parts?[0], farDip, depth, leftEnd, rightEnd, outward),
            NearSharpToes = near.SharpToes,
            FarSharpToes = far.SharpToes,
        };
        refusal = default;
        return true;
    }

    private static int ClosureSegmentCount(PlanarChannelClosure closure, double tolerance) =>
        closure.Sagitta > tolerance && closure.ToeOverlap > tolerance ? 5 : 1;

    private static int CheckProfileBudget(long segments)
    {
        if (segments > PlanarProfileTopology.MaximumProfileSegments)
            throw new ArgumentException("The section and its closures exceed the planar profile segment limit.");
        return (int)segments;
    }

    private readonly record struct ClosurePath(PlanarProfileSegment[]? Parts, bool BuiltFlat = false,
        PlanarChannelSharpToes? SharpToes = null, PlanarChannelFillRefusal Refusal = default);

    private static ClosurePath Close(Point2d start, Point2d end, PlanarChannelClosure closure, PlanarChannelFillSide side,
        Vector2d? depthNormal, double allowance, double tolerance)
    {
        var sagitta = closure.Sagitta;
        var size = Math.Abs(sagitta);
        if (size <= tolerance)
            return new([new ProfileLine(start, end)], size > 0);

        var halfChord = .5 * start.DistanceTo(end);
        var overlap = closure.ToeOverlap;
        PlanarChannelSharpToes? sharpToes = null;
        Vector2d? toeDirection = null;
        if (overlap > 0)
        {
            if (overlap <= tolerance)
            {
                if (size <= halfChord + overlap + allowance)
                    size = Math.Min(size, halfChord);
                sharpToes = new(overlap, sagitta, size);
                overlap = 0;
                if (size <= tolerance)
                    return new([new ProfileLine(start, end)], true, sharpToes);
            }
            else if (depthNormal is { } normal)
            {
                var chord = start.OffsetFrom(end);
                if (Math.Abs(chord.Dot(normal)) > allowance)
                {
                    var along = new Vector2d(normal.Y, -normal.X);
                    toeDirection = along.Dot(chord) >= 0 ? along : along * -1;
                }
            }
        }
        if (sagitta > 0)
        {
            var floor = MinimumSagitta(halfChord, tolerance, overlap);
            if (size < floor)
                return Refuse(PlanarChannelFillFailure.FaceTooShallow, floor);
        }
        if (size > halfChord + overlap)
            return Refuse(sagitta > 0 ? PlanarChannelFillFailure.ConvexFaceTooHigh : PlanarChannelFillFailure.ConcaveFaceTooDeep,
                halfChord + overlap);
        if (overlap > 0)
        {
            if (PlanarChannelBlend.Create(start, end, size, overlap, toeDirection) is { } blend)
                return new(blend);
            return toeDirection.HasValue
                ? new(null, Refusal: new(PlanarChannelFillFailure.BlendedToesOffChord, side))
                : Refuse(PlanarChannelFillFailure.ConvexFaceTooHigh, halfChord + overlap);
        }
        if (PlanarGeometry.ReadBulgedArc(new(start, Math.CopySign(size / halfChord, sagitta)), end) is not { } arc)
            return new(null, Refusal: new(PlanarChannelFillFailure.InvalidSection));
        return new([arc], SharpToes: sharpToes);

        ClosurePath Refuse(PlanarChannelFillFailure failure, double fit)
        {
            if (toeDirection.HasValue && PlanarChannelBlend.Create(start, end, fit, overlap, toeDirection) is null)
                return new(null, Refusal: new(PlanarChannelFillFailure.BlendedToesOffChord, side));
            return new(null, Refusal: new(failure, side, fit));
        }
    }

    private static int CopyOpposite(ClosurePath path, Point2d start, Point2d end, Span<CellGridPiece> destination)
    {
        if (path.Parts is not { } parts)
        {
            destination[0] = new(start, end);
            return 1;
        }
        for (var i = 0; i < parts.Length; i++)
        {
            var segment = parts[i];
            destination[i] = segment is ProfileArc arc
                ? CellGridPiece.Arc(arc.Center, arc.Radius, arc.StartAngleRadians, arc.SweepRadians)
                : new(segment.Start, segment.End);
        }
        return parts.Length;
    }

    private static PlanarChannelFillRefusal? CheckConcave(Point2d start, Point2d end, double depth, PlanarChannelFillSide side,
        ReadOnlySpan<CellGridPiece> otherSides, double allowance, double tolerance, CancellationToken cancellationToken)
    {
        var (limit, contact) = PlanarChannelClearance.Find(start, end, otherSides, allowance, cancellationToken);
        var upper = contact ? limit - Math.Max(tolerance, allowance) : limit;
        var floor = MinimumSagitta(.5 * start.DistanceTo(end), tolerance);
        if (depth >= floor && depth <= upper + (contact ? 0 : allowance))
            return null;

        var failure = depth < floor ? PlanarChannelFillFailure.FaceTooShallow
            : contact ? PlanarChannelFillFailure.ConcaveFaceCrossesBoundary : PlanarChannelFillFailure.ConcaveFaceTooDeep;
        var fit = upper < floor ? tolerance : depth < floor ? floor : upper;
        return new(failure, side, fit);
    }

    private static double MinimumSagitta(double halfChord, double tolerance, double overlap = 0)
    {
        const double radiusLimit = 1e9;
        var (minimumSweep, _) = PlanarProfileTopology.GetArcSweepLimits(double.MaxValue, tolerance);
        var reach = halfChord + overlap;
        var largest = Math.Max(halfChord, overlap);
        var sweepFloor = reach * Math.Tan((overlap > 0 ? .5 : .25) * minimumSweep);
        var radiusFloor = reach * largest /
            (radiusLimit + Math.Sqrt(Math.Max(0, (radiusLimit - largest) * (radiusLimit + largest))));
        return Math.Max(sweepFloor, radiusFloor) * (1 + 1e-9);
    }

    private static PlanarChannelDip? MeasureDip(PlanarProfileSegment? segment, double sagitta, double channelDepth,
        Point2d left, Point2d right, Vector2d? inward)
    {
        if (!(sagitta > 0) || segment is not ProfileArc arc)
            return null;
        if (inward is not { } direction)
            return new(sagitta, sagitta, sagitta, sagitta / channelDepth);

        var piece = CellGridPiece.Arc(arc.Center, arc.Radius, arc.StartAngleRadians, arc.SweepRadians);
        var angle = Math.Atan2(direction.Y, direction.X);
        return new(sagitta, GetPieceDepth(piece, left, direction, angle), GetPieceDepth(piece, right, direction, angle), sagitta / channelDepth);
    }

    private readonly record struct WallCut(int Count, PlanarProfileSegment? TrimmedLast)
    {
        internal Point2d GetEnd(ReadOnlySpan<PlanarProfileSegment> wall) => (TrimmedLast ?? wall[Count - 1]).End;

        internal PlanarProfileSegment[] CopyFrom(ReadOnlySpan<PlanarProfileSegment> wall)
        {
            var retained = wall[..Count].ToArray();
            if (TrimmedLast is { } trimmed)
                retained[^1] = trimmed;
            return retained;
        }
    }

    private static WallCut? FindWallCut(ReadOnlySpan<PlanarProfileSegment> chain,
        double depth, Point2d origin, Vector2d down, double allowance, CancellationToken cancellationToken)
    {
        for (var i = 0; i < chain.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var piece = PlanarChannelBridge.ReadWall(chain[i], nameof(chain));
            var fraction = piece.IsArc ? ArcCut(piece) : LineCut(piece);
            var length = piece.Length;
            if (!double.IsFinite(fraction))
                continue;
            if (fraction * length <= allowance)
                return i == 0 ? null : new WallCut(i, null);
            if ((1 - fraction) * length > allowance)
            {
                PlanarProfileSegment trimmed = chain[i] is ProfileArc arc
                    ? arc with { SweepRadians = arc.SweepRadians * fraction }
                    : new ProfileLine(piece.Start, piece.Start.Along(piece.End.OffsetFrom(piece.Start), fraction));
                return new(i + 1, trimmed);
            }
            return new(i + 1, null);
        }
        return null;

        double LineCut(CellGridPiece line)
        {
            var start = line.Start.OffsetFrom(origin).Dot(down) - depth;
            var end = line.End.OffsetFrom(origin).Dot(down) - depth;
            return (start <= 0 && end >= 0 || start >= 0 && end <= 0) && start != end
                ? start / (start - end) : double.NaN;
        }

        double ArcCut(CellGridPiece arc)
        {
            var cosine = (depth - arc.Center.OffsetFrom(origin).Dot(down)) / arc.Radius;
            if (!(Math.Abs(cosine) <= 1))
                return double.NaN;
            var direction = Math.Atan2(down.Y, down.X);
            var offset = Math.Acos(cosine);
            var sweep = Math.Abs(arc.Sweep);
            var sign = Math.Sign(arc.Sweep);
            var first = CellGridPiece.PositiveAngle((direction + offset - arc.StartAngle) * sign);
            var second = CellGridPiece.PositiveAngle((direction - offset - arc.StartAngle) * sign);
            var hit = Math.Min(first, second);
            return hit <= sweep + allowance / arc.Radius ? hit / sweep : double.NaN;
        }
    }

    private readonly record struct WallOutline(Point2d Start, Point2d End, double Extent, double MaximumJoinGap);

    private static WallOutline InspectWall(ReadOnlySpan<PlanarProfileSegment> wall, string parameter, CancellationToken cancellationToken)
    {
        Point2d start = default;
        Point2d end = default;
        var extent = 0d;
        var joinGap = 0d;
        for (var i = 0; i < wall.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var piece = PlanarChannelBridge.ReadWall(wall[i], parameter);
            if (piece.IsArc && Math.Abs(piece.Sweep) >= Math.Tau)
                throw new ArgumentException("A channel wall arc must turn less than a full circle.", parameter);
            if (i == 0)
                start = piece.Start;
            else
                joinGap = Math.Max(joinGap, end.DistanceTo(piece.Start));
            end = piece.End;
            var bounds = piece.GetBounds();
            extent = Math.Max(extent, Math.Max(Math.Max(Magnitude(bounds.Min), Magnitude(bounds.Max)), 1e-6 * piece.Radius));
        }
        return new(start, end, extent, joinGap);

        static double Magnitude(Point2d point) => Math.Max(Math.Abs(point.X), Math.Abs(point.Y));
    }

    private static void CheckJoins(WallOutline wall, double tolerance, string parameter)
    {
        if (wall.MaximumJoinGap > tolerance)
            throw new ArgumentException("Consecutive segments of a channel wall must join.", parameter);
    }

    private static double Deepest(ReadOnlySpan<PlanarProfileSegment> wall, Point2d origin, Vector2d down,
        CancellationToken cancellationToken)
    {
        var depth = 0d;
        var angle = Math.Atan2(down.Y, down.X);
        foreach (var segment in wall)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var piece = PlanarChannelBridge.ReadWall(segment, nameof(wall));
            depth = Math.Max(depth, GetPieceDepth(piece, origin, down, angle));
        }
        return depth;
    }

    private static double GetPieceDepth(CellGridPiece piece, Point2d origin, Vector2d down, double angle)
    {
        var depth = Math.Max(0, Math.Max(piece.Start.OffsetFrom(origin).Dot(down), piece.End.OffsetFrom(origin).Dot(down)));
        if (piece.IsArc && piece.IncludesAngle(angle, 1e-12 / piece.Radius))
            depth = Math.Max(depth, piece.Center.OffsetFrom(origin).Dot(down) + piece.Radius);
        return depth;
    }
}
