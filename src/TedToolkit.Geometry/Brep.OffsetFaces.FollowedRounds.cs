// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts taking off, moving, and restoring the rounds in offset/offset_faces.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct RoundSupport(Vector3d Normal, double Level)
    {
        internal bool Matches(RoundSupport candidate, double tolerance) =>
            Normal.Dot(candidate.Normal) > 0 && Normal.Cross(candidate.Normal).Length <= 1e-10 &&
            Math.Abs(Level - candidate.Level) <= tolerance;
    }

    private readonly record struct FollowedPlanarRound(RoundSupport First, RoundSupport Second, double Radius, int SourceFace,
        ExactRoundFaceLabel? OffsetDefinition = null);

    private Brep? MoveWithPlanarRounds(ReadOnlySpan<BrepFaceId> selection, double distance, double tolerance,
        CancellationToken cancellationToken, SupportOffsetLineage? lineage, bool uniform = false)
    {
        if (_faces.Length < 7 || _faces.All(face => ReadAxialCapPlane(face, tolerance, allowCapRoundoff: true) is not null))
            return null;
        var (origin, resolution) = ReadPlanarCellFrame(distance, tolerance);
        var matching = Math.Max(8 * resolution, tolerance / 128);
        var selected = new RoundSupport[selection.Length];
        for (var i = 0; i < selection.Length; i++)
        {
            if (ReadRoundPlane(selection[i], origin, tolerance) is not { } support)
                return null;
            selected[i] = support;
        }

        var rounds = new List<FollowedPlanarRound>();
        var sharp = this;
        var surviving = lineage is null ? null : Enumerable.Range(0, _faces.Length).ToList();
        while (true)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var i = Array.FindIndex(sharp._faces, face => ReadAxialCapPlane(face, tolerance, allowCapRoundoff: true) is null);
            if (i < 0)
                break;
            var face = sharp._faces[i];
            if (face.Surface.RecognizeAnalyticSupport(0) is not CylinderSurface3d cylinder ||
                !ExactRoundBuilder.TryRemoveRound(sharp, new(i), out var unrounded, out var edge, tolerance) ||
                unrounded._faces.Length != sharp._faces.Length - 1)
                return null;
            var sides = unrounded.GetRadialEdgeUses(edge);
            if (sides.Length != 2 || sides[0].Face == sides[1].Face ||
                unrounded.ReadRoundPlane(sides[0].Face, origin, tolerance) is not { } first ||
                unrounded.ReadRoundPlane(sides[1].Face, origin, tolerance) is not { } second)
                return null;
            var radius = uniform ? cylinder.Radius + distance : cylinder.Radius;
            if (!uniform || radius > tolerance)
            {
                ExactRoundFaceLabel? definition = null;
                if (uniform && face.SurfaceLabel is ExactRoundFaceLabel { Class: ExactRoundClass.Line } exact)
                {
                    var signed = sharp.ReadOutwardFaceUse(new(i)).IsReversed ? -distance : distance;
                    definition = ExactRoundBuilder.CreateExactRoundOffset(exact, face.NurbsForm, signed, tolerance)?.Definition ??
                        throw new ArithmeticException("The offset round does not agree with the displaced supports.");
                }
                rounds.Add(new(first, second, radius, surviving?[i] ?? -1, definition));
            }
            surviving?.RemoveAt(i);
            sharp = unrounded;
        }

        var unmovedSupports = sharp.ReadRoundPlanes(origin, tolerance);
        var movedFaces = Array.ConvertAll(selected, support => FindRoundSide(unmovedSupports, support, matching));
        var stationary = Enumerable.Repeat(true, sharp._faces.Length).ToArray();
        foreach (var face in movedFaces)
            stationary[face.Index] = false;
        var displacedLineage = lineage is null ? null : new SupportOffsetLineage();
        var moved = uniform ? sharp.OffsetConvexPlanes(distance, tolerance, cancellationToken)
            : sharp.OffsetPlanarFaces(movedFaces, stationary, distance, tolerance, cancellationToken, displacedLineage);
        if (rounds.Count == 0)
            return moved;

        // Match the two displaced supports, since an offset cell can reorder its sides and edges.
        var displacedSupports = moved.ReadRoundPlanes(origin, tolerance);
        var rebuild = new BrepEdgeRound[rounds.Count];
        for (var i = 0; i < rebuild.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var round = rounds[i];
            var first = FindRoundSide(displacedSupports, Displace(round.First), matching);
            var second = FindRoundSide(displacedSupports, Displace(round.Second), matching);
            var joint = moved.FindRoundJoint(first, second);
            rebuild[i] = new(joint, round.Radius);
        }
        if (!ExactRoundBuilder.TryRoundEdges(moved, rebuild, out var rounded, tolerance))
            throw new InvalidOperationException("The original rounds do not fit on the displaced supports.");
        if (uniform)
            foreach (var round in rounds)
            {
                if (round.OffsetDefinition is not { } definition)
                    continue;
                var match = Array.FindIndex(rounded._faces, face => face.SurfaceLabel is not ExactRoundFaceLabel &&
                    ExactRoundBuilder.CertifyExactRoundForm(definition, face.NurbsForm));
                if (match < 0)
                    throw new ArithmeticException("The rebuilt round could not be matched to its offset definition.");
                rounded._faces[match] = rounded._faces[match].WithSurfaceLabel(definition);
            }
        if (lineage is not null)
            ReadFollowedPlanarOrigins(rounded, moved, rebuild, rounds, displacedSupports, displacedLineage!, surviving!,
                origin, tolerance, matching, lineage, cancellationToken);
        return rounded;

        RoundSupport Displace(RoundSupport support) => uniform || selected.Any(side => side.Matches(support, matching))
            ? support with { Level = support.Level + distance } : support;
    }

    private RoundSupport? ReadRoundPlane(BrepFaceId face, Point3d origin, double tolerance)
    {
        if (ReadAxialCapPlane(GetFace(face), tolerance, allowCapRoundoff: true) is not { } plane ||
            !plane.AxisU.TryNormalizeDirection(out var u) || !plane.AxisV.TryNormalizeDirection(out var v) ||
            !u.Cross(v).TryNormalizeDirection(out var normal))
            return null;
        if (ReadOutwardFaceUse(face).IsReversed)
            normal = normal.Scale(-1);
        return new(normal, normal.Dot(plane.Origin.OffsetFrom(origin)));
    }

    private RoundSupport[] ReadRoundPlanes(Point3d origin, double tolerance)
    {
        var supports = new RoundSupport[_faces.Length];
        for (var i = 0; i < supports.Length; i++)
            supports[i] = ReadRoundPlane(new(i), origin, tolerance) ??
                throw new NotSupportedException("A restored side must have an unambiguous planar support.");
        return supports;
    }

    private static BrepFaceId FindRoundSide(RoundSupport[] supports, RoundSupport target, double tolerance)
    {
        var matches = Enumerable.Range(0, supports.Length).Where(i => target.Matches(supports[i], tolerance)).ToArray();
        if (matches.Length != 1)
            throw new InvalidOperationException("The displaced support for a followed round is missing or ambiguous.");
        return new(matches[0]);
    }

    private BrepEdgeId FindRoundJoint(BrepFaceId first, BrepFaceId second)
    {
        BrepEdgeId? found = null;
        foreach (var loop in GetFace(first).Loops)
            foreach (var use in GetLoop(loop).Edges)
            {
                var sides = GetRadialEdgeUses(use.Edge);
                if (sides.Length != 2 || sides[0].Face != second && sides[1].Face != second)
                    continue;
                if (found.HasValue)
                    throw new InvalidOperationException("The followed round has more than one possible sharp edge.");
                found = use.Edge;
            }
        return found ?? throw new InvalidOperationException("The displaced supports no longer meet along the round's edge.");
    }
}
