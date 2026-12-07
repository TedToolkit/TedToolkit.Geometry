// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the extended offset and merge for concave rounded feet in offset/offset_executive/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record BossRound(TorusSurface3d Original, RoundSupport Roof, double Radius,
        ExactRoundFaceLabel? Definition, BrepFaceMassAttribute? MassAttribute);

    private Brep? TryOffsetCircularBosses(double distance, double tolerance, CancellationToken cancellationToken)
    {
        if (!_faces.Any(face => face.Loops.Length > 1))
            return null;
        var (origin, resolution) = ReadPlanarCellFrame(distance, tolerance);
        var sharp = this;
        var rounds = new List<BossRound>();
        while (sharp.TryReadBossRound(origin, tolerance) is { } read)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (id, roof, torus) = read;
            var face = sharp.GetFace(id);
            var radius = torus.MinorRadius - distance;
            if (radius <= tolerance)
                throw new InvalidOperationException("The concave root round collapses and cannot join the offset faces.");
            if (!ExactRoundBuilder.TryRemoveRound(sharp, id, out var unrounded, out _, tolerance))
                return null;

            ExactRoundFaceLabel? moved = null;
            if (face.SurfaceLabel is ExactRoundFaceLabel { Class: ExactRoundClass.Circle } exact)
            {
                var signed = sharp.ReadOutwardFaceUse(id).IsReversed ? -distance : distance;
                moved = ExactRoundBuilder.CreateExactRoundOffset(exact, face.NurbsForm, signed, tolerance)?.Definition;
                if (moved is null || Math.Abs(moved.Radius - radius) > tolerance)
                    throw new ArithmeticException("The circular offset disagrees with the concave round's moved radius.");
            }
            rounds.Add(new(torus, roof, radius, moved, face.MassAttribute));
            sharp = unrounded;
        }

        if (sharp.ReadFootprintStock(origin, resolution, tolerance, trackOrigins: false, cancellationToken) is not { } footprint ||
            footprint.Branches.Count == 0)
            return null;
        var (stock, branches, _, _) = footprint;
        var supports = stock.ReadPlanarFaceSupports(new bool[stock._faces.Length], origin, resolution, cancellationToken);
        if (!stock.IsConvexCell(supports, origin, resolution, cancellationToken))
            return null;
        var result = stock.OffsetConvexPlanes(distance, tolerance, cancellationToken);
        var extensions = new List<(Brep Cell, PlanarCellSupport Roof, Bounds3d Bounds, BossRound? Round)>();
        foreach (var branch in branches)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (branch.Body.ReadFootprintConic(branch.Attachment.Normal, tolerance) is not { } conic ||
                BuildCurvedBranchCell(conic, branch, supports, origin, -distance, tolerance, resolution) is not
                { Kind: BranchCavityKind.Circular } extension)
                return null;

            var attachment = new RoundSupport(branch.Attachment.Normal, branch.Attachment.Level);
            var roundIndex = rounds.FindIndex(round => MatchesBoss(round, conic, attachment, tolerance));
            var round = roundIndex < 0 ? null : rounds[roundIndex];
            if (roundIndex >= 0)
                rounds.RemoveAt(roundIndex);
            var cell = extension.Cell;
            cell._faces[0] = cell._faces[0].WithMassAttribute(branch.Body._faces[conic.Wall].MassAttribute);
            if (cell._faces.Length == 3)
                cell._faces[2] = cell._faces[2].WithMassAttribute(branch.Body._faces[conic.Top.Face].MassAttribute);
            var bounds = cell.GetBounds(modelTolerance: round?.Radius ?? tolerance);
            if (extensions.Any(other => BranchBoundsMeet(other.Bounds, bounds)))
                throw new NotSupportedException("The displaced boss footprints or their rounds cannot be separated.");
            extensions.Add((cell, branch.Attachment, bounds, round));
        }
        if (rounds.Count != 0)
            return null;

        foreach (var (cell, roof, _, round) in extensions)
        {
            var lineage = round is null ? null : new SupportOffsetLineage();
            var firstAddedEdge = result._edges.Length;
            var oldRim = cell.GetLoop(cell._faces[1].Loops[0]).GetTrim(0).Edge!.Value.Index;
            result = result.JoinCircularBranch(cell, roof, origin, -distance, tolerance, resolution, cancellationToken, lineage);
            if (round is null)
                continue;
            var joint = Array.FindIndex(lineage!.Edges!, sources => sources.Length == 1 && sources[0] == firstAddedEdge + oldRim);
            if (joint < 0 || !ExactRoundBuilder.TryInsertCircularRound(result, new(joint), round.Radius, out var rounded, out var id, tolerance))
                throw new InvalidOperationException("The shifted concave round does not fit its displaced supports.");
            var face = rounded.GetFace(id).WithMassAttribute(round.MassAttribute);
            if (round.Definition is { } definition)
            {
                if (!ExactRoundBuilder.CertifyExactRoundForm(definition, face.NurbsForm))
                    throw new ArithmeticException("The rebuilt circular round does not agree with its offset definition.");
                face = face.WithSurfaceLabel(definition);
            }
            rounded._faces[id.Index] = face;
            result = rounded;
        }
        return result;
    }

    private (BrepFaceId Id, RoundSupport Roof, TorusSurface3d Torus)? TryReadBossRound(Point3d origin, double tolerance)
    {
        for (var index = 0; index < _faces.Length; index++)
        {
            var face = _faces[index];
            if (face.ProceduralBlend is not null || ReadRoundTorus(face) is not { } torus)
                continue;
            var id = new BrepFaceId(index);
            var uv = face.Surface.ActiveSurfaceBounds.Midpoint;
            var point = face.Surface.Evaluate(uv.X, uv.Y);
            var fromAxis = point.OffsetFrom(torus.Frame.Origin);
            var radial = fromAxis.Subtract(torus.Frame.ZAxis.Scale(fromAxis.Dot(torus.Frame.ZAxis)));
            if (!radial.TryNormalizeDirection(out var direction) || !face.Surface.TryEvaluateNormal(uv.X, uv.Y, out var normal))
                continue;
            if (ReadOutwardFaceUse(id).IsReversed)
                normal = normal.Scale(-1);
            if (fromAxis.Subtract(direction.Scale(torus.MajorRadius)).Dot(normal) >= -torus.MinorRadius * .5)
                continue;
            foreach (var loopId in face.Loops)
                foreach (var edge in GetLoop(loopId).Edges)
                    foreach (var use in GetRadialEdgeUses(edge.Edge))
                        if (use.Face != id && GetFace(use.Face).Loops.Length > 1 &&
                            ReadRoundPlane(use.Face, origin, tolerance) is { } roof)
                            return (id, roof, torus);
        }
        return null;
    }

    private static bool MatchesBoss(BossRound round, FootprintConic conic, RoundSupport roof, double tolerance) =>
        round.Roof.Matches(roof, tolerance) && Math.Abs(conic.BottomRadius - conic.TopRadius) <= tolerance &&
        Math.Abs(round.Original.MajorRadius - round.Original.MinorRadius - conic.BottomRadius) <= tolerance &&
        conic.Frame.ZAxis.Cross(round.Original.Frame.ZAxis).Length <= 1e-10 &&
        conic.Frame.Origin.OffsetFrom(round.Original.Frame.Origin).Cross(conic.Frame.ZAxis).Length <= tolerance;
}
