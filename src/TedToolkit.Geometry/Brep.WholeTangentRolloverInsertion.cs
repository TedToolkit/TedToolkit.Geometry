// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the whole-rail support change in fillet_executive/session/tangent_rollover.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool TryInsertWholeTangentRollover(BrepBlendEdgeOffsets offsets, WholeTangentRolloverSelection selection,
        double tolerance, double tangencyTolerance, bool checkClearance, CancellationToken cancellationToken,
        [NotNullWhen(true)] out Brep? body,
        [NotNullWhen(true)] out TangentRolloverPlacement? placement, bool continueCylinderCap = false)
    {
        body = null;
        placement = null;
        var guide = GetEdge(offsets.Edge);
        if (guide.StartVertex is not { } start || guide.EndVertex is not { } end || start == end ||
            !TryRebuildWholeRolloverRails(offsets, selection, tolerance, tangencyTolerance, cancellationToken, out var contacts, out var rails))
            return false;
        if (checkClearance &&
            (selection.First.HasValue && !CertifyTangentRolloverRailClearance(contacts.First.Face, rails.FirstRail, tolerance, cancellationToken) ||
             selection.Second.HasValue && !CertifyTangentRolloverRailClearance(contacts.Second.Face, rails.SecondRail, tolerance, cancellationToken)))
            return false;
        var built = continueCylinderCap
            ? TryCreateCylindricalRulingRoundSheet(rails, tolerance, out var sheet)
            : ExactRoundBuilder.TryCreateRebuiltRoundSheet(rails, tolerance, out sheet, cancellationToken: cancellationToken);
        if (!built || sheet is null ||
            sheet.Edges.Length != 4)
            return false;

        var surface = sheet.GetFace(new(0)).Surface;
        var ribA = surface.CreateIsoCurveAtU(surface.DomainU.Start);
        var ribB = surface.CreateIsoCurveAtU(surface.DomainU.End);
        var removed = new List<BrepFaceId>(2);
        if (selection.First.HasValue)
            removed.Add(offsets.FirstFace);
        if (selection.Second.HasValue)
            removed.Add(offsets.SecondFace);
        return TryPlaceTangentRollover(offsets.Edge, sheet, [new(contacts, rails, ribB)], (ribA, start), (ribB, end),
            [.. removed], tolerance, cancellationToken, out body, out placement, checkOtherFaces: removed.Count == 0,
            continueCylinderCap);
    }

    private bool TryRebuildWholeRolloverRails(BrepBlendEdgeOffsets offsets, WholeTangentRolloverSelection selection,
        double tolerance, double tangencyTolerance, CancellationToken cancellationToken, out BrepBlendSectionContacts contacts,
        [NotNullWhen(true)] out RebuiltRoundRails? rails)
    {
        contacts = default;
        rails = null;
        var guide = GetEdge(offsets.Edge);
        var jet = guide.Curve.EvaluateJet(guide.Interval.Min, SplineKnotSide.Right);
        if (!TryReadTangentRolloverSupport(offsets.Edge, offsets.FirstFace, offsets.FirstOffset, selection.First,
                jet.Position, tangencyTolerance, out var firstFace, out var first) ||
            !TryReadTangentRolloverSupport(offsets.Edge, offsets.SecondFace, offsets.SecondOffset, selection.Second,
                jet.Position, tangencyTolerance, out var secondFace, out var second) ||
            firstFace == secondFace ||
            !ExactRoundBuilder.TrySolveSpineStation(first, second, jet, Math.Max(double.Epsilon, tolerance / 32), includeAcceleration: false,
                out var sample, out _, out _, out _))
            return false;
        contacts = new(sample.Center, new(firstFace, sample.FirstParameters, sample.FirstContact),
            new(secondFace, sample.SecondParameters, sample.SecondContact));
        return TryBuildTangentRolloverRails(guide, guide.Interval.Min, guide.Interval.Max, contacts,
                first.Support.SignedOffset, second.Support.SignedOffset, selection.First.HasValue, selection.Second.HasValue,
                tolerance, tolerance, cancellationToken, out rails);
    }

    private bool TryReadTangentRolloverSupport(BrepEdgeId guide, BrepFaceId original, double distance,
        WholeTangentRolloverSupport? change, Point3d start, double tangencyTolerance, out BrepFaceId face,
        out RoundStationSupport support)
    {
        face = original;
        support = default;
        var edge = guide;
        var parameter = GetEdge(guide).Interval.Min;
        if (change is { } rolled)
        {
            face = rolled.Face;
            if (ClosestPointOnTangentRolloverEdge(original, face, start, tangencyTolerance) is not
                { Edge: { } crossed, EdgeParameter: { } hit })
                return false;
            edge = crossed;
            parameter = hit;
            if (rolled.OppositeNormals)
                distance = -distance;
        }
        return ReadRolloverOccurrence(face, edge) is { } use &&
            TryReadBlendSectionSupport(use, distance, parameter, stepOff: false, out support);
    }
}
