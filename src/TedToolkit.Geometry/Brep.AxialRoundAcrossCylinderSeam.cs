// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exposes the existing whole tangent rollover for the axial case in SolidCore gallery #15934.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep? TryRoundAxialAcrossCylinderSeam(BrepEdgeId selected, double radius, double tolerance,
        CancellationToken cancellationToken, out BrepFaceId roundFace)
    {
        roundFace = default;
        cancellationToken.ThrowIfCancellationRequested();
        try
        {
            return TryRoundAxialAcrossCylinderSeamCore(selected, radius, tolerance, cancellationToken, out roundFace);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return null;
        }
    }

    private Brep? TryRoundAxialAcrossCylinderSeamCore(BrepEdgeId selected, double radius, double tolerance,
        CancellationToken cancellationToken, out BrepFaceId roundFace)
    {
        roundFace = default;
        if ((_faces.Length, _edges.Length, _vertices.Length, _loops.Length) != (9, 21, 14, 9) ||
            !(radius > tolerance) || !IsManifoldSolid || GetMaterialCensus() != (1, 0) ||
            _vertices.Any(vertex => vertex.MassAttribute.HasValue || vertex.Tolerance != 0 && vertex.Tolerance != Tolerance) ||
            _edges.Any(edge => edge.MassAttribute.HasValue || edge.Tolerance != 0 && edge.Tolerance != Tolerance ||
                edge.RayTraversalIsReversed || edge.CurveLabel is not (null or Circle3d)) ||
            _faces.Any(face => face.Loops.Length != 1 || face.MassAttribute.HasValue || face.Tolerance != 0 ||
                face.ProceduralBlend is not null || face.ProceduralSweep is not null || face.ScrewSweepDefinition is not null ||
                face.DraftedSurface is not null || face.NativeScrewProvenance is not null ||
                (face.Plane is null ? face.SurfaceLabel is not CylinderFaceLabel : face.SurfaceLabel is not null)) ||
            _faces.Count(face => face.SurfaceLabel is CylinderFaceLabel) != 2)
            return null;

        var guideEdge = GetEdge(selected);
        if (!TryReadRolloverLine(guideEdge, out var start, out var end, out var axis) ||
            !TryReadRollingBallGuide(selected, radius, radius, out var guide) ||
            !TrySelectWholeTangentRollover(guide.Offsets, out var choice, BatchRolloverTangency, cancellationToken) ||
            choice.First.HasValue == choice.Second.HasValue)
            return null;

        var fromId = choice.First.HasValue ? guide.Offsets.FirstFace : guide.Offsets.SecondFace;
        var planeId = choice.First.HasValue ? guide.Offsets.SecondFace : guide.Offsets.FirstFace;
        var crossed = (choice.First ?? choice.Second)!.Value;
        var from = GetFace(fromId);
        var onto = GetFace(crossed.Face);
        if (GetFace(planeId).Plane is null || from.SurfaceLabel is not CylinderFaceLabel first ||
            onto.SurfaceLabel is not CylinderFaceLabel second || !(first.Radius > 0 && second.Radius > 0) ||
            !IsSameCylinder(first, second, tolerance) ||
            !ProvesAxialCylinderChart(from, first, start, end, axis, tolerance) ||
            !ProvesAxialCylinderChart(onto, second, start, end, axis, tolerance) ||
            !GetFaceEdgeIds(fromId).Intersect(GetFaceEdgeIds(crossed.Face)).SequenceEqual([crossed.Edge]) ||
            !TryBoundEdgeTrimGap(selected, tolerance, out _, cancellationToken) ||
            !TryBoundEdgeTrimGap(crossed.Edge, tolerance, out _, cancellationToken) ||
            !CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return null;

        // The whole rollover removes the passed sector and cuts the destination, end caps and plane together.
        if (!TryInsertWholeTangentRollover(guide.Offsets, choice, tolerance, BatchRolloverTangency,
                checkClearance: false, cancellationToken, out var result, out var placement) ||
            (result.Faces.Length, result.Edges.Length, result.Vertices.Length) != (9, 21, 14) ||
            !ClearsUntouchedAxialRoundFaces(result, placement, planeId, fromId, crossed.Face, Math.Max(Tolerance, tolerance)) ||
            !HasRemovedAxialSeam(result, GetEdge(crossed.Edge), Math.Max(Tolerance, tolerance), cancellationToken) ||
            !result.IsManifoldSolid || result.GetMaterialCensus() != (1, 0) ||
            !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return null;

        roundFace = placement.FirstRoundFace;
        return result;
    }

    private bool ClearsUntouchedAxialRoundFaces(Brep result, TangentRolloverPlacement placement, BrepFaceId plane,
        BrepFaceId removed, BrepFaceId destination, double tolerance)
    {
        var retained = placement.RetainedFaces;
        if (retained[plane.Index].HasValue || retained[removed.Index].HasValue || retained[destination.Index].HasValue)
            return false;
        var caps = Enumerable.Range(0, retained.Length).Select(index => new BrepFaceId(index))
            .Where(id => !retained[id.Index].HasValue && id != plane && id != removed && id != destination).ToArray();
        return caps is [var first, var second] && GetFace(first).Plane is not null && GetFace(second).Plane is not null &&
            ExactRoundBuilder.ClearsOpenRoundFaces(this, plane, destination, first, second,
                result.GetFace(placement.FirstRoundFace).Surface, tolerance, continuedSides: [removed]);
    }

    private static bool HasRemovedAxialSeam(Brep result, BrepEdge original, double tolerance, CancellationToken cancellationToken)
    {
        if (!TryReadRolloverLine(original, out var start, out var end, out var axis))
            return false;
        var length = end.OffsetFrom(start).Dot(axis);
        foreach (var edge in result.Edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!TryReadRolloverLine(edge, out var first, out var last, out _))
                continue;
            var a = first.OffsetFrom(start);
            var b = last.OffsetFrom(start);
            if (!(a.Cross(axis).Length <= tolerance && b.Cross(axis).Length <= tolerance))
                continue;
            var lower = Math.Min(a.Dot(axis), b.Dot(axis));
            var upper = Math.Max(a.Dot(axis), b.Dot(axis));
            if (Math.Max(lower, 0) < Math.Min(upper, length))
                return false;
        }
        return true;
    }

    private static bool IsSameCylinder(CylinderFaceLabel first, CylinderFaceLabel second, double tolerance) =>
        Math.Abs(first.Radius - second.Radius) <= tolerance &&
        second.Frame.Origin.OffsetFrom(first.Frame.Origin).Cross(first.Frame.ZAxis).Length <= tolerance &&
        second.Frame.ZAxis.Cross(first.Frame.ZAxis).Length <= WholeRolloverDirectionTolerance;

    private bool ProvesAxialCylinderChart(BrepFace face, CylinderFaceLabel label, Point3d start, Point3d end,
        Vector3d axis, double tolerance)
    {
        var form = face.NurbsForm;
        if (GetLoop(face.Loops[0]).Edges.Length != 4 || form.DegreeU != 2 || form.DegreeV != 1 ||
            form.ControlPointCountU is < 3 or > 9 || form.ControlPointCountV != 2 ||
            !HasMatchingAxialWeights(form) || axis.Cross(label.Frame.ZAxis).Length > WholeRolloverDirectionTolerance ||
            !form.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius)))
            return false;

        var domain = face.Surface.ActiveSurfaceBounds;
        if (form.DomainV.Start != domain.Min.Y || form.DomainV.End != domain.Max.Y)
            return false;
        var guideLength = end.OffsetFrom(start).Dot(axis);
        var points = form.ControlPoints;
        var increasing = points[1].OffsetFrom(points[0]).Dot(axis) > 0;
        for (var i = 0; i < points.Length; i += 2)
        {
            var a = points[increasing ? i : i + 1];
            var b = points[increasing ? i + 1 : i];
            if (!(Math.Abs(a.OffsetFrom(start).Dot(axis)) <= tolerance &&
                Math.Abs(b.OffsetFrom(start).Dot(axis) - guideLength) <= tolerance &&
                b.OffsetFrom(a).Cross(axis).Length <= tolerance && b.OffsetFrom(a).Dot(axis) > 0))
                return false;
        }

        // Equal axial weights give each angular control the same straight translation. Verify the active conic's winding.
        var row = form.CreateIsoCurveAtV(domain.Min.Y, domain.U);
        var frame = label.Frame;
        var station = row.Evaluate(domain.Min.X).OffsetFrom(frame.Origin).Dot(frame.ZAxis);
        var section = frame.Translate(frame.ZAxis.Scale(station));
        return (HomogeneousBSplineCurve.TryMeasureConicSweep(row, section, label.Radius, label.Radius, out var angle) ||
            HomogeneousBSplineCurve.TryMeasureConicSweep(row.Reverse(), section, label.Radius, label.Radius, out angle)) &&
            angle > 0 && angle < Math.Tau;
    }
}
