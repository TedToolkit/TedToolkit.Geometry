// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the equal-radius rectangular case of blend/fillet_executive/session/planar_bands.rs.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryReadSelectedBoxBandOverlap(Brep body, ReadOnlySpan<BrepEdgeRound> rounds,
        CancellationToken cancellationToken,
        out (BrepFaceId Face, Point3d EdgeMidpoint, Point3d FacePoint, double ContactRadius) contact)
    {
        contact = default;
        cancellationToken.ThrowIfCancellationRequested();
        if (rounds.Length != 2 || rounds[0].Edge == rounds[1].Edge || rounds[0].Radius != rounds[1].Radius)
            return false;

        const double tolerance = 1e-8;
        var radius = rounds[0].Radius;
        if (!(radius > 0 && double.IsFinite(radius)))
            return false;

        Span<int> masks = stackalloc int[8];
        Span<BrepFaceId> sideFaces = stackalloc BrepFaceId[6];
        if (!TryReadRoundBox(body, rounds[0].Edge, tolerance, masks, sideFaces, out var frame, out _))
            return false;

        Span<int> axes = [PrincipalAxis(frame.XAxis), PrincipalAxis(frame.YAxis), PrincipalAxis(frame.ZAxis)];
        if (axes.Contains(-1))
            return false;

        var bounds = Bounds3d.Empty;
        foreach (var vertex in body.Vertices)
            bounds = bounds.Include(vertex.Point);
        foreach (var vertex in body.Vertices)
        {
            var point = vertex.Point;
            for (var axis = 0; axis < 3; axis++)
                if (Component(point, axis) != Component(bounds.Min, axis) && Component(point, axis) != Component(bounds.Max, axis))
                    return false;
        }

        for (var side = 0; side < sideFaces.Length; side++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = body.GetFace(sideFaces[side]);
            var axis = axes[side / 2];
            if (face.Plane is not { } plane || face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
                face.DraftedSurface is not null || face.OffsetDefinition is not null ||
                BoxComponent(plane.AxisU, axis) != 0 || BoxComponent(plane.AxisV, axis) != 0)
                return false;
            var origin = Component(frame.Origin, axis);
            var opposite = origin == Component(bounds.Min, axis) ? Component(bounds.Max, axis) : Component(bounds.Min, axis);
            var level = Component(plane.Origin, axis);
            if (level != (side % 2 == 0 ? origin : opposite))
                return false;
            foreach (var point in face.NurbsForm.ControlPoints)
                if (Component(point, axis) != level)
                    return false;
        }

        Span<int> corners = stackalloc int[2];
        Span<Point3d> feet = stackalloc Point3d[2];
        var zone = Math.Max(tolerance, body.Tolerance);
        for (var i = 0; i < rounds.Length; i++)
        {
            var pick = rounds[i];
            var edge = body.GetEdge(pick.Edge);
            if (edge.Curve is not LineSegment3d || edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
                (masks[start.Index] ^ masks[end.Index]) != 4 ||
                edge.Curve.Evaluate(edge.Interval.Min) != body.GetVertex(start).Point ||
                edge.Curve.Evaluate(edge.Interval.Max) != body.GetVertex(end).Point ||
                !TryReadPlanarRoundResolution(body, pick, requireTrimProof: true, cancellationToken, out var tooSmall) ||
                tooSmall.HasValue)
                return false;
            corners[i] = masks[start.Index] & 3;
            feet[i] = edge.Curve.Evaluate(edge.Interval.Evaluate(.5));
            zone = Math.Max(zone, edge.Tolerance);
        }

        var across = (corners[0] ^ corners[1]) switch { 1 => 0, 2 => 1, _ => -1 };
        if (across < 0)
            return false;
        var common = 1 - across;
        var faceId = sideFaces[2 * common + ((corners[0] >> common) & 1)];
        if (!HasFace(body.GetRadialEdgeUses(rounds[0].Edge), faceId) ||
            !HasFace(body.GetRadialEdgeUses(rounds[1].Edge), faceId))
            return false;

        var gap = SpanAt(axes[across]);
        var lateral = SpanAt(axes[common]);
        var axial = SpanAt(axes[2]);
        if (!gap.IsFinite || !lateral.IsFinite || !axial.IsFinite ||
            !(((RoundedInterval)Math.Min(gap.Low, lateral.Low)).TightSubtract(zone).Low > radius) ||
            !(axial.Low > 2 * zone))
            return false;

        // Native planar_bands::gap_proved_under excludes equality and shortfalls attributable to placement rounding.
        var widths = ((RoundedInterval)radius).TightAdd(radius);
        var coordinate = Math.Max(feet[0].MaximumMagnitude, feet[1].MaximumMagnitude);
        var rounding = ((RoundedInterval)Math.BitIncrement(CertifiedGeometry.Gamma(32))) *
            ((RoundedInterval)coordinate + widths);
        if (!(gap.High < widths.TightSubtract(rounding).Low))
            return false;

        // The width event is closed. The ordinary rectangular builder may still require a face with nonzero width.
        var contactRadius = (Component(bounds.Max, axes[across]) - Component(bounds.Min, axes[across])) / 2;
        var facePoint = feet[0].Midpoint(feet[1]);
        var pointOnSupport = Component(body.GetFace(faceId).Plane!.Origin, axes[common]);
        if (!facePoint.IsFinite || !feet[0].IsFinite || !(contactRadius > 0 && double.IsFinite(contactRadius)) ||
            Component(facePoint, axes[common]) != pointOnSupport ||
            !StrictlyInside(facePoint, axes[across]) || !StrictlyInside(facePoint, axes[2]) ||
            !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return false;
        contact = (faceId, feet[0], facePoint, contactRadius);
        return true;

        RoundedInterval SpanAt(int axis) =>
            ((RoundedInterval)Component(bounds.Max, axis)).TightSubtract(Component(bounds.Min, axis));

        bool StrictlyInside(Point3d point, int axis)
        {
            var value = Component(point, axis);
            return ((RoundedInterval)value).TightSubtract(Component(bounds.Min, axis)).Low > zone &&
                ((RoundedInterval)Component(bounds.Max, axis)).TightSubtract(value).Low > zone;
        }

        static bool HasFace(ReadOnlySpan<BrepEdgeUseReference> uses, BrepFaceId face) =>
            uses.Length == 2 && (uses[0].Face == face || uses[1].Face == face);

        static int PrincipalAxis(Vector3d axis) =>
            Math.Abs(axis.X) == 1 && axis.Y == 0 && axis.Z == 0 ? 0 :
            Math.Abs(axis.Y) == 1 && axis.X == 0 && axis.Z == 0 ? 1 :
            Math.Abs(axis.Z) == 1 && axis.X == 0 && axis.Y == 0 ? 2 : -1;

        static double Component(Point3d point, int axis) => axis == 0 ? point.X : axis == 1 ? point.Y : point.Z;
    }
}
