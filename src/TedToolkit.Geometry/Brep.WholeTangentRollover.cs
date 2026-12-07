// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the planar section, full-span boundary, and seed in blend/fillet_tangent_rollover.rs.

namespace TedToolkit.Geometry;

/// <summary>A face reached across a smooth edge for the full length of a guide.</summary>
/// <param name="Edge">The tangent edge of the original support.</param>
/// <param name="Face">The support beyond that edge.</param>
/// <param name="OppositeNormals">Whether the destination's natural chart reverses the signed offset.</param>
public readonly record struct WholeTangentRolloverSupport(BrepEdgeId Edge, BrepFaceId Face, bool OppositeNormals);

/// <summary>The full-length support substitutions in the guide's original support order.</summary>
public readonly record struct WholeTangentRolloverSelection(WholeTangentRolloverSupport? First, WholeTangentRolloverSupport? Second);

public sealed partial class Brep
{
    private const double WholeRolloverLineTolerance = 1e-8;
    private const double WholeRolloverDirectionTolerance = 1e-9;

    /// <summary>Decides whether a straight round between planes or parallel circular cylinders rolls completely onto a neighboring face.</summary>
    /// <param name="offsets">The straight guide and offsets in the natural charts of its original faces.</param>
    /// <param name="selection">A substitution for each rail whose contact lies past a full-span tangent boundary.</param>
    /// <param name="tangencyToleranceRadians">The permitted angular change in [0, π/2].</param>
    /// <param name="cancellationToken">Cancels boundary and offset checks.</param>
    /// <returns>True when the support section gives a decision. Either substitution can be absent.</returns>
    /// <remarks>The signed offsets are intersected in the section normal to the guide. A boundary must cover the
    /// guide along its whole length. A contact on the boundary stays on its original face. Planar destination
    /// supports and circular cylinders parallel to the guide can receive the rail.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">An ID, offset, or angle is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TrySelectWholeTangentRollover(BrepBlendEdgeOffsets offsets, out WholeTangentRolloverSelection selection,
        double tangencyToleranceRadians = .001, CancellationToken cancellationToken = default)
    {
        if (!double.IsFinite(offsets.FirstOffset) || !double.IsFinite(offsets.SecondOffset))
            throw new ArgumentOutOfRangeException(nameof(offsets), "Both signed offsets must be finite.");
        ValidateSectorAngle(tangencyToleranceRadians);
        var guide = RequireEdgeForQuery(offsets.Edge);
        var first = RequireFaceForQuery(offsets.FirstFace);
        var second = RequireFaceForQuery(offsets.SecondFace);
        cancellationToken.ThrowIfCancellationRequested();
        selection = default;
        try
        {
            var radial = GetRadialEdgeUses(offsets.Edge);
            if (radial.Length != 2 || radial[0].Face == radial[1].Face ||
                ReadRolloverOccurrence(offsets.FirstFace, offsets.Edge) is null ||
                ReadRolloverOccurrence(offsets.SecondFace, offsets.Edge) is null ||
                offsets.FirstFace == offsets.SecondFace ||
                !TryReadRolloverLine(guide, out var begin, out var end, out var axis))
                return false;

            var midpoint = guide.Curve.Evaluate(guide.Interval.Midpoint);
            if (ReadJoinPlane(first) is not { } a || ReadJoinPlane(second) is not { } b)
                return TrySelectCylindricalRollover(offsets, guide, begin, end, axis, midpoint, tangencyToleranceRadians,
                    cancellationToken, out selection);
            if (!ReadSectionNormal(a, axis, out var n0) || !ReadSectionNormal(b, axis, out var n1))
                return false;

            var across = axis.Cross(n0);
            var determinant = n1.Dot(across);
            if (!(Math.Abs(determinant) > WholeRolloverDirectionTolerance))
                return false;
            var center = n0.Scale(offsets.FirstOffset).Add(across.Scale(
                (offsets.SecondOffset - offsets.FirstOffset * n1.Dot(n0)) / determinant));
            if (!center.IsFinite)
                return false;
            var firstChoice = ReadFarSide(offsets.FirstFace, n0, offsets.FirstOffset);
            var secondChoice = ReadFarSide(offsets.SecondFace, n1, offsets.SecondOffset);
            selection = new(firstChoice, secondChoice);
            return true;

            WholeTangentRolloverSupport? ReadFarSide(BrepFaceId face, Vector3d normal, double offset)
            {
                var contact = center.Subtract(normal.Scale(offset));
                foreach (var id in GetFaceEdgeIds(face))
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (id == offsets.Edge || !TryReadFullSpanRolloverEdge(id, begin, end, axis, midpoint, out var acrossEdge))
                        continue;
                    if (!acrossEdge.TryGetLengthAndDirection(out var width, out var outward) ||
                        !(width > Tolerance && contact.Dot(outward) > width + Tolerance))
                        continue;
                    if (ReadPrismaticRolloverDestination(face, id, offset, axis, tangencyToleranceRadians) is { } destination)
                        return destination;
                }
                return null;
            }
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private bool TryReadFullSpanRolloverEdge(BrepEdgeId edge, Point3d begin, Point3d end, Vector3d axis, Point3d midpoint,
        out Vector3d sectionPosition)
    {
        sectionPosition = default;
        if (!TryReadRolloverLine(GetEdge(edge), out var p, out var q, out var d) ||
            !(axis.Cross(d).Length <= WholeRolloverDirectionTolerance))
            return false;
        var a = p.OffsetFrom(begin).Dot(axis);
        var b = q.OffsetFrom(begin).Dot(axis);
        if (!(Math.Min(a, b) <= Tolerance && Math.Max(a, b) >= end.OffsetFrom(begin).Dot(axis) - Tolerance))
            return false;
        var shift = p.OffsetFrom(midpoint);
        sectionPosition = shift.Subtract(d.Scale(shift.Dot(axis) / d.Dot(axis)));
        return sectionPosition.IsFinite;
    }

    private WholeTangentRolloverSupport? ReadPrismaticRolloverDestination(BrepFaceId from, BrepEdgeId edge, double offset,
        Vector3d axis, double tangencyToleranceRadians)
    {
        if (ReadTangentRolloverDestination(from, edge, tangencyToleranceRadians) is not { } destination)
            return null;
        var face = GetFace(destination.Face);
        if (ReadJoinPlane(face) is { } plane)
            return ReadSectionNormal(plane, axis, out _) ? destination : null;

        if (ReadRolloverOccurrence(destination.Face, edge) is not { } beyond ||
            !TryGetEdgeUseBinormal(beyond, GetEdge(edge).Interval.Midpoint, new(beyond.Face, false), out var frame,
                projectWhenTrimMissing: true) ||
            ReadRolloverCylinder(face, axis, frame.Point, frame.FaceNormal) is not { } circle)
            return null;
        var rolledOffset = destination.OppositeNormals ? -offset : offset;
        return circle.OffsetRadius(rolledOffset) > 0 ? destination : null;
    }

    private WholeTangentRolloverSupport? ReadTangentRolloverDestination(BrepFaceId from, BrepEdgeId edge, double tolerance)
    {
        if (!TryMeasureCliffTangency(edge, tolerance, out var tangent, out var opposite) || !tangent)
            return null;
        var uses = GetRadialEdgeUses(edge);
        return new(edge, uses[0].Face == from ? uses[1].Face : uses[0].Face, opposite);
    }

    /// <summary>Finds the closest point on a tangent edge shared by the two supplied supports.</summary>
    /// <param name="from">The support the rail leaves.</param>
    /// <param name="onto">The support beyond the tangent edge.</param>
    /// <param name="point">The guide point in model space.</param>
    /// <param name="tangencyToleranceRadians">The permitted angular change in [0, π/2].</param>
    /// <returns>The closest edge witness, or null when there is no shared tangent edge.</returns>
    /// <remarks>When distances are equal the first edge in the destination's face order is selected.</remarks>
    /// <exception cref="ArgumentException">The query point is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face ID or angle is invalid.</exception>
    public BrepClosestPoint? ClosestPointOnTangentRolloverEdge(BrepFaceId from, BrepFaceId onto, Point3d point,
        double tangencyToleranceRadians = .001)
    {
        _ = RequireFaceForQuery(from);
        _ = RequireFaceForQuery(onto);
        ValidateSectorAngle(tangencyToleranceRadians);
        if (!point.IsFinite)
            throw new ArgumentException("The query point must be finite.", nameof(point));
        if (from == onto)
            return null;
        BrepClosestPoint? best = null;
        foreach (var id in GetFaceEdgeIds(onto))
        {
            if (ReadRolloverOccurrence(from, id) is not null &&
                TryMeasureCliffTangency(id, tangencyToleranceRadians, out var tangent, out _) && tangent &&
                ClosestPointOnEdge(id, point, Tolerance) is { } candidate &&
                (best is not { } previous || candidate.Distance < previous.Distance))
                best = candidate;
        }
        return best;
    }

    private static bool ReadSectionNormal(PlanarSurface3d plane, Vector3d axis, out Vector3d normal)
    {
        var n = plane.AxisU.Cross(plane.AxisV);
        normal = default;
        return n.TryNormalizeDirection(out var unit) && Math.Abs(unit.Dot(axis)) <= WholeRolloverDirectionTolerance &&
            unit.Subtract(axis.Scale(unit.Dot(axis))).TryNormalizeDirection(out normal);
    }

    private static bool TryReadRolloverLine(BrepEdge edge, out Point3d begin, out Point3d end, out Vector3d axis)
    {
        begin = end = default;
        axis = default;
        if (!(edge.Interval.Length > 0 && edge.Interval.IsBounded &&
              edge.Curve is LineSegment3d or Line3d or BSplineCurve) ||
            edge.Curve is BSplineCurve spline &&
            !spline.Extract(edge.Interval).TryReadOffsetLine(WholeRolloverLineTolerance, out _))
            return false;
        begin = edge.Curve.Evaluate(edge.Interval.Min);
        end = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
        return end.OffsetFrom(begin).TryNormalizeDirection(out axis);
    }
}
