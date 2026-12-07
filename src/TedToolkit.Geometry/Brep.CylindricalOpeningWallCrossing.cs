// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the plane and half-cylinder case of offset/offset_executive/reach/opening.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Bounds where an inset planar wall can continue into an externally tangent cylindrical opening.</summary>
    /// <param name="opening">The cylindrical opening face in this solid.</param>
    /// <param name="edge">The straight ruling shared with the tangent plane.</param>
    /// <param name="wall">The finite positive thickness of the inward wall offset.</param>
    /// <param name="cancellationToken">Cancels support verification.</param>
    /// <returns>The upper bound on the distance from each edge point to the crossing, or null when unresolved.</returns>
    /// <remarks>The opening must have a rectangular chart of at most half a turn. The shared edge must span an
    /// entire ruling and the crossing must clear the other face boundaries.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A face or edge is outside the snapshot or the wall distance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public double? GetCylindricalOpeningWallCrossing(BrepFaceId opening, BrepEdgeId edge, double wall,
        CancellationToken cancellationToken = default)
    {
        var open = RequireFaceForQuery(opening);
        if ((uint)edge.Index >= _edges.Length)
            throw new ArgumentOutOfRangeException(nameof(edge));
        if (!(wall > 0 && double.IsFinite(wall)))
            throw new ArgumentOutOfRangeException(nameof(wall));
        cancellationToken.ThrowIfCancellationRequested();
        if (!IsManifoldSolid || TryReadOffsetSplineSides(open) is not { } sides ||
            (open.Surface.RecognizeAnalyticSupport(0) as CylinderSurface3d) is not { } cylinder ||
            !(wall > Tolerance && cylinder.Radius - wall > Tolerance))
            return null;
        var boundary = sides.Where(side => side.Trim.Edge == edge).ToArray();
        var use = GetRadialEdgeUses(edge);
        if (boundary.Length != 1 || use.Length != 2 || use[0].Face == use[1].Face)
            return null;
        BrepFaceId? neighbor = use[0].Face == opening ? use[1].Face : use[1].Face == opening ? use[0].Face : null;
        if (neighbor is not { } wallFace)
            return null;
        var planeFace = GetFace(wallFace);
        var plane = planeFace.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(planeFace.Surface, relativeTolerance: 0);
        if (plane is null || !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var planeNormal))
            return null;

        var shared = GetEdge(edge);
        if (!IsAffineBooleanEdge(shared.Curve))
            return null;
        var first = shared.Curve.Evaluate(shared.Interval.Min);
        var last = shared.Curve.Evaluate(shared.Interval.Max);
        var axis = cylinder.Frame.ZAxis;
        var offset = first.OffsetFrom(cylinder.Frame.Origin);
        var radial = offset.Subtract(axis.Scale(offset.Dot(axis)));
        var roundoff = CertifiedGeometry.Gamma(128) * Math.Max(cylinder.Radius, Math.Max(first.MaximumMagnitude, last.MaximumMagnitude));
        if (!(roundoff < Tolerance) || !radial.TryNormalizeDirection(out var direction) ||
            !last.OffsetFrom(first).TryNormalizeDirection(out var ruling) || ruling.Cross(axis).Length > 1e-12 ||
            Math.Abs(radial.Length - cylinder.Radius) > roundoff ||
            Math.Abs(first.GetSignedProjection(plane.Origin, planeNormal)) > roundoff ||
            Math.Abs(last.GetSignedProjection(plane.Origin, planeNormal)) > roundoff ||
            planeNormal.Cross(direction).Length > 1e-12)
            return null;
        var faceUse = ReadOutwardFaceUse(wallFace);
        var facing = planeNormal.Dot(direction);
        if (!(faceUse.IsReversed ? facing < 0 : facing > 0))
            return null;

        var domain = open.Surface.ActiveSurfaceBounds;
        var arc = boundary[0].FixedU ? open.Surface.CreateIsoCurveAtV(domain.V.Midpoint)
            : open.Surface.CreateIsoCurveAtU(domain.U.Midpoint);
        if (!TryMeasureAngularTraversal(arc, cylinder.Frame, out var sweep) || Math.Abs(sweep) > Math.PI + 1e-12 ||
            !TryGetFaceInteriorPoint(wallFace, out var point))
            return null;
        var transverse = axis.Cross(direction);
        var middle = arc.Evaluate(double.Lerp(arc.DomainStart, arc.DomainEnd, .5));
        var openingSide = middle.OffsetFrom(first).Dot(transverse);
        var wallSide = point.Point.OffsetFrom(first).Dot(transverse);
        if (!(openingSide > roundoff && wallSide < -roundoff || openingSide < -roundoff && wallSide > roundoff))
            return null;
        return ReadCircularOpeningReach(cylinder.Radius, wall, roundoff) is { } reach &&
            HoldsOpeningWallCrossing(opening, edge, reach, cancellationToken) ? reach : null;
    }
}
