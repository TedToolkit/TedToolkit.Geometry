// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts circular walls that meet a sphere in offset/offset_executive/reach/opening.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Bounds where an inset cylindrical or conical wall can continue into a tangent spherical opening.</summary>
    /// <param name="opening">The spherical cap opening in this solid.</param>
    /// <param name="edge">The full circular rim shared with the adjacent wall.</param>
    /// <param name="wall">The finite positive thickness of the inward wall offset.</param>
    /// <param name="cancellationToken">Cancels support and rim verification.</param>
    /// <returns>The upper bound on the distance from each rim point to the crossing, or null when the crossing is unresolved.</returns>
    /// <remarks>The spherical trim must be a complete band or cap. The adjacent wall must share its axis and tangent circle.
    /// The crossing must lie on the regular branch of the displaced wall and clear the other face boundaries.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A face or edge is outside the snapshot or the wall distance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public double? GetSphericalOpeningWallCrossing(BrepFaceId opening, BrepEdgeId edge, double wall,
        CancellationToken cancellationToken = default)
    {
        var dome = RequireFaceForQuery(opening);
        if ((uint)edge.Index >= _edges.Length)
            throw new ArgumentOutOfRangeException(nameof(edge));
        if (!(wall > 0 && double.IsFinite(wall)))
            throw new ArgumentOutOfRangeException(nameof(wall));
        cancellationToken.ThrowIfCancellationRequested();
        return ReadSphericalOpeningCrossing(opening, dome, edge, wall) is { } crossing &&
            HoldsOpeningWallCrossing(opening, edge, crossing.Reach, cancellationToken) ? crossing.Reach : null;
    }

    private readonly record struct SphericalOpeningCrossing(BrepFaceId Wall, BrepEdgeId? FarRim, Circle3d Circle,
        double CapSide, double AxialTravel, double Reach, double Roundoff);

    private SphericalOpeningCrossing? ReadSphericalOpeningCrossing(BrepFaceId opening, BrepFace dome, BrepEdgeId edge, double wall)
    {
        if (!IsManifoldSolid || dome.SurfaceLabel is not SphereFaceLabel sphere ||
            !(wall > Tolerance && sphere.Radius - wall > Tolerance) ||
            TryReadOffsetSplineSides(dome) is not { } sides)
            return null;

        var uses = GetRadialEdgeUses(edge);
        if (uses.Length != 2 || uses[0].Face == uses[1].Face)
            return null;
        BrepFaceId? neighbor = uses[0].Face == opening ? uses[1].Face : uses[1].Face == opening ? uses[0].Face : null;
        if (neighbor is not { } wallFace)
            return null;
        var wallEntity = GetFace(wallFace);
        (Frame3d Frame, double Radius, double Slope, ISurface3d? Support) geometry = wallEntity.SurfaceLabel switch
        {
            CylinderFaceLabel cylinder => (cylinder.Frame, cylinder.Radius, 0d,
                (ISurface3d?)new CylinderSurface3d(cylinder.Frame, cylinder.Radius)),
            ConeFaceLabel cone => (cone.Frame, cone.RadiusAtOrigin, Math.Tan(cone.HalfAngleRadians),
                (ISurface3d?)new ConeSurface3d(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians)),
            _ => default,
        };
        var (axisFrame, baseRadius, slope, support) = geometry;
        if (support is null)
            return null;
        var axis = axisFrame.ZAxis;
        var shared = GetEdge(edge);
        var position = sphere.Frame.Origin;
        var scale = Math.Max(position.MaximumMagnitude, sphere.Radius);
        var roundoff = CertifiedGeometry.Gamma(128) * scale;
        if (!(roundoff < Tolerance) || shared.StartVertex is null || shared.StartVertex != shared.EndVertex ||
            BrepCurveGeometry.ReadExactAffineSpline(shared.Curve, shared.Interval) is not { } rim ||
            !rim.TryReadOffsetCircle(roundoff, out var circle, out var sweep) || sweep != Math.Tau ||
            circle.Frame.ZAxis.Cross(axis).Length > 1e-12 ||
            position.OffsetFrom(axisFrame.Origin).Cross(axis).Length > roundoff)
            return null;
        var circleOffset = circle.Center.OffsetFrom(position);
        var height = circleOffset.Dot(axis);
        var radius = Math.FusedMultiplyAdd(slope, circle.Center.OffsetFrom(axisFrame.Origin).Dot(axis), baseRadius);
        if (!(radius > 0) || circleOffset.Cross(axis).Length > roundoff || Math.Abs(radius - circle.Radius) > roundoff ||
            Math.Abs(double.Hypot(height, circle.Radius) - sphere.Radius) > roundoff ||
            Math.Abs(Math.FusedMultiplyAdd(slope, circle.Radius, height)) > roundoff * Math.Max(1, Math.Abs(slope)))
            return null;
        var rimSides = sides.Where(side => side.Trim.Edge == edge).ToArray();
        if (rimSides.Length != 1)
            return null;
        var opposite = sides.Single(side => side.Side != rimSides[0].Side && side.FixedU == rimSides[0].FixedU);
        var remaining = sides.Where(side => side.FixedU != rimSides[0].FixedU).ToArray();
        if (remaining.Length != 2 || remaining[0].Trim.Edge is not { } meridian || remaining[1].Trim.Edge != meridian ||
            !IsShellBandSeam(opening, meridian))
            return null;

        var end = dome.Surface.Evaluate(opposite.Start.X, opposite.Start.Y);
        var endHeight = end.OffsetFrom(circle.Center).Dot(axis);
        if (!(Math.Abs(endHeight) > roundoff) || !dome.Surface.LiesOnAnalyticSupport(new SphereSurface3d(sphere.Frame, sphere.Radius)) ||
            !wallEntity.Surface.LiesOnAnalyticSupport(support))
            return null;
        var capSide = Math.CopySign(1, endHeight);
        if (!TryGetFaceInteriorPoint(wallFace, out var sample) || sample.Point.OffsetFrom(circle.Center).Dot(axis) * capSide >= 0 ||
            !wallEntity.Surface.TryEvaluateNormal(sample.SurfaceParameters.X, sample.SurfaceParameters.Y, out var normal))
            return null;
        var radial = sample.Point.OffsetFrom(axisFrame.Origin);
        var dot = normal.Dot(radial.Subtract(axis.Scale(radial.Dot(axis))));
        if (!(ReadOutwardFaceUse(wallFace).IsReversed ? dot < 0 : dot > 0))
            return null;

        var chord = BrepPrimitives.ReadCircularOpeningTransverse(sphere.Radius, wall);
        var axialNormal = height / sphere.Radius;
        var radialNormal = circle.Radius / sphere.Radius;
        var axialTravel = chord * radialNormal - capSide * wall * axialNormal;
        var remainingRadius = circle.Radius - wall * radialNormal - capSide * chord * axialNormal;
        return axialTravel > Tolerance + roundoff && remainingRadius > Tolerance + roundoff &&
            ReadCircularOpeningReach(sphere.Radius, wall, roundoff) is { } reach
            ? new(wallFace, opposite.Trim.Edge, circle, capSide, axialTravel, reach, roundoff) : null;
    }

    private double? ReadCircularOpeningReach(double radius, double wall, double roundoff)
    {
        // Every rim point has the same meridian section. The normal displacement
        // and the transverse crossing together have squared length 2 * radius * wall.
        var transverse = BrepPrimitives.ReadCircularOpeningTransverse(radius, wall);
        var reach = double.Hypot(wall, transverse) + roundoff;
        return transverse > Tolerance + roundoff && double.IsFinite(reach) ? Math.BitIncrement(reach) : null;
    }
}
