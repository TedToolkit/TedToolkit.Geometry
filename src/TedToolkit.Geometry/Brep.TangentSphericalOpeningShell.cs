// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the continued-wall case of offset/offset_executive/reach/opening.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record TangentSphericalOpening(Frame3d Frame, TangentSphericalWallSection Section, BrepFaceId Dome,
        BrepFaceId Wall, BrepFaceId Bottom, BrepEdgeId OpeningRim, BrepEdgeId DomeMeridian, BrepEdgeId WallMeridian, BrepEdgeId BaseRim);

    private TangentSphericalOpening? ReadTangentSphericalOpening(BrepFaceId opening, double wall, double tolerance,
        CancellationToken cancellationToken)
    {
        if (_faces.Length != 3 || GetFace(opening).SurfaceLabel is not SphereFaceLabel sphere)
            return null;
        var domeEdges = GetFaceEdgeIds(opening).ToArray();
        if (domeEdges.Length != 2)
            return null;
        var firstSeam = IsShellBandSeam(opening, domeEdges[0]);
        var openingRim = firstSeam ? domeEdges[1] : domeEdges[0];
        var domeMeridian = firstSeam ? domeEdges[0] : domeEdges[1];
        if (GetSphericalOpeningWallCrossing(opening, openingRim, wall, cancellationToken) is null)
            return null;
        var uses = GetRadialEdgeUses(openingRim);
        var wallId = uses[0].Face == opening ? uses[1].Face : uses[0].Face;
        var bottomId = new BrepFaceId(3 - wallId.Index - opening.Index);
        var bottom = GetFace(bottomId);
        if (bottom.Loops.Length != 1 || GetLoop(bottom.Loops[0]).TrimCount != 1 ||
            GetLoop(bottom.Loops[0]).GetTrim(0).Edge is not { } baseRim)
            return null;
        var plane = bottom.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(bottom.Surface, relativeTolerance: 0);
        if (plane is null || !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var baseNormal))
            return null;
        var wallEdges = GetFaceEdgeIds(wallId).ToArray();
        var baseUses = GetRadialEdgeUses(baseRim);
        if (wallEdges.Length != 3 || baseUses.Length != 2 ||
            !(baseUses[0].Face == wallId && baseUses[1].Face == bottomId || baseUses[1].Face == wallId && baseUses[0].Face == bottomId))
            return null;
        var wallMeridian = wallEdges.Single(id => id != openingRim && id != baseRim);
        if (!IsShellBandSeam(wallId, wallMeridian))
            return null;
        var dome = GetFace(opening);
        var domeLoop = GetLoop(dome.Loops[0]);
        var pole = Enumerable.Range(0, domeLoop.TrimCount).Select(i => domeLoop.GetTrim(i).SingularVertex).First(id => id.HasValue)!.Value;
        var center = sphere.Frame.Origin;
        var seamRim = GetEdge(openingRim);
        var seamPoint = seamRim.Curve.Evaluate(seamRim.Interval.Min);
        if (!Frame3d.TryCreateFromStep(center, GetVertex(pole).Point.OffsetFrom(center), seamPoint.OffsetFrom(center), out var frame))
            return null;
        var rim = GetEdge(baseRim);
        if (BrepCurveGeometry.ReadExactAffineSpline(rim.Curve, rim.Interval) is not { } curve ||
            !curve.TryReadOffsetCircle(tolerance, out var circle, out var sweep) || sweep != Math.Tau ||
            circle.Frame.ZAxis.Cross(frame.ZAxis).Length > 1e-12)
            return null;
        var baseOffset = circle.Center.OffsetFrom(center);
        var baseLevel = baseOffset.Dot(frame.ZAxis);
        var contact = frame.ToLocal(seamPoint);
        var cylindrical = ReadSeamCylinder(GetFace(wallId)) is not null;
        var rimLevel = cylindrical ? 0 : contact.Z;
        var rimRadius = cylindrical ? sphere.Radius : double.Hypot(contact.X, contact.Y);
        var baseRadius = cylindrical ? sphere.Radius : circle.Radius;
        if (!(rimLevel - baseLevel > tolerance) || Math.Abs(circle.Radius - baseRadius) > tolerance ||
            baseOffset.Cross(frame.ZAxis).Length > tolerance ||
            baseNormal.Cross(frame.ZAxis).Length > 1e-12 ||
            Math.Abs(circle.Center.GetSignedProjection(plane.Origin, baseNormal)) > tolerance)
            return null;
        return new(frame, new(sphere.Radius, baseLevel, baseRadius, rimLevel, rimRadius), opening, wallId, bottomId,
            openingRim, domeMeridian, wallMeridian, baseRim);
    }

    private Brep ShellTangentSphericalOpening(TangentSphericalOpening source, double wall, double tolerance,
        CancellationToken cancellationToken)
    {
        if (!(source.Section.RimLevel - source.Section.BaseLevel - wall > tolerance))
            throw new InvalidOperationException("The inward wall consumes the room below the spherical opening.");
        var shell = BrepPrimitives.CreateTangentSphericalOpeningWall(source.Section, wall, tolerance)
            .Transform(Transform3d.FromFrame(source.Frame));
        return shell.RunToleranceGapPass(update: true, BrepToleranceScope.Body, cancellationToken).Body;
    }
}
