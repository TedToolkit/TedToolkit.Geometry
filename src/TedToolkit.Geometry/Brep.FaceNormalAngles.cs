// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts query/face_normal_angle.rs and query/face/p1.rs::proved_uv_box.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Encloses the angles between a direction and the oriented normals over a trimmed face.</summary>
    /// <param name="faceUse">The face and side that supplies the orientation.</param>
    /// <param name="direction">The reference direction. Its length does not affect the angles.</param>
    /// <param name="cancellationToken">Cancels the trim and control-net searches.</param>
    /// <returns>An interval in radians within [0, π], or null if the face or direction cannot be certified.</returns>
    /// <remarks>A spline uses a proved rectangle enclosing the trims. Named analytic supports use a normal cone over
    /// a spatial ball. An upper bound below π/2 proves local transversality to the direction.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is invalid.</exception>
    /// <exception cref="OperationCanceledException">The calculation was canceled.</exception>
    public ParameterInterval? GetFaceNormalAngleEnclosure(BrepFaceUse faceUse, Vector3d direction,
        CancellationToken cancellationToken = default)
    {
        var face = RequireFaceForQuery(faceUse.Face);
        cancellationToken.ThrowIfCancellationRequested();
        if (!direction.IsFinite || direction == default || face.ProceduralBlend is not null || face.ProceduralSweep is not null)
            return null;

        // Common scaling preserves the angles. Keep the outward rounding of the original direction.
        var scale = direction.MaximumMagnitude;
        var d = new RoundedVector3d(((Interval)direction.X).TightDivide(scale),
            ((Interval)direction.Y).TightDivide(scale), ((Interval)direction.Z).TightDivide(scale));
        var reversed = faceUse.IsReversed;
        try
        {
            if (face.Plane is { } plane)
            {
                if (!plane.TryGetCertifiedNormal(default, out var normal, reversed))
                    return null;
                var half = Math.BitIncrement(Math.Asin(normal.ErrorBound) + CertifiedGeometry.Gamma(8));
                return SurfaceNormalCones.EncloseOrientedAngles(normal.Direction, half, d);
            }

            var form = face.NurbsForm;
            var trimTolerance = Math.Max(Tolerance, face.Tolerance);
            var trims = CertifiedFaceTrims.TryCreate(this, face,
                trim => TryRecoverLoopParameterCurve(face, trim, trimTolerance), cancellationToken);
            if (trims is null || !trims.TryBoundFaceDomain(form.ActiveSurfaceBounds, out var domain))
                return null;
            switch (face.SurfaceLabel)
            {
                case null:
                    return form.EncloseNetNormalAngles(domain, d, reversed, cancellationToken);
                case LinearExtrusionFaceLabel extrusion:
                    var profile = extrusion.Extrusion.Profile as BSplineCurve;
                    if (profile is null && extrusion.Extrusion.Profile is HomogeneousBSplineCurve homogeneous)
                        homogeneous.TryToBSplineCurve(out profile);
                    return profile is null ? null : BSplineSurface.EncloseExtrusionNormalAngles(profile,
                        extrusion.Extrusion.TranslationPerUnit, extrusion.SplineAxesSwapped ? domain.V : domain.U,
                        d, reversed != extrusion.SplineAxesSwapped, cancellationToken);
                case BallPatchLabel ball when ball.Radius > 0 && face.TryGetBallPatch(out _):
                    var sphere = new SphereSurface3d(Frame3d.Identity.Translate(ball.Center.OffsetFrom(default)), ball.Radius);
                    return EncloseAnalyticFaceAngles(face, sphere, domain, d, reversed, pad: 0, cancellationToken);
                case ConeFaceLabel cone when cone.HalfAngleRadians == 0 && cone.RadiusAtOrigin > 0 && double.IsFinite(cone.RadiusAtOrigin):
                    var cylinder = new CylinderSurface3d(cone.Frame, cone.RadiusAtOrigin);
                    return form.LiesOnAnalyticSupport(cylinder) ? EncloseAnalyticFaceAngles(face, cylinder,
                        domain, d, reversed, ReadNormalAngleBoxPadding(face, trimTolerance), cancellationToken) : null;
                case CylinderFaceLabel or ConeFaceLabel or SphereFaceLabel or TorusFaceLabel:
                    return ReadAnalyticFootSupport(face) is { } analytic ? EncloseAnalyticFaceAngles(face, analytic.Surface,
                        domain, d, reversed, ReadNormalAngleBoxPadding(face, trimTolerance), cancellationToken) : null;
                default:
                    return null;
            }
        }
        catch (ArithmeticException)
        {
            return null;
        }
    }

    /// <summary>Encloses the angles between a direction and the face's outward normals.</summary>
    /// <param name="face">The face in this snapshot. For a sheet, the primary side supplies the orientation.</param>
    /// <param name="direction">The reference direction. Its length does not affect the angles.</param>
    /// <param name="cancellationToken">Cancels the calculation.</param>
    /// <returns>An interval in radians, or null when the face or direction cannot be certified.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is invalid.</exception>
    /// <exception cref="NotSupportedException">The face has no resolvable outward use.</exception>
    /// <exception cref="OperationCanceledException">The calculation was canceled.</exception>
    public ParameterInterval? GetFaceNormalAngleEnclosure(BrepFaceId face, Vector3d direction,
        CancellationToken cancellationToken = default)
    {
        RequireFaceForQuery(face);
        cancellationToken.ThrowIfCancellationRequested();
        return GetFaceNormalAngleEnclosure(ReadOutwardFaceUse(face), direction, cancellationToken);
    }

    private ParameterInterval? EncloseAnalyticFaceAngles(BrepFace face, ISurface3d surface, Bounds2d domain,
        RoundedVector3d direction, bool reversed, double pad, CancellationToken cancellationToken)
    {
        var form = face.NurbsForm;
        if (!form.TryGetCertifiedPieceBounds(domain, out var box))
            return null;
        var center = box.Midpoint;
        var radius = ((Interval)Radius(box, center)).TightAdd(pad).High;
        if (surface.GetNormalConeInBall(center, radius) is not { } cone)
            return null;

        if (At(domain.Midpoint) is { } middle)
            return middle;
        foreach (var id in face.Loops)
        {
            var loop = GetLoop(id);
            for (var i = 0; i < loop.TrimCount; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (loop.GetTrim(i).ParameterCurve is not { } trim)
                    continue;
                var uv = trim.Evaluate(double.Lerp(trim.DomainStart, trim.DomainEnd, .5));
                if (At(new(uv.X, uv.Y)) is { } range)
                    return range;
            }
        }
        return null;

        ParameterInterval? At(Point2d uv)
        {
            if (!domain.Contains(uv) || !form.TryGetPointBounds(uv, out var point) || !(Radius(point, center) <= radius) ||
                !form.TryGetCertifiedNormal(uv, out var normal, reversed))
                return null;
            var axis = new RoundedVector3d(cone.Axis);
            var sense = axis.Dot(new(normal.Direction));
            var error = axis.ScaledLength().TightMultiply(normal.ErrorBound).High;
            if (!(sense.Low > error || sense.High < -error))
                return null;
            return SurfaceNormalCones.EncloseOrientedAngles(sense.High < -error ? cone.Axis.Scale(-1) : cone.Axis,
                cone.HalfAngle, direction);
        }

        static double Radius(Bounds3d bounds, Point3d origin) => new RoundedVector3d(
            new Interval(bounds.Min.X, bounds.Max.X).TightSubtract(origin.X),
            new Interval(bounds.Min.Y, bounds.Max.Y).TightSubtract(origin.Y),
            new Interval(bounds.Min.Z, bounds.Max.Z).TightSubtract(origin.Z)).ScaledLength().High;
    }

    private double ReadNormalAngleBoxPadding(BrepFace face, double tolerance)
    {
        var boundary = GetFaceBoundary(face);
        foreach (var edge in boundary.Edges)
            tolerance = Math.Max(tolerance, GetEdge(edge).Tolerance);
        foreach (var vertex in boundary.Vertices)
            tolerance = Math.Max(tolerance, GetVertex(vertex).Tolerance);
        return ((Interval)tolerance).TightMultiply(2).High;
    }
}
