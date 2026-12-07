// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the named supports of sweep/analytic_revolution.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep WithCertifiedSweepSupports(Vector3d? revolutionAxis = null)
    {
        BrepFace[]? faces = null;
        for (var i = 0; i < _faces.Length; i++)
        {
            var face = _faces[i];
            if (face.SurfaceLabel is not null || face.Plane is not null || face.Surface.RecognizeAnalyticSupport(torusClearance: 0) is not { } support ||
                CertifiedSurfaceExtensions.GetAnalyticSplineLabel(support) is not { } label)
                continue;
            if (label is ConeFaceLabel && revolutionAxis is { } axis && !RevolutionConeReachesMinimumHeight(face.Surface, axis))
                continue;
            if (label is TorusFaceLabel torus)
                label = AnchorTorusLabel(torus, face.Surface);
            faces ??= (BrepFace[])_faces.Clone();
            faces[i] = face.WithSurfaceLabel(label);
        }
        return faces is null ? this : new(_vertices, _edges, _loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
    }

    private static bool RevolutionConeReachesMinimumHeight(BSplineSurface surface, Vector3d axis)
    {
        // A direct rotation begins at the authored meridian. Clamping makes the
        // first and last controls of that row actual points on the support.
        if (surface.KnotsU[0] != surface.DomainU.Start || surface.KnotsV[0] != surface.DomainV.Start ||
            surface.KnotsV[^1] != surface.DomainV.End)
            return false;

        // analytic_revolution.rs accepts the inclusive Cone::MIN_HEIGHT.
        const double minimumHeight = 1e-6;
        var first = surface.ControlPoints[0];
        var last = surface.ControlPoints[surface.ControlPointCountV - 1];
        switch (axis)
        {
            case { X: 1 or -1, Y: 0, Z: 0 }:
                return PrincipalHeightReachesMinimum(first.X, last.X);
            case { X: 0, Y: 1 or -1, Z: 0 }:
                return PrincipalHeightReachesMinimum(first.Y, last.Y);
            case { X: 0, Y: 0, Z: 1 or -1 }:
                return PrincipalHeightReachesMinimum(first.Z, last.Z);
        }

        var dx = ((RoundedInterval)last.X).TightSubtract(first.X);
        var dy = ((RoundedInterval)last.Y).TightSubtract(first.Y);
        var dz = ((RoundedInterval)last.Z).TightSubtract(first.Z);
        var height = dx.TightMultiply(axis.X).TightAdd(dy.TightMultiply(axis.Y)).TightAdd(dz.TightMultiply(axis.Z))
            .TightDivide(new RoundedVector3d(axis).ScaledLength());
        return height.IsFinite && (height.Low >= minimumHeight || height.High <= -minimumHeight);

        static bool PrincipalHeightReachesMinimum(double startCoordinate, double endCoordinate)
        {
            // The rounded difference determines the comparison except at a threshold.
            // At equality, the exact subtraction residual resolves the remaining side.
            var (difference, residual) = FloatingPointExpansion.AddWithResidual(endCoordinate, -startCoordinate);
            return double.IsFinite(difference) && double.IsFinite(residual) &&
                (difference > minimumHeight || difference < -minimumHeight ||
                    difference == minimumHeight && residual >= 0 ||
                    difference == -minimumHeight && residual <= 0);
        }
    }

    private static TorusFaceLabel AnchorTorusLabel(TorusFaceLabel label, BSplineSurface surface)
    {
        var corner = surface.Evaluate(surface.DomainU.Start, surface.DomainV.Start);
        var offset = corner.OffsetFrom(label.Frame.Origin);
        var axis = label.Frame.ZAxis;
        var height = offset.Dot(axis);
        var radial = offset.Subtract(axis.Scale(height));
        if (!Frame3d.TryCreateFromStep(label.Frame.Origin, axis, radial, out var frame))
            return label;
        return label with { Frame = frame, TubeStartRadians = Math.Atan2(height, radial.Length - label.MajorRadius) };
    }
}
