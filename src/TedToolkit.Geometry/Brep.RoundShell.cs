// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts analytic support offsets and material subtraction from offset/offset_executive/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private SphereSurface3d? ReadShellSphere()
    {
        if (_faces.Length != 1 || _edges.Length != 1 || _vertices.Length != 2 ||
            _faces[0].Loops.Length != 1 || _faces[0].ProceduralBlend is not null || _faces[0].ProceduralSweep is not null)
            return null;
        var loop = GetLoop(_faces[0].Loops[0]);
        if (loop.TrimCount != 4 || loop.Edges.Length != 2)
            return null;
        var face = _faces[0];
        if (face.SurfaceLabel is SphereFaceLabel label && label.Radius > 0 && double.IsFinite(label.Radius))
        {
            var authored = new SphereSurface3d(label.Frame, label.Radius);
            if (face.Surface.LiesOnAnalyticSupport(authored))
                return authored;
        }
        return face.Surface.RecognizeAnalyticSupport(0) as SphereSurface3d;
    }

    private Brep ShellSphere(SphereSurface3d sphere, double thickness, double tolerance, CancellationToken cancellationToken)
    {
        var radius = sphere.Radius + thickness;
        if (!(radius > tolerance))
            throw new InvalidOperationException("The inward offset consumes the spherical cavity.");
        if (!double.IsFinite(radius) || radius == sphere.Radius)
            throw new ArithmeticException("The spherical wall thickness is below coordinate resolution.");
        var moved = ScaleSphericalOffset(this, sphere.Frame.Origin, radius / sphere.Radius);
        var (outer, inner) = thickness > 0 ? (moved, this) : (this, moved);
        var outerUse = outer.ReadOutwardFaceUse(new(0));
        var innerUse = inner.ReadOutwardFaceUse(new(0));
        var pair = BrepStitcher.Compose([outer, inner]);
        return BuildClosedSheetWall(pair, outerUse, new(new(1), !innerUse.IsReversed), tolerance, cancellationToken);
    }

    private sealed record CappedConic(Frame3d Axis, double BottomRadius, double TopRadius, double Height, BrepFaceId Bottom,
        BrepFaceId Top, BrepFaceId Wall, PeriodicBand Band);

    private CappedConic? ReadCappedConic(double tolerance, CancellationToken cancellationToken)
    {
        if (_faces.Length != 3 || ReadAxialBody(this, null, tolerance, cancellationToken, allowCapRoundoff: true) is not { } body ||
            body.Walls.Length != 1)
            return null;
        var wall = body.Walls[0];
        var support = wall.Band.Surface.RecognizeAnalyticSupport(0);
        if (support is not (CylinderSurface3d or ConeSurface3d))
            return null;
        var bottom = body.Axis.Origin.Along(body.Axis.ZAxis, body.Interval.Min);
        var rim = wall.Section(body.Interval, body.Interval.Min);
        // Carry the source seam phase into the displaced supports.
        var radial = rim.Evaluate(rim.DomainStart).OffsetFrom(bottom);
        if (!Frame3d.TryCreateFromStep(bottom, body.Axis.ZAxis, radial, out var axis))
            return null;
        var top = body.Axis.Origin.Along(body.Axis.ZAxis, body.Interval.Max);
        var far = wall.Section(body.Interval, body.Interval.Max);
        var r0 = support is CylinderSurface3d cylinder ? cylinder.Radius : radial.Length;
        var r1 = support is CylinderSurface3d ? r0 : far.Evaluate(far.DomainStart).OffsetFrom(top).Length;
        return new(axis, r0, r1, body.Interval.Length, body.Lower.Face, body.Upper.Face, wall.Face, wall.Band);
    }

    private static Brep ShellFrustum(CappedConic body, bool[] open,
        double thickness, double tolerance, CancellationToken cancellationToken, ShellLineage? lineage)
    {
        // Subtract the cells in their common axial frame. The caps share exact planes in this frame.
        var stationary = BrepPrimitives.CreateCone(Frame3d.Identity, body.BottomRadius, body.TopRadius, body.Height).WithTolerance(tolerance);
        var moved = BuildConicOffsetCell(body, open, thickness, tolerance);
        var (outer, inner) = thickness > 0 ? (moved, stationary) : (stationary, moved);
        lineage?.ReadConicCells(body);
        return BooleanCore(outer, inner, BrepBooleanOperation.Difference, tolerance, cancellationToken, lineage)
            .Transform(Transform3d.FromFrame(body.Axis));
    }

    private static Brep BuildConicOffsetCell(CappedConic body, bool[] stationary, double distance, double tolerance)
    {
        var (_, r0, r1, height, bottomFace, topFace, wallFace, _) = body;
        var bottom = stationary[bottomFace.Index] ? 0 : -distance;
        var topShift = stationary[topFace.Index] ? 0 : distance;
        var top = height + topShift;
        var slope = (r1 - r0) / height;
        // Translate the flank along its unit normal before intersecting it with the displaced caps.
        var radialShift = stationary[wallFace.Index] ? 0 : distance * double.Hypot(1, slope);
        var lowerRadius = Math.FusedMultiplyAdd(slope, bottom, r0 + radialShift);
        var upperRadius = Math.FusedMultiplyAdd(slope, topShift, r1 + radialShift);
        if (!(top - bottom > tolerance) || lowerRadius <= 0 && upperRadius <= 0)
            throw new InvalidOperationException("The offset leaves no conic cell.");
        if (!(lowerRadius > tolerance && upperRadius > tolerance))
            throw new NotSupportedException("An offset that moves a disk cap across the conic apex requires a topology change.");
        if (!double.IsFinite(lowerRadius) || !double.IsFinite(upperRadius) || !double.IsFinite(top - bottom) ||
            (radialShift != 0 && r0 + radialShift == r0) || (topShift != 0 && top == height))
            throw new ArithmeticException("The conic wall is below coordinate resolution.");

        return BrepPrimitives.CreateCone(Frame3d.Identity.Translate(new(0, 0, bottom)), lowerRadius, upperRadius, top - bottom)
            .WithTolerance(tolerance);
    }
}
