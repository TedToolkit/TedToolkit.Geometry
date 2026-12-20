// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-sweep/src/sweep/swept_volume.rs::{slide_characteristic, plane_slid}.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private (Frame3d Frame, double Radius, double Height) ReadSweepCylinder(double tolerance, CancellationToken token)
    {
        token.ThrowIfCancellationRequested();
        // ReadAxialBody certifies two planar caps, a periodic wall with equal-weight
        // axial stations, both rim uses and the common seam. It also excludes mass attributes.
        var labels = _faces.Select(f => f.SurfaceLabel).OfType<CylinderFaceLabel>().ToArray();
        var label = labels.FirstOrDefault();
        if (labels.Length > 1 || _loops.Length != 3 ||
            _faces.Any(f => f.DraftedSurface is not null || f.ScrewSweepDefinition is not null ||
                f.NativeScrewProvenance is not null || f.SurfaceLabel is not (null or CylinderFaceLabel { RoundDefinition: null })) ||
            ReadAxialBody(this, label?.Frame, tolerance, token, allowCapRoundoff: true) is not { Walls: [var wall] } solid ||
            !ReferenceEquals(GetFace(wall.Face).SurfaceLabel, label) ||
            wall.Band.Surface.RecognizeAnalyticSupport(0) is not CylinderSurface3d support)
            throw new NotSupportedException("A cylindrical slide requires a complete circular wall and two flat caps.");

        // Use the stored placement only after the wall's two full turns, radial
        // normal, translated control pairs and circular middle section agree with it.
        label ??= new(support.Frame, support.Radius);
        var chart = wall.Band.Surface;
        if (!HasAnnularCylinderChart(solid, wall, label, outward: true) ||
            !TryReadSectionCylinder(chart, chart.ActiveSurfaceBounds.V, label, tolerance, out _, out _) ||
            !CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid)
            throw new NotSupportedException("The cylindrical support or its boundary could not be certified.");

        return (solid.Axis.Translate(solid.Axis.ZAxis.Scale(solid.Interval.Min)), label.Radius, solid.Interval.Length);
    }

    private Brep SlideCircularCylinder(Vector3d displacement, double length, double tolerance, CancellationToken token)
    {
        var (placement, r, height) = ReadSweepCylinder(tolerance, token);
        var axis = placement.ZAxis;
        var direction = displacement.Scale(1 / length);
        var axial = direction.Dot(axis);
        if (!(Math.Abs(axial) <= 1e-12))
            throw new NotSupportedException("A cylindrical slide must be perpendicular to the axis.");

        var center = placement.Origin;
        var transverse = direction.Subtract(axis.Scale(axial));
        if (!Frame3d.TryCreateFromStep(center, axis, transverse, out var frame))
            throw new ArithmeticException("The cylindrical slide has no resolvable section frame.");
        // The two seam vertices alone do not bound the diameter. Account for both
        // stations in world coordinates and for any axial travel lost on projection.
        var scale = Math.Max(Math.Max(2 * r, height), Math.Max(center.MaximumMagnitude, length));
        var resolution = Math.ScaleB(scale, -43);
        var carried = frame.ToWorld(new Point3d(length, 0, 0));
        var positionError = carried.OffsetFrom(center).Subtract(displacement).Length;
        if (!(resolution > 0 && resolution < tolerance / 8 && Math.Min(length, r) > Math.Max(1e-12, resolution) &&
              Math.Abs(axis.Dot(displacement)) < tolerance / 8 && positionError < tolerance / 8))
            throw new ArithmeticException("The cylindrical slide cannot preserve its displacement at this precision.");

        // The two silhouette rulings translate along the straight sides. The old
        // back half and the translated front half complete the circular ends.
        var outline = new PlanarProfileLoop([
            new ProfileLine(new(0, -r), new(length, -r)),
            new ProfileArc(new(length, 0), r, -Math.PI / 2, Math.PI),
            new ProfileLine(new(length, r), new(0, r)),
            new ProfileArc(new(0, 0), r, Math.PI / 2, Math.PI),
        ]);
        token.ThrowIfCancellationRequested();
        Brep result;
        try
        {
            result = BrepPrimitives.CreateProfilePrism(new(outline), frame, 0, height,
                joinTolerance: Math.Min(1e-7, tolerance / 10), zoneTolerance: tolerance).WithTolerance(Tolerance);
        }
        catch (ArgumentException error)
        {
            throw new ArithmeticException("The swept cylinder profile cannot be resolved.", error);
        }
        if (!result.CheckOutwardSolid(cancellationToken: token).IsOutward ||
            !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid)
            throw new InvalidOperationException("The swept cylinder does not enclose a valid outward solid.");
        return result;
    }
}
