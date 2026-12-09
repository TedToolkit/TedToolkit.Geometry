// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts turns_about in solidcore-ops/src/axial_section.rs and solidcore/src/eval/surface.rs.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

public static partial class SurfaceOperations
{
    private const int MaximumTurnProfileDepth = 16;

    /// <summary>Determines whether a portable surface turns about a given model-space line.</summary>
    /// <param name="surface">The surface whose stored frame or placed revolution axis supplies the comparison line.</param>
    /// <param name="origin">A finite point on the proposed axis.</param>
    /// <param name="axis">A direction with a finite, positive squared length. Either sense describes the same axis.</param>
    /// <param name="tolerance">The finite distance tolerance in model units. Its magnitude is used.</param>
    /// <param name="reach">The finite distance sampled on either side of each axis origin. Its magnitude is used.</param>
    /// <returns>True if both lines stay within tolerance at the two origins and their reach samples.
    /// False if the surface has no supported stored axis or the axis comparison cannot be made.</returns>
    /// <remarks>A cylinder, cone, sphere, or torus uses its canonicalized frame's Z axis. A placed revolution
    /// uses its stored axis after placement and requires a native-compatible profile structure.</remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    public static bool TurnsAbout(SurfaceRecord surface, Coordinate3 origin, Coordinate3 axis, double tolerance, double reach)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (!double.IsFinite(tolerance) || !double.IsFinite(reach) ||
            ReadTurnAxis(Read(origin), ReadVector(axis)) is not { } line)
            return false;

        var support = surface is PlacedRevolutionSurfaceRecord revolution ? ReadPlacedTurnAxis(revolution) : ReadNamedTurnAxis(surface);
        return support is { } frame && frame.IsCoaxialWith(line, tolerance, reach);
    }

    private static Frame3d? ReadNamedTurnAxis(SurfaceRecord surface)
    {
        FrameRecord? authored = surface switch
        {
            CylinderSurfaceRecord cylinder => cylinder.Frame,
            ConeSurfaceRecord cone => cone.Frame,
            SphereSurfaceRecord sphere => sphere.Frame,
            TorusSurfaceRecord torus => torus.Frame,
            _ => null,
        };
        if (authored is not { } frame)
            return null;

        var origin = Read(frame.Origin);
        var x = ReadVector(frame.XAxis);
        var y = ReadVector(frame.YAxis);
        var xSquared = x.LengthSquared;
        if (!origin.IsFinite || !double.IsFinite(xSquared) || !double.IsFinite(y.LengthSquared))
            return null;
        if (Frame3d.TryCreate(origin, x, y, out var placement))
            return placement;

        // The native constructor keeps the partial frame when axis normalization fails. The failing
        // axis becomes world Z and the final cross product uses the same native fallback.
        if (!x.TryUnitize(out var unitX))
            return ReadPartialTurnAxis(origin, unitX.Cross(y));
        if (y.TryUnitize(out var unitY))
            return null;
        var canonicalX = Math.Abs(xSquared - 1) <= 1e-14 ? x : unitX;
        return ReadPartialTurnAxis(origin, canonicalX.Cross(unitY));
    }

    private static Frame3d? ReadPartialTurnAxis(Point3d origin, Vector3d cross)
    {
        if (!double.IsFinite(cross.LengthSquared))
            return null;
        _ = cross.TryUnitize(out var axis);
        return ReadTurnAxis(origin, axis);
    }

    private static Frame3d? ReadPlacedTurnAxis(PlacedRevolutionSurfaceRecord surface)
    {
        if (surface.PlacementMatrix.IsDefault || surface.PlacementMatrix.Length != 16 || !HasNativeTurnProfile(surface.Profile, 1))
            return null;
        var matrix = surface.PlacementMatrix.AsSpan();
        foreach (var coefficient in matrix)
            if (!double.IsFinite(coefficient))
                return null;
        var placement = Transform3d.FromRowVectorMatrix(matrix);
        return ReadTurnAxis(placement.Transform(Read(surface.AxisOrigin)), placement.Transform(ReadVector(surface.AxisDirection)));
    }

    private static Frame3d? ReadTurnAxis(Point3d origin, Vector3d direction)
    {
        var squared = direction.LengthSquared;
        return squared > 0 && double.IsFinite(squared) && direction.TryNormalizeDirection(out var unit) &&
            Frame3d.TryCreateFromStep(origin, unit, default, out var axis) ? axis : null;
    }

    // Match the record converter's type and depth preflight. The axis query never evaluates the profile.
    private static bool HasNativeTurnProfile(CurveRecord? curve, int depth) => depth <= MaximumTurnProfileDepth && (curve switch
    {
        SegmentRecord or CircleRecord or EllipseRecord or PolylineRecord or SplineCurveRecord or HomogeneousSplineCurveRecord => true,
        SurfaceIntersectionCurveRecord trace => HasNativeTurnSupport(trace.FirstSurface, depth + 1) &&
            HasNativeTurnSupport(trace.SecondSurface, depth + 1) && HasNativeTurnProfile(trace.Leader, depth + 1),
        _ => false,
    });

    private static bool HasNativeTurnSupport(SurfaceRecord? surface, int depth) => depth <= MaximumTurnProfileDepth && (surface switch
    {
        PlaneSurfaceRecord or PlaneThroughPointsRecord or CylinderSurfaceRecord or ConeSurfaceRecord or SphereSurfaceRecord or
            TorusSurfaceRecord or BallPatchSurfaceRecord or SplineSurfaceRecord or HomogeneousSplineSurfaceRecord => true,
        PlacedRevolutionSurfaceRecord revolution => HasNativeTurnProfile(revolution.Profile, depth + 1),
        _ => false,
    });
}
