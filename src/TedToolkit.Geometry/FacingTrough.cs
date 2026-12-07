// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/geom/facing_trough.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The tangent wings and semicircle of a trough, with its extrusion frame and reach.</summary>
/// <param name="Frame">The cylinder axis frame. Its X axis points across the cylinder along travel.</param>
/// <param name="Radius">The cylinder radius.</param>
/// <param name="SweepRadians">The signed semicircle sweep from the top of the section.</param>
/// <param name="Reach">The wing length and the extrusion reach on either side of the frame.</param>
public readonly record struct FacingTroughSection(Frame3d Frame, double Radius, double SweepRadians, double Reach)
{
    /// <summary>The starting angle of the arc, at the top of the section.</summary>
    public const double StartAngleRadians = Math.PI / 2;

    /// <summary>The arc's upper tangent point in the section plane.</summary>
    public Point2d Top => new(0, Radius);

    /// <summary>The arc's lower tangent point in the section plane.</summary>
    public Point2d Bottom => new(0, -Radius);

    /// <summary>The outer end of the upper wing in the section plane.</summary>
    public Point2d TopWing => new(Math.CopySign(Reach, SweepRadians), Radius);

    /// <summary>The outer end of the lower wing in the section plane.</summary>
    public Point2d BottomWing => new(Math.CopySign(Reach, SweepRadians), -Radius);

    /// <summary>Gets the exact open section from the upper wing to the lower wing.</summary>
    public ImmutableArray<PlanarProfileSegment> GetSegments() =>
        [new ProfileLine(TopWing, Top), new ProfileArc(default, Radius, StartAngleRadians, SweepRadians), new ProfileLine(Bottom, BottomWing)];

    /// <summary>Finds the half-cylinder facing the supplied point as seen along the travel direction, with wings that pass the box.</summary>
    /// <param name="cylinder">The untrimmed cylindrical support.</param>
    /// <param name="near">The selected radial side of the cylinder.</param>
    /// <param name="travel">The travel direction. Its axial component does not affect the section plane.</param>
    /// <param name="bounds">The box that the section and extrusion must span.</param>
    /// <param name="section">The oriented section on success.</param>
    /// <returns>True when the selected point and travel identify one half-cylinder.</returns>
    public static bool TryCreate(AnalyticSurfaceDefinition.Cylinder cylinder, Point3d near, Vector3d travel,
        Bounds3d bounds, out FacingTroughSection section)
    {
        ArgumentNullException.ThrowIfNull(cylinder);
        section = default;
        if (!(cylinder.Radius > 0 && double.IsFinite(cylinder.Radius)) || !cylinder.Origin.IsFinite ||
            !bounds.IsValid || !bounds.Min.IsFinite || !bounds.Max.IsFinite || !cylinder.Axis.TryUnitize(out var axis))
            return false;
        if (!Across(travel).TryUnitize(out var x) || !Across(near.OffsetFrom(cylinder.Origin)).TryUnitize(out var radial))
            return false;
        var facing = radial.Dot(x);
        if (!double.IsFinite(facing) || Math.Abs(facing) < 1e-9 ||
            !Frame3d.TryReadOrthonormalAxes(cylinder.Origin, x, axis.Cross(x), out var frame))
            return false;
        var reach = 0d;
        foreach (var corner in bounds.GetCorners())
            reach = Math.Max(reach, corner.OffsetFrom(cylinder.Origin).Length);
        reach += cylinder.Radius + 1;
        if (!double.IsFinite(reach))
            return false;
        section = new(frame, cylinder.Radius, Math.CopySign(Math.PI, -facing), reach);
        return true;

        Vector3d Across(Vector3d v) => v.Subtract(axis.Scale(v.Dot(axis)));
    }
}
