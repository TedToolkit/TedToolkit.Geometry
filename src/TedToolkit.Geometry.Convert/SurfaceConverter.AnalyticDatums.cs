// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts analytic_of in solidcore/src/geom/datum/surface.rs.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

public static partial class SurfaceConverter
{
    /// <summary>Reads the natural analytic support from a portable label, independent of its modeled chart.</summary>
    /// <remarks>A signed cone is converted to its apex and inward-pointing axis. A zero-angle cone is a cylinder.</remarks>
    /// <exception cref="ArgumentNullException">The record is null.</exception>
    /// <exception cref="DatumConstructionException">The label is not analytic or has no normal direction.</exception>
    public static AnalyticSurfaceDefinition ToAnalyticDatum(SurfaceRecord record)
    {
        ArgumentNullException.ThrowIfNull(record);
        return record switch
        {
            PlaneSurfaceRecord p => new AnalyticSurfaceDefinition.Plane(Read(p.Origin), Axis(ReadVector(p.AxisU), ReadVector(p.AxisV))),
            PlaneThroughPointsRecord p => new AnalyticSurfaceDefinition.Plane(Read(p.Origin),
                Axis(Read(p.PointU).OffsetFrom(Read(p.Origin)), Read(p.PointV).OffsetFrom(Read(p.Origin)))),
            CylinderSurfaceRecord c => new AnalyticSurfaceDefinition.Cylinder(Read(c.Frame.Origin), Axis(c.Frame), c.Radius),
            ConeSurfaceRecord c => ReadCone(c),
            SphereSurfaceRecord s => new AnalyticSurfaceDefinition.Sphere(Read(s.Frame.Origin), s.Radius),
            TorusSurfaceRecord t => new AnalyticSurfaceDefinition.Torus(Read(t.Frame.Origin), Axis(t.Frame), t.MajorRadius, t.MinorRadius),
            BallPatchSurfaceRecord p => new AnalyticSurfaceDefinition.Sphere(Read(p.Center), p.Radius),
            _ => throw new DatumConstructionException(DatumFailure.NotAnalytic, "The record does not supply an analytic label."),
        };
    }

    private static AnalyticSurfaceDefinition ReadCone(ConeSurfaceRecord cone)
    {
        var origin = Read(cone.Frame.Origin);
        var axis = Axis(cone.Frame);
        var tangent = Math.Tan(cone.HalfAngleRadians);
        if (tangent == 0)
            return new AnalyticSurfaceDefinition.Cylinder(origin, axis, cone.RadiusAtOrigin);
        var apex = origin.Along(axis, -cone.RadiusAtOrigin / tangent);
        return new AnalyticSurfaceDefinition.Cone(apex, cone.HalfAngleRadians > 0 ? axis : axis.Scale(-1), Math.Abs(cone.HalfAngleRadians));
    }

    private static Vector3d Axis(FrameRecord frame) => Axis(ReadVector(frame.XAxis), ReadVector(frame.YAxis));

    private static Vector3d Axis(Vector3d u, Vector3d v) => DatumConstruction.CreateLine(default, u.Cross(v)).Direction;
}
