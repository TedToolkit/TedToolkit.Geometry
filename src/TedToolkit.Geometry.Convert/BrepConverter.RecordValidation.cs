// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/record_check.rs and solidcore/src/eval/check.rs.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

public static partial class BrepConverter
{
    /// <summary>Validates a complete portable B-rep before it is used as an operand.</summary>
    /// <param name="record">The portable body, including its stored curve and surface definitions.</param>
    /// <remarks>Checks topology, matching edge and trim parameter intervals, and the frames, planes,
    /// and revolution placements stored in the record. Use the kernel's body check for spatial
    /// gaps, support agreement, and other measured properties.</remarks>
    /// <exception cref="ArgumentNullException">The record is null.</exception>
    /// <exception cref="ArgumentException">The record fails a structure, topology, or definition check.</exception>
    public static void ValidateRecord(BrepRecord record)
    {
        ArgumentNullException.ThrowIfNull(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);

        for (var i = 0; i < record.Edges.Length; i++)
        {
            var edge = record.Edges[i];
            if ((CheckCurveDefinition(edge.Curve) ?? CheckCurveDefinition(edge.CurveLabel)) is { } failure)
                throw new ArgumentException($"{failure} (edge {i})", nameof(record));
        }
        for (var i = 0; i < record.Faces.Length; i++)
        {
            var face = record.Faces[i];
            if ((CheckSurfaceDefinition(face.Plane ?? face.SurfaceLabel) ?? CheckSurfaceDefinition(face.Draft?.Source.Support)) is { } failure)
                throw new ArgumentException($"{failure} (face {i})", nameof(record));
            if (face.Draft is { } draft)
                _ = SurfaceConverter.ToKernel(draft.Draft);
        }
    }

    private static string? CheckCurveDefinition(CurveRecord? curve) => curve switch
    {
        CircleRecord circle => CheckFrameDefinition(new(circle.Center, circle.XAxis, circle.YAxis)),
        EllipseRecord ellipse => CheckFrameDefinition(new(ellipse.Center, ellipse.XAxis, ellipse.YAxis)),
        SurfaceIntersectionCurveRecord trace => CheckSurfaceDefinition(trace.FirstSurface) ?? CheckSurfaceDefinition(trace.SecondSurface),
        _ => null,
    };

    private static string? CheckSurfaceDefinition(SurfaceRecord? surface) => surface switch
    {
        PlaneSurfaceRecord plane => CheckPlaneDefinition(ReadVector(plane.AxisU), ReadVector(plane.AxisV)),
        PlaneThroughPointsRecord plane => CheckPlaneDefinition(Read(plane.PointU).OffsetFrom(Read(plane.Origin)),
            Read(plane.PointV).OffsetFrom(Read(plane.Origin))),
        CylinderSurfaceRecord cylinder => CheckFrameDefinition(cylinder.Frame),
        ConeSurfaceRecord cone => CheckFrameDefinition(cone.Frame),
        SphereSurfaceRecord sphere => CheckFrameDefinition(sphere.Frame),
        TorusSurfaceRecord torus => CheckFrameDefinition(torus.Frame),
        ToroidalSurfaceRecord torus => CheckFrameDefinition(torus.Frame),
        PlacedRevolutionSurfaceRecord revolution => CheckRevolutionDefinition(revolution),
        LinearExtrusionSurfaceRecord extrusion => CheckCurveDefinition(extrusion.Profile),
        _ => null,
    };

    private static string? CheckFrameDefinition(FrameRecord frame) =>
        Frame3d.TryReadOrthonormalAxes(Read(frame.Origin), ReadVector(frame.XAxis), ReadVector(frame.YAxis), out _)
            ? null : "The frame axes must be unit and perpendicular.";

    private static string? CheckPlaneDefinition(Vector3d u, Vector3d v) =>
        u.Cross(v).Length > 1e-12 ? null : "The plane must span two directions.";

    private static string? CheckRevolutionDefinition(PlacedRevolutionSurfaceRecord revolution)
    {
        if (!(Math.Abs(ReadVector(revolution.AxisDirection).Length - 1) <= 1e-8))
            return "The revolution axis must be unit length.";
        var matrix = revolution.PlacementMatrix;
        var x = new Vector3d(matrix[0], matrix[1], matrix[2]);
        var y = new Vector3d(matrix[4], matrix[5], matrix[6]);
        var z = new Vector3d(matrix[8], matrix[9], matrix[10]);
        return Math.Abs(x.Cross(y).Dot(z)) > 1e-12 ? CheckCurveDefinition(revolution.Profile) :
            "The revolution placement must be nonsingular.";
    }
}
