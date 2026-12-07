// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts source placements and swept profiles in SolidCore's faceted_exchange/geometry.rs. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class FacetExchangeOperations
{
    /// <summary>Transforms a point using the placement's origin and three basis axes.</summary>
    public static Coordinate3 TransformPoint(FacetPlacementRecord placement, Coordinate3 point) =>
        Write(ReadPlacement(placement).Transform(new Point3d(point.X, point.Y, point.Z)));

    /// <summary>Transforms a direction using the placement's basis axes.</summary>
    public static Coordinate3 TransformDirection(FacetPlacementRecord placement, Coordinate3 direction) =>
        Write(ReadPlacement(placement).Transform(Vector(direction)).AsPoint());

    /// <summary>Expresses the child placement in the frame that contains its parent.</summary>
    /// <remarks>Both bases retain the supplied axis lengths. The output Y is recomputed from its X and Z.</remarks>
    public static FacetPlacementRecord ComposePlacements(FacetPlacementRecord parent, FacetPlacementRecord child)
    {
        var transform = ReadPlacement(parent);
        return new(Write(transform.Transform(new Point3d(child.Origin.X, child.Origin.Y, child.Origin.Z))),
            Write(transform.Transform(Vector(child.XAxis)).AsPoint()), Write(transform.Transform(Vector(child.ZAxis)).AsPoint()));
    }

    /// <summary>Gets the unit two-dimensional direction for a heading in radians from positive X.</summary>
    public static Coordinate2 GetHeadingDirection(double radians)
    {
        var (sin, cos) = Math.SinCos(radians);
        return new(cos, sin);
    }

    /// <summary>Checks that the bounds overlap by more than the supplied tolerance on all three axes.</summary>
    public static bool HavePositiveOverlap(FacetMeshBoundsRecord first, FacetMeshBoundsRecord second, double tolerance) =>
        second.Min.X < first.Max.X - tolerance && second.Max.X > first.Min.X + tolerance &&
        second.Min.Y < first.Max.Y - tolerance && second.Max.Y > first.Min.Y + tolerance &&
        second.Min.Z < first.Max.Z - tolerance && second.Max.Z > first.Min.Z + tolerance;

    /// <summary>Measures the source profile sweep, including oblique paths, in source units.</summary>
    /// <param name="extrusion">The polygon and its source sweep data.</param>
    /// <returns>The placed point bounds and source volume based on the perpendicular sweep height.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="extrusion"/> is null.</exception>
    public static FacetProfileMeasurementsRecord Measure(FacetProfileExtrusionRecord extrusion)
    {
        var prepared = ReadExtrusion(extrusion);
        var bounds = prepared.GetBounds();
        var direction = prepared.GetStraightDirection() switch
        {
            true => FacetSweepDirection.NegativeNormal,
            false => FacetSweepDirection.PositiveNormal,
            null => FacetSweepDirection.ObliqueOrDegenerate,
        };
        return new(Write(prepared.SweepVector.AsPoint()), prepared.GetVolume(),
            bounds is { } extent ? new FacetMeshBoundsRecord(Write(extent.Min), Write(extent.Max)) : null, direction);
    }

    /// <summary>Triangulates the swept profile's caps and builds oriented sidewalls in parent coordinates.</summary>
    /// <param name="extrusion">The polygon, placement, sweep vector and optional holes.</param>
    /// <returns>The sampled boundary mesh over the original source rings.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="extrusion"/> is null.</exception>
    public static FacetMeshRecord CreateMesh(FacetProfileExtrusionRecord extrusion)
    {
        var (points, triangles) = ReadExtrusion(extrusion).CreateMesh();
        return new([.. points.Select(Write)], WriteTriangles(triangles));
    }

    private static FacetProfileExtrusion ReadExtrusion(FacetProfileExtrusionRecord extrusion)
    {
        ArgumentNullException.ThrowIfNull(extrusion);
        var holes = extrusion.Holes.IsDefault ? [] : extrusion.Holes.Select(ReadRing).ToArray();
        return new(ReadRing(extrusion.Outer), holes, extrusion.Depth, Vector(extrusion.Direction),
            ReadPlacement(extrusion.Placement ?? FacetPlacementRecord.Identity), extrusion.AnalyticRings);
    }

    private static Point2d[] ReadRing(ImmutableArray<Coordinate2> ring) => ring.IsDefaultOrEmpty
        ? [] : ring.Select(p => new Point2d(p.X, p.Y)).ToArray();

    private static Vector3d Vector(Coordinate3 p) => new(p.X, p.Y, p.Z);

    private static Transform3d ReadPlacement(FacetPlacementRecord placement)
    {
        var origin = new Point3d(placement.Origin.X, placement.Origin.Y, placement.Origin.Z);
        var x = Vector(placement.XAxis);
        var z = Vector(placement.ZAxis);
        return new(origin, x, z.Cross(x), z);
    }
}
