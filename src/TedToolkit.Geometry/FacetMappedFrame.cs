// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts affine source frames in SolidCore's faceted_exchange/decode_geometry.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal readonly record struct FacetMappedSweep(Transform3d Placement, Vector3d Direction, double Depth, double ScaleX, double ScaleY);

internal readonly record struct FacetMappedFrame(Transform3d Outer, Transform3d Map, Transform3d Inner)
{
    internal Point3d Transform(Point3d point)
    {
        var input = Inner.Transform(point);
        return Outer.Transform(Shift(input));
    }

    internal Transform3d? FoldRigidPlacement()
    {
        var (x, y, z) = (Map.XAxis, Map.YAxis, Map.ZAxis);
        if (!(IsUnit(x) && IsUnit(y) && IsUnit(z) && IsSquare(x, y, z, 1e-9) && z.Cross(x).Dot(y) > 0))
            return null;
        var middle = new Transform3d(Map.Origin, x, z.Cross(x), z);
        return ComposePlacement(Outer, ComposePlacement(middle, Inner));

        static bool IsUnit(Vector3d v) => Math.Abs(v.LengthSquared - 1) < 1e-9;
    }

    internal FacetMappedSweep? MapSweep(Transform3d placement, Vector3d direction, double depth)
    {
        var local = ComposePlacement(Inner, placement);
        var (x, y, z) = (Map.Transform(local.XAxis), Map.Transform(local.YAxis), Map.Transform(local.ZAxis));
        var (sx, sy, sz) = (Length(x), Length(y), Length(z));
        if (!(IsUsable(sx) && IsUsable(sy) && IsUsable(sz)))
            return null;
        (x, y, z) = (x.Divide(sx), y.Divide(sy), z.Divide(sz));
        if (Math.Abs(x.Dot(y)) > 1e-6 || Math.Abs(y.Dot(z)) > 1e-6 || Math.Abs(z.Dot(x)) > 1e-6)
            return null;
        if (z.Cross(x).Dot(y) < 0)
            sy = -sy;
        var image = new Transform3d(Shift(local.Origin), x, z.Cross(x), z);
        var stretched = new Vector3d(direction.X * sx, direction.Y * sy, direction.Z * sz);
        var stretch = Length(stretched) / double.MaxNumber(Length(direction), 1e-12);
        return new(ComposePlacement(Outer, image), stretched, depth * stretch, sx, sy);

        static bool IsUsable(double scale) => double.IsFinite(scale) && scale >= 1e-12;
    }

    internal static Transform3d ComposePlacement(Transform3d parent, Transform3d child)
    {
        var x = parent.Transform(child.XAxis);
        var z = parent.Transform(child.ZAxis);
        return new(parent.Transform(child.Origin), x, z.Cross(x), z);
    }

    private Point3d Shift(Point3d point) => Map.Origin.Along(Map.Transform(point.OffsetFrom(default)), 1);

    private static bool IsSquare(Vector3d x, Vector3d y, Vector3d z, double tolerance) =>
        Math.Abs(x.Dot(y)) < tolerance && Math.Abs(y.Dot(z)) < tolerance && Math.Abs(z.Dot(x)) < tolerance;

    private static double Length(Vector3d v) => Math.Sqrt(v.LengthSquared);
}
