// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts HalfSpacePlane in SolidCore's faceted_exchange/decode_geometry.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal readonly record struct FacetHalfSpace(Point3d Origin, Vector3d Inward)
{
    internal RecoveredFacetPrism? Slab(Bounds3d bounds, bool reverseSide, double padding)
    {
        var orientation = reverseSide ? Inward.Scale(-1) : Inward;
        if (!TryUnit(orientation, out var z))
            return null;
        var seed = Math.Abs(z.X) < .9 ? new Vector3d(1, 0, 0) : new Vector3d(0, 1, 0);
        if (!TryUnit(seed.Subtract(z.Scale(seed.Dot(z))), out var x))
            return null;
        var (_, far) = bounds.GetProjectionEnds(Origin, z);
        var depth = far + padding;
        if (!(depth > padding + 1e-6))
            return null;
        var (left, right) = bounds.GetProjectionEnds(Origin, x);
        var (bottom, top) = bounds.GetProjectionEnds(Origin, z.Cross(x));
        var section = new Point2d[] { new(left - padding, bottom - padding), new(right + padding, bottom - padding),
            new(right + padding, top + padding), new(left - padding, top + padding) };
        return new(section, depth, Origin, x, z);
    }

    internal (RecoveredFacetPrism Prism, bool NeedsPlaneClip)? BoundedPrism(Transform3d placement, Point2d[] ring,
        Bounds3d bounds, double padding)
    {
        var axis = placement.ZAxis;
        var (low, high) = bounds.GetProjectionEnds(placement.Origin, axis);
        var (from, to) = (low - padding, high + padding);
        var lean = Inward.Dot(axis);
        var square = Math.Abs(lean) > 1 - 1e-9;
        if (square)
        {
            var level = Origin.OffsetFrom(placement.Origin).Dot(axis);
            if (lean > 0)
                from = double.MaxNumber(from, level);
            else
                to = double.MinNumber(to, level);
        }
        var depth = to - from;
        return depth >= 1e-6
            ? (new RecoveredFacetPrism(ring, depth, placement.Transform(new Point3d(0, 0, from)), placement.XAxis, axis), !square)
            : null;
    }

    private static bool TryUnit(Vector3d vector, out Vector3d unit)
    {
        unit = default;
        var length = Math.Sqrt(vector.LengthSquared);
        if (!(length > 1e-12 && double.IsFinite(length)))
            return false;
        unit = vector.Divide(length);
        return true;
    }
}
