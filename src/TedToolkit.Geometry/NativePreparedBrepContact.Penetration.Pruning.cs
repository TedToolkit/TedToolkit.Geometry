// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-kernel/src/query/contact.rs::{penetration, box_union_scale,
// candidate_separating_cylinders, face_nurbs_radial_bounds, body_outside_cylinder}.

using static TedToolkit.Geometry.CertifiedGeometry;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal sealed partial class NativePreparedBrepContact
{
    // The enclosing wall and both cap trims have already been certified by ReadDepthCylinder.
    // If every opposing boundary misses the open inner cylinder, so does its bounded material:
    // the open cylinder is connected and reaches infinity without crossing that boundary.
    private static bool TrySeparateRadially(DepthSearchBody a, DepthSearchBody b, DepthCylinder? left,
        DepthCylinder? right, double tolerance, PenetrationWork work, out double upper)
    {
        upper = double.PositiveInfinity;
        if (left is not { ParallelWall: true } && right is not { ParallelWall: true })
            return false;

        var boxA = Cover(a, work);
        var boxB = Cover(b, work);
        var scale = Math.Max(1, boxA.Union(boxB).Size.Length);
        if (!double.IsFinite(scale))
            return false;
        var band = Math.Min(1e-11 * scale, 1e-7);
        return Separates(a, boxA, left, b, band, tolerance, work, out upper) ||
            Separates(b, boxB, right, a, band, tolerance, work, out upper);

        static Bounds3d Cover(DepthSearchBody body, PenetrationWork work)
        {
            var bounds = Bounds3d.Empty;
            foreach (var face in body.Supports)
                foreach (var piece in face.Pieces)
                {
                    work.Poll();
                    bounds = bounds.Union(piece.Box);
                }
            return bounds;
        }
    }

    private static bool Separates(DepthSearchBody inside, Bounds3d box, DepthCylinder? candidate,
        DepthSearchBody outside, double band, double tolerance, PenetrationWork work, out double upper)
    {
        upper = double.PositiveInfinity;
        if (candidate is not { ParallelWall: true } ||
            inside.Body.Faces[0].SurfaceLabel is not CylinderFaceLabel label ||
            !Frame3d.TryCreateOrthonormal(default, candidate.Axis, default, out var axes))
            return false;

        var axis = axes.XAxis;
        var placement = inside.Origin.OffsetFrom(candidate.Origin);
        var station = box.Min.OffsetFrom(default).Add(box.Size.Scale(.5)).Add(placement).Dot(axis);
        var offset = axis.Scale(station);
        var projected = candidate.Origin.OffsetFrom(default).Add(offset);
        if (!projected.IsFinite)
            return false;

        var eps = band + Gamma(32) * projected.Length;
        var overlap = Math.BitIncrement(2 * eps);
        if (!(overlap <= tolerance) || !(candidate.Radius <= label.Radius + eps))
            return false;

        var relative = outside.Origin.OffsetFrom(default).Subtract(projected);
        var reach = relative.Length;
        var minimum = label.Radius - eps;
        if (!(minimum > 0 && double.IsFinite(reach)))
            return false;
        foreach (var face in outside.Supports)
            foreach (var piece in face.Pieces)
            {
                work.Poll();
                var bounds = piece.Box;
                var pad = Gamma(8) * (bounds.Size.Length + reach);
                if (!OutsideRadialBox(bounds, relative, axes, pad, minimum))
                    return false;
            }
        upper = overlap;
        return true;
    }

    // Project all eight corners of the widened local box onto the normal plane. The
    // distance to the resulting rectangle is a lower bound for every point on the patch.
    private static bool OutsideRadialBox(Bounds3d bounds, Vector3d relative, Frame3d axes, double pad, double minimum)
    {
        var u = new Interval(double.PositiveInfinity, double.NegativeInfinity);
        var v = u;
        for (var mask = 0; mask < 8; mask++)
        {
            var p = new Vector3d((mask & 1) == 0 ? bounds.Min.X : bounds.Max.X,
                (mask & 2) == 0 ? bounds.Min.Y : bounds.Max.Y, (mask & 4) == 0 ? bounds.Min.Z : bounds.Max.Z);
            var delta = new RoundedVector3d(p) + new RoundedVector3d(relative);
            u = u.Hull(delta.Dot(new RoundedVector3d(axes.YAxis)));
            v = v.Hull(delta.Dot(new RoundedVector3d(axes.ZAxis)));
        }
        var distance = Root(u.Square() + v.Square());
        var lower = Math.Max(0, (distance - pad).Low);
        return double.IsFinite(lower) && lower >= minimum;
    }
}
