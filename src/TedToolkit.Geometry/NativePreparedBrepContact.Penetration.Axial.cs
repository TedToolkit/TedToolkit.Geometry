// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Specialized sample bounds for solidcore-kernel/src/query/contact.rs::signed_depth_at.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal sealed partial class NativePreparedBrepContact
{
    // WallRadii bounds the entire ruled net, including the change of radial
    // coordinates from base to top. Two flat caps at exact stations then give
    // a connected open cylinder disjoint from every boundary face. Classify
    // one point in that core before using it as evidence of interior material.
    private sealed record DepthAxialCore(double Bottom, double Top, double Inner);

    private static DepthAxialCore? ReadAxialCore(Brep body, Frame3d frame, double inner, double height,
        double band, PenetrationWork work)
    {
        if (frame != Frame3d.Identity || !(inner > band && height * .5 > band))
            return null;
        for (var i = 0; i < body.Faces.Length; i++)
        {
            work.Poll();
            var points = body.Faces[i].Surface.ControlPoints;
            for (var j = 0; j < points.Length; j++)
            {
                // The ruled wall's V pairs occupy consecutive controls.
                var upper = i == 2 || i == 0 && (j & 1) == 1;
                if (points[j].Z != (upper ? height : 0))
                    return null;
            }
        }

        work.Poll();
        var anchor = body.ClassifyPoint(new(.125 * inner, .25 * inner, .5 * height), true, band, band);
        work.Poll();
        return anchor.Region is { } id && !body.GetRegion(id).IsVoid ? new(0, height, inner) : null;
    }

    // Inner and outer finite cylinders sandwich signed distance, also outside
    // the caps: any separating ray gives a ceiling, but a positive witness
    // needs a ball certified inside all three supports. This is a point query
    // only. A frustum still takes ordinary quartering with its varying radius.
    private static (double Lower, double Upper) AxialSample(DepthCylinder target, DepthAxialCore core,
        Point3d point, double band, ref int tested, PenetrationWork work)
    {
        if (tested >= PairLimit)
            return (double.NegativeInfinity, double.PositiveInfinity);
        work.Poll();
        tested++;
        var radial = Root(((Interval)point.X).Square() + ((Interval)point.Y).Square());
        var outside = (target.Radius - radial).High;
        var inside = ((Interval)core.Inner - radial).Low;
        for (var i = 0; i < 2; i++)
        {
            if (tested >= PairLimit)
                return (double.NegativeInfinity, outside);
            work.Poll();
            tested++;
            var cap = i == 0 ? (Interval)point.Z - core.Bottom : (Interval)core.Top - point.Z;
            outside = Math.Min(outside, cap.High);
            inside = Math.Min(inside, cap.Low);
        }
        return (inside > band ? inside : double.NegativeInfinity, outside);
    }

    private static double AxialSampleError(BSplineSurface chart, Point2d uv, Point3d point)
    {
        if (!chart.TryGetPointBounds(uv, out var box))
            return double.PositiveInfinity;
        var bounds = new RoundedVector3d(new(box.Min.X, box.Max.X), new(box.Min.Y, box.Max.Y), new(box.Min.Z, box.Max.Z));
        return (bounds - new RoundedVector3d(point)).Length().High;
    }
}
