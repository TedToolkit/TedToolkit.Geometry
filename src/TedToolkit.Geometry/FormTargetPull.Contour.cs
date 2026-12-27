// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-forms/src/form_clearance/target.rs::{piece,clip,clipped_gap,separated}.

namespace TedToolkit.Geometry;

public static partial class FormTargetPull
{
    // For an affine chart the extrema of a linear functional are on the
    // boundary. This specializes the trim cut to the whole supporting piece.
    // No sampled chord is allowed to replace an enclosing trim hull.
    private static bool TryReadContour(Brep body, BrepFace face, BrepLoop loop, BrepFaceId id, Point3d origin,
        bool? reversed, ref double size, out ClearancePiece result)
    {
        result = null!;
        var support = face.Surface;
        if (face.SurfaceLabel is not null || face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
            support.DegreeU != 1 || support.DegreeV != 1 || support.ControlPoints.Length != 4 || !support.Weights.IsEmpty)
            return false;
        var net = support.ControlPoints;
        var box = support.ActiveSurfaceBounds;
        var spanU = net[2].OffsetFrom(net[0]);
        var spanV = net[1].OffsetFrom(net[0]);
        if (!spanU.Cross(spanV).TryGetLengthAndDirection(out _, out var normal))
            return false;

        var hull = Array.ConvertAll(net.ToArray(), p => p.OffsetFrom(origin));
        var largest = origin.MaximumMagnitude;
        foreach (var point in net)
            largest = Math.Max(largest, point.MaximumMagnitude);
        var local = hull.Max(p => p.MaximumMagnitude);
        if (!double.IsFinite(local))
            return false;
        var middle = hull[0].Add(spanU.Scale(.5)).Add(spanV.Scale(.5));
        // Include the possible nonzero mixed coefficient in the stored corner
        // net. The true UV chart and its affine part differ by this coefficient
        // times a product of two parameters in [0,1].
        var twist = net[3].OffsetFrom(net[1]).Subtract(spanU).MaximumMagnitude;
        var error = CertifiedGeometry.Gamma(64) * (largest + 1);
        if (!(error < 1 && twist <= 4 * error))
            return false;
        var padding = (twist + error * (1 + local) / (1 - error) + CertifiedGeometry.Gamma(32) * local) *
            (1 + CertifiedGeometry.Gamma(8));
        ClearanceDisk? disk = null;
        if (loop.TrimCount == 1 && loop.GetTrim(0) is
            { Edge: { } edge, IsReversed: false, ParameterCurve: Circle3d circle })
        {
            // CreatePlanarCircle stores a single complete circle in the unit
            // square. Use its actual UV frame, even for a rotated sheet.
            var x = circle.Frame.XAxis;
            var y = circle.Frame.YAxis;
            if (body.GetEdge(edge) is not { Curve: Circle3d, Interval.Min: 0, Interval.Max: Math.Tau } ||
                box.Min != default || box.Max != new Point2d(1, 1) ||
                circle.Center != new Point3d(.5, .5, 0) || x.Z != 0 || y.Z != 0 ||
                !(x.X * y.Y - x.Y * y.X > 0 && circle.Radius > 0 && circle.Radius < .5 &&
                  x.LengthSquared <= 1 + CertifiedGeometry.Gamma(16) && y.LengthSquared <= 1 + CertifiedGeometry.Gamma(16)))
                return false;
            disk = new(middle, InPlane(x), InPlane(y));

            Vector3d InPlane(Vector3d direction) =>
                spanU.Scale(circle.Radius * direction.X).Add(spanV.Scale(circle.Radius * direction.Y));
        }
        else
        {
            // An authored plane's exact UV segments give all extreme stations
            // by their endpoints. Retain the hull even for a concave outline.
            if (face.Plane is null || loop.TrimCount is < 3 or > 4096)
                return false;
            hull = new Vector3d[loop.TrimCount];
            Point3d first = default, previous = default;
            for (var i = 0; i < loop.TrimCount; i++)
            {
                var trim = loop.GetTrim(i);
                if (trim.Edge is null)
                    return false;
                var ends = trim.ParameterCurve switch
                {
                    LineSegment3d line => (line.Start, line.End),
                    BSplineCurve { Degree: 1 } spline when spline.ControlPoints.Length == 2 && spline.Weights.IsEmpty =>
                        (spline.ControlPoints[0], spline.ControlPoints[1]),
                    BSplineCurve2d { Degree: 1 } line2 when line2.ControlPoints.Length == 2 =>
                        (Lift(line2.ControlPoints[0]), Lift(line2.ControlPoints[1])),
                    _ => ((Point3d, Point3d)?)null,
                };
                if (ends is not { } pair)
                    return false;
                var (a, b) = trim.IsReversed ? (pair.Item2, pair.Item1) : pair;
                if (a.Z != 0 || !box.Contains(new Point2d(a.X, a.Y)) || i > 0 && previous != a)
                    return false;
                if (i == 0)
                    first = a;
                previous = b;
                var u = (a.X - box.Min.X) / box.Width;
                var v = (a.Y - box.Min.Y) / box.Height;
                hull[i] = net[0].OffsetFrom(origin).Add(spanU.Scale(u)).Add(spanV.Scale(v));
                if (!hull[i].IsFinite)
                    return false;
            }
            if (first != previous)
                return false;
        }
        size = Math.Max(size, 3 * (local + padding));
        result = new(id, hull, padding, reversed, normal, Disk: disk);
        return true;

        static Point3d Lift(Point2d p) => new(p.X, p.Y, 0);
    }

    // The trim maps to Center + U cos(t) + V sin(t). Cauchy gives the
    // support value independently of the trial direction used to find it.
    private sealed record ClearanceDisk(Vector3d Center, Vector3d U, Vector3d V)
    {
        internal double Reach(Vector3d axis)
        {
            var a = U.Dot(axis);
            var b = V.Dot(axis);
            return Center.Dot(axis) + Math.Sqrt(a * a + b * b) * (1 + CertifiedGeometry.Gamma(8));
        }

        internal Vector3d Propose(Vector3d[] points)
        {
            var middle = default(Vector3d);
            foreach (var point in points)
                middle = middle.Add(point);
            middle = middle.Divide(points.Length);
            var to = middle.Subtract(Center);
            var a = U.Dot(to);
            var b = V.Dot(to);
            var length = Math.Sqrt(a * a + b * b);
            var axis = length > 0 ? to.Subtract(U.Scale(a / length)).Subtract(V.Scale(b / length)) : to;
            return TryClearanceDirection(axis, out var unit) ? unit : default;
        }
    }
}
