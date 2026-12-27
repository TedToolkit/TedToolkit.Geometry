// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// SolidCore blend/fillet_geom/p4.rs and blend/blend_corner/ball.rs.
// Reproduces the three spherical corners and one mitre of kernel case fillets/1008.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    private sealed record TrayCorner(BrepVertexId ShoulderStart, BrepVertexId ShoulderEnd, BrepVertexId TopStart,
        BrepVertexId TopEnd, BrepVertexId Pole, BrepEdgeId StartSeam, BrepEdgeId EndSeam, TrayUpright? Round);

    private sealed record TrayUpright(BrepEdgeId ShoulderArc, BrepEdgeId TopArc, BSplineSurface Ball, Frame3d Frame);

    // Local stock occupies [0,size]. The unselected upright is at (right, front).
    // Keep the eleven support faces in the same order as CreateTightClosedPocket.
    internal static Brep CreateTrayRounds(TightClosedPocketDimensions dimensions, double radius, double tolerance)
    {
        var (size, left, right, front, back, floor, cornerRadius) = dimensions;
        var (length, width, height) = size;
        var shoulder = floor + radius;
        var wallHeight = height - shoulder;
        if (!(radius > SolidEffectiveZero && double.IsFinite(radius)))
            throw new ArgumentOutOfRangeException(nameof(radius));
        if (cornerRadius != 0 || !size.IsFinite || !(wallHeight > SolidEffectiveZero && left > 0 && front > 0 && floor > 0 &&
            right < length && back < width && right - left > 2 * radius && back - front > 2 * radius))
            throw new ArgumentOutOfRangeException(nameof(dimensions));

        Vector3d x = new(1, 0, 0), y = new(0, 1, 0), z = new(0, 0, 1);
        Vector3d[] directions = [y, x, y.Scale(-1), x.Scale(-1)];
        Point3d[] squares = [new(left, back, floor), new(right, back, floor), new(right, front, floor), new(left, front, floor)];
        var boundary = new SolidBoundary(tolerance);

        Point3d[] outside =
        [default, new(length, 0, 0), new(length, width, 0), new(0, width, 0), new(0, 0, height),
         new(length, 0, height), new(length, width, height), new(0, width, height)];
        var outer = Array.ConvertAll(outside, point => boundary.AddVertex(point));
        var corners = new TrayCorner[4];
        for (var i = 0; i < corners.Length; i++)
            corners[i] = MakeCorner(i);

        boundary.AddRectangle(y, x, new(0, 0, width, length), outer[0], outer[3], outer[2], outer[1]);
        boundary.AddRectangle(z, y, new(0, 0, height, width), outer[0], outer[4], outer[7], outer[3]);
        boundary.AddRectangle(z, x, new(0, 0, height, length), outer[3], outer[7], outer[6], outer[2]);
        boundary.AddRectangle(y, z, new(0, 0, width, height), outer[1], outer[2], outer[6], outer[5]);
        boundary.AddRectangle(x, z, new(0, 0, length, height), outer[0], outer[1], outer[5], outer[4]);
        AddExteriorTop();
        boundary.AddRectangle(x, y, new(0, 0, right - left - 2 * radius, back - front - 2 * radius),
            corners[3].Pole, corners[2].Pole, corners[1].Pole, corners[0].Pole);

        for (var i = 0; i < corners.Length; i++)
        {
            var from = corners[(i + 3) % 4];
            var to = corners[i];
            boundary.AddRectangle(directions[i], z, new(0, 0, Span(i, from, to), wallHeight), from.ShoulderEnd,
                to.ShoulderStart, to.TopStart, from.TopEnd);
        }
        foreach (var corner in corners)
            if (corner.Round is { } upright)
                AddUpright(corner, upright);
        for (var i = 0; i < corners.Length; i++)
            AddFloorRound(i, corners[(i + 3) % 4], corners[i]);
        foreach (var corner in corners)
            if (corner.Round is { } upright)
                AddBall(corner, upright);
        return boundary.Build();

        double Span(int index, TrayCorner from, TrayCorner to) =>
            (index % 2 == 0 ? back - front : right - left) -
            (from.Round is null ? 0 : radius) - (to.Round is null ? 0 : radius);

        TrayCorner MakeCorner(int index)
        {
            var sharp = squares[index];
            var previous = directions[index].Scale(-1);
            var next = directions[(index + 1) % directions.Length];
            if (index == 2)
            {
                // In the vertical bisector plane the common cut of the two cylinders
                // has semiaxes R sqrt(2) and R. Both bands use this edge clock.
                var upper = sharp with { Z = shoulder };
                var lower = sharp.Along(previous.Add(next), radius);
                var ellipse = new BSplineCurve(2, [upper, sharp, lower], [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);
                var atWall = boundary.AddVertex(upper);
                var atFloor = boundary.AddVertex(lower);
                var atTop = boundary.AddVertex(sharp with { Z = height });
                var mitre = boundary.AddSplineEdge(ellipse, atWall, atFloor);
                return new(atWall, atWall, atTop, atTop, atFloor, mitre, mitre, null);
            }

            // Equal section and corner radii collapse the inner rail to one
            // pole. Reflect the box octant so the ball faces into the cavity.
            var reflected = CreateTightBoxCornerPatch(sharp with { Z = -floor }, previous, next, radius, radius);
            var net = Array.ConvertAll(reflected.ControlPoints.ToArray(), point => point with { Z = -point.Z });
            var ball = new BSplineSurface(2, 2, net, reflected.KnotsU, reflected.KnotsV, reflected.Weights);
            var shoulderArc = ball.CreateIsoCurveAtV(0);
            var topArc = MapProfile(shoulderArc, point => point with { Z = height });
            var start = boundary.AddVertex(shoulderArc.ControlPoints[0]);
            var end = boundary.AddVertex(shoulderArc.ControlPoints[^1]);
            var topStart = boundary.AddVertex(topArc.ControlPoints[0]);
            var topEnd = boundary.AddVertex(topArc.ControlPoints[^1]);
            var pole = boundary.AddVertex(net[2]);
            var center = net[2] with { Z = shoulder };
            return new(start, end, topStart, topEnd, pole,
                boundary.AddSplineEdge(ball.CreateIsoCurveAtU(0), start, pole),
                boundary.AddSplineEdge(ball.CreateIsoCurveAtU(1), end, pole),
                new(boundary.AddSplineEdge(shoulderArc, start, end), boundary.AddSplineEdge(topArc, topStart, topEnd),
                    ball, CylinderFrame(center, z.Scale(-1), next.Scale(-1))));
        }

        void AddExteriorTop()
        {
            static Point3d Uv(Point3d point) => new(point.X, point.Y, 0);
            BrepEdgeUse Line(BrepVertexId start, BrepVertexId end) =>
                boundary.LineUse(start, end, Uv(boundary.GetPoint(start)), Uv(boundary.GetPoint(end)));
            var hole = new List<BrepEdgeUse>(7);
            for (var i = 0; i < corners.Length; i++)
            {
                var corner = corners[i];
                hole.Add(Line(corners[(i + 3) % 4].TopEnd, corner.TopStart));
                if (corner.Round is { } upright)
                    hole.Add(new(upright.TopArc, false, MapProfile(boundary.GetSplineEdge(upright.TopArc), Uv)));
            }
            boundary.AddPlanarFace(new(new(0, 0, height), x, y), new(0, 0, length, width),
                [[Line(outer[4], outer[5]), Line(outer[5], outer[6]), Line(outer[6], outer[7]), Line(outer[7], outer[4])],
                 [.. hole]]);
        }

        void AddUpright(TrayCorner corner, TrayUpright upright)
        {
            var profile = boundary.GetSplineEdge(upright.ShoulderArc);
            var surface = BSplineSurface.CreateParameterizedExtrusion(profile, z, new(0, wallHeight));
            Point3d p = default, q = new(1, 0, 0), u = new(1, wallHeight, 0), v = new(0, wallHeight, 0);
            boundary.AddLabeledFace(surface, new CylinderFaceLabel(upright.Frame, radius),
                [new(upright.ShoulderArc, false, new LineSegment3d(p, q)), boundary.LineUse(corner.ShoulderEnd, corner.TopEnd, q, u),
                 new(upright.TopArc, true, new LineSegment3d(v, u)), boundary.LineUse(corner.TopStart, corner.ShoulderStart, v, p)]);
        }

        void AddFloorRound(int index, TrayCorner from, TrayCorner to)
        {
            var along = directions[index];
            var inward = along.Cross(z);
            var span = Span(index, from, to);
            var wall = boundary.GetPoint(from.ShoulderEnd);
            var near = boundary.GetSplineEdge(from.EndSeam);
            var far = boundary.GetSplineEdge(to.StartSeam);
            // Project the ellipse onto the normal section before extruding.
            // Its axial displacement is restored by the rational UV trim.
            var profile = from.Round is null
                ? MapProfile(near, point => point.Along(along, -point.OffsetFrom(wall).Dot(along)))
                : near;
            var surface = BSplineSurface.CreateParameterizedExtrusion(profile, along, new(0, span));
            var cylinder = CylinderFrame(wall.Along(inward, radius), along.Scale(-1), inward.Scale(-1));
            var start = from.Round is null ? radius : 0;
            var end = to.Round is null ? span - radius : span;
            Point3d p = default, q = new(1, start, 0), u = new(1, end, 0), v = new(0, span, 0);
            boundary.AddLabeledFace(surface, new CylinderFaceLabel(cylinder, radius),
                [new(from.EndSeam, false, CreateBoxMitreTrim(near, 0, 0, 0, start)), boundary.LineUse(from.Pole, to.Pole, q, u),
                 new(to.StartSeam, true, CreateBoxMitreTrim(far, 0, span, span, end)), boundary.LineUse(to.ShoulderStart, from.ShoulderEnd, v, p)]);
        }

        void AddBall(TrayCorner corner, TrayUpright upright)
        {
            Point3d p = default, q = new(1, 0, 0), u = new(1, 1, 0), v = new(0, 1, 0);
            boundary.AddTrimmedFace(upright.Ball.ReverseU(),
                [new(upright.ShoulderArc, null, true, new LineSegment3d(q, p)), new(corner.StartSeam, null, false, new LineSegment3d(q, u)),
                 new(null, corner.Pole, false, new LineSegment3d(u, v)), new(corner.EndSeam, null, true, new LineSegment3d(p, v))],
                new BallPatchLabel(upright.Frame.Origin, radius));
        }

        static Frame3d CylinderFrame(Point3d center, Vector3d axis, Vector3d radial) =>
            Frame3d.TryCreateFromStep(center, axis, radial, out var frame) ? frame :
            throw new ArithmeticException("The tray cylinder could not be placed.");
    }
}
