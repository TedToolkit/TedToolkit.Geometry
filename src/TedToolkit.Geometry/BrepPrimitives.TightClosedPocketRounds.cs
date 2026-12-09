// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the four-corner concave pocket of solidcore/tests/issue_2403_chain_over_end_curve.rs.

namespace TedToolkit.Geometry;

internal readonly record struct TightClosedPocketDimensions(Vector3d Size, double Left, double Right, double Front,
    double Back, double Floor, double CornerRadius);

public static partial class BrepPrimitives
{
    internal static Brep CreateTightClosedPocket(TightClosedPocketDimensions dimensions, double radius, double tolerance,
        ReadOnlySpan<bool> reversedTopArcs)
    {
        var (size, left, right, front, back, floor, small) = dimensions;
        var (length, width, height) = size;
        var shoulder = floor + radius;
        var wallHeight = height - shoulder;
        var inset = radius - small;
        Vector3d x = new(1, 0, 0), y = new(0, 1, 0), z = new(0, 0, 1);
        Vector3d[] directions = [y, x, y.Scale(-1), x.Scale(-1)];
        Point3d[] squares = [new(left, back, floor), new(right, back, floor), new(right, front, floor), new(left, front, floor)];
        var boundary = new SolidBoundary(tolerance);

        Point3d[] outside =
        [default, new(length, 0, 0), new(length, width, 0), new(0, width, 0), new(0, 0, height),
         new(length, 0, height), new(length, width, height), new(0, width, height)];
        var outer = Array.ConvertAll(outside, point => boundary.AddVertex(point));
        var corners = new TightPocketCorner[4];
        for (var i = 0; i < corners.Length; i++)
            corners[i] = MakeCorner(i, reversedTopArcs[i]);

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
            boundary.AddRectangle(directions[i], z, new(0, 0, Span(i), wallHeight), from.ShoulderEnd, to.ShoulderStart,
                to.TopStart, from.TopEnd);
        }
        foreach (var corner in corners)
            AddOldCylinder(corner);
        for (var i = 0; i < corners.Length; i++)
            AddFloorRound(i, corners[(i + 3) % 4], corners[i]);
        foreach (var corner in corners)
            AddBridge(corner);
        return boundary.Build();

        double Span(int index) => (index % 2 == 0 ? back - front : right - left) - 2 * small;

        TightPocketCorner MakeCorner(int index, bool reverseTop)
        {
            var sharp = squares[index];
            var previous = directions[index].Scale(-1);
            var next = directions[(index + 1) % directions.Length];
            var mirrored = CreateTightBoxCornerPatch(sharp with { Z = -floor }, previous, next, small, radius);
            var controls = Array.ConvertAll(mirrored.ControlPoints.ToArray(), point => point with { Z = -point.Z });
            var patch = new BSplineSurface(2, 2, controls, mirrored.KnotsU, mirrored.KnotsV, mirrored.Weights);
            var shoulderArc = patch.CreateIsoCurveAtV(0);
            var topArc = MapProfile(shoulderArc, point => point with { Z = height });
            var shoulderStart = boundary.AddVertex(shoulderArc.ControlPoints[0]);
            var shoulderEnd = boundary.AddVertex(shoulderArc.ControlPoints[^1]);
            var topStart = boundary.AddVertex(topArc.ControlPoints[0]);
            var topEnd = boundary.AddVertex(topArc.ControlPoints[^1]);
            var shoulderEdge = boundary.AddSplineEdge(shoulderArc, shoulderStart, shoulderEnd);
            var topEdge = reverseTop ? boundary.AddSplineEdge(topArc.Reverse(), topEnd, topStart) :
                boundary.AddSplineEdge(topArc, topStart, topEnd);
            var pole = boundary.AddVertex(controls[2]);
            var center = (sharp with { Z = shoulder }).Along(previous.Add(next), small);
            return new(shoulderStart, shoulderEnd, topStart, topEnd, pole,
                shoulderEdge, topEdge,
                boundary.AddSplineEdge(patch.CreateIsoCurveAtU(0), shoulderStart, pole),
                boundary.AddSplineEdge(patch.CreateIsoCurveAtU(1), shoulderEnd, pole), patch,
                CylinderFrame(center, z.Scale(-1), next.Scale(-1)));
        }

        void AddExteriorTop()
        {
            static Point3d Uv(Point3d point) => new(point.X, point.Y, 0);
            BrepEdgeUse Line(BrepVertexId start, BrepVertexId end) =>
                boundary.LineUse(start, end, Uv(boundary.GetPoint(start)), Uv(boundary.GetPoint(end)));
            var hole = new List<BrepEdgeUse>(8);
            for (var i = 0; i < corners.Length; i++)
            {
                var corner = corners[i];
                hole.Add(Line(corners[(i + 3) % 4].TopEnd, corner.TopStart));
                hole.Add(new(corner.TopArc, boundary.Start(corner.TopArc) != corner.TopStart,
                    MapProfile(boundary.GetSplineEdge(corner.TopArc), Uv)));
            }
            boundary.AddPlanarFace(new(new(0, 0, height), x, y), new(0, 0, length, width),
                [[Line(outer[4], outer[5]), Line(outer[5], outer[6]), Line(outer[6], outer[7]), Line(outer[7], outer[4])],
                 [.. hole]]);
        }

        void AddOldCylinder(TightPocketCorner corner)
        {
            var surface = BSplineSurface.CreateParameterizedExtrusion(boundary.GetSplineEdge(corner.ShoulderArc), z, new(0, wallHeight));
            Point3d p = default, q = new(1, 0, 0), u = new(1, wallHeight, 0), v = new(0, wallHeight, 0);
            var reverseTop = boundary.Start(corner.TopArc) != corner.TopStart;
            var topUse = reverseTop ? new BrepEdgeUse(corner.TopArc, false, new LineSegment3d(u, v)) :
                new BrepEdgeUse(corner.TopArc, true, new LineSegment3d(v, u));
            boundary.AddLabeledFace(surface, new CylinderFaceLabel(corner.Frame, small),
                [new(corner.ShoulderArc, false, new LineSegment3d(p, q)), boundary.LineUse(corner.ShoulderEnd, corner.TopEnd, q, u),
                 topUse, boundary.LineUse(corner.TopStart, corner.ShoulderStart, v, p)]);
        }

        void AddFloorRound(int index, TightPocketCorner from, TightPocketCorner to)
        {
            var along = directions[index];
            var inward = along.Cross(z);
            var span = Span(index);
            var wall = boundary.GetPoint(from.ShoulderEnd);
            var near = boundary.GetSplineEdge(from.EndSeam);
            var far = boundary.GetSplineEdge(to.StartSeam);
            var profile = MapProfile(near, point => point.Along(along, -point.OffsetFrom(wall).Dot(along)));
            var surface = BSplineSurface.CreateParameterizedExtrusion(profile, along, new(0, span));
            var cylinder = CylinderFrame(wall.Along(inward, radius), along.Scale(-1), inward.Scale(-1));
            var nearTrim = CreateBoxMitreTrim(near, 0, 0, 0, inset);
            var farTrim = CreateBoxMitreTrim(far, 0, span, span, span - inset);
            Point3d p = default, q = new(1, inset, 0), u = new(1, span - inset, 0), v = new(0, span, 0);
            boundary.AddLabeledFace(surface, new CylinderFaceLabel(cylinder, radius),
                [new(from.EndSeam, false, nearTrim), boundary.LineUse(from.Pole, to.Pole, q, u), new(to.StartSeam, true, farTrim),
                 boundary.LineUse(to.ShoulderStart, from.ShoulderEnd, v, p)]);
        }

        void AddBridge(TightPocketCorner corner)
        {
            Point3d p = default, q = new(1, 0, 0), u = new(1, 1, 0), v = new(0, 1, 0);
            boundary.AddTrimmedFace(corner.Patch.ReverseU(),
                [new(corner.ShoulderArc, null, true, new LineSegment3d(q, p)), new(corner.StartSeam, null, false, new LineSegment3d(q, u)),
                 new(null, corner.Pole, false, new LineSegment3d(u, v)), new(corner.EndSeam, null, true, new LineSegment3d(p, v))]);
        }

        static Frame3d CylinderFrame(Point3d center, Vector3d axis, Vector3d radial) =>
            Frame3d.TryCreateFromStep(center, axis, radial, out var frame) ? frame :
            throw new ArithmeticException("The closed pocket cylinder could not be placed.");
    }
}
