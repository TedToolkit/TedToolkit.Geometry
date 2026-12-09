// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the exact concave bridge and open pocket of solidcore/src/blend/blend_corner/tight_corner.rs.

namespace TedToolkit.Geometry;

internal readonly record struct TightPocketDimensions(Vector3d Size, double Left, double Right, double Back, double Floor, double CornerRadius);

public static partial class BrepPrimitives
{
    private sealed record TightPocketCorner(BrepVertexId ShoulderStart, BrepVertexId ShoulderEnd, BrepVertexId TopStart, BrepVertexId TopEnd,
        BrepVertexId Pole, BrepEdgeId ShoulderArc, BrepEdgeId TopArc, BrepEdgeId StartSeam, BrepEdgeId EndSeam, BSplineSurface Patch, Frame3d Frame);

    internal static Brep CreateTightConcavePocket(TightPocketDimensions dimensions, double radius, double tolerance,
        bool leftTopArcReversed, bool rightTopArcReversed)
    {
        var (size, left, right, back, floor, small) = dimensions;
        var (length, width, height) = size;
        var shoulder = floor + radius;
        var wallHeight = height - shoulder;
        var inset = radius - small;
        Vector3d x = new(1, 0, 0), y = new(0, 1, 0), z = new(0, 0, 1);
        var boundary = new SolidBoundary(tolerance);

        Point3d[] outside =
        [default, new(length, 0, 0), new(length, width, 0), new(0, width, 0),
         new(0, 0, height), new(length, 0, height), new(length, width, height), new(0, width, height)];
        var outer = Array.ConvertAll(outside, point => boundary.AddVertex(point));
        var a = MakeCorner(left, y.Scale(-1), x, leftTopArcReversed);
        var b = MakeCorner(right, x.Scale(-1), y.Scale(-1), rightTopArcReversed);
        BrepVertexId[] lower =
        [boundary.AddVertex(new(left, 0, shoulder)), a.ShoulderStart, a.ShoulderEnd, b.ShoulderStart, b.ShoulderEnd,
         boundary.AddVertex(new(right, 0, shoulder))];
        BrepVertexId[] upper =
        [boundary.AddVertex(new(left, 0, height)), a.TopStart, a.TopEnd, b.TopStart, b.TopEnd,
         boundary.AddVertex(new(right, 0, height))];
        BrepVertexId[] floorEnds = [boundary.AddVertex(new(left + radius, 0, floor)), a.Pole, b.Pole,
            boundary.AddVertex(new(right - radius, 0, floor))];
        var leftEnd = EndSection(lower[0], floorEnds[0]);
        var rightEnd = EndSection(lower[5], floorEnds[3]);

        // Keep the six exterior faces, the floor, the three walls and the two old corner cylinders first.
        boundary.AddRectangle(y, x, new(0, 0, width, length), outer[0], outer[3], outer[2], outer[1]);
        boundary.AddRectangle(z, y, new(0, 0, height, width), outer[0], outer[4], outer[7], outer[3]);
        boundary.AddRectangle(z, x, new(0, 0, height, length), outer[3], outer[7], outer[6], outer[2]);
        boundary.AddRectangle(y, z, new(0, 0, width, height), outer[1], outer[2], outer[6], outer[5]);
        AddExteriorTop();
        AddExteriorFront();
        boundary.AddRectangle(x, y, new(0, 0, right - left - 2 * radius, back - radius), floorEnds[0], floorEnds[3], floorEnds[2], floorEnds[1]);
        AddPocketWall(0, y, back - small);
        AddPocketWall(2, x, right - left - 2 * small);
        AddPocketWall(4, y.Scale(-1), back - small);
        AddRearCylinder(a);
        AddRearCylinder(b);

        AddFloorRound(0, 0, y, back - small, leftEnd, a.StartSeam, 0, inset);
        AddFloorRound(2, 1, x, right - left - 2 * small, a.EndSeam, b.StartSeam, inset, inset);
        AddFloorRound(4, 2, y.Scale(-1), back - small, b.EndSeam, rightEnd, inset, 0);
        AddBridge(a);
        AddBridge(b);
        return boundary.Build();

        TightPocketCorner MakeCorner(double wall, Vector3d previous, Vector3d next, bool reverseTop)
        {
            // Reflect the convex control net about the floor to put the old rim above the new pole.
            var mirrored = CreateTightBoxCornerPatch(new(wall, back, -floor), previous, next, small, radius);
            var controls = Array.ConvertAll(mirrored.ControlPoints.ToArray(), point => point with { Z = -point.Z });
            var patch = new BSplineSurface(2, 2, controls, mirrored.KnotsU, mirrored.KnotsV, mirrored.Weights);
            var shoulderArc = patch.CreateIsoCurveAtV(0);
            var topArc = MapProfile(shoulderArc, point => point with { Z = height });
            var shoulderStart = boundary.AddVertex(shoulderArc.ControlPoints[0]);
            var shoulderEnd = boundary.AddVertex(shoulderArc.ControlPoints[^1]);
            var topStart = boundary.AddVertex(topArc.ControlPoints[0]);
            var topEnd = boundary.AddVertex(topArc.ControlPoints[^1]);
            var shoulderEdge = boundary.AddSplineEdge(shoulderArc, shoulderStart, shoulderEnd);
            // Keep the original edge clock so the retained circle retains its authored frame and sense.
            var topEdge = reverseTop ? boundary.AddSplineEdge(topArc.Reverse(), topEnd, topStart) :
                boundary.AddSplineEdge(topArc, topStart, topEnd);
            var pole = boundary.AddVertex(controls[2]);
            var center = new Point3d(wall, back, shoulder).Along(previous.Add(next), small);
            return new(shoulderStart, shoulderEnd, topStart, topEnd, pole,
                shoulderEdge, topEdge,
                boundary.AddSplineEdge(patch.CreateIsoCurveAtU(0), shoulderStart, pole),
                boundary.AddSplineEdge(patch.CreateIsoCurveAtU(1), shoulderEnd, pole), patch,
                CylinderFrame(center, z.Scale(-1), next.Scale(-1)));
        }

        BrepEdgeId EndSection(BrepVertexId start, BrepVertexId end)
        {
            var p = boundary.GetPoint(start);
            var q = boundary.GetPoint(end);
            var section = new BSplineCurve(2, [p, p with { Z = floor }, q], [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);
            return boundary.AddSplineEdge(section, start, end);
        }

        void AddExteriorTop()
        {
            static Point3d TopUv(Point3d point) => new(point.X, point.Y, 0);
            BrepEdgeUse Line(BrepVertexId start, BrepVertexId end) => PlaneLine(start, end, TopUv);
            var trims = new List<BrepEdgeUse>(10)
            {
                Line(outer[4], upper[0]), Line(upper[0], upper[1]), Project(a.TopArc, leftTopArcReversed, TopUv), Line(upper[2], upper[3]),
                Project(b.TopArc, rightTopArcReversed, TopUv), Line(upper[4], upper[5]), Line(upper[5], outer[5]),
                Line(outer[5], outer[6]), Line(outer[6], outer[7]), Line(outer[7], outer[4]),
            };
            boundary.AddPlanarFace(new(new(0, 0, height), x, y), new(0, 0, length, width), [trims.ToArray()]);
        }

        void AddExteriorFront()
        {
            static Point3d FrontUv(Point3d point) => new(point.X, point.Z, 0);
            BrepEdgeUse Line(BrepVertexId start, BrepVertexId end) => PlaneLine(start, end, FrontUv);
            boundary.AddPlanarFace(new(default, x, z), new(0, 0, length, height),
                [[Line(outer[0], outer[1]), Line(outer[1], outer[5]), Line(outer[5], upper[5]), Line(upper[5], lower[5]),
                  Project(rightEnd, false, FrontUv), Line(floorEnds[3], floorEnds[0]), Project(leftEnd, true, FrontUv),
                  Line(lower[0], upper[0]), Line(upper[0], outer[4]), Line(outer[4], outer[0])]]);
        }

        BrepEdgeUse PlaneLine(BrepVertexId start, BrepVertexId end, Func<Point3d, Point3d> parameters) =>
            boundary.LineUse(start, end, parameters(boundary.GetPoint(start)), parameters(boundary.GetPoint(end)));

        BrepEdgeUse Project(BrepEdgeId edge, bool reverse, Func<Point3d, Point3d> parameters) =>
            new(edge, reverse, MapProfile(boundary.GetSplineEdge(edge), parameters));

        void AddPocketWall(int start, Vector3d along, double span) => boundary.AddRectangle(along, z, new(0, 0, span, wallHeight),
            lower[start], lower[start + 1], upper[start + 1], upper[start]);

        void AddRearCylinder(TightPocketCorner corner)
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

        void AddBridge(TightPocketCorner corner)
        {
            Point3d p = default, q = new(1, 0, 0), u = new(1, 1, 0), v = new(0, 1, 0);
            boundary.AddTrimmedFace(corner.Patch.ReverseU(),
                [new(corner.ShoulderArc, null, true, new LineSegment3d(q, p)),
                 new(corner.StartSeam, null, false, new LineSegment3d(q, u)),
                 new(null, corner.Pole, false, new LineSegment3d(u, v)),
                 new(corner.EndSeam, null, true, new LineSegment3d(p, v))]);
        }

        void AddFloorRound(int start, int aperture, Vector3d along, double span, BrepEdgeId near, BrepEdgeId far,
            double nearInset, double farInset)
        {
            var intoPocket = along.Cross(z);
            var wall = boundary.GetPoint(lower[start]);
            var nearSection = boundary.GetSplineEdge(near);
            var farSection = boundary.GetSplineEdge(far);
            var round = MapProfile(nearSection, point => point.Along(along, -point.OffsetFrom(wall).Dot(along)));
            var surface = BSplineSurface.CreateParameterizedExtrusion(round, along, new(0, span));
            var cylinder = CylinderFrame(wall.Along(intoPocket, radius), along.Scale(-1), intoPocket.Scale(-1));
            var nearTrim = CreateBoxMitreTrim(nearSection, 0, 0, 0, nearInset);
            var farTrim = CreateBoxMitreTrim(farSection, 0, span, span, span - farInset);
            Point3d p = default, q = new(1, nearInset, 0), u = new(1, span - farInset, 0), v = new(0, span, 0);
            boundary.AddLabeledFace(surface, new CylinderFaceLabel(cylinder, radius),
                [new(near, false, nearTrim), boundary.LineUse(floorEnds[aperture], floorEnds[aperture + 1], q, u),
                 new(far, true, farTrim), boundary.LineUse(lower[start + 1], lower[start], v, p)]);
        }

        static Frame3d CylinderFrame(Point3d center, Vector3d axis, Vector3d radial) =>
            Frame3d.TryCreateFromStep(center, axis, radial, out var frame) ? frame :
            throw new ArithmeticException("The pocket cylinder could not be placed.");
    }
}
