// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the exact convex bridge in solidcore/src/blend/blend_corner/tight_corner.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    private sealed record TightBoxCorner(BrepVertexId BottomStart, BrepVertexId BottomEnd, BrepVertexId ShoulderStart,
        BrepVertexId ShoulderEnd, BrepVertexId Top, BrepEdgeId BottomArc, BrepEdgeId ShoulderArc, BrepEdgeId StartSeam,
        BrepEdgeId EndSeam, BSplineSurface Patch, Frame3d VerticalFrame);

    internal static Brep CreateTightConvexRoundedBox(Vector3d size, double cornerRadius, double rimRadius, double tolerance)
    {
        var boundary = new SolidBoundary(tolerance);
        Vector3d up = new(0, 0, 1);
        Vector3d[] sides = [new(1, 0, 0), new(0, 1, 0), new(-1, 0, 0), new(0, -1, 0)];
        Point3d[] corners = [new(0, 0, size.Z), new(size.X, 0, size.Z), new(size.X, size.Y, size.Z), new(0, size.Y, size.Z)];
        var shoulderLevel = size.Z - rimRadius;
        var insetChange = rimRadius - cornerRadius;
        var sections = new TightBoxCorner[corners.Length];
        for (var i = 0; i < sections.Length; i++)
            sections[i] = CreateCorner(i);

        AddBottom();
        for (var i = 0; i < sections.Length; i++)
        {
            var corner = sections[i];
            var next = sections[(i + 1) % sections.Length];
            AddVerticalRound(corner);
            var verticalSpan = SideLength(i) - 2 * cornerRadius;
            boundary.AddRectangle(sides[i], up, new(0, 0, verticalSpan, shoulderLevel), corner.BottomEnd,
                next.BottomStart, next.ShoulderStart, corner.ShoulderEnd);
        }
        boundary.AddRectangle(sides[0], sides[1], new(0, 0, size.X - 2 * rimRadius, size.Y - 2 * rimRadius),
            sections[0].Top, sections[1].Top, sections[2].Top, sections[3].Top);

        // The four bridges and four flanking rounds follow the ten retained supports in the result.
        for (var i = 0; i < sections.Length; i++)
        {
            AddBridge(sections[i]);
            AddTopRound(i, sections[i], sections[(i + 1) % sections.Length]);
        }
        return boundary.Build();

        double SideLength(int index) => index % 2 == 0 ? size.X : size.Y;

        TightBoxCorner CreateCorner(int index)
        {
            var sharp = corners[index];
            var back = sides[(index + 3) % corners.Length].Scale(-1);
            var forward = sides[index];
            var patch = CreateTightBoxCornerPatch(sharp, back, forward, cornerRadius, rimRadius);
            var shoulder = patch.CreateIsoCurveAtV(0);
            var lower = MapProfile(shoulder, point => new(point.X, point.Y, 0));
            var bottomStart = boundary.AddVertex(lower.ControlPoints[0]);
            var bottomEnd = boundary.AddVertex(lower.ControlPoints[^1]);
            var shoulderStart = boundary.AddVertex(shoulder.ControlPoints[0]);
            var shoulderEnd = boundary.AddVertex(shoulder.ControlPoints[^1]);
            var apex = boundary.AddVertex(patch.ControlPoints[2]);
            var axisCenter = new Point3d(sharp.X, sharp.Y, 0).Along(back.Add(forward), cornerRadius);
            var cylinder = MakeCylinderFrame(axisCenter, up, forward.Scale(-1));
            return new(bottomStart, bottomEnd, shoulderStart, shoulderEnd, apex,
                boundary.AddSplineEdge(lower, bottomStart, bottomEnd), boundary.AddSplineEdge(shoulder, shoulderStart, shoulderEnd),
                boundary.AddSplineEdge(patch.CreateIsoCurveAtU(0), shoulderStart, apex),
                boundary.AddSplineEdge(patch.CreateIsoCurveAtU(1), shoulderEnd, apex), patch, cylinder);
        }

        void AddBottom()
        {
            var trims = new List<BrepEdgeUse>(8);
            for (var i = sections.Length - 1; i >= 0; i--)
            {
                var corner = sections[i];
                var previous = sections[(i + sections.Length - 1) % sections.Length];
                trims.Add(new(corner.BottomArc, true, MapProfile(boundary.GetSplineEdge(corner.BottomArc), SwapCoordinates)));
                trims.Add(boundary.LineUse(corner.BottomStart, previous.BottomEnd,
                    SwapCoordinates(boundary.GetPoint(corner.BottomStart)), SwapCoordinates(boundary.GetPoint(previous.BottomEnd))));
            }
            boundary.AddPlanarFace(new(default, sides[1], sides[0]), new(0, 0, size.Y, size.X), [trims.ToArray()]);
        }

        void AddVerticalRound(TightBoxCorner corner)
        {
            var surface = BSplineSurface.CreateParameterizedExtrusion(boundary.GetSplineEdge(corner.BottomArc), up, new(0, shoulderLevel));
            Point3d a = default, b = new(1, 0, 0), c = new(1, shoulderLevel, 0), d = new(0, shoulderLevel, 0);
            boundary.AddLabeledFace(surface, new CylinderFaceLabel(corner.VerticalFrame, cornerRadius),
                [new(corner.BottomArc, false, new LineSegment3d(a, b)), boundary.LineUse(corner.BottomEnd, corner.ShoulderEnd, b, c),
                 new(corner.ShoulderArc, true, new LineSegment3d(d, c)), boundary.LineUse(corner.ShoulderStart, corner.BottomStart, d, a)]);
        }

        void AddBridge(TightBoxCorner corner)
        {
            Point3d a = default, b = new(1, 0, 0), c = new(1, 1, 0), d = new(0, 1, 0);
            boundary.AddTrimmedFace(corner.Patch,
                [new(corner.ShoulderArc, null, false, new LineSegment3d(a, b)),
                 new(corner.EndSeam, null, false, new LineSegment3d(b, c)),
                 new(null, corner.Top, false, new LineSegment3d(c, d)),
                 new(corner.StartSeam, null, true, new LineSegment3d(a, d))]);
        }

        void AddTopRound(int index, TightBoxCorner near, TightBoxCorner far)
        {
            var along = sides[index];
            var outside = along.Cross(up);
            var span = SideLength(index) - 2 * cornerRadius;
            var nearSeam = boundary.GetSplineEdge(near.EndSeam);
            var farSeam = boundary.GetSplineEdge(far.StartSeam);
            var start = boundary.GetPoint(near.ShoulderEnd);
            var profile = MapProfile(nearSeam, point => point.Along(along, -point.OffsetFrom(start).Dot(along)));
            var surface = BSplineSurface.CreateParameterizedExtrusion(profile, along, new(0, span)).SwapUV();
            var cylinder = MakeCylinderFrame(start.Along(outside, -rimRadius), along.Scale(-1), outside);

            // In this chart V is the shared section's exact quadratic parameter. Its U coordinate
            // on each seam uses the same denominator with only the apex control inset along the ruling.
            var farTrim = MapProfile(CreateBoxMitreTrim(farSeam, 0, span, span, span - insetChange), SwapCoordinates);
            var nearTrim = MapProfile(CreateBoxMitreTrim(nearSeam, 0, 0, 0, insetChange), SwapCoordinates);
            Point3d a = default, b = new(span, 0, 0), c = new(span - insetChange, 1, 0), d = new(insetChange, 1, 0);
            boundary.AddLabeledFace(surface, new CylinderFaceLabel(cylinder, rimRadius),
                [boundary.LineUse(near.ShoulderEnd, far.ShoulderStart, a, b), new(far.StartSeam, false, farTrim),
                 boundary.LineUse(far.Top, near.Top, c, d), new(near.EndSeam, true, nearTrim)]);
        }

        static Frame3d MakeCylinderFrame(Point3d center, Vector3d axis, Vector3d radial) =>
            Frame3d.TryCreateFromStep(center, axis, radial, out var frame) ? frame :
            throw new ArithmeticException("The rounded-box cylinder could not be placed.");
    }

    internal static BSplineSurface CreateTightBoxCornerPatch(Point3d sharpTop, Vector3d back, Vector3d forward,
        double cornerRadius, double rimRadius)
    {
        var contactStart = sharpTop.Along(back, cornerRadius);
        var contactEnd = sharpTop.Along(forward, cornerRadius);
        var apex = sharpTop.Along(back.Add(forward), rimRadius);
        Vector3d down = new(0, 0, -rimRadius);
        var w = Math.Sqrt(.5);
        // U follows the old corner arc. V runs from the shoulder arc to the new pole on the cap.
        ReadOnlySpan<Point3d> points =
        [contactStart.Along(down, 1), contactStart, apex, sharpTop.Along(down, 1), sharpTop, apex,
         contactEnd.Along(down, 1), contactEnd, apex];
        ReadOnlySpan<double> knots = [0, 0, 0, 1, 1, 1];
        return new(2, 2, points, knots, knots, [1, w, 1, w, w * w, w, 1, w, 1]);
    }
}
