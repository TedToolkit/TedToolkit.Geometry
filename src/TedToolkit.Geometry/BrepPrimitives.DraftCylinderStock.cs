// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    // Complete the cylinder with separate wall panels so a section can retain the original seam.
    internal static Brep CreateSplitDraftCylinder(Frame3d frame, double radius, double height, double splitAngle)
    {
        var surface = SurfaceOfRevolution3d.CreateBoundedCylinder(frame, radius, height).ToBSplineSurface();
        var (u0, u2) = surface.DomainU;
        var (v0, v1) = surface.DomainV;
        var u1 = u0 + (u2 - u0) / 2;
        if (splitAngle != Math.PI)
        {
            // The stock is rationally parameterized, so find the meridian in model space.
            var lowParameter = u0;
            var highParameter = u2;
            for (var i = 0; i < 52; i++)
            {
                u1 = lowParameter + (highParameter - lowParameter) / 2;
                var radial = surface.Evaluate(u1, v0).OffsetFrom(frame.Origin);
                var angle = Math.Atan2(radial.Dot(frame.YAxis), radial.Dot(frame.XAxis));
                if ((angle < 0 ? angle + Math.Tau : angle) < splitAngle)
                    lowParameter = u1;
                else
                    highParameter = u1;
            }
        }
        var boundary = new SolidBoundary();
        var bottom = new[] { boundary.AddVertex(surface.Evaluate(u0, v0)), boundary.AddVertex(surface.Evaluate(u1, v0)) };
        var top = new[] { boundary.AddVertex(surface.Evaluate(u0, v1)), boundary.AddVertex(surface.Evaluate(u1, v1)) };
        var lower = new BrepEdgeId[2];
        var upper = new BrepEdgeId[2];
        ParameterInterval[] intervals = [new(u0, u1), new(u1, u2)];
        var label = new CylinderFaceLabel(frame, radius);
        for (var panel = 0; panel < intervals.Length; panel++)
        {
            var next = 1 - panel;
            var range = intervals[panel];
            var wall = surface.Extract(new(range.Min, v0, range.Max, v1));
            lower[panel] = boundary.AddSplineEdge(wall.CreateIsoCurveAtV(v0), bottom[panel], bottom[next]);
            upper[panel] = boundary.AddSplineEdge(wall.CreateIsoCurveAtV(v1), top[panel], top[next]);
            Point3d a = new(range.Min, v0, 0), b = new(range.Max, v0, 0);
            Point3d c = new(range.Max, v1, 0), d = new(range.Min, v1, 0);
            boundary.AddTrimmedFace(wall,
            [
                new(lower[panel], null, false, new LineSegment3d(a, b).ToBSplineCurve().Reparameterize(range)),
                new(boundary.LineUse(bottom[next], top[next], b, c)),
                new(upper[panel], null, true, new LineSegment3d(d, c).ToBSplineCurve().Reparameterize(range)),
                new(boundary.LineUse(top[panel], bottom[panel], d, a))
            ], label);
        }

        var bottomFrame = MakeFrame(frame.Origin, frame.YAxis, frame.XAxis);
        var topFrame = frame.Translate(frame.ZAxis.Scale(height));
        AddCap(bottomFrame, lower[1], lower[0], reversed: true);
        AddCap(topFrame, upper[0], upper[1], reversed: false);
        return boundary.Build();

        void AddCap(Frame3d cap, BrepEdgeId first, BrepEdgeId second, bool reversed)
        {
            var plane = new PlanarSurface3d(cap.Origin, cap.XAxis, cap.YAxis);
            boundary.AddPlanarFace(plane, new(-radius, -radius, radius, radius), [[Use(first), Use(second)]]);

            BrepEdgeUse Use(BrepEdgeId id) =>
                new(id, reversed, MapProfile(boundary.GetSplineEdge(id), point =>
                {
                    var uv = cap.DropToPlane(point);
                    return new(uv.X, uv.Y, 0);
                }));
        }
    }
}
