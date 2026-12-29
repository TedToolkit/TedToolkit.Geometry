// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Circular support intersections after solidcore-offset/src/offset/offset_faces.rs::closes_at_level.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    // The offset has consumed the pocket walls and their triangular ceilings. In the
    // remaining band, cylinders meet along two rulings. Their intersections with a
    // horizontal plane are isocurves, with the same rational clocks on both faces.
    internal static Brep? CreateWallWithExposedPlug(Frame3d frame, double radius, double spacing, double plugRadius,
        double height, double depth, double wallSeam, double plugSeam, double wallAngle, double plugAngle,
        double tolerance, double limit, CancellationToken cancellationToken)
    {
        var boundary = new SolidBoundary(tolerance);
        var axis = frame.ZAxis;
        var plugCenter = frame.Origin.Along(frame.XAxis, spacing);
        var wallLabel = new CylinderFaceLabel(Turn(frame.Origin, wallSeam), radius);
        var wall = SurfaceSplineForm.Create(wallLabel, new(0, 0, Math.Tau, height));
        var u0 = wall.ModeledDomain.U.Min;
        var u1 = wall.ToSplineParameters(new(Math.Tau - wallAngle - wallSeam, 0)).X;
        var u2 = wall.ToSplineParameters(new(Math.Tau + wallAngle - wallSeam, 0)).X;
        var u3 = wall.ModeledDomain.U.Max;
        if (!(u0 < u1 && u1 < u2 && u2 < u3))
            return null;

        var first = boundary.AddVertex(wall.Spline.Evaluate(u0, 0));
        var top = boundary.AddVertex(wall.Spline.Evaluate(u0, height));
        var right = boundary.AddVertex(wall.Spline.Evaluate(u1, 0));
        var left = boundary.AddVertex(wall.Spline.Evaluate(u2, 0));
        var upperRight = boundary.AddVertex(wall.Spline.Evaluate(u1, depth));
        var upperLeft = boundary.AddVertex(wall.Spline.Evaluate(u2, depth));
        var lowerStart = Rim(wall, wallLabel, u0, u1, 0, first, right);
        var lowerEnd = Rim(wall, wallLabel, u2, u3, 0, left, first);
        var inner = Rim(wall, wallLabel, u1, u2, depth, upperRight, upperLeft);
        var upper = Rim(wall, wallLabel, u0, u3, height, top, top);
        boundary.AddLabeledFace(wall.Spline, wallLabel,
        [
            lowerStart,
            boundary.LineUse(right, upperRight, new(u1, 0, 0), new(u1, depth, 0)),
            inner,
            boundary.LineUse(upperLeft, left, new(u2, depth, 0), new(u2, 0, 0)),
            lowerEnd,
            boundary.LineUse(first, top, new(u3, 0, 0), new(u3, height, 0)),
            upper with { IsReversed = true },
            boundary.LineUse(top, first, new(u0, height, 0), new(u0, 0, 0)),
        ]);

        // Keep the plug seam, including the two pairs of rim intervals it separates.
        var seamPoint = plugCenter.Along(Turn(plugCenter, plugSeam).XAxis, plugRadius);
        var seam = boundary.AddVertex(seamPoint);
        var upperSeam = boundary.AddVertex(seamPoint.Along(axis, depth));
        var negative = AddPlugSide(-plugAngle, plugSeam, right, seam, upperRight, upperSeam);
        var positive = AddPlugSide(plugSeam, plugAngle, seam, left, upperSeam, upperLeft);
        AddCap(frame.Origin, true, [(lowerEnd, true), (positive.Base, true), (negative.Base, true), (lowerStart, true)]);
        AddCap(plugCenter.Along(axis, depth), false, [(negative.Top, false), (positive.Top, false), (inner, true)]);
        AddCap(frame.Origin.Along(axis, height), false, [(upper, false)]);
        return BindExactTrimEndpoints(boundary.Build(), limit, cancellationToken);

        Frame3d Turn(Point3d center, double angle)
        {
            var direction = frame.ToWorld(new Vector3d(Math.Cos(angle), Math.Sin(angle), 0));
            return MakeFrame(center, direction, axis.Cross(direction));
        }

        BrepEdgeUse Rim(SurfaceSplineForm form, CylinderFaceLabel label, double start, double end, double z,
            BrepVertexId from, BrepVertexId to)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var interval = new ParameterInterval(start, end);
            var arc = form.Spline.CreateIsoCurveAtV(z, interval);
            var circle = new Circle3d(label.Frame.Translate(axis.Scale(z)), label.Radius);
            var id = boundary.AddEdge(arc, interval, from, to, circle);
            var uv = new LineSegment3d(new(start, z, 0), new(end, z, 0)).ToBSplineCurve().Reparameterize(interval);
            return new(id, false, uv);
        }

        (BrepEdgeUse Base, BrepEdgeUse Top) AddPlugSide(double start, double end, BrepVertexId a,
            BrepVertexId b, BrepVertexId highA, BrepVertexId highB)
        {
            var label = new CylinderFaceLabel(Turn(plugCenter, start), plugRadius);
            var form = SurfaceSplineForm.CreateOnOwnArcs(label, new(0, 0, end - start, depth));
            var u = form.ModeledDomain.U;
            var bottom = Rim(form, label, u.Min, u.Max, 0, a, b);
            var rim = Rim(form, label, u.Min, u.Max, depth, highA, highB);
            boundary.AddLabeledFace(form.Spline, label,
            [
                bottom,
                boundary.LineUse(b, highB, new(u.Max, 0, 0), new(u.Max, depth, 0)),
                rim with { IsReversed = true },
                boundary.LineUse(highA, a, new(u.Min, depth, 0), new(u.Min, 0, 0)),
            ]);
            return (bottom, rim);
        }

        void AddCap(Point3d origin, bool bottom, (BrepEdgeUse Use, bool Reverse)[] rims)
        {
            var y = bottom ? frame.YAxis.Scale(-1) : frame.YAxis;
            var plane = new PlanarSurface3d(origin, frame.XAxis, y);
            var bounds = Bounds2d.Empty;
            var loop = new BrepEdgeUse[rims.Length];
            for (var i = 0; i < rims.Length; i++)
            {
                var (use, reverse) = rims[i];
                var trim = MapProfile(boundary.GetSplineEdge(use.Edge), point =>
                {
                    var delta = point.OffsetFrom(origin);
                    return new(delta.Dot(frame.XAxis), delta.Dot(y), 0);
                });
                foreach (var uv in trim.ControlPoints)
                    bounds = bounds.Include(new Point2d(uv.X, uv.Y));
                loop[i] = new(use.Edge, reverse, trim);
            }
            boundary.AddPlanarFace(plane, new(bounds.U.Min - tolerance, bounds.V.Min - tolerance,
                bounds.U.Max + tolerance, bounds.V.Max + tolerance), [loop]);
        }
    }
}
