// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the circular convex edge caps in offset/offset_geometry_creation.rs::edgeuse_offset.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep? TryOffsetRoundedCappedConic(double distance, double tolerance, CancellationToken cancellationToken)
    {
        if (_faces.Length != 3)
            return null;

        // The axial Boolean recognizer omits attributed faces. Its geometric checks also
        // apply to this snapshot, and the displaced faces inherit the original attributes.
        var geometry = Array.Exists(_faces, face => face.MassAttribute.HasValue)
            ? new Brep(_vertices, _edges, _loops, Array.ConvertAll(_faces, face => face.WithMassAttribute(null)),
                _shells, _regions, _authoredRadialUses, tolerance: Tolerance)
            : this;
        if (geometry.ReadCappedConic(tolerance, cancellationToken) is not { } conic)
            return null;
        var isCylinder = conic.BottomRadius == conic.TopRadius;
        var shape = isCylinder ? "cylinder" : "frustum";
        if (!geometry.HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
            throw new ArgumentException($"The offset requires a valid outward {shape}.");
        if (!(distance > Math.Max(tolerance, 1e-12) && Math.Min(conic.BottomRadius, conic.TopRadius) > tolerance))
            throw new ArithmeticException($"The offset {shape} is below the modeling resolution.");

        cancellationToken.ThrowIfCancellationRequested();
        var rounded = isCylinder
            ? BrepPrimitives.CreateRoundedCylinderOffset(conic.BottomRadius, conic.Height, distance, tolerance)
            : BrepPrimitives.CreateRoundedFrustumOffset(conic.BottomRadius, conic.TopRadius, conic.Height, distance, tolerance);
        CarryFace(0, conic.Wall);
        CarryFace(1, conic.Bottom);
        CarryFace(2, conic.Top);
        rounded = rounded.Transform(Transform3d.FromFrame(conic.Axis), preserveTolerances: true);
        if (!rounded.HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
            throw new InvalidOperationException($"The displaced {shape} and rim rounds do not enclose one outward solid.");
        return rounded;

        void CarryFace(int index, BrepFaceId source)
        {
            var original = GetFace(source);
            var face = rounded._faces[index].WithMassAttribute(original.MassAttribute);
            rounded._faces[index] = isCylinder ? face : face.WithTolerance(original.Tolerance);
        }
    }
}

public static partial class BrepPrimitives
{
    internal static Brep CreateRoundedCylinderOffset(double radius, double height, double distance, double tolerance)
    {
        var wide = radius + distance;
        var high = height + distance;
        if (!(wide > radius && high > height && double.IsFinite(wide) && double.IsFinite(high)))
            throw new ArithmeticException("The shifted cylinder is below the available coordinate precision.");

        Point3d lowCap = new(radius, 0, -distance), lowWall = new(wide, 0, 0);
        Point3d highWall = new(wide, 0, height), highCap = new(radius, 0, high);
        // Each rational quarter is on the outer side of its rim circle. The modeled
        // bands stay clear of the axis even when the untrimmed torus has a singularity.
        var lower = Quarter(lowCap, new(wide, 0, -distance), lowWall);
        var wall = new LineSegment3d(lowWall, highWall).ToBSplineCurve();
        var upper = Quarter(highWall, new(wide, 0, high), highCap);
        return BuildRoundedCappedConic(lower, wall, upper, new CylinderFaceLabel(Frame3d.Identity, wide),
            new(Frame3d.Identity, radius, distance, -Math.PI / 2),
            new(Frame3d.Identity.Translate(new(0, 0, height)), radius, distance, 0), height, distance, tolerance);

        static BSplineCurve Quarter(Point3d start, Point3d tangentIntersection, Point3d end) =>
            new(2, [start, tangentIntersection, end], [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);
    }

    internal static Brep CreateRoundedFrustumOffset(double bottomRadius, double topRadius, double height, double distance, double tolerance)
    {
        var taper = topRadius - bottomRadius;
        var sideLength = double.Hypot(height, taper);
        var normalAngle = Math.Atan2(-taper, height);
        var radial = distance * (height / sideLength);
        var axial = distance * (-taper / sideLength);
        var lowRadius = bottomRadius + radial;
        var highRadius = topRadius + radial;
        var rimSpan = distance * (Math.PI / 2 - Math.Abs(normalAngle));
        if (!(lowRadius > bottomRadius && highRadius > topRadius && height + distance > height &&
              rimSpan > tolerance && double.IsFinite(highRadius) && double.IsFinite(lowRadius) && double.IsFinite(height + distance)))
            throw new ArithmeticException("The shifted frustum or one of its rim bands is below the available coordinate precision.");

        // Both generator endpoints move by the same outward unit normal.
        // Each rim band turns from that normal to its adjacent disk normal about the original rim.
        Point3d lowCenter = new(bottomRadius, 0, 0), highCenter = new(topRadius, 0, height);
        Point3d lowCap = new(bottomRadius, 0, -distance), highCap = new(topRadius, 0, height + distance);
        Point3d lowWall = new(lowRadius, 0, axial), highWall = new(highRadius, 0, height + axial);
        var lower = Arc(lowCenter, -Math.PI / 2, normalAngle, lowCap, lowWall);
        var wall = new LineSegment3d(lowWall, highWall).ToBSplineCurve();
        var upper = Arc(highCenter, normalAngle, Math.PI / 2, highWall, highCap);
        var wallLabel = new ConeFaceLabel(Frame3d.Identity.Translate(new(0, 0, axial)), lowRadius, -normalAngle);
        return BuildRoundedCappedConic(lower, wall, upper, wallLabel,
            new(Frame3d.Identity, bottomRadius, distance, -Math.PI / 2),
            new(Frame3d.Identity.Translate(new(0, 0, height)), topRadius, distance, normalAngle), height, distance, tolerance);

        BSplineCurve Arc(Point3d center, double from, double to, Point3d start, Point3d end)
        {
            var frame = MakeFrame(center, new(1, 0, 0), new(0, 0, 1));
            var arc = new CircularArc3d(new Circle3d(frame, distance), from, to).ToBSplineCurve();
            // Use the same exact contact coordinates in each adjacent meridian.
            var points = arc.ControlPoints.ToArray();
            points[0] = start;
            points[^1] = end;
            return new(arc.Degree, points, arc.Knots, arc.Weights);
        }
    }

    private static Brep BuildRoundedCappedConic(BSplineCurve lowerProfile, BSplineCurve wallProfile, BSplineCurve upperProfile,
        IBrepFaceLabel wallLabel, TorusFaceLabel lowerLabel, TorusFaceLabel upperLabel, double height, double distance, double tolerance)
    {
        var lower = Revolve(lowerProfile);
        var wall = Revolve(wallProfile);
        var upper = Revolve(upperProfile);
        var boundary = new SolidBoundary(tolerance);
        var bottomRim = boundary.AddRim(lower.CreateIsoCurveAtV(0), closed: true);
        var lowerRail = boundary.AddRim(wall.CreateIsoCurveAtV(0), closed: true);
        var upperRail = boundary.AddRim(wall.CreateIsoCurveAtV(1), closed: true);
        var topRim = boundary.AddRim(upper.CreateIsoCurveAtV(1), closed: true);
        AddBand(wall, lowerRail, upperRail, wallLabel);
        AddDisk(bottomRim, -distance, lowerLabel.MajorRadius, bottom: true);
        AddDisk(topRim, height + distance, upperLabel.MajorRadius, bottom: false);
        AddBand(lower, bottomRim, lowerRail, lowerLabel);
        AddBand(upper, upperRail, topRim, upperLabel);
        return boundary.Build();

        static BSplineSurface Revolve(BSplineCurve meridian) =>
            BSplineSurface.CreateRevolutionSector(meridian, Frame3d.Identity, new(0, 360));

        void AddBand(BSplineSurface surface, BrepEdgeId first, BrepEdgeId last, IBrepFaceLabel label)
        {
            var start = boundary.Start(first);
            var end = boundary.Start(last);
            var seam = boundary.AddSplineEdge(surface.CreateIsoCurveAtU(0), start, end);
            AddSweptFace(boundary, surface, new(start, start, first, null), new(end, end, last, null),
                seam, seam, label: label);
        }

        void AddDisk(BrepEdgeId rim, double level, double radius, bool bottom)
        {
            var origin = new Point3d(0, 0, level);
            var frame = bottom ? MakeFrame(origin, new(0, 1, 0), new(1, 0, 0)) : Frame3d.Identity.Translate(new(0, 0, level));
            var trim = ProjectCurve(boundary.GetSplineEdge(rim), frame);
            boundary.AddPlanarFace(new(origin, frame.XAxis, frame.YAxis), new(-radius, -radius, radius, radius),
                [[new BrepEdgeUse(rim, bottom, trim)]]);
        }
    }
}
