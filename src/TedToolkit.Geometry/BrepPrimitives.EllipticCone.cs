// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts N_ConeEllipticEnds and SmPrimitiveCreation::CreateConeEllipticEnds in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Creates a ruled cone with independently tilted planar ends.</summary>
    /// <param name="frame">The base center and the frame whose Z axis connects the end centers.</param>
    /// <param name="baseRadius">The finite nonnegative radius at the base before tilting.</param>
    /// <param name="topRadius">The finite nonnegative radius at the top before tilting.</param>
    /// <param name="height">The axial distance between end centers, greater than 1e-12.</param>
    /// <param name="baseTiltDegrees">Angles whose tangents give the base plane's height slopes along local X and Y.</param>
    /// <param name="topTiltDegrees">Angles whose tangents give the top plane's height slopes along local X and Y.</param>
    /// <param name="capEnds">Whether to add both tilted end faces. A capped body requires two positive radii.</param>
    /// <returns>A conic solid with two cap faces or an open B-rep with one ruled face.</returns>
    /// <remarks>The end controls lie at the intersections of the original control rulings with the tilted planes.
    /// The rational weights follow the original circular control net.</remarks>
    /// <exception cref="ArgumentException">The frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A dimension or tilt is invalid.</exception>
    /// <exception cref="ArithmeticException">An end control, curve, or support cannot be represented.</exception>
    public static Brep CreateConeWithEllipticEnds(Frame3d frame, double baseRadius, double topRadius, double height,
        Vector2d baseTiltDegrees, Vector2d topTiltDegrees, bool capEnds = true)
    {
        ValidateFrame(frame);
        ValidateConeDimensions(baseRadius, topRadius, height);
        if (capEnds)
        {
            RequireSolidDimension(baseRadius, nameof(baseRadius));
            RequireSolidDimension(topRadius, nameof(topRadius));
        }
        var lowerSlope = TiltSlope(baseTiltDegrees, nameof(baseTiltDegrees));
        var upperSlope = TiltSlope(topTiltDegrees, nameof(topTiltDegrees));
        var circle = new Circle3d(Frame3d.Identity, 1).ToBSplineCurve();
        var points = new Point3d[2 * circle.ControlPoints.Length];
        var weights = new double[points.Length];
        var scale = Math.Max(Math.Max(baseRadius, topRadius), height);
        var basisRadius = baseRadius / scale;
        var radiusChange = (topRadius - baseRadius) / scale;
        var axialLength = height / scale;
        for (var i = 0; i < circle.ControlPoints.Length; i++)
        {
            var point = circle.ControlPoints[i];
            points[2 * i] = IntersectRuling(point, lowerSlope, 0, baseRadius);
            points[2 * i + 1] = IntersectRuling(point, upperSlope, height, topRadius);
            weights[2 * i] = weights[2 * i + 1] = circle.Weights[i];
        }

        var local = new BSplineSurface(2, 1, points, circle.Knots, [0, 0, 1, 1], weights);
        var placement = Transform3d.FromFrame(frame);
        var support = local.Transform(placement);
        var boundary = new SolidBoundary();
        var (lowerVertex, lowerEdge) = AddConicEnd(boundary, support, 0, baseRadius);
        var (upperVertex, upperEdge) = AddConicEnd(boundary, support, 1, topRadius);
        var seam = boundary.LineUse(lowerVertex, upperVertex, new(0, 0, 0), new(0, 1, 0)).Edge;
        AddSweptFace(boundary, support, new(lowerVertex, lowerVertex, lowerEdge, null),
            new(upperVertex, upperVertex, upperEdge, null), seam, seam, transpose: !capEnds);
        if (capEnds)
        {
            AddTiltedCap(boundary, local.CreateIsoCurveAtV(0), placement, lowerSlope, 0, lowerEdge!.Value, bottom: true);
            AddTiltedCap(boundary, local.CreateIsoCurveAtV(1), placement, upperSlope, height, upperEdge!.Value, bottom: false);
        }
        return boundary.Build(closed: capEnds);

        Point3d IntersectRuling(Point3d radial, Vector2d slope, double z, double radius)
        {
            if (radius == 0 || slope == default)
                return new(radial.X * radius, radial.Y * radius, z);
            var gradient = double.FusedMultiplyAdd(radial.X, slope.X, radial.Y * slope.Y);
            var denominator = double.FusedMultiplyAdd(-radiusChange, gradient, axialLength);
            if (denominator == 0)
                throw new ArithmeticException("The end plane is parallel to a cone control ruling.");
            var factor = double.FusedMultiplyAdd(basisRadius, gradient, z / scale) / denominator;
            var intersectedRadius = double.FusedMultiplyAdd(radiusChange, factor, basisRadius) * scale;
            var point = new Point3d(radial.X * intersectedRadius, radial.Y * intersectedRadius, height * factor);
            return point.IsFinite ? point : throw new ArithmeticException("A tilted end control exceeds the coordinate range.");
        }
    }

    private static Vector2d TiltSlope(Vector2d degrees, string name)
    {
        if (!double.IsFinite(degrees.X) || !double.IsFinite(degrees.Y))
            throw new ArgumentOutOfRangeException(name);
        if (Math.Abs(degrees.X) < 1e-8 && Math.Abs(degrees.Y) < 1e-8)
            return default;
        var x = double.TanPi(degrees.X % 180 / 180);
        var y = double.TanPi(degrees.Y % 180 / 180);
        if (!double.IsFinite(x) || !double.IsFinite(y))
            throw new ArgumentOutOfRangeException(name, "The end plane must have finite slopes.");
        return new(x, y);
    }

    private static void AddTiltedCap(SolidBoundary boundary, BSplineCurve rim, Transform3d placement, Vector2d slope,
        double height, BrepEdgeId edge, bool bottom)
    {
        var normal = new Vector3d(-slope.X, -slope.Y, 1);
        if (!normal.TryNormalizeDirection(out var unit))
            throw new ArithmeticException("The end plane normal exceeds the coordinate range.");
        var capFrame = Frame3d.FromPlane(unit.Scale(bottom ? -1 : 1), 0).Translate(new(0, 0, height));
        var trim = MapProfile(rim, point =>
        {
            var uv = capFrame.DropToPlane(point);
            return new(uv.X, uv.Y, 0);
        });
        var bounds = Bounds2d.Empty;
        foreach (var point in trim.ControlPoints)
            bounds = bounds.Include(new(point.X, point.Y));
        var cap = CreatePlane(capFrame, bounds).Transform(placement);
        BrepEdgeUse[] loop = [new(edge, bottom, trim)];
        boundary.AddFace(cap, loop);
    }
}
