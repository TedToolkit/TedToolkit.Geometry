// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts sm_CreateConicSolid and the full-turn CreateCone and CreateCylinder in SmPrimitiveCreation.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Creates a capped circular cone, frustum, or equal-radius cylinder.</summary>
    /// <param name="frame">The base center and the frame whose Z axis points toward the top.</param>
    /// <param name="baseRadius">The finite nonnegative radius at the base. Zero places an apex at the base.</param>
    /// <param name="topRadius">The finite nonnegative radius at the top. Zero places an apex at the top.</param>
    /// <param name="height">The axial height in model units, greater than 1e-12.</param>
    /// <returns>A closed solid with one wall and a disk cap at each positive-radius end.</returns>
    /// <exception cref="ArgumentException">The frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The radii or height are invalid, or neither radius exceeds 1e-12.</exception>
    /// <exception cref="ArithmeticException">The geometry cannot be represented in double precision.</exception>
    public static Brep CreateCone(Frame3d frame, double baseRadius, double topRadius, double height)
    {
        ValidateFrame(frame);
        ValidateConeDimensions(baseRadius, topRadius, height);
        var surface = SurfaceOfRevolution3d.CreateCone(frame, baseRadius, topRadius, height).ToBSplineSurface();
        return CreateConicSolid(frame, surface, baseRadius, topRadius, height);
    }

    private static void ValidateConeDimensions(double baseRadius, double topRadius, double height)
    {
        RequireSolidDimension(height, nameof(height));
        if (!(baseRadius >= 0 && double.IsFinite(baseRadius)))
            throw new ArgumentOutOfRangeException(nameof(baseRadius));
        if (!(topRadius >= 0 && double.IsFinite(topRadius)) || Math.Max(baseRadius, topRadius) <= SolidEffectiveZero)
            throw new ArgumentOutOfRangeException(nameof(topRadius));
    }

    /// <summary>Creates a circular cylinder with a disk cap at each end.</summary>
    /// <param name="frame">The base center and the frame whose Z axis points toward the top.</param>
    /// <param name="radius">The radius in model units, greater than 1e-12.</param>
    /// <param name="height">The axial height in model units, greater than 1e-12.</param>
    /// <returns>A closed solid with a cylindrical wall and two disk caps.</returns>
    /// <exception cref="ArgumentException">The frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A dimension is nonfinite or at most 1e-12.</exception>
    /// <exception cref="ArithmeticException">The geometry cannot be represented in double precision.</exception>
    public static Brep CreateCylinder(Frame3d frame, double radius, double height)
    {
        ValidateFrame(frame);
        var surface = SurfaceOfRevolution3d.CreateBoundedCylinder(frame, radius, height).ToBSplineSurface();
        return CreateConicSolid(frame, surface, radius, radius, height);
    }

    private static Brep CreateConicSolid(Frame3d frame, BSplineSurface surface, double baseRadius, double topRadius, double height)
    {
        var (u0, u1) = surface.DomainU;
        var (v0, v1) = surface.DomainV;
        Point3d a = new(u0, v0, 0), b = new(u1, v0, 0), c = new(u1, v1, 0), d = new(u0, v1, 0);
        var boundary = new SolidBoundary();
        var topFrame = frame.Translate(frame.ZAxis.Scale(height));
        var (baseVertex, baseRim) = AddConicEnd(boundary, surface, v0, baseRadius);
        var (topVertex, topRim) = AddConicEnd(boundary, surface, v1, topRadius);
        var angularRange = new ParameterInterval(u0, u1);
        BrepTrim[] wallTrims =
        [
            baseRim is { } lower ? new(lower, null, false, new LineSegment3d(a, b).ToBSplineCurve().Reparameterize(angularRange))
                : new(null, baseVertex, false, new LineSegment3d(a, b)),
            new(boundary.LineUse(baseVertex, topVertex, b, c)),
            topRim is { } upper ? new(upper, null, true, new LineSegment3d(d, c).ToBSplineCurve().Reparameterize(angularRange))
                : new(null, topVertex, false, new LineSegment3d(c, d)),
            new(boundary.LineUse(topVertex, baseVertex, d, a))
        ];
        var halfAngle = Math.Atan2(topRadius - baseRadius, height);
        IBrepFaceLabel? label = baseRadius == topRadius
            ? new CylinderFaceLabel(frame, baseRadius)
            : Math.Abs(halfAngle) < Math.PI / 2 ? new ConeFaceLabel(frame, baseRadius, halfAngle) : null;
        boundary.AddTrimmedFace(surface, wallTrims, label);

        if (baseRim is { } bottom)
            AddConicCap(boundary, frame, baseRadius, bottom, bottom: true);
        if (topRim is { } top)
            AddConicCap(boundary, topFrame, topRadius, top, bottom: false);
        return boundary.Build();
    }

    private static (BrepVertexId Vertex, BrepEdgeId? Rim) AddConicEnd(
        SolidBoundary boundary, BSplineSurface surface, double v, double radius)
    {
        if (radius == 0)
            return (boundary.AddVertex(surface.Evaluate(surface.DomainU.Start, v)), null);

        var curve = surface.CreateIsoCurveAtV(v);
        if (curve.ControlPoints.IndexOfAnyExcept(curve.ControlPoints[0]) < 0)
            throw new ArithmeticException("A circular rim collapses at the available coordinate precision.");
        var rim = boundary.AddRim(curve, closed: true);
        return (boundary.Start(rim), rim);
    }

    private static void AddConicCap(SolidBoundary boundary, Frame3d frame, double radius, BrepEdgeId rim, bool bottom)
    {
        var capFrame = bottom ? MakeFrame(frame.Origin, frame.YAxis, frame.XAxis) : frame;
        var cap = CreatePlane(capFrame, new(-radius, -radius, radius, radius));
        var trim = new Circle3d(Frame3d.Identity, radius).ToBSplineCurve().Reparameterize(boundary.GetEdge(rim).Interval);
        if (bottom)
            trim = MapProfile(trim, SwapCoordinates);
        BrepEdgeUse[] loop = [new(rim, bottom, trim)];
        boundary.AddFace(cap, loop);
    }
}
