// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Builds the exact sphere-plane rims used by shelling in offset/offset_executive/p2.rs.

namespace TedToolkit.Geometry;

internal readonly record struct TangentSphericalWallSection(double SphereRadius, double BaseLevel, double BaseRadius,
    double RimLevel, double RimRadius);

public static partial class BrepPrimitives
{
    internal static Brep CreateSphericalCapCell(Frame3d frame, double radius, double level, double tolerance)
    {
        var boundary = new SolidBoundary(tolerance);
        var (rim, _) = AddSphereBand(boundary, frame, radius, level, radius, inward: false);
        AddConicCap(boundary, frame.Translate(frame.ZAxis.Scale(level)), rim.Radius, rim.Edge, bottom: true);
        return boundary.Build();
    }

    internal static Brep CreateOpenSphericalWall(Frame3d frame, double outerRadius, double innerRadius,
        double level, double tolerance)
    {
        var boundary = new SolidBoundary(tolerance);
        var (outer, _) = AddSphereBand(boundary, frame, outerRadius, level, outerRadius, inward: false);
        var (_, inner) = AddSphereBand(boundary, frame, innerRadius, level, innerRadius, inward: true);
        var cap = frame.Translate(frame.ZAxis.Scale(level));
        AddCylinderCap(boundary, cap, outer.Radius, CapTrim(outer), CapTrim(inner), outer.Edge, inner.Edge,
            fullTurn: true, bottom: true);
        return boundary.Build();

        BSplineCurve CapTrim(SphereRim rim) => new Circle3d(Frame3d.Identity, rim.Radius).ToBSplineCurve()
            .Reparameterize(boundary.GetEdge(rim.Edge).Interval);
    }

    internal static Brep CreateTangentSphericalOpeningWall(TangentSphericalWallSection source, double wall, double tolerance)
    {
        var outerHeight = source.RimLevel - source.BaseLevel;
        var slope = (source.RimRadius - source.BaseRadius) / outerHeight;
        var expectedBase = source.BaseRadius + wall * (slope - double.Hypot(1, slope));
        var chord = ReadCircularOpeningTransverse(source.SphereRadius, wall);
        var radialNormal = source.RimRadius / source.SphereRadius;
        var axialNormal = source.RimLevel / source.SphereRadius;
        var crossing = source.RimLevel - wall * axialNormal + chord * radialNormal;
        var innerTop = source.RimRadius - wall * radialNormal - chord * axialNormal;
        var innerLevel = source.BaseLevel + wall;
        if (!(expectedBase > tolerance && innerTop > tolerance && crossing - innerLevel > tolerance))
            throw new InvalidOperationException("The inward offset consumes the cavity below the spherical opening.");

        var boundary = new SolidBoundary(tolerance);
        var frame = Frame3d.Identity;
        var (outside, opening) = AddSphereBand(boundary, frame, source.SphereRadius, source.RimLevel, crossing, inward: false);
        var bottomFrame = frame.Translate(new(0, 0, source.BaseLevel));
        var innerFrame = frame.Translate(new(0, 0, innerLevel));
        var outer = AddAxialWallBand(boundary, bottomFrame, outerHeight, source.BaseRadius, source.RimRadius,
            0, Math.Tau, fullTurn: true, inner: false, sharedTop: outside.Edge);
        AddConicCap(boundary, bottomFrame, source.BaseRadius, outer.Bottom, bottom: true);
        var inner = AddAxialWallBand(boundary, innerFrame, crossing - innerLevel, expectedBase, innerTop, 0, Math.Tau,
            fullTurn: true, inner: true, sharedTop: opening.Edge);
        AddConicCap(boundary, innerFrame, expectedBase, inner.Bottom, bottom: false);
        return boundary.Build();
    }

    internal static double ReadCircularOpeningTransverse(double radius, double wall)
    {
        var fraction = wall / radius;
        return radius * Math.Sqrt(fraction * (2 - fraction));
    }

    internal static Brep CreateSphericalBandCell(Frame3d frame, double radius, double lower, double upper, double tolerance)
    {
        var boundary = new SolidBoundary(tolerance);
        var (bottom, top) = AddSphereBand(boundary, frame, radius, lower, upper, inward: false);
        AddConicCap(boundary, frame.Translate(frame.ZAxis.Scale(lower)), bottom.Radius, bottom.Edge, bottom: true);
        AddConicCap(boundary, frame.Translate(frame.ZAxis.Scale(upper)), top.Radius, top.Edge, bottom: false);
        return boundary.Build();
    }

    private readonly record struct SphereRim(BrepEdgeId Edge, double Radius);

    private static (SphereRim VMin, SphereRim VMax) AddSphereBand(SolidBoundary boundary, Frame3d frame,
        double radius, double bottom, double top, bool inward)
    {
        var from = Math.Asin(bottom / radius) * (180 / Math.PI);
        var to = Math.Asin(top / radius) * (180 / Math.PI);
        var surface = SurfaceOfRevolution3d.CreateSphere(frame, radius)
            .WithStepDomain(new Bounds2d(0, from, 360, to)).ToBSplineSurface();
        if (inward)
            surface = surface.ReverseV();
        var (u0, u1) = surface.DomainU;
        var (v0, v1) = surface.DomainV;
        var (a, edgeA, rimA) = AddEnd(v0, inward ? top : bottom);
        var (b, edgeB, rimB) = AddEnd(v1, inward ? bottom : top);
        var meridian = boundary.AddSplineEdge(surface.CreateIsoCurveAtU(u0), a, b);
        Point3d lowLeft = new(u0, v0, 0), lowRight = new(u1, v0, 0), highRight = new(u1, v1, 0), highLeft = new(u0, v1, 0);
        var u = new ParameterInterval(u0, u1);
        var v = new ParameterInterval(v0, v1);
        boundary.AddTrimmedFace(surface,
        [
            new(edgeA, edgeA is null ? a : null, false, ProfileLine(lowLeft, lowRight).Reparameterize(u)),
            new(meridian, null, false, ProfileLine(lowRight, highRight).Reparameterize(v)),
            new(edgeB, edgeB is null ? b : null, true, ProfileLine(highLeft, highRight).Reparameterize(u)),
            new(meridian, null, true, ProfileLine(lowLeft, highLeft).Reparameterize(v)),
        ], new SphereFaceLabel(frame, radius));
        return (rimA, rimB);

        (BrepVertexId Vertex, BrepEdgeId? Edge, SphereRim Rim) AddEnd(double parameter, double height)
        {
            if (Math.Abs(height) == radius)
                return (boundary.AddVertex(surface.Evaluate(u0, parameter)), null, default);
            var ratio = height / radius;
            var rimRadius = radius * Math.Sqrt((1 - ratio) * (1 + ratio));
            var rimFrame = frame.Translate(frame.ZAxis.Scale(height));
            var edge = boundary.AddRim(surface.CreateIsoCurveAtV(parameter), closed: true, new Circle3d(rimFrame, rimRadius));
            return (boundary.Start(edge), edge, new(edge, rimRadius));
        }
    }
}
