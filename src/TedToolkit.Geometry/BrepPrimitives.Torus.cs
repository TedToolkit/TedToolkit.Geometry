// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the full-turn SmPrimitiveCreation::CreateTorus in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Creates a full toroidal B-rep with one face and two shared seams.</summary>
    /// <param name="frame">The center, axis, and zero-angle directions of the torus.</param>
    /// <param name="majorRadius">The distance from the axis to the generating circle's center in model units.</param>
    /// <param name="minorRadius">The radius of the generating circle in model units.</param>
    /// <returns>The closed toroidal topology with the requested support.</returns>
    /// <remarks>Equal radii produce a horn torus with an axial singularity. A minor radius larger than the major
    /// radius produces a spindle torus. Both use the same topological seam representation as a ring torus.</remarks>
    /// <exception cref="ArgumentException">The frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A radius is nonfinite or at most 1e-12.</exception>
    /// <exception cref="ArithmeticException">A circular seam or the support cannot be represented in double precision.</exception>
    public static Brep CreateTorus(Frame3d frame, double majorRadius, double minorRadius)
    {
        ValidateFrame(frame);
        var surface = SurfaceOfRevolution3d.CreateTorus(frame, majorRadius, minorRadius).ToBSplineSurface();
        return CreateDoublyPeriodicBody(surface, new TorusFaceLabel(frame, majorRadius, minorRadius, 0));
    }

    internal static Brep CreateCircularRoundSheet(BSplineSurface surface, TorusFaceLabel? label)
    {
        var (u0, u1) = surface.DomainU;
        var (v0, v1) = surface.DomainV;
        var boundary = new SolidBoundary();
        var first = boundary.AddVertex(surface.Evaluate(u0, v0));
        var second = boundary.AddVertex(surface.Evaluate(u0, v1));
        var lower = boundary.AddSplineEdge(surface.CreateIsoCurveAtV(v0), first, first);
        var upper = boundary.AddSplineEdge(surface.CreateIsoCurveAtV(v1), second, second);
        var seam = boundary.AddSplineEdge(surface.CreateIsoCurveAtU(u0), first, second);
        Point3d a = new(u0, v0, 0), b = new(u1, v0, 0), c = new(u1, v1, 0), d = new(u0, v1, 0);
        BrepEdgeUse[] loop =
        [
            new(lower, false, RingIsoTrim(a, b, new(u0, u1))),
            new(seam, false, RingIsoTrim(b, c, new(v0, v1))),
            new(upper, true, RingIsoTrim(d, c, new(u0, u1))),
            new(seam, true, RingIsoTrim(a, d, new(v0, v1))),
        ];
        boundary.AddLabeledFace(surface, label, loop);
        return boundary.Build(closed: false);
    }

    internal static ICurve3d RingIsoTrim(Point3d first, Point3d last, ParameterInterval interval)
    {
        var segment = new LineSegment3d(first, last);
        return interval == new ParameterInterval(0, 1) ? segment : segment.ToBSplineCurve().Reparameterize(interval);
    }

    private static Brep CreateDoublyPeriodicBody(BSplineSurface surface, IBrepFaceLabel? label = null)
    {
        var u0 = surface.DomainU.Start;
        var v0 = surface.DomainV.Start;
        var uCurve = surface.CreateIsoCurveAtV(v0);
        var vCurve = surface.CreateIsoCurveAtU(u0);
        ValidateCircularEdge(uCurve);
        ValidateCircularEdge(vCurve);

        var boundary = new SolidBoundary();
        var vertex = boundary.AddVertex(surface.Evaluate(u0, v0));
        var alongU = boundary.AddSplineEdge(uCurve, vertex, vertex);
        var alongV = boundary.AddSplineEdge(vCurve, vertex, vertex);
        boundary.AddLabeledFace(surface, label, Brep.CreateDoublyPeriodicSeamUses(surface, alongU, alongV));
        return boundary.Build();
    }

    private static void ValidateCircularEdge(BSplineCurve curve)
    {
        var start = curve.Evaluate(curve.DomainStart);
        var quarter = curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, .25));
        var half = curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, .5));
        if (!quarter.OffsetFrom(start).TryNormalizeDirection(out var first) ||
            !half.OffsetFrom(start).TryNormalizeDirection(out var second) || !first.Cross(second).TryUnitize(out _))
            throw new ArithmeticException("A circular edge collapses at the available coordinate precision.");
    }
}
