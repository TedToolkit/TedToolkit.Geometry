// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the subtract material choice in boolean/merge/p4.rs to axial line sections.
// Public sequence: solidcore-ops/tests/measure.rs::a_thin_ring_measures_the_same_turned_off_its_axis.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    // A cylinder through a narrowing cone cuts one circle from the cap and another
    // from the wall. In the meridian the retained cell is a triangle. Keep those
    // distinct stations even if a parameter-space endpoint test would merge them.
    private Brep? TrySubtractAxialBore(Brep tool, double zone, CancellationToken cancellationToken)
    {
        if (_faces.Length is not (2 or 3) || tool._faces.Length != 3 ||
            _faces[0].SurfaceLabel is not ConeFaceLabel { HalfAngleRadians: < 0 } cone ||
            tool._faces[0].SurfaceLabel is not CylinderFaceLabel cylinder)
            return null;
        var axis = cone.Frame;
        var cutter = cylinder.Frame;
        if (axis.XAxis != cutter.XAxis || axis.YAxis != cutter.YAxis)
            return null;

        var bottom = cone.RadiusAtOrigin;
        var top = _faces.Length == 2 ? 0 : _faces[2].Surface.ActiveSurfaceBounds.Max.X;
        var radius = cylinder.Radius;
        var height = _faces[0].Surface.ActiveSurfaceBounds.V.Length;
        var reach = tool._faces[0].Surface.ActiveSurfaceBounds.V.Length;
        var start = cutter.Origin.GetSignedProjection(axis.Origin, axis.ZAxis);
        var width = bottom - radius;
        var taper = bottom - top;
        if (!(top >= 0 && width > zone && radius - top > zone && height > zone && radius > zone &&
            start < -zone && start + reach - height > zone) ||
            axis.Translate(axis.ZAxis.Scale(start)).Origin != cutter.Origin)
            return null;

        // Solve R(z) = r from the near end. Subtracting two stations measured
        // from the apex instead would spend the precision of the thin remainder.
        var station = width * height / taper;
        var scale = Math.Max(bottom, Math.Max(reach, Math.Max(height,
            Math.Max(axis.Origin.MaximumMagnitude, cutter.Origin.MaximumMagnitude))));
        var roundoff = scale * CertifiedGeometry.Gamma(128);
        if (!(roundoff <= zone / 16 && station > zone + roundoff && height - station > zone + roundoff &&
            width * height / double.Hypot(taper, height) > zone + roundoff &&
            Math.Abs(Math.FusedMultiplyAdd(-station / height, taper, width)) <= roundoff))
            return null;

        cancellationToken.ThrowIfCancellationRequested();
        try
        {
            if (!MatchesCompleteConic(BrepPrimitives.CreateCone(axis, bottom, top, height)) ||
                !tool.MatchesCompleteConic(BrepPrimitives.CreateCylinder(cutter, radius, reach)))
                return null;
            var result = BrepPrimitives.CreateAxialBoreBoundary(axis, bottom, radius, station, zone);
            if (result.IsManifoldSolid && result.CheckTopology(cancellationToken).Length == 0)
                return result;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or
            InvalidOperationException or NotSupportedException)
        {
            // Keep the ordinary intersection path for an unrepresentable circular section.
        }
        return null;
    }

    // Labels alone do not prove full circles, untouched cap domains or material
    // orientation. Compare the authored patches and complete directed boundaries.
    private bool MatchesCompleteConic(Brep support)
    {
        if (_faces.Length != support._faces.Length || _loops.Length != support._loops.Length ||
            _edges.Length != support._edges.Length || !_vertices.AsSpan().SequenceEqual(support._vertices) ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0) ||
            _vertices.Any(vertex => vertex.MassAttribute.HasValue || vertex.Tolerance != 0) ||
            ReadMaterialSides(this).Any(side => side is not { IsReversed: true }))
            return false;
        for (var i = 0; i < _faces.Length; i++)
        {
            var face = _faces[i];
            var expected = support._faces[i];
            if (face.MassAttribute.HasValue || face.Tolerance != 0 || face.ProceduralBlend is not null ||
                face.ProceduralSweep is not null || face.DraftedSurface is not null ||
                face.FirstSideIsReversed != expected.FirstSideIsReversed || !face.Loops.SequenceEqual(expected.Loops) ||
                !SameSplineChart(face.Surface, expected.Surface) || !SameSplineChart(face.NurbsForm, expected.NurbsForm))
                return false;
        }
        for (var i = 0; i < _edges.Length; i++)
        {
            var edge = _edges[i];
            var expected = support._edges[i];
            if (edge.MassAttribute.HasValue || edge.Tolerance != 0 || edge.Interval != expected.Interval ||
                edge.StartVertex != expected.StartVertex || edge.EndVertex != expected.EndVertex ||
                !SameCurve(edge.Curve, expected.Curve))
                return false;
        }
        for (var i = 0; i < _loops.Length; i++)
        {
            var loop = _loops[i];
            var expected = support._loops[i];
            if (loop.TrimCount != expected.TrimCount)
                return false;
            for (var j = 0; j < loop.TrimCount; j++)
            {
                var a = loop.GetTrim(j);
                var b = expected.GetTrim(j);
                if (a.Edge != b.Edge || a.SingularVertex != b.SingularVertex || a.IsReversed != b.IsReversed ||
                    !SameCurve(a.ParameterCurve, b.ParameterCurve))
                    return false;
            }
        }
        return true;

        static bool SameCurve(ICurve3d a, ICurve3d b) =>
            a is BSplineCurve x && b is BSplineCurve y
                ? x.Degree == y.Degree && x.Knots.SequenceEqual(y.Knots) &&
                    x.ControlPoints.SequenceEqual(y.ControlPoints) && x.Weights.SequenceEqual(y.Weights)
                : a is LineSegment3d first && b is LineSegment3d second && first == second;
    }
}

public static partial class BrepPrimitives
{
    internal static Brep CreateAxialBoreBoundary(Frame3d frame, double stockRadius, double boreRadius,
        double height, double tolerance)
    {
        var boundary = new SolidBoundary(tolerance);
        var outer = AddAxialWallBand(boundary, frame, height, stockRadius, boreRadius, 0, Math.Tau,
            fullTurn: true, inner: false, sharedTop: null);
        var inner = AddAxialWallBand(boundary, frame, height, boreRadius, boreRadius, 0, Math.Tau,
            fullTurn: true, inner: true, sharedTop: outer.Top);
        AddCylinderCap(boundary, frame, stockRadius, outer.Profile, inner.Profile, outer.Bottom, inner.Bottom,
            fullTurn: true, bottom: true);
        return boundary.Build();
    }
}
