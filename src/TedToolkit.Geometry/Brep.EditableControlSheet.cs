// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts editable_sheet and face_spline_sheet in SolidCore's topology/brep/sheet.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Copies a face as a standalone spline sheet with an editable control net.</summary>
    /// <param name="face">The face in this snapshot to prepare for editing.</param>
    /// <returns>A sheet exposing both sides of the editable spline.</returns>
    /// <remarks>A planar face uses a Coons patch of its three or four edges. A spline face or
    /// a labeled cylinder, cone, sphere, torus or revolution uses its authored full spline rectangle.
    /// Topology IDs in the returned sheet index that sheet.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside the snapshot.</exception>
    /// <exception cref="NotSupportedException">The face has holes, incompatible trims or an unsupported support.</exception>
    /// <exception cref="ArithmeticException">The conversion cannot construct a consistent spline sheet.</exception>
    public Brep CreateEditableControlSheet(BrepFaceId face)
    {
        var source = RequireFaceForQuery(face);
        if (source.Loops.Length != 1)
            throw new NotSupportedException("An editable face requires one outer loop.");
        if (source.Plane is { } plane)
            return CreatePlanarControlSheet(source, plane);
        if (source.ProceduralBlend is not null || source.ProceduralSweep is not null ||
            (source.SurfaceLabel is not null && !HasEditableAnalyticForm(source)))
            throw new NotSupportedException("The face requires an authored spline or an exact analytic spline form.");

        if (source.SurfaceLabel is null && _faces.Length == 1 && _loops.Length == 1 && _regions.Length == 1 &&
            _shells is [var shell] && shell.WireEdges.IsEmpty && shell.Vertex is null)
        {
            _ = ReadSplineSheetSides();
            return this;
        }

        // The single-loop check above makes the existing face isolation copy the whole boundary.
        var isolated = UntrimFace(face);
        var spline = new BrepFace(source.NurbsForm, [new(0)], source.FirstSideIsReversed, modeledDomain: source.ModeledDomain,
            surfaceLabel: source.SurfaceLabel);
        var input = new Brep(isolated._vertices, isolated._edges, isolated._loops, [spline], isolated._shells, isolated._regions, Tolerance);
        // Keep the analytic kind through the natural-box check. Only the replacement
        // sheet becomes an authored spline; the input retains its literal trims.
        return input.ReplaceSplineSheetSurface(spline.NurbsForm, normalizeChart: false, allowAnalyticForm: true);
    }

    private static bool HasEditableAnalyticForm(BrepFace face) =>
        face.SurfaceLabel is CylinderFaceLabel or ConeFaceLabel or SphereFaceLabel or TorusFaceLabel or RevolutionFaceLabel;

    // Whole-box conversion makes fresh isocurves on a copy (sheet.rs::exact_form_sheet).
    // The UV image alone cannot tell whether a shared edge has been re-timed.
    // Compare the authored lift over the complete carrier clock before conversion.
    private void RequireControlSheetClocks(SplineSheetSide[] sides, BSplineSurface surface)
    {
        foreach (var side in sides)
        {
            // A single retimed edge changes both uses of a seam, even if
            // the opposite trim is still an ordinary polynomial line.
            if (side.Trim.Edge is not { } id || !sides.Any(other =>
                other.Trim.Edge == id && RequiresProof(other.Trim.ParameterCurve)))
                continue;

            var edge = GetEdge(id);
            var interval = edge.Interval;
            var trim = side.Trim.ParameterCurve;
            if (!interval.HasSameBounds(trim.DomainStart, trim.DomainEnd) || !(Tolerance > 0))
                throw new NotSupportedException("The UV trim must use the full carrier interval.");

            var spatial = BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, interval);
            var guide = Source(trim) is HomogeneousBSplineCurve2d rational
                ? (ICurve3d)rational.EmbeddedCurve
                : BrepCurveGeometry.ReadExactAffineSpline(trim, interval);
            // Exact endpoint ranges follow from the full, monotone side proof.
            // A divided interval hull can round a point past the active chart.
            // Compose before division on the original support and edge interval.
            var u = new RoundedInterval(Math.Min(side.Start.X, side.End.X), Math.Max(side.Start.X, side.End.X));
            var v = new RoundedInterval(Math.Min(side.Start.Y, side.End.Y), Math.Max(side.Start.Y, side.End.Y));
            if (spatial is null || guide is null || !interval.HasSameBounds(spatial.DomainStart, spatial.DomainEnd) ||
                !TrimPiecePolynomialBound.TryBound(spatial, interval, guide, interval, surface, u, v, out var gap) ||
                !(gap <= Tolerance))
                throw new NotSupportedException("The rational UV lift must follow the edge throughout its clock.");
        }

        static ICurve3d Source(ICurve3d curve) => curve is BoundedUvCurve bounded ? bounded.Source : curve;

        static bool RequiresProof(ICurve3d curve) => Source(curve) is HomogeneousBSplineCurve2d rational &&
            (rational.Degree != 1 || rational.ControlPoints.Length != 2 ||
             rational.ControlPoints[0].Weight != rational.ControlPoints[1].Weight);
    }

    private Brep CreatePlanarControlSheet(BrepFace face, PlanarSurface3d plane)
    {
        var loop = GetLoop(face.Loops[0]);
        if (loop.TrimCount is < 3 or > 4 || loop.Edges.Length != loop.TrimCount)
            throw new NotSupportedException("A planar editable face requires a three- or four-edge boundary.");
        var sides = new BSplineCurve[4];
        for (var i = 0; i < loop.Edges.Length; i++)
        {
            var use = loop.Edges[i];
            var curve = BrepCurveGeometry.ToBoundedSpline(GetEdge(use.Edge), 0);
            sides[i] = use.IsReversed ? curve.Reverse() : curve;
        }
        var triangle = loop.Edges.Length == 3;
        if (triangle)
        {
            var corner = sides[0].Evaluate(sides[0].DomainStart);
            sides[3] = new(1, [corner, corner], [0, 0, 1, 1]);
        }
        var form = BSplineSurface.CreateCoonsPatch(sides[0], sides[2].Reverse(), sides[3].Reverse(), sides[1], Tolerance);
        var normal = UnitDirection(plane.AxisU).Cross(UnitDirection(plane.AxisV));
        var domain = form.ActiveSurfaceBounds;
        for (var i = 1; i <= 5; i++)
            for (var j = 1; j <= 5; j++)
                CheckOrientation(i / 6d, j / 6d);

        // A reflex corner can fold outside the grid. Stay inside the chart because a
        // triangular patch collapses one side and has no regular normal on that side.
        const double inset = 1e-4;
        CheckOrientation(inset, inset);
        CheckOrientation(1 - inset, inset);
        CheckOrientation(inset, 1 - inset);
        CheckOrientation(1 - inset, 1 - inset);

        var sheet = triangle ? BrepPrimitives.CreateTriangularControlSheet(form) : BrepPrimitives.CreateRectangularSplineSheet(form, null);
        return sheet.WithTolerance(Tolerance);

        void CheckOrientation(double u, double v)
        {
            var (_, du, dv) = form.EvaluateWithDerivatives(domain.U.Evaluate(u), domain.V.Evaluate(v),
                SplineKnotSide.Left, SplineKnotSide.Left);
            if (!(UnitDirection(du).Cross(UnitDirection(dv)).Dot(normal) > 0))
                throw new NotSupportedException("The planar boundary folds its Coons patch.");
        }

        static Vector3d UnitDirection(Vector3d vector) => vector.TryNormalizeDirection(out var unit) ? unit : default;
    }
}

public static partial class BrepPrimitives
{
    internal static Brep CreateTriangularControlSheet(BSplineSurface surface)
    {
        var (u0, u1) = surface.DomainU;
        var (v0, v1) = surface.DomainV;
        var boundary = new SolidBoundary();
        var first = boundary.AddVertex(surface.Evaluate(u0, v0));
        var second = boundary.AddVertex(surface.Evaluate(u1, v0));
        var third = boundary.AddVertex(surface.Evaluate(u1, v1));
        var bottom = boundary.AddSplineEdge(surface.CreateIsoCurveAtV(v0), first, second);
        var right = boundary.AddSplineEdge(surface.CreateIsoCurveAtU(u1), second, third);
        var top = boundary.AddSplineEdge(surface.CreateIsoCurveAtV(v1).Reverse(), third, first);
        Point3d a = new(u0, v0, 0), b = new(u1, v0, 0), c = new(u1, v1, 0), d = new(u0, v1, 0);
        boundary.AddTrimmedFace(surface, [Trim(bottom, a, b), Trim(right, b, c), Trim(top, c, d),
            new(null, first, false, new LineSegment3d(d, a))], null);
        return boundary.Build(closed: false);

        BrepTrim Trim(BrepEdgeId edge, Point3d start, Point3d end) =>
            new(edge, null, false, new LineSegment3d(start, end).ToBSplineCurve().Reparameterize(boundary.GetEdge(edge).Interval));
    }
}
