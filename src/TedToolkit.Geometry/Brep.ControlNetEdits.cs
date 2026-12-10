// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the whole-box sheet checks and edits of SolidCore's solidcore-ops/src/surface_cvs.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Gets the editable spline support of a one-face B-rep whose loop covers the spline's full rectangle.</summary>
    /// <returns>The authored spline in its original parameterization.</returns>
    /// <exception cref="NotSupportedException">The B-rep is outside the supported one-face spline scope.</exception>
    public BSplineSurface GetSplineSheetControlSurface() => ReadSplineSheetSides().Surface;

    /// <summary>Builds a sheet on a replacement spline, preserving the boundary incidence, edge IDs and trim order.</summary>
    /// <param name="surface">The replacement spline with the same active parameter rectangle.</param>
    /// <returns>A standalone sheet with both sides of its face exposed. Its edges and UV trims follow the replacement spline.</returns>
    /// <remarks>The new boundary uses the original model tolerance. Geometry-specific labels and mass attributes are recomputed by callers as needed.</remarks>
    /// <exception cref="ArgumentNullException">The spline is null.</exception>
    /// <exception cref="ArgumentException">The replacement has a different parameter rectangle.</exception>
    /// <exception cref="NotSupportedException">The B-rep is outside the supported one-face spline scope.</exception>
    /// <exception cref="ArithmeticException">The replacement collapses an edge or separates an identified seam or pole.</exception>
    public Brep WithSplineSheetControlSurface(BSplineSurface surface) => ReplaceSplineSheetSurface(surface, normalizeChart: false);

    /// <summary>Refits the editable polynomial spline of a one-face body on the unit square.</summary>
    /// <param name="degreeU">The target U degree.</param>
    /// <param name="degreeV">The target V degree.</param>
    /// <param name="spansU">The positive number of U knot spans.</param>
    /// <param name="spansV">The positive number of V knot spans.</param>
    /// <param name="maximumDeviation">The finite nonnegative upper limit in model units.</param>
    /// <param name="cancellationToken">Cancels sampling, fitting, and deviation certification.</param>
    /// <returns>The refitted standalone sheet when its certified deviation meets the requested limit, and the computed bound.</returns>
    /// <exception cref="NotSupportedException">The body does not have one supported editable face.</exception>
    /// <exception cref="ArgumentException">A tolerance, spline representation, degree or span count is invalid.</exception>
    /// <exception cref="ArithmeticException">The fit or boundary reconstruction cannot be represented.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public (Brep? Sheet, double DeviationBound) RebuildSplineSheet(int degreeU, int degreeV, int spansU, int spansV,
        double maximumDeviation, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!(maximumDeviation >= 0 && double.IsFinite(maximumDeviation)))
            throw new ArgumentOutOfRangeException(nameof(maximumDeviation));
        if (_faces.Length != 1)
            throw new NotSupportedException("A control sheet operation requires one face.");
        var editable = CreateEditableControlSheet(new(0));
        var source = editable.GetSplineSheetControlSurface();
        var (surface, bound) = source.RebuildUniform(degreeU, degreeV, spansU, spansV, cancellationToken);
        return (bound <= maximumDeviation ? editable.ReplaceSplineSheetSurface(surface, normalizeChart: true) : null, bound);
    }

    private Brep ReplaceSplineSheetSurface(BSplineSurface surface, bool normalizeChart)
    {
        ArgumentNullException.ThrowIfNull(surface);
        var (original, sides) = ReadSplineSheetSides();
        var sourceDomain = original.ActiveSurfaceBounds;
        if (!normalizeChart && surface.ActiveSurfaceBounds != sourceDomain)
            throw new ArgumentException("The replacement must use the original parameter rectangle.", nameof(surface));

        var vertices = new BrepVertex[_vertices.Length];
        var assignedVertices = new bool[_vertices.Length];
        var edges = new BrepEdge[_edges.Length];
        var trims = new BrepTrim[sides.Length];
        for (var i = 0; i < sides.Length; i++)
        {
            var (trim, start, end, _) = sides[i];
            var fixedU = sides[i].FixedU;
            if (normalizeChart)
            {
                start = NormalizeCorner(start);
                end = NormalizeCorner(end);
            }
            var section = fixedU ? surface.CreateIsoCurveAtU(start.X) : surface.CreateIsoCurveAtV(start.Y);
            var interval = new ParameterInterval(section.DomainStart, section.DomainEnd);
            var decreasing = fixedU ? start.Y > end.Y : start.X > end.X;
            if (decreasing)
                section = section.Reverse();
            var parameterCurve = new LineSegment3d(start, end).ToBSplineCurve().Reparameterize(interval);
            var first = section.Evaluate(interval.Min);
            var last = section.Evaluate(interval.Max);
            if (trim.SingularVertex is { } pole)
            {
                Assign(pole, first);
                var vertex = vertices[pole.Index];
                var gap = vertex.Tolerance;
                foreach (var point in section.ControlPoints)
                    gap = Math.Max(gap, point.OffsetFrom(vertex.Point).Length);
                if (gap > Tolerance)
                    throw new ArithmeticException("An edited pole no longer collapses to its vertex.");
                vertices[pole.Index] = vertex with { Tolerance = gap };
            }
            else if (trim.Edge is { } edge)
            {
                var previous = _edges[edge.Index];
                if (section.ControlPoints.IndexOfAnyExcept(section.ControlPoints[0]) < 0)
                    throw new ArithmeticException("The edited spline collapses a regular boundary edge.");
                if (edges[edge.Index].Curve is BSplineCurve other)
                {
                    if (!SameSection(section, other))
                    {
                        if (!other.TryBoundLiftGap(parameterCurve, surface, out var gap, interval, sufficientBound: Tolerance) || gap > Tolerance)
                            throw new ArithmeticException("The edited spline separates the sides of a shared seam edge.");
                        edges[edge.Index] = edges[edge.Index] with { Tolerance = Math.Max(edges[edge.Index].Tolerance, gap) };
                    }
                }
                else
                {
                    edges[edge.Index] = new(section, interval, previous.StartVertex, previous.EndVertex);
                }
                Assign(previous.StartVertex!.Value, first);
                Assign(previous.EndVertex!.Value, last);
            }
            trims[i] = trim with { ParameterCurve = parameterCurve };
        }

        var face = new BrepFace(surface, [new(0)], _faces[0].FirstSideIsReversed);
        return new(vertices, edges, [new(trims)], [face],
            [new(new(0), [new(new(0), false), new(new(0), true)])], [new(true, [new(0)])], Tolerance);

        void Assign(BrepVertexId id, Point3d point)
        {
            var index = id.Index;
            if (!assignedVertices[index])
            {
                vertices[index] = new(point);
                assignedVertices[index] = true;
                return;
            }
            var vertex = vertices[index];
            var gap = vertex.Point.OffsetFrom(point).Length;
            if (gap > Tolerance)
                throw new ArithmeticException("The edited boundaries no longer meet at a shared vertex.");
            vertices[index] = vertex with { Tolerance = Math.Max(vertex.Tolerance, gap) };
        }

        static bool SameSection(BSplineCurve first, BSplineCurve second) =>
            first.Degree == second.Degree && first.Knots.SequenceEqual(second.Knots) &&
            first.ControlPoints.SequenceEqual(second.ControlPoints) && first.Weights.SequenceEqual(second.Weights);

        Point3d NormalizeCorner(Point3d point) =>
            new(point.X == sourceDomain.Min.X ? 0 : 1, point.Y == sourceDomain.Min.Y ? 0 : 1, 0);
    }

    private (BSplineSurface Surface, SplineSheetSide[] Sides) ReadSplineSheetSides()
    {
        if (_faces is not [var face] || _loops.Length != 1)
            throw new NotSupportedException("An editable B-rep requires one face with a single boundary.");
        var sides = ReadSplineFaceSides(face);
        var usedEdges = new HashSet<BrepEdgeId>();
        var usedVertices = new HashSet<BrepVertexId>();
        foreach (var side in sides)
        {
            var trim = side.Trim;
            if (trim.Edge is { } edgeId)
            {
                var edge = GetEdge(edgeId);
                if (edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                    throw new NotSupportedException("A spline sheet boundary edge must have two vertex references.");
                usedEdges.Add(edgeId);
                usedVertices.Add(start);
                usedVertices.Add(end);
            }
            else if (trim.SingularVertex is { } vertex)
                usedVertices.Add(vertex);
            else
                throw new NotSupportedException("Each spline sheet trim requires an edge or a singular vertex.");
        }
        if (usedEdges.Count != _edges.Length || usedVertices.Count != _vertices.Length ||
            _shells.Any(shell => shell.Vertex is not null || !shell.WireEdges.IsEmpty))
            throw new NotSupportedException("The spline sheet has topology outside the edited boundary.");
        return (face.NurbsForm, sides);
    }

    private SplineSheetSide[] ReadSplineFaceSides(BrepFace face, bool allowAnalyticForm = false)
    {
        if (face.Loops.Length != 1 || face.Plane is not null ||
            face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
            face.SurfaceLabel is not null && (!allowAnalyticForm || !HasEditableAnalyticForm(face)))
            throw new NotSupportedException("An editable B-rep requires one face on an authored spline with a single boundary.");
        var surface = face.NurbsForm;
        var domain = surface.ActiveSurfaceBounds;
        var loop = GetLoop(face.Loops[0]);
        if (face.Surface.ActiveSurfaceBounds != domain || loop.TrimCount != 4)
            throw new NotSupportedException("The face must use all four sides of its full spline rectangle.");

        var sides = new SplineSheetSide[4];
        var mask = SurfaceBoundarySides.None;
        for (var i = 0; i < sides.Length; i++)
        {
            var trim = loop.GetTrim(i);
            var side = ReadSplineSheetSide(trim, domain);
            if ((mask & side.Side) != 0)
                throw new NotSupportedException("Each side of the full spline rectangle must have one trim.");
            mask |= side.Side;
            sides[i] = side;
        }
        for (var i = 0; i < sides.Length; i++)
            if (sides[i].TraversalEnd != sides[(i + 1) % sides.Length].TraversalStart)
                throw new NotSupportedException("The full spline boundary must be a connected UV loop.");
        return sides;
    }

    private static SplineSheetSide ReadSplineSheetSide(BrepTrim trim, Bounds2d domain)
    {
        if (trim.ParameterCurve is not { } curve)
            throw new NotSupportedException("The spline sheet requires authored polynomial UV trims.");
        var uv = ReadPolynomialSplineSheetTrim(curve, new(curve.DomainStart, curve.DomainEnd));
        var start = uv.Evaluate(uv.DomainStart);
        var end = uv.Evaluate(uv.DomainEnd);
        var fixedU = start.X == end.X && (start.X == domain.Min.X || start.X == domain.Max.X) &&
            Math.Min(start.Y, end.Y) == domain.Min.Y && Math.Max(start.Y, end.Y) == domain.Max.Y;
        var fixedV = start.Y == end.Y && (start.Y == domain.Min.Y || start.Y == domain.Max.Y) &&
            Math.Min(start.X, end.X) == domain.Min.X && Math.Max(start.X, end.X) == domain.Max.X;
        if (!fixedU && !fixedV)
            throw new NotSupportedException("Each trim must span one full side of the spline rectangle.");
        foreach (var point in uv.ControlPoints)
            if (point.Z != 0 || !domain.Contains(new Point2d(point.X, point.Y)) || (fixedU ? point.X != start.X : point.Y != start.Y))
                throw new NotSupportedException("The UV trim leaves its side of the spline rectangle.");
        var side = fixedU ? (start.X == domain.Min.X ? SurfaceBoundarySides.MinimumU : SurfaceBoundarySides.MaximumU) :
            (start.Y == domain.Min.Y ? SurfaceBoundarySides.MinimumV : SurfaceBoundarySides.MaximumV);
        return new(trim, start, end, side);
    }

    private static BSplineCurve ReadPolynomialSplineSheetTrim(ICurve3d curve, ParameterInterval interval)
    {
        if (curve is BoundedUvCurve bounded)
            return ReadPolynomialSplineSheetTrim(bounded.Source, interval);
        if (curve is NormalizedCurveSpan span)
        {
            var (source, window, reversed) = span.ReadSourceWindow();
            var from = window.Evaluate(reversed ? 1 - interval.Min : interval.Min);
            var to = window.Evaluate(reversed ? 1 - interval.Max : interval.Max);
            var part = ReadPolynomialSplineSheetTrim(source, new(from, to));
            return reversed ? part.Reverse() : part;
        }
        if (curve is not (LineSegment3d or BSplineCurve or BSplineCurve2d))
            throw new NotSupportedException("The spline sheet requires authored polynomial UV trims.");
        if (curve is BSplineCurve2d { Degree: 1, ControlPoints.Length: 2 } affine &&
            interval.HasSameBounds(affine.DomainStart, affine.DomainEnd))
        {
            // The bounded Cartesian conversion may retain explicit unit weights.
            // Lift the two authored polynomial UV controls directly in their held clock.
            var a = affine.ControlPoints[0];
            var b = affine.ControlPoints[1];
            return new(1, [new(a.X, a.Y, 0), new(b.X, b.Y, 0)], affine.Knots);
        }
        var spline = BrepCurveGeometry.ToBoundedSpline(curve, interval, 0);
        return spline.Weights.IsEmpty ? spline :
            throw new NotSupportedException("The spline sheet requires authored polynomial UV trims.");
    }

    private readonly record struct SplineSheetSide(BrepTrim Trim, Point3d Start, Point3d End, SurfaceBoundarySides Side)
    {
        internal bool FixedU => Side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MaximumU;
        internal Point3d TraversalStart => Trim.IsReversed ? End : Start;
        internal Point3d TraversalEnd => Trim.IsReversed ? Start : End;
    }
}
