// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the one-face sheet and bounded face builders in topology/brep/sheet.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Builds a two-sided sheet bounded by the isocurves of a spline rectangle.</summary>
    /// <param name="surface">The spline support, including any part outside the modeled rectangle.</param>
    /// <param name="domain">The modeled rectangle, or null for the whole spline domain.</param>
    /// <param name="tolerance">The finite nonnegative model-space tolerance for coincident seams and collapsed sides.</param>
    /// <returns>A sheet with one face. Coincident opposite sides share a seam edge. A collapsed side uses a singular UV trim.</returns>
    /// <exception cref="ArgumentNullException">The spline is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance or modeled rectangle is invalid.</exception>
    /// <exception cref="NotSupportedException">The spline has a full interior knot break or the rectangle has no valid boundary.</exception>
    public static Brep CreateSurfaceSheet(BSplineSurface surface, Bounds2d? domain = null, double tolerance = Brep.DefaultTolerance)
    {
        ArgumentNullException.ThrowIfNull(surface);
        return CreateSurfaceSheetCore(surface, domain, null, tolerance, false, null, out _);
    }

    /// <summary>Builds a two-sided sheet over the modeled rectangle of an analytic spline form.</summary>
    /// <param name="form">The analytic definition and its exact spline parameterization.</param>
    /// <param name="tolerance">The finite nonnegative model-space tolerance for seams and collapsed sides.</param>
    /// <returns>A one-face sheet retaining the analytic label.</returns>
    /// <exception cref="ArgumentNullException">The form is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">The modeled spline has a full interior knot break or no valid boundary.</exception>
    public static Brep CreateSurfaceSheet(SurfaceSplineForm form, double tolerance = Brep.DefaultTolerance)
    {
        ArgumentNullException.ThrowIfNull(form);
        return CreateSurfaceSheetCore(form.Spline.Extract(form.ModeledDomain), null, form.Label, tolerance, false, null, out _);
    }

    // The order follows the positive boundary in parameter space.
    internal static ReadOnlySpan<SurfaceBoundarySides> SheetBoxSides =>
        [SurfaceBoundarySides.MinimumV, SurfaceBoundarySides.MaximumU, SurfaceBoundarySides.MaximumV, SurfaceBoundarySides.MinimumU];

    internal static Brep CreateSurfaceSheetCore(BSplineSurface surface, Bounds2d? domain, IBrepFaceLabel? label, double tolerance,
        bool firstSideIsReversed, BrepFaceMassAttribute? mass, out BrepEdgeId?[] sides)
    {
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (surface.HasInteriorBreaks)
            throw new NotSupportedException("A sheet requires a continuous spline chart. Extract each side of a full interior break first.");
        var bounds = domain ?? surface.ActiveSurfaceBounds;
        if (!(bounds.Width > 0 && bounds.Height > 0 && bounds.IsBounded && double.IsFinite(bounds.MaximumLength) &&
              surface.ActiveSurfaceBounds.Contains(bounds.Min) && surface.ActiveSurfaceBounds.Contains(bounds.Max)))
            throw new ArgumentOutOfRangeException(nameof(domain));
        Point2d[] corners = [bounds.Min, new(bounds.Max.X, bounds.Min.Y), bounds.Max, new(bounds.Min.X, bounds.Max.Y)];
        var positions = Array.ConvertAll(corners, p => surface.Evaluate(p.X, p.Y));
        var allowance = Math.Max(tolerance, 32 * (double.BitIncrement(1d) - 1) * positions.Max(p => p.MaximumMagnitude));
        var curves = new BSplineCurve[4];
        var pcurves = new BSplineCurve2d[4];
        var poles = new bool[4];
        int[] vertexGroups = [0, 1, 2, 3];
        for (var i = 0; i < 4; i++)
        {
            var alongU = i % 2 == 0;
            var start = corners[i < 2 ? i : (i + 1) % 4];
            var end = corners[i < 2 ? i + 1 : i];
            var interval = alongU ? bounds.U : bounds.V;
            curves[i] = alongU ? surface.CreateIsoCurveAtV(start.Y, interval) : surface.CreateIsoCurveAtU(start.X, interval);
            pcurves[i] = new(1, [start, end], [interval.Min, interval.Min, interval.Max, interval.Max]);
            poles[i] = surface.GetSideDiameter(SheetBoxSides[i], bounds).Upper <= allowance;
            if (poles[i])
                JoinVertices(i, (i + 1) % 4);
        }
        var closeU = !poles[1] && !poles[3] && MatchesSeam(SurfaceParameterAxis.U, 1, 3);
        var closeV = !poles[0] && !poles[2] && MatchesSeam(SurfaceParameterAxis.V, 0, 2);
        if (closeU)
        {
            JoinVertices(0, 1);
            JoinVertices(2, 3);
        }
        if (closeV)
        {
            JoinVertices(0, 3);
            JoinVertices(1, 2);
        }

        var vertices = new List<BrepVertex>(4);
        var ids = new BrepVertexId[4];
        for (var i = 0; i < 4; i++)
        {
            var representative = vertexGroups[i];
            if (representative != i)
            {
                ids[i] = ids[representative];
                continue;
            }
            var gap = 0d;
            for (var j = i + 1; j < 4; j++)
                if (vertexGroups[j] == i)
                    gap = Math.Max(gap, positions[j].OffsetFrom(positions[i]).Length);
            ids[i] = new(vertices.Count);
            vertices.Add(new(positions[i]) { Tolerance = gap <= tolerance ? 0 : gap });
        }

        var edges = new List<BrepEdge>(4);
        var trims = new BrepTrim[4];
        sides = new BrepEdgeId?[4];
        for (var i = 0; i < 4; i++)
        {
            if (poles[i])
            {
                trims[i] = new(null, ids[i], i >= 2, pcurves[i]);
                continue;
            }
            if (i == 3 && closeU)
                sides[i] = sides[1];
            else if (i == 2 && closeV)
                sides[i] = sides[0];
            else
            {
                var next = (i + 1) % 4;
                var spline = curves[i];
                sides[i] = new(edges.Count);
                edges.Add(new(spline, new(spline.DomainStart, spline.DomainEnd), ids[i < 2 ? i : next], ids[i < 2 ? next : i]));
            }
            trims[i] = new(sides[i], null, i >= 2, pcurves[i]);
        }
        if (edges.Count == 0)
            throw new NotSupportedException("The surface rectangle has no spatial boundary.");
        var face = new BrepFace(surface, [new(0)], firstSideIsReversed, mass, domain, label);
        var sheet = new Brep(vertices.ToArray(), edges.ToArray(), [new(trims)], [face],
            [new(new(0), [new(new(0), firstSideIsReversed), new(new(0), !firstSideIsReversed)])], [new(true, [new(0)])], tolerance);
        if (sheet.CheckTopology().Length != 0)
            throw new NotSupportedException("The rectangle could not be assembled as a valid sheet.");
        return sheet;

        bool MatchesSeam(SurfaceParameterAxis axis, int first, int opposite) => surface.IsClosed(axis, bounds, allowance) &&
            curves[first].TryBoundLiftGap(pcurves[opposite], surface, out var gap, resolution: allowance, sufficientBound: allowance) && gap <= allowance;

        void JoinVertices(int a, int b)
        {
            var lesser = Math.Min(vertexGroups[a], vertexGroups[b]);
            var greater = Math.Max(vertexGroups[a], vertexGroups[b]);
            for (var j = 0; j < vertexGroups.Length; j++)
                if (vertexGroups[j] == greater)
                    vertexGroups[j] = lesser;
        }
    }
}
