// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts create_setback_patches in SolidCore's blend/blend_corner/setback.rs.

namespace TedToolkit.Geometry;

internal readonly record struct SetbackPatchBoundary(BrepEdgeId Section, BrepEdgeId StartSide, BrepEdgeId EndSide);

internal static class SetbackPatchTopology
{
    internal static Brep CreateSheet(SetbackFill fill, SetbackFillDefinition3d definition, double tolerance)
    {
        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        var loops = new List<BrepLoop>();
        var faces = new List<BrepFace>();
        Append(fill.Patches, definition, vertices, edges, loops, faces, tolerance);
        var uses = new BrepFaceUse[2 * faces.Count];
        for (var i = 0; i < faces.Count; i++)
        {
            uses[i] = new(new(i), false);
            uses[faces.Count + i] = new(new(i), true);
        }
        return new(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(),
            [new(new(0), uses)], [new(true, [new(0)])]);
    }

    internal static SetbackPatchBoundary[] Append(BSplineSurface[] patches, SetbackFillDefinition3d definition, List<BrepVertex> vertices,
        List<BrepEdge> edges, List<BrepLoop> loops, List<BrepFace> faces, double tolerance, double junctionZoneBudget = 0)
    {
        var n = patches.Length / 2;
        if (n < 3 || patches.Length != 2 * n)
            throw new ArgumentException("A setback fill needs one outside and one inside patch per round.", nameof(patches));
        var sections = new SetbackPatchBoundary[n];
        var firstHalf = new BrepEdgeId[n];
        var secondHalf = new BrepEdgeId[n];
        var spokes = new BrepEdgeId[n];
        var bases = new BrepVertexId[n];
        var firstVertex = vertices.Count;
        var firstLoop = loops.Count;
        var junctionZones = junctionZoneBudget > 0 ? new Dictionary<BrepVertexId, double>(n + 1) : null;
        var center = Vertex(patches[n].Evaluate(0, 0));
        junctionZones?.Add(center, 0);
        for (var i = 0; i < n; i++)
            bases[i] = Vertex(patches[i].Evaluate(1, 0));

        for (var i = 0; i < n; i++)
        {
            var next = (i + 1) % n;
            var outer = patches[i];
            var start = Vertex(outer.Evaluate(0, 0));
            var end = Vertex(outer.Evaluate(0, 1));
            var mid = Vertex(outer.Evaluate(1, .5));
            junctionZones?.Add(mid, 0);
            sections[i] = new(Edge(outer.CreateIsoCurveAtU(0), start, end),
                Edge(outer.CreateIsoCurveAtV(0), start, bases[i]), Edge(outer.CreateIsoCurveAtV(1), end, bases[next]));
            firstHalf[i] = Edge(outer.CreateIsoCurveAtU(1, new(0, .5)), bases[i], mid);
            secondHalf[i] = Edge(outer.CreateIsoCurveAtU(1, new(.5, 1)), mid, bases[next]);
            spokes[i] = Edge(patches[n + i].CreateIsoCurveAtV(0), center, mid);
        }

        for (var i = 0; i < n; i++)
        {
            var section = sections[i];
            Face(i,
                Use(section.StartSide, 0, 0, 1, 0),
                Use(firstHalf[i], 1, 0, 1, .5),
                Use(secondHalf[i], 1, .5, 1, 1),
                Use(section.EndSide, 0, 1, 1, 1, true),
                Use(section.Section, 0, 0, 0, 1, true));
        }
        for (var i = 0; i < n; i++)
        {
            var previous = (i + n - 1) % n;
            var inside = patches[n + i];
            if (!Matches(firstHalf[i], inside.CreateIsoCurveAtU(1).Reverse()) ||
                !Matches(secondHalf[previous], inside.CreateIsoCurveAtV(1)) ||
                !Matches(spokes[previous], inside.CreateIsoCurveAtU(0)))
                throw new ArithmeticException("The setback patch seam has incompatible boundary curves.");
            Face(n + i,
                Use(spokes[i], 0, 0, 1, 0),
                Use(firstHalf[i], 1, 1, 1, 0, true),
                Use(secondHalf[previous], 0, 1, 1, 1, true),
                Use(spokes[previous], 0, 0, 0, 1, true));
        }
        if (junctionZones is not null)
            CoverJunctionRoundoff(patches, vertices, edges, loops, firstVertex, firstLoop, junctionZones, junctionZoneBudget);
        return sections;

        bool Matches(BrepEdgeId edge, BSplineCurve curve) =>
            CurvesAgree((BSplineCurve)edges[edge.Index].Curve, curve, tolerance);

        BrepVertexId Vertex(Point3d point)
        {
            var id = new BrepVertexId(vertices.Count);
            vertices.Add(new(point));
            return id;
        }

        BrepEdgeId Edge(BSplineCurve curve, BrepVertexId start, BrepVertexId end)
        {
            var id = new BrepEdgeId(edges.Count);
            edges.Add(CreateEdge(curve, start, end));
            return id;
        }

        void Face(int patch, params BrepEdgeUse[] boundary)
        {
            faces.Add(new(patches[patch], [new(loops.Count)], false, surfaceLabel: new SetbackCornerFaceLabel(definition, patch)));
            loops.Add(new(boundary));
        }
    }

    private static void CoverJunctionRoundoff(BSplineSurface[] patches, List<BrepVertex> vertices, List<BrepEdge> edges,
        List<BrepLoop> loops, int firstVertex, int firstLoop, Dictionary<BrepVertexId, double> zones, double budget)
    {
        var extent = Bounds3d.Empty;
        for (var i = firstVertex; i < vertices.Count; i++)
        {
            var point = vertices[i].Point;
            if (!point.IsFinite)
                return;
            extent = extent.Include(point);
        }
        var span = Math.Max(((RoundedInterval)extent.Max.X).TightSubtract(extent.Min.X).Low,
            Math.Max(((RoundedInterval)extent.Max.Y).TightSubtract(extent.Min.Y).Low,
                ((RoundedInterval)extent.Max.Z).TightSubtract(extent.Min.Z).Low));
        if (!(span > 0 && double.IsFinite(span) && double.IsFinite(budget)))
            return;

        try
        {
            for (var i = 0; i < patches.Length; i++)
                foreach (var use in loops[firstLoop + i].Edges)
                {
                    var edge = edges[use.Edge.Index];
                    if (!Measure(edge.StartVertex, edge.Interval.Min, SplineKnotSide.Right, edge, use.ParameterCurve, patches[i]) ||
                        !Measure(edge.EndVertex, edge.Interval.Max, SplineKnotSide.Left, edge, use.ParameterCurve, patches[i]))
                        return;
                }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return;
        }

        // The center and the split-section midpoints only belong to the newly built patches.
        // Their stored zones are diameters. Apply every measured zone together after all witnesses pass.
        foreach (var (id, zone) in zones)
            if (zone > vertices[id.Index].Tolerance)
                vertices[id.Index] = vertices[id.Index] with { Tolerance = zone };

        bool Measure(BrepVertexId? endpoint, double parameter, SplineKnotSide side, BrepEdge edge, ICurve3d trim, BSplineSurface patch)
        {
            if (endpoint is not { } id || !zones.TryGetValue(id, out var current))
                return true;
            if (trim.DomainStart != edge.Interval.Min || trim.DomainEnd != edge.Interval.Max)
                return false;
            var vertex = vertices[id.Index].Point;
            var trimPoint = trim.Evaluate(parameter, side);
            var uv = new Point2d(trimPoint.X, trimPoint.Y);
            if (!patch.ActiveSurfaceBounds.Contains(uv) ||
                !TryBound(vertex, edge.Curve.Evaluate(parameter, side), out var spatial))
                return false;
            var held = patch.Evaluate(uv.X, uv.Y);
            if (!TryBound(vertex, held, out var lifted))
                return false;

            // Vertex validation may return a different point from the held lift, even with that UV as its seed.
            SurfacePointDrop foot;
            try
            {
                if (!patch.TryDropPoint(vertex, out foot, preferredParameters: uv))
                    return false;
            }
            catch (ArithmeticException)
            {
                // The validation fallback uses the held lift. The smaller construction budget
                // and the roundoff proof above also satisfy its endpoint limits.
                if (!(lifted <= budget / 16))
                    return false;
                foot = new(uv, held, lifted, false);
            }
            if (!TryBound(vertex, foot.Point, out var projected, foot.Distance))
                return false;

            var gap = Math.Max(Math.Max(spatial, lifted), projected);
            if (gap == 0)
                return true;
            var zone = ((RoundedInterval)gap).TightMultiply(2).TightMultiply(1.1).High;
            if (!(zone <= budget))
                return false;
            zones[id] = Math.Max(current, zone);
            return true;
        }

        bool TryBound(Point3d vertex, Point3d witness, out double gap, double reported = 0)
        {
            var scale = Math.Min(span, Math.Max(vertex.MaximumMagnitude, witness.MaximumMagnitude));
            var roundoff = ((RoundedInterval)scale).TightMultiply(CertifiedGeometry.Gamma(64)).Low;
            if (!CurveGapQueries.TryBoundPointDistance(vertex, witness, out gap) || !(reported >= 0 && double.IsFinite(reported)))
                return false;
            gap = Math.Max(gap, reported);
            return gap <= roundoff;
        }
    }

    internal static BrepEdgeUse Use(BrepEdgeId edge, double u0, double v0, double u1, double v1, bool reversed = false) =>
        new(edge, reversed, new LineSegment3d(new(u0, v0, 0), new(u1, v1, 0)));

    internal static BrepEdge CreateEdge(BSplineCurve curve, BrepVertexId start, BrepVertexId end)
    {
        // The new spatial edge and its face trims share a unit parameter interval.
        var interval = new ParameterInterval(0, 1);
        return new(curve.Reparameterize(interval), interval, start, end);
    }

    internal static bool CurvesAgree(BSplineCurve first, BSplineCurve second, double tolerance)
    {
        var degree = Math.Max(first.Degree, second.Degree);
        var common = new ParameterInterval(0, 1);
        var a = first.Reparameterize(common).ElevateDegree(degree);
        var b = second.Reparameterize(common).ElevateDegree(degree);
        return a.FitsSplineDeviation(b, tolerance);
    }
}
