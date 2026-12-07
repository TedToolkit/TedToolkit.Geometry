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
        List<BrepEdge> edges, List<BrepLoop> loops, List<BrepFace> faces, double tolerance)
    {
        var n = patches.Length / 2;
        if (n < 3 || patches.Length != 2 * n)
            throw new ArgumentException("A setback fill needs one outside and one inside patch per round.", nameof(patches));
        var sections = new SetbackPatchBoundary[n];
        var firstHalf = new BrepEdgeId[n];
        var secondHalf = new BrepEdgeId[n];
        var spokes = new BrepEdgeId[n];
        var bases = new BrepVertexId[n];
        var center = Vertex(patches[n].Evaluate(0, 0));
        for (var i = 0; i < n; i++)
            bases[i] = Vertex(patches[i].Evaluate(1, 0));

        for (var i = 0; i < n; i++)
        {
            var next = (i + 1) % n;
            var outer = patches[i];
            var start = Vertex(outer.Evaluate(0, 0));
            var end = Vertex(outer.Evaluate(0, 1));
            var mid = Vertex(outer.Evaluate(1, .5));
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
