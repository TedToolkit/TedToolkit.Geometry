// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the tangent-band and planar End assembly in blend/fillet_executive/p3.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? BuildNearFocalReplacement(NearFocalRoundPair pair, NearFocalUpperClosure terminal, double tolerance,
        CancellationToken token)
    {
        var lower = pair.LowerEnd.Section;
        var middle = pair.JointSection;
        var upper = terminal.Transition;
        var end = terminal.EndSection;
        var flat = pair.Plane.Form;
        var cylinder = pair.Cylinder.Form;
        var continuation = terminal.Form;

        var lowerOuter = new BrepVertexId(0);
        var lowerInner = new BrepVertexId(1);
        var middleOuter = new BrepVertexId(2);
        var middleInner = new BrepVertexId(3);
        var upperOuter = new BrepVertexId(4);
        var upperInner = new BrepVertexId(5);
        var terminalOuter = new BrepVertexId(6);
        var terminalInner = new BrepVertexId(7);
        var corner = new BrepVertexId(8);
        BrepVertex[] vertices =
        [
            Vertex(lower, true), Vertex(lower, false), Vertex(middle, true), Vertex(middle, false),
            Vertex(upper, true), Vertex(upper, false), Vertex(end, true), Vertex(end, false), GetVertex(pair.UpperEnd.Vertex),
        ];
        var edges = new List<BrepEdge>(12);
        var lowRib = Add(lower, lowerOuter, lowerInner);
        var midRib = Add(middle, middleOuter, middleInner);
        var upperRib = Add(upper, upperOuter, upperInner);
        var endRib = Add(end, terminalOuter, terminalInner);
        var flatOuter = Add(flat.CreateIsoCurveAtV(0), lowerOuter, middleOuter);
        var flatInner = Add(flat.CreateIsoCurveAtV(1), lowerInner, middleInner);
        var cylindricalOuter = Add(cylinder.CreateIsoCurveAtV(0), middleOuter, upperOuter);
        var cylindricalInner = Add(cylinder.CreateIsoCurveAtV(1), middleInner, upperInner);
        var continuationOuter = Add(continuation.CreateIsoCurveAtV(0), upperOuter, terminalOuter);
        var continuationInner = Add(continuation.CreateIsoCurveAtV(1), upperInner, terminalInner);
        var endOuter = Add(terminal.PlaneCut.Curve, corner, terminalOuter);
        var endInner = Add(terminal.PocketCut.Curve, corner, terminalInner);

        BrepEdgeUse[][] uses =
        [
            Band(flat, flatOuter, flatInner, lowRib, midRib),
            Band(cylinder, cylindricalOuter, cylindricalInner, midRib, upperRib),
            Band(continuation, continuationOuter, continuationInner, upperRib, endRib),
            [new(endInner, false, terminal.PocketCut.EndTrim), new(endRib, true, terminal.EndSectionTrim),
                new(endOuter, true, terminal.PlaneCut.EndTrim)],
        ];
        BrepFace[] faces =
        [
            new(flat, [new(0)]), new(cylinder, [new(1)]),
            new(continuation, [new(2)], firstSideIsReversed: false,
                modeledDomain: continuation.ActiveSurfaceBounds, surfaceLabel: terminal.Label),
            new(terminal.EndPlane, terminal.EndDomain, [new(3)]),
        ];
        var provisional = Sheet();
        for (var index = 0; index < faces.Length; index++)
        {
            token.ThrowIfCancellationRequested();
            var loop = new BrepLoopId(index);
            switch (provisional.GetFaceLoopUvOrientation(new(index), loop, token))
            {
                case BrepLoopOrientation.Counterclockwise:
                    break;
                case BrepLoopOrientation.Clockwise:
                    Array.Reverse(uses[index]);
                    for (var j = 0; j < uses[index].Length; j++)
                        uses[index][j] = uses[index][j] with { IsReversed = !uses[index][j].IsReversed };
                    faces[index] = faces[index].WithLoops([loop], firstSideIsReversed: true);
                    break;
                default:
                    return null;
            }
        }

        var replacement = Sheet();
        if (!replacement.IsOrientedSheet || replacement.CheckTopology(token).Length != 0 ||
            Enumerable.Range(0, replacement.Edges.Length).Count(i => replacement.GetRadialEdgeUses(new(i)).Length == 1) != 9)
            return null;
        for (var i = 0; i < faces.Length; i++)
            if (replacement.CheckFaceLoops(new(i), checkIntersections: true, token).Length != 0)
                return null;
        for (var i = 0; i < edges.Count; i++)
        {
            var edge = new BrepEdgeId(i);
            // This rail is the form's clamped V=1 row on its intrinsic U clock. Certify the
            // complete control cells directly instead of subdividing both spatial enclosures.
            if (!replacement.TryBoundEdgeTrimGap(edge, tolerance, out _, token, usePiecewiseSplineProof: edge == cylindricalInner))
                return null;
        }
        return replacement;

        BrepVertex Vertex(BSplineCurve curve, bool first) => new(curve.Evaluate(first ? curve.DomainStart : curve.DomainEnd))
        {
            Tolerance = tolerance,
        };

        BrepEdgeId Add(BSplineCurve curve, BrepVertexId first, BrepVertexId last)
        {
            var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            if (!(range.Length > 0) || curve.Evaluate(range.Min).OffsetFrom(vertices[first.Index].Point).Length > tolerance / 8 ||
                curve.Evaluate(range.Max).OffsetFrom(vertices[last.Index].Point).Length > tolerance / 8)
                throw new ArithmeticException("A focal-round edge does not reach its declared endpoints.");
            var id = new BrepEdgeId(edges.Count);
            edges.Add(new(curve, range, first, last) { Tolerance = tolerance });
            return id;
        }

        BrepEdgeUse[] Band(BSplineSurface surface, BrepEdgeId outer, BrepEdgeId inner, BrepEdgeId from, BrepEdgeId to)
        {
            var bounds = surface.ActiveSurfaceBounds;
            Point3d a = new(bounds.U.Min, bounds.V.Min, 0), b = new(bounds.U.Max, bounds.V.Min, 0);
            Point3d c = new(bounds.U.Max, bounds.V.Max, 0), d = new(bounds.U.Min, bounds.V.Max, 0);
            return [new(outer, false, Trim(outer, a, b)), new(to, false, Trim(to, b, c)),
                new(inner, true, Trim(inner, d, c)), new(from, true, Trim(from, a, d))];
        }

        ICurve3d Trim(BrepEdgeId id, Point3d from, Point3d to) => new LineSegment3d(from, to).ToBSplineCurve()
            .Reparameterize(edges[id.Index].Interval);

        Brep Sheet()
        {
            var loops = Array.ConvertAll(uses, row => new BrepLoop((BrepEdgeUse[])row.Clone()));
            var sides = new BrepFaceUse[faces.Length * 2];
            for (var i = 0; i < faces.Length; i++)
            {
                var reverse = faces[i].FirstSideIsReversed;
                sides[2 * i] = new(new(i), reverse);
                sides[2 * i + 1] = new(new(i), !reverse);
            }
            return new(vertices, edges.ToArray(), loops, (BrepFace[])faces.Clone(), [new(new(0), sides)], [new(true, [new(0)])], tolerance);
        }
    }
}
