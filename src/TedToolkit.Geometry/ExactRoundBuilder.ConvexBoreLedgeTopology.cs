// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed class BoreLedgeConvexEdit(Brep source, BrepEdgeId selected, BrepFaceId top, BrepFaceId bore,
        BoreLedgeEnd near, BoreLedgeEnd far, StraightRoundPatch patch, double limit)
    {
        internal ConvexBoreLedgeRound Result { get; private set; }

        internal BrepEdgeId[] EditedEdges => [selected, Result.BoreRail, Result.EndRib, new(Result.EndRib.Index + 1),
            Result.CliffArc, near.TopEdge, far.TopEdge, far.BoreEdge];

        internal Brep Assemble()
        {
            var boreRail = new BrepEdgeId(source.Edges.Length);
            var nearRib = new BrepEdgeId(boreRail.Index + 1);
            var farRib = new BrepEdgeId(boreRail.Index + 2);
            var cliffArc = new BrepEdgeId(boreRail.Index + 3);
            var pNear = new BrepVertexId(source.Vertices.Length);
            var qNear = new BrepVertexId(pNear.Index + 1);
            var qFar = new BrepVertexId(pNear.Index + 2);
            var pFar = far.Vertex;
            var roundId = new BrepFaceId(source.Faces.Length);
            var domain = patch.Surface.ActiveSurfaceBounds;
            var nearCut = patch.Surface.CreateIsoCurveAtU(domain.U.Min);
            var farCut = patch.Surface.CreateIsoCurveAtU(domain.U.Max);
            var vertices = new BrepVertex[source.Vertices.Length + 3];
            source.Vertices.CopyTo(vertices);
            vertices[pNear.Index] = NewVertex(nearCut.ControlPoints[0]);
            vertices[qNear.Index] = NewVertex(nearCut.ControlPoints[^1]);
            vertices[pFar.Index] = NewVertex(farCut.ControlPoints[0]);
            vertices[qFar.Index] = NewVertex(farCut.ControlPoints[^1]);

            var edges = new BrepEdge[source.Edges.Length + 4];
            source.Edges.CopyTo(edges);
            edges[selected.Index] = NewEdge(patch.Surface.CreateIsoCurveAtV(domain.V.Min), pNear, pFar);
            edges[boreRail.Index] = NewEdge(patch.Surface.CreateIsoCurveAtV(domain.V.Max), qNear, qFar);
            edges[nearRib.Index] = NewEdge(nearCut, pNear, qNear);
            edges[farRib.Index] = NewEdge(farCut, pFar, qFar);
            Restrict(near.TopEdge, near.Vertex, pNear);
            Restrict(far.TopEdge, far.Vertex, pFar);
            var farClock = Restrict(far.BoreEdge, far.Vertex, qFar);
            var wUv = ReadUv(BoreLedgeTrim(bore, selected).ParameterCurve.Evaluate(IntrinsicAt(selected, near.Vertex)));
            var qFarUv = ReadUv(BoreLedgeTrim(bore, far.BoreEdge).ParameterCurve.Evaluate(farClock));
            var qNearUv = new Point2d(qFarUv.X, wUv.Y);
            var boreSurface = source.GetFace(bore).Surface;
            if (qNearUv.X == wUv.X || wUv.Y == qFarUv.Y ||
                !BoreMatches(wUv, near.Vertex) || !BoreMatches(qNearUv, qNear) || !BoreMatches(qFarUv, qFar))
                throw new ArithmeticException("The retained bore clock does not cover the new rail and cliff arc.");
            var arcRange = new ParameterInterval(Math.Min(qNearUv.X, wUv.X), Math.Max(qNearUv.X, wUv.X));
            var carrier = boreSurface.CreateIsoCurveAtV(wUv.Y, arcRange);
            edges[cliffArc.Index] = NewEdge(wUv.X < qNearUv.X ? carrier : carrier.Reverse(), near.Vertex, qNear);

            var loops = new BrepLoop[source.Loops.Length + 1];
            source.Loops.CopyTo(loops);
            var changed = new Dictionary<BrepFaceId, BrepLoop>(4);
            var nearCap = near.TopNeighbor;
            var farCap = far.TopNeighbor;
            Rewrite(top, (trim, edge) => edge == selected
                ? [Planar(top, selected, !StartsAt(trim, edge, near.Vertex))] : [Shorten(trim, edge)]);
            Rewrite(bore, (trim, edge) => edge == selected
                ? StartsAt(trim, edge, near.Vertex)
                    ? [LinearUv(cliffArc, false, wUv, qNearUv), LinearUv(boreRail, false, qNearUv, qFarUv)]
                    : [LinearUv(boreRail, true, qNearUv, qFarUv), LinearUv(cliffArc, true, wUv, qNearUv)]
                : [Shorten(trim, edge)]);
            Rewrite(nearCap, (trim, edge) => edge == near.TopEdge
                ? StartsAt(trim, edge, near.Vertex)
                    ? [Planar(nearCap, cliffArc, false), Planar(nearCap, nearRib, true), Shorten(trim, edge)]
                    : [Shorten(trim, edge), Planar(nearCap, nearRib, false), Planar(nearCap, cliffArc, true)]
                : [trim]);
            Rewrite(farCap, (trim, edge) => edge == far.TopEdge
                ? StartsAt(trim, edge, far.Vertex)
                    ? [Planar(farCap, farRib, true), Shorten(trim, edge)]
                    : [Shorten(trim, edge), Planar(farCap, farRib, false)]
                : [Shorten(trim, edge)]);
            var nearA = domain.Min;
            var farA = new Point2d(domain.U.Max, domain.V.Min);
            var farB = domain.Max;
            var nearB = new Point2d(domain.U.Min, domain.V.Max);
            var roundLoop = new BrepLoopId(source.Loops.Length);
            loops[roundLoop.Index] = new BrepLoop([LinearUv(selected, false, nearA, farA), LinearUv(farRib, false, farA, farB),
                LinearUv(boreRail, true, nearB, farB), LinearUv(nearRib, true, nearA, nearB)]);

            var shells = source.Shells.ToArray();
            bool? materialSide = null, exteriorSide = null;
            for (var i = 0; i < shells.Length; ++i)
            {
                var shell = shells[i];
                var region = source.GetRegion(shell.Region);
                if (!shell.WireEdges.IsEmpty || shell.Vertex is not null || shell.Faces.Length != shell.AuthoredFaces.Length ||
                    !region.Shells.Contains(new BrepShellId(i)))
                    throw new InvalidOperationException("The ledge requires the two region-owned closed shell sides.");
                var side = ClosingSide(shell, top, selected, false);
                if (ClosingSide(shell, farCap, farRib, false) != side || ClosingSide(shell, bore, boreRail, true) != side ||
                    ClosingSide(shell, nearCap, nearRib, true) != side)
                    throw new InvalidOperationException("The new cylinder has incompatible shell incidences.");
                if (region.IsExterior)
                    exteriorSide = side;
                else if (!region.IsVoid)
                    materialSide = side;
                shells[i] = new(shell.Region, [.. shell.Faces, new BrepFaceUse(roundId, side)]);
            }
            if (materialSide is not { } primary || exteriorSide != !primary)
                throw new InvalidOperationException("The cylinder sides do not bound the held material and exterior.");

            var faces = new BrepFace[source.Faces.Length + 1];
            source.Faces.CopyTo(faces);
            faces[roundId.Index] = new(patch.Surface, [roundLoop], primary,
                surfaceLabel: new CylinderFaceLabel(patch.Cylinder.Frame, patch.Cylinder.Radius));
            var radial = new BrepEdgeUseReference[]?[edges.Length];
            for (var index = 0; index < source.Edges.Length; ++index)
            {
                if (index == selected.Index || source.GetAuthoredRadialUses(index) is not { } old)
                    continue;
                var edge = new BrepEdgeId(index);
                radial[index] = old.Select(use => changed.TryGetValue(use.Face, out var loop)
                    ? use with { TrimIndex = FindBoreLedgeTrim(loop, edge) } : use).ToArray();
            }

            Result = new(roundId, top, bore, near.BoreNeighbor, nearCap, near.BoreEdge, selected, boreRail, near.TopEdge, nearRib, cliffArc);
            return new Brep(vertices, edges, loops, faces, shells, source.Regions.ToArray(), radial, tolerance: source.Tolerance)
                .ReanchorAuthoredRadialUses(default);

            double Restrict(BrepEdgeId id, BrepVertexId at, BrepVertexId to)
            {
                var old = source.GetEdge(id);
                if (old.MassAttribute is not null || source.ClosestPointOnEdge(id, vertices[to.Index].Point, tolerance: 0) is not
                    { Distance: var distance, EdgeParameter: { } t } || distance > limit / 10 ||
                    !(old.Interval.Min < t && t < old.Interval.Max))
                    throw new ArithmeticException("A new contact misses its retained end edge.");
                var kept = old.StartVertex == at ? old with { StartVertex = to, Interval = new(t, old.Interval.Max) } :
                    old with { EndVertex = to, Interval = new(old.Interval.Min, t) };
                edges[id.Index] = kept.WithNativeCarrier(old.IsNativeBareLine, old.NativeLineBasis);
                return t;
            }

            double IntrinsicAt(BrepEdgeId id, BrepVertexId at)
            {
                var edge = source.GetEdge(id);
                return edge.StartVertex == at ? edge.Interval.Min : edge.Interval.Max;
            }

            bool StartsAt(BrepTrim trim, BrepEdgeId id, BrepVertexId at)
            {
                var edge = source.GetEdge(id);
                return (trim.IsReversed ? edge.EndVertex : edge.StartVertex) == at;
            }

            bool BoreMatches(Point2d uv, BrepVertexId vertex) => boreSurface.ActiveSurfaceBounds.Contains(uv) &&
                boreSurface.Evaluate(uv.X, uv.Y).OffsetFrom(vertices[vertex.Index].Point).Length <= limit / 10;

            void Rewrite(BrepFaceId face, Func<BrepTrim, BrepEdgeId, BrepTrim[]> replace)
            {
                var loopId = source.GetFace(face).Loops[0];
                var from = source.GetLoop(loopId);
                var to = new List<BrepTrim>(from.TrimCount + 2);
                for (var index = 0; index < from.TrimCount; ++index)
                {
                    var trim = from.GetTrim(index);
                    to.AddRange(replace(trim, trim.Edge!.Value));
                }
                loops[loopId.Index] = new(to.ToArray());
                changed.Add(face, loops[loopId.Index]);
            }

            BrepTrim Planar(BrepFaceId face, BrepEdgeId edge, bool reversed)
            {
                if (!AffineSurfaceChart.TryCreate(source.GetFace(face).Surface, out var chart) || edges[edge.Index].Curve is not BSplineCurve curve)
                    throw new ArithmeticException("The retained cap chart does not admit the generated edge.");
                var controls = curve.ControlPoints.ToArray().Select(point => EmbedUv(chart.ParametersOf(point))).ToArray();
                return new(edge, null, reversed, BSplineCurve.FromControlNet(curve.Degree, controls, curve.Knots, curve.Weights));
            }

            BrepTrim Shorten(BrepTrim trim, BrepEdgeId edge)
            {
                if (edge != near.TopEdge && edge != far.TopEdge && edge != far.BoreEdge)
                    return trim;
                var curve = trim.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : trim.ParameterCurve;
                return trim with { ParameterCurve = new BoundedUvCurve(curve, edges[edge.Index].Interval) };
            }

            BrepTrim LinearUv(BrepEdgeId id, bool reversed, Point2d a, Point2d b)
            {
                var clock = edges[id.Index].Interval;
                return new(id, null, reversed, new BSplineCurve2d(1, [a, b], [clock.Min, clock.Min, clock.Max, clock.Max]));
            }

            bool ClosingSide(BrepShell shell, BrepFaceId face, BrepEdgeId edge, bool reversed)
            {
                var edited = changed[face];
                var trim = edited.GetTrim(FindBoreLedgeTrim(edited, edge));
                var use = shell.Faces.ToArray().Single(held => held.Face == face);
                return !(reversed ^ trim.IsReversed ^ use.IsReversed);
            }

            BrepEdge NewEdge(BSplineCurve curve, BrepVertexId a, BrepVertexId b) =>
                new(curve, new(curve.DomainStart, curve.DomainEnd), a, b) { Tolerance = limit };

            BrepVertex NewVertex(Point3d point) => new(point) { Tolerance = limit / 10 };
        }

        private BrepTrim BoreLedgeTrim(BrepFaceId face, BrepEdgeId edge)
        {
            var loop = source.GetLoop(source.GetFace(face).Loops[0]);
            return loop.GetTrim(FindBoreLedgeTrim(loop, edge));
        }

        private static int FindBoreLedgeTrim(BrepLoop loop, BrepEdgeId edge) =>
            Enumerable.Range(0, loop.TrimCount).Single(index => loop.GetTrim(index).Edge == edge);

        private static Point2d ReadUv(Point3d point) => new(point.X, point.Y);
        private static Point3d EmbedUv(Point2d point) => new(point.X, point.Y, 0);
    }
}
