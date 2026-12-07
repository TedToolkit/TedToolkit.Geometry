// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts periodic seam restoration after face coverage in SolidCore's topology/brep/p5.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryRestoreAngularSeam(BrepFace original, BSplineSurface joined, HashSet<BrepEdgeId> retainedEdges,
        CancellationToken cancellationToken)
    {
        var index = Array.FindIndex(_faces, face => ReferenceEquals(face.NurbsForm, joined));
        if (index < 0 || _faces[index].Loops.Length != 1)
            return null;
        var face = _faces[index];
        var swapped = joined.DegreeU == 1;
        var patch = swapped ? joined.SwapUV() : joined;
        var natural = swapped ? original.NurbsForm.SwapUV() : original.NurbsForm;
        var old = patch.ActiveSurfaceBounds;
        var target = new Bounds2d(natural.ActiveSurfaceBounds.U, old.V);
        var resolution = FaceUvRegion.ReadResolution(target);
        var loopId = face.Loops[0];
        var loop = GetLoop(loopId);
        var lo = natural.CreateIsoCurveAtV(target.V.Min);
        var hi = natural.CreateIsoCurveAtV(target.V.Max);
        var vertices = new List<BrepVertex>(_vertices);
        var edges = new List<BrepEdge>(_edges);
        var lowVertex = new BrepVertexId(vertices.Count);
        var highVertex = new BrepVertexId(vertices.Count + 1);
        vertices.Add(new(lo.Evaluate(target.U.Min)));
        vertices.Add(new(hi.Evaluate(target.U.Min)));
        var lower = new List<(double Start, BrepTrim Trim)>();
        var upper = new List<(double Start, BrepTrim Trim)>();
        BrepEdgeId? seam = null;
        var touched = new HashSet<BrepEdgeId>();
        var cuts = 0;
        for (var i = 0; i < loop.TrimCount; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var trim = loop.GetTrim(i);
            if (trim.Edge is not { } id || retainedEdges.Contains(id) || !IsAffineBooleanEdge(trim.ParameterCurve))
                return null;
            var curve = trim.ParameterCurve;
            var startUv = ReadUv(curve.Evaluate(curve.DomainStart));
            var endUv = ReadUv(curve.Evaluate(curve.DomainEnd));
            var radial = GetRadialEdgeUses(id);
            if (radial.Length == 2 && radial[0].Face.Index == index && radial[1].Face.Index == index &&
                Math.Abs(startUv.X - endUv.X) <= resolution)
            {
                if (seam.HasValue && seam.Value != id)
                    return null;
                seam = id;
                continue;
            }
            if (radial.Length != 1 || Math.Abs(startUv.Y - endUv.Y) > resolution ||
                Math.Abs(startUv.X - endUv.X) <= resolution || GetEdge(id) is not { StartVertex: { } start, EndVertex: { } end } edge)
                return null;
            var atLow = Math.Abs(startUv.Y - old.V.Min) <= resolution;
            if (!atLow && Math.Abs(startUv.Y - old.V.Max) > resolution)
                return null;
            var iso = atLow ? lo : hi;
            var v = atLow ? target.V.Min : target.V.Max;
            if (FindParameter(iso, GetVertex(start).Point) is not { } u0 || FindParameter(iso, GetVertex(end).Point) is not { } u1)
                return null;
            var direction = Math.Sign(endUv.X - startUv.X);
            if (direction * (u1 - u0) > resolution)
            {
                if (!WriteArc(id, edge, start, end, u0, u1, v, atLow, iso))
                    return null;
            }
            else
            {
                var cut = atLow ? lowVertex : highVertex;
                var (exit, enter) = direction > 0 ? (target.U.Max, target.U.Min) : (target.U.Min, target.U.Max);
                if (!WriteArc(id, edge, start, cut, u0, exit, v, atLow, iso) ||
                    !WriteArc(new(edges.Count), edge, cut, end, enter, u1, v, atLow, iso))
                    return null;
                cuts++;
            }
        }
        if (seam is not { } seamId || cuts != 2 || lower.Count < 2 || upper.Count < 2)
            return null;

        var seamEdge = GetEdge(seamId);
        if (seamEdge.MassAttribute.HasValue || seamEdge.CurveLabel is not null)
            return null;
        var seamLine = new LineSegment3d(vertices[lowVertex.Index].Point, vertices[highVertex.Index].Point);
        edges[seamId.Index] = seamEdge with
        {
            Curve = seamLine.ToBSplineCurve().Reparameterize(seamEdge.Interval), StartVertex = lowVertex, EndVertex = highVertex,
        };
        touched.Add(seamId);
        BrepTrim[] trims = [.. lower.OrderBy(arc => arc.Start).Select(arc => arc.Trim), SeamTrim(target.U.Max, false),
            .. upper.OrderByDescending(arc => arc.Start).Select(arc => arc.Trim), SeamTrim(target.U.Min, true)];
        if (swapped)
        {
            Array.Reverse(trims);
            for (var i = 0; i < trims.Length; i++)
                trims[i] = trims[i] with { IsReversed = !trims[i].IsReversed };
        }
        var loops = (BrepLoop[])_loops.Clone();
        loops[loopId.Index] = new(trims);
        var faces = (BrepFace[])_faces.Clone();
        faces[index] = new(original.NurbsForm, [loopId], face.FirstSideIsReversed, face.MassAttribute,
            swapped ? target.Transpose() : target, original.SurfaceLabel);
        var uses = _authoredRadialUses?.ToArray();
        if (uses is not null)
        {
            Array.Resize(ref uses, edges.Count);
            foreach (var id in touched)
                uses[id.Index] = null;
        }
        var result = new Brep(vertices.ToArray(), edges.ToArray(), loops, faces, _shells, _regions, uses, tolerance: Tolerance);
        return result.CheckTopology(cancellationToken).Length == 0 && result.CheckFaceSeams(new(index), cancellationToken: cancellationToken) == default
            ? result.RunToleranceGapPass(update: true, BrepToleranceScope.Body, cancellationToken, edgesToMeasure: touched).Body
            : null;

        Point2d ReadUv(Point3d uv) => swapped ? new(uv.Y, uv.X) : new(uv.X, uv.Y);
        Point3d WriteUv(double u, double v) => swapped ? new(v, u, 0) : new(u, v, 0);

        double? FindParameter(BSplineCurve iso, Point3d point)
        {
            var matches = iso.SolvePointInSpans(point, default, target.U);
            if (matches.Length != 1 || matches[0].Distance > Tolerance * .01 ||
                matches[0].Parameters.Min <= target.U.Min + resolution || matches[0].Parameters.Max >= target.U.Max - resolution)
                return null;
            return matches[0].Parameters.Min;
        }

        bool WriteArc(BrepEdgeId id, BrepEdge source, BrepVertexId start, BrepVertexId end, double u0, double u1, double v,
            bool atLow, BSplineCurve iso)
        {
            var interval = new ParameterInterval(Math.Min(u0, u1), Math.Max(u0, u1));
            var arc = iso.Extract(interval);
            var reversed = u1 < u0;
            var curve = reversed ? arc.Reverse() : arc;
            if (ReadRebuiltEdgeTolerance(curve, vertices[start.Index], vertices[end.Index], source.Tolerance) is not { } tolerance)
                return false;
            var edge = source with { Curve = curve, Interval = interval, StartVertex = start, EndVertex = end, Tolerance = tolerance };
            if (id.Index == edges.Count)
                edges.Add(edge);
            else
                edges[id.Index] = edge;
            touched.Add(id);
            var uv = new LineSegment3d(WriteUv(u0, v), WriteUv(u1, v)).ToBSplineCurve().Reparameterize(interval);
            (atLow ? lower : upper).Add((interval.Min, new(id, null, atLow == reversed, uv)));
            return true;
        }

        BrepTrim SeamTrim(double u, bool reverse) => new(seamId, null, reverse,
            new LineSegment3d(WriteUv(u, target.V.Min), WriteUv(u, target.V.Max)).ToBSplineCurve().Reparameterize(seamEdge.Interval));
    }
}
