// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the surface cover and seam repair in boolean/merge/p1.rs and topology/face/p1.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct PeriodicBandRim(BrepEdgeId Edge, bool Increases);

    private sealed record PeriodicBand(BSplineSurface Surface, bool Swapped, int ContactRow, PeriodicBandRim Bottom,
        PeriodicBandRim Top, BrepEdgeId Seam)
    {
        internal PeriodicBandRim FarRim => ContactRow == 0 ? Top : Bottom;
        internal PeriodicBandRim ContactRim => ContactRow == 0 ? Bottom : Top;
    }

    private Brep MergeContinuousBooleanBands(IEnumerable<BrepEdgeId> commonRims, IReadOnlyList<PeriodicBandDeparture>? departures,
        IReadOnlySet<BrepEdgeId>? retainedEdges, IReadOnlySet<BrepVertexId>? retainedVertices, CancellationToken cancellationToken,
        out Dictionary<BrepEdgeId, BrepEdgeId>? edgeMap, out Dictionary<BrepVertexId, BrepVertexId>? vertexMap,
        BrepBooleanTrace? provenance = null)
    {
        edgeMap = null;
        vertexMap = null;
        var faces = _faces.ToArray();
        var keep = Enumerable.Repeat(true, faces.Length).ToArray();
        var loops = _loops.ToList();
        var edges = _edges.ToList();
        var edited = new HashSet<BrepFaceId>();
        var removedRims = new HashSet<BrepEdgeId>();
        var joins = provenance is null ? null : new List<BrepPeriodicBandJoin>();
        var breaks = provenance is null || departures is null ? null : new List<BrepPeriodicSeamBreak>();
        foreach (var rimId in commonRims)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var rim = GetEdge(rimId);
            if (retainedEdges?.Contains(rimId) == true || rim.StartVertex is not { } vertex || rim.EndVertex != vertex ||
                rim.MassAttribute.HasValue || retainedVertices?.Contains(vertex) == true ||
                GetVertex(vertex).MassAttribute.HasValue)
                continue;
            var uses = GetRadialEdgeUses(rimId);
            if (uses.Length != 2 || uses[0].Face == uses[1].Face)
                continue;
            var (firstId, secondId) = uses[0].Face.Index < uses[1].Face.Index
                ? (uses[0].Face, uses[1].Face) : (uses[1].Face, uses[0].Face);
            var first = GetFace(firstId);
            var second = GetFace(secondId);
            if (edited.Contains(firstId) || edited.Contains(secondId) || first.MassAttribute != second.MassAttribute ||
                first.SurfaceLabel?.GetType() != second.SurfaceLabel?.GetType() ||
                ReadPeriodicBand(first, rimId) is not { } a || ReadPeriodicBand(second, rimId) is not { } b ||
                TryContinueBooleanBands(a, b) is not { } continued)
                continue;

            var (surface, bottom, bottomIncreases, top, topIncreases) = continued;
            var seamA = GetEdge(a.Seam);
            var seamB = GetEdge(b.Seam);
            if (retainedEdges is not null && (retainedEdges.Contains(a.Seam) || retainedEdges.Contains(b.Seam)) ||
                seamA.MassAttribute != seamB.MassAttribute || seamA.CurveLabel is not null || seamB.CurveLabel is not null)
                continue;
            var start = GetEdge(bottom).StartVertex!.Value;
            var end = GetEdge(top).StartVertex!.Value;
            var line = new LineSegment3d(GetVertex(start).Point, GetVertex(end).Point);
            var seam = new BrepEdge(line, new(0, 1), start, end)
            {
                Tolerance = Math.Max(Tolerance, Math.Max(seamA.Tolerance, seamB.Tolerance)),
                MassAttribute = seamA.MassAttribute,
            };
            var edgeId = new BrepEdgeId(edges.Count);
            var boundary = CreatePeriodicBandTrims(surface, a.Swapped, new(bottom, bottomIncreases), new(top, topIncreases), edgeId, seam.Interval);
            var face = new BrepFace(a.Swapped ? surface.SwapUV() : surface, [new(loops.Count)], first.FirstSideIsReversed,
                first.MassAttribute, surfaceLabel: first.SurfaceLabel);
            faces[firstId.Index] = face;
            keep[secondId.Index] = false;
            edited.Add(firstId);
            edited.Add(secondId);
            removedRims.Add(rimId);
            loops.Add(new(boundary));
            edges.Add(seam);
            if (joins is not null)
            {
                var lengthA = seamA.Curve.ApproximateLength(5, seamA.Interval);
                var lengthB = seamB.Curve.ApproximateLength(5, seamB.Interval);
                var (deletedId, survivorId) = lengthA <= lengthB ? (a.Seam, b.Seam) : (b.Seam, a.Seam);
                var deleted = GetEdge(deletedId);
                var far = deleted.StartVertex == vertex ? deleted.EndVertex!.Value : deleted.StartVertex!.Value;
                var rebuilt = departures?.Any(departure => departure.Rim == rimId) == true;
                var childKeepsFace = rebuilt && a.ContactRim.Increases != WalksRimBackward(rimId, firstId);
                joins.Add(new(
                    new(BrepProvenanceEditKind.Merge, secondId.Index, firstId.Index),
                    new(BrepProvenanceEditKind.Merge, deletedId.Index, survivorId.Index),
                    new(BrepProvenanceEditKind.Merge, vertex.Index, far.Index),
                    edgeId.Index, rebuilt ? b.Seam.Index : null, childKeepsFace, rimId.Index));
            }
        }
        if (edited.Count == 0 && departures is null)
            return this;
        var body = new Brep(_vertices, [.. edges], [.. loops], faces, _shells, _regions, tolerance: Tolerance);
        if (departures is not null)
            body = PreservePeriodicBandBreaks(body, departures, removedRims, cancellationToken, breaks);
        var result = edited.Count == 0 ? body : BrepStitcher.KeepFaces(body, keep, out edgeMap, out vertexMap);
        if (joins is not null)
        {
            var faceSources = Enumerable.Range(0, keep.Length).Where(i => keep[i]).ToArray();
            var seamSources = joins.ToDictionary(join => join.ResultSeam, join => join.Seam.Target);
            var edgeSources = (edgeMap is null ? Enumerable.Range(0, body._edges.Length)
                : edgeMap.OrderBy(pair => pair.Value.Index).Select(pair => pair.Key.Index))
                .Select(i => seamSources.GetValueOrDefault(i, i)).ToArray();
            var vertexSources = vertexMap is null ? Enumerable.Range(0, body._vertices.Length).ToArray()
                : vertexMap.OrderBy(pair => pair.Value.Index).Select(pair => pair.Key.Index).ToArray();
            provenance!.PeriodicCleanup = new(faceSources, edgeSources, vertexSources, joins, breaks ?? []);
        }
        return result;
    }

    private bool WalksRimBackward(BrepEdgeId rim, BrepFaceId face)
    {
        var use = GetRadialEdgeUses(rim).ToArray().Single(use => use.Face == face);
        var side = _shells[0].Faces.ToArray().Single(use => use.Face == face);
        var loop = GetLoop(GetFace(face).Loops[use.LoopIndex]);
        return loop.GetTrim(use.TrimIndex).IsReversed != side.IsReversed;
    }

    private BrepTrim[] CreatePeriodicBandTrims(BSplineSurface surface, bool swapped, PeriodicBandRim bottom,
        PeriodicBandRim top, BrepEdgeId seam, ParameterInterval seamInterval)
    {
        var bounds = surface.ActiveSurfaceBounds;
        BrepTrim[] trims =
        [
            RimTrim(bottom, bounds.V.Min, reversed: !bottom.Increases),
            new(seam, null, false, UvLine(bounds.U.Max, bounds.V.Min, bounds.U.Max, bounds.V.Max, seamInterval)),
            RimTrim(top, bounds.V.Max, reversed: top.Increases),
            new(seam, null, true, UvLine(bounds.U.Min, bounds.V.Min, bounds.U.Min, bounds.V.Max, seamInterval)),
        ];
        if (swapped)
        {
            // Exchanging the chart axes reverses its natural loop direction.
            Array.Reverse(trims);
            for (var i = 0; i < trims.Length; i++)
                trims[i] = trims[i] with { IsReversed = !trims[i].IsReversed };
        }
        return trims;

        BrepTrim RimTrim(PeriodicBandRim rim, double station, bool reversed) => new(rim.Edge, null, reversed,
            UvLine(rim.Increases ? bounds.U.Min : bounds.U.Max, station, rim.Increases ? bounds.U.Max : bounds.U.Min, station,
                GetEdge(rim.Edge).Interval));

        BSplineCurve UvLine(double u0, double v0, double u1, double v1, ParameterInterval range)
        {
            Point3d from = swapped ? new(v0, u0, 0) : new(u0, v0, 0);
            Point3d to = swapped ? new(v1, u1, 0) : new(u1, v1, 0);
            return new LineSegment3d(from, to).ToBSplineCurve().Reparameterize(range);
        }
    }

    private PeriodicBand? ReadPeriodicBand(BrepFace face, BrepEdgeId contact)
    {
        if (face.Loops.Length != 1 || face.ProceduralBlend is not null || face.ProceduralSweep is not null)
            return null;
        var loop = GetLoop(face.Loops[0]);
        if (loop.TrimCount != 4 || loop.Edges.Length != 4)
            return null;
        var surface = face.Surface;
        var swapped = surface.DegreeU == 1 && surface.ControlPointCountU == 2 && surface.DegreeV > 1;
        if (swapped)
            surface = surface.SwapUV();
        if (surface.DegreeV != 1 || surface.ControlPointCountV != 2 || surface.DegreeU <= 1)
            return null;

        var bounds = surface.ActiveSurfaceBounds;
        var epsilon = 1e-12 * Math.Max(1, Math.Max(bounds.Width, bounds.Height));
        var sides = new BrepEdgeUse?[4];
        foreach (var use in loop.Edges)
        {
            var trim = use.ParameterCurve;
            if (!IsAffineBooleanEdge(trim) &&
                (ReadBooleanSpline(trim, new(trim.DomainStart, trim.DomainEnd)) is not { } planar || !IsAffineBooleanEdge(planar)))
                return null;
            var from = ReadUv(trim.Evaluate(trim.DomainStart));
            var to = ReadUv(trim.Evaluate(trim.DomainEnd));
            var side = OnSide(0, bounds.V.Min, bounds.U) ? 0 : OnSide(0, bounds.V.Max, bounds.U) ? 2 :
                OnSide(1, bounds.U.Min, bounds.V) ? 3 : OnSide(1, bounds.U.Max, bounds.V) ? 1 : -1;
            if (side < 0 || sides[side].HasValue)
                return null;
            sides[side] = use;

            bool OnSide(int axis, double fixedParameter, ParameterInterval range)
            {
                var (a, b, c, d) = axis == 0 ? (from.U, to.U, from.V, to.V) : (from.V, to.V, from.U, to.U);
                return Near(c, fixedParameter) && Near(d, fixedParameter) &&
                    Near(Math.Min(a, b), range.Min) && Near(Math.Max(a, b), range.Max);
            }
        }
        var bottom = sides[0]!.Value;
        var top = sides[2]!.Value;
        var seam = sides[1]!.Value.Edge;
        if (sides[3]!.Value.Edge != seam || !IsAffineBooleanEdge(GetEdge(seam).Curve) ||
            (bottom.Edge != contact && top.Edge != contact))
            return null;
        var contactRow = bottom.Edge == contact ? 0 : 1;
        if (ReadRim(bottom, bounds.V.Min) is not { } lower || ReadRim(top, bounds.V.Max) is not { } upper)
            return null;
        return new(surface, swapped, contactRow, lower, upper, seam);

        PeriodicBandRim? ReadRim(BrepEdgeUse use, double station)
        {
            var edge = GetEdge(use.Edge);
            if (edge.StartVertex is null || edge.StartVertex != edge.EndVertex ||
                BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } spline)
                return null;
            var trim = use.ParameterCurve;
            var increases = ReadUv(trim.Evaluate(trim.DomainStart)).U < ReadUv(trim.Evaluate(trim.DomainEnd)).U;
            return surface.CreateIsoCurveAtV(station).FitsAlignedCurve(increases ? spline : spline.Reverse(), Tolerance)
                ? new(use.Edge, increases) : null;
        }

        bool Near(double a, double b) => Math.Abs(a - b) <= epsilon;
        (double U, double V) ReadUv(Point3d point) => swapped ? (point.Y, point.X) : (point.X, point.Y);
    }

    private (BSplineSurface Surface, BrepEdgeId Bottom, bool BottomIncreases, BrepEdgeId Top, bool TopIncreases)?
        TryContinueBooleanBands(PeriodicBand a, PeriodicBand b)
    {
        var first = a.Surface;
        var second = b.Surface;
        if (!HasAffineAxialWeights(first) || !HasAffineAxialWeights(second))
            return null;
        var u = first.ActiveSurfaceBounds.U;
        var oldV = first.ActiveSurfaceBounds.V;
        var otherV = second.ActiveSurfaceBounds.V;
        var limit = .1 * Tolerance;
        var firstFar = first.CreateIsoCurveAtV(oldV.Evaluate(1 - a.ContactRow));
        var firstRim = first.CreateIsoCurveAtV(oldV.Evaluate(a.ContactRow));
        var secondFar = second.CreateIsoCurveAtV(otherV.Evaluate(1 - b.ContactRow)).Reparameterize(u);
        var secondRim = second.CreateIsoCurveAtV(otherV.Evaluate(b.ContactRow)).Reparameterize(u);
        var reverse = !firstRim.FitsAlignedCurve(secondRim, limit);
        if (reverse)
        {
            secondRim = secondRim.Reverse();
            if (!firstRim.FitsAlignedCurve(secondRim, limit))
                return null;
            secondFar = secondFar.Reverse();
        }

        // Rephasing can introduce extra knots. Refine all four end rows before comparing their rulings.
        var rows = BSplineCurve.MakeCompatible([firstFar, firstRim, secondRim, secondFar], knotTolerance: 0);
        var bottomIsFirst = a.ContactRow == 1;
        var bottom = bottomIsFirst ? rows[0] : rows[3];
        var top = bottomIsFirst ? rows[3] : rows[0];
        var controls = new Point3d[2 * bottom.ControlPoints.Length];
        var weights = bottom.Weights.IsEmpty ? [] : new double[controls.Length];
        var length = 0d;
        var split = double.NaN;
        for (var i = 0; i < bottom.ControlPoints.Length; i++)
        {
            var index = 2 * i;
            controls[index] = bottom.ControlPoints[i];
            controls[index + 1] = top.ControlPoints[i];
            if (weights.Length != 0)
                weights[index] = weights[index + 1] = bottom.Weights[i];
            var axis = controls[index + 1].OffsetFrom(controls[index]);
            var width = axis.Length;
            if (width > length && axis.TryNormalizeDirection(out var direction))
            {
                length = width;
                split = rows[1].ControlPoints[i].OffsetFrom(controls[index]).Dot(direction) / length;
            }
        }
        if (!(split > 0 && split < 1))
            return null;
        var from = bottomIsFirst ? oldV.Min : oldV.Max - oldV.Length / (1 - split);
        var to = bottomIsFirst ? oldV.Min + oldV.Length / split : oldV.Max;
        if (!(from < to && double.IsFinite(to - from)))
            return null;
        var merged = new BSplineSurface(bottom.Degree, 1, controls, bottom.Knots, [from, from, to, to], weights);
        var junction = merged.CreateIsoCurveAtV(double.Lerp(from, to, split));
        if (!merged.CreateIsoCurveAtV(to).FitsAlignedCurve(top, limit) || !junction.FitsAlignedCurve(firstRim, limit) ||
            !junction.FitsAlignedCurve(secondRim, limit))
            return null;
        var otherRimIncreases = b.FarRim.Increases ^ reverse;
        return bottomIsFirst ? (merged, a.FarRim.Edge, a.FarRim.Increases, b.FarRim.Edge, otherRimIncreases)
            : (merged, b.FarRim.Edge, otherRimIncreases, a.FarRim.Edge, a.FarRim.Increases);

        static bool HasAffineAxialWeights(BSplineSurface surface)
        {
            var weights = surface.Weights;
            for (var i = 0; i < weights.Length; i += 2)
                if (weights[i] != weights[i + 1])
                    return false;
            return true;
        }
    }
}
