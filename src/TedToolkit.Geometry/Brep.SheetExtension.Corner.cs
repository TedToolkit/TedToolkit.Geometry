// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts query/edge_turn.rs::past_corner and kernel-solidcore/src/surface_extend.rs::
// each_other, ends_run_free, cut_where_met, sewn_at_corner and closes_corner for flat strips.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Continues the two end edges of adjacent strips until their planes meet.</summary>
    /// <param name="ends">One free end edge on each strip, sharing the base corner.</param>
    /// <param name="continuation">Natural, tangent or curvature continuation. Each keeps the plane on itself.</param>
    /// <param name="cancellationToken">Cancels selection, cutting and result validation.</param>
    /// <returns>A sewn sheet with the same face order. The common edge reaches the nearer top.
    /// Any remaining length of the intersection bounds the taller strip alone.</returns>
    /// <remarks>The supported sheet has a planar base with a single outer trim and two strips
    /// attached to perpendicular sides at one corner. A third strip may attach at the opposite end, including
    /// along a previously sewn joint. Both strips must meet in front of their selected ends and
    /// within four times their combined bounding-box diagonal. An extension along or across an
    /// incident face is refused. The two continued faces keep their original plane charts.
    /// Other sheet components keep their own edges, even along a newly extended boundary.</remarks>
    /// <exception cref="ArgumentException">The selection does not pick two distinct free ends at one corner.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A topology ID or mode is invalid.</exception>
    /// <exception cref="NotSupportedException">The supports, corner or meeting are outside the supported case.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public Brep ExtendSheetCorner(ReadOnlySpan<BrepEdgeId> ends,
        CertifiedSurfaceContinuation continuation = CertifiedSurfaceContinuation.Natural, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (continuation is not (CertifiedSurfaceContinuation.Natural or CertifiedSurfaceContinuation.Tangent or CertifiedSurfaceContinuation.Curvature))
            throw new ArgumentOutOfRangeException(nameof(continuation));
        if (ends.Length != 2 || ends[0] == ends[1])
            throw new ArgumentException("Pick exactly two different end edges.", nameof(ends));
        RequireEdgeForQuery(ends[0]);
        RequireEdgeForQuery(ends[1]);
        var first = ReadIncidentSheetFaces(ends[0]);
        var second = ReadIncidentSheetFaces(ends[1]);
        if (first.Count != 1 || second.Count != 1 || first[0] == second[0])
            throw new ArgumentException("Pick one boundary edge on each of two different faces.", nameof(ends));
        var a = GetEdge(ends[0]);
        var b = GetEdge(ends[1]);
        var shared = a.StartVertex == b.StartVertex || a.StartVertex == b.EndVertex ? a.StartVertex :
            a.EndVertex == b.StartVertex || a.EndVertex == b.EndVertex ? a.EndVertex : null;
        if (shared is not { } corner)
            throw new ArgumentException("The end edges must meet at the same corner.", nameof(ends));
        if (GetFaceEdgeIds(first[0]).Intersect(GetFaceEdgeIds(second[0])).Any())
            throw new NotSupportedException("The selected faces already meet.");
        if (_faces.Length > 4 || _faces.Length == 4 && !IsSheet)
            return ExtendSeparateSheetCorner(ends, first[0], second[0], continuation, cancellationToken);
        if (!IsSheet || _faces.Length < 3 || !(Tolerance > 0))
            throw new NotSupportedException("The corner requires two strips attached to a planar base.");

        var count = _faces.Length;
        var floor = count == 3 ? new BrepFaceId(3 - first[0].Index - second[0].Index) :
            FindCornerBase(first[0], second[0], corner);
        var panels = new PlanarTrimUse[count][];
        var planes = new PlanarSurface3d[count];
        for (var i = 0; i < count; i++)
        {
            var face = _faces[i];
            planes[i] = face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface)
                ?? throw new NotSupportedException("Every corner face requires an affine plane.");
            if (face.Loops.Length != 1)
                throw new NotSupportedException("Each panel must have one outer loop.");
            var loop = GetLoop(face.Loops[0]);
            // surface_extend.rs::each_other grows only the selected pair. The
            // opposite boundary of their base can be trimmed independently.
            if (i == floor.Index)
            {
                if (loop.TrimCount < 4 || loop.Edges.Length != loop.TrimCount ||
                    _edges.Length != loop.TrimCount + 3 * (count - 1) || _vertices.Length != loop.TrimCount + 2 * (count - 1))
                    throw new NotSupportedException("The two strips must attach to a single planar outline.");
                foreach (var use in loop.Edges)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var edge = GetEdge(use.Edge);
                    if (edge.StartVertex is not { } fromVertex || edge.EndVertex is not { } toVertex ||
                        GetVertex(fromVertex).Point.OffsetFrom(GetVertex(toVertex).Point).Length <= 10 * Tolerance)
                        throw new NotSupportedException("The base outline requires distinct corners.");
                }
                continue;
            }
            if (loop.TrimCount < 4 || loop.TrimCount > count + 1 || loop.Edges.Length != loop.TrimCount)
                throw new NotSupportedException("A strip may have one split at a previous meeting.");
            var ring = panels[i] = new PlanarTrimUse[loop.TrimCount];
            for (var j = 0; j < ring.Length; j++)
            {
                var use = loop.Edges[j];
                var edge = GetEdge(use.Edge);
                if (!IsStraightTrim(edge) || edge.StartVertex is null || edge.EndVertex is null)
                    throw new NotSupportedException("The corner needs straight sides with endpoint vertices.");
                ring[j] = new(use.Edge, edge, use.IsReversed, use.ParameterCurve);
            }
            for (var j = 0; j < ring.Length; j++)
            {
                if (ring[j].Point(true).OffsetFrom(ring[j].Point(false)).Length <= 10 * Tolerance)
                    throw new NotSupportedException("A strip has a collapsed side.");
            }
        }

        var x = ReadStrip(first[0], ends[0]);
        var y = ReadStrip(second[0], ends[1]);
        if (Math.Abs(x.Grow.Dot(y.Grow)) > 1e-9)
            throw new NotSupportedException("The two base sides must meet at a right angle.");
        var origin = GetVertex(corner).Point;
        if (count == 4)
            CheckThirdStrip(x, y);
        RequireFreeRun(x, y);
        RequireFreeRun(y, x);

        // On planes the cutting trace is a line through the corner. Its forward
        // branch must cross each full width beyond the end, including the part
        // cutting the taller strip past the shorter one's far edge.
        if (!x.Normal.Cross(y.Normal).TryNormalizeDirection(out var line))
            throw new NotSupportedException("Parallel strips have no unique meeting line.");
        if (line.Dot(x.Across) < 0)
            line = line.Scale(-1);
        var gap = 10 * Tolerance;
        var dx = Reach(x);
        var dy = Reach(y);
        var box = Bounds3d.Empty;
        foreach (var id in new[] { x.Face, y.Face })
            foreach (var use in panels[id.Index])
                box = box.Include(use.Point(false));
        var size = Math.Max(box.Size.Length, 1e-6);
        if (!new[] { .0625, .125, .25, .5, 1, 2, 4 }.Any(k => size * k <= 1e6 && Math.Max(dx, dy) <= size * k))
            throw new NotSupportedException("The two strips do not meet within the supported reach.");

        var tx = x.Width / line.Dot(x.Across);
        var ty = y.Width / line.Dot(y.Across);
        var close = Math.Abs(tx - ty) <= gap;
        var joint = origin.Along(line, Math.Min(tx, ty));
        Grow(x, close ? joint : origin.Along(line, tx), !close && tx > ty);
        Grow(y, close ? joint : origin.Along(line, ty), !close && ty > tx);

        var parts = new List<SheetSideContinuationPart>(count);
        for (var i = 0; i < count; i++)
        {
            if (i != x.Face.Index && i != y.Face.Index)
            {
                // Keep the original charts. Each part represents one face so
                // sewing can track its edge IDs, including the previous joint.
                var keep = new bool[count];
                keep[i] = true;
                var kept = BrepStitcher.KeepFaces(this, keep, out var map, out _, keepWires: false);
                parts.Add(new(new(i), kept, map));
                continue;
            }
            var face = BuildPlanarTrimExtension(_faces[i], planes[i], Math.Max(dx, dy), [panels[i]], cancellationToken);
            parts.Add(new(new(i), face.Body, face.Edges.ToDictionary(e => e.Source, e => e.Result)));
        }
        var stitched = SewContinuedSheetSide(parts, cancellationToken).Body
            ?? throw new NotSupportedException("The corner did not sew into a sheet.");
        var seam = stitched.GetFaceEdgeIds(x.Face).Intersect(stitched.GetFaceEdgeIds(y.Face)).ToArray();
        if (seam.Length != 1 || stitched.Edges.Length != _edges.Length - (close ? 1 : 0) ||
            stitched.Vertices.Length != _vertices.Length - (close ? 1 : 0) ||
            !stitched.IsOrientedSheet || stitched.CheckTopology(cancellationToken).Length != 0)
            throw new NotSupportedException("The extended strips did not close one joint.");
        var (start, end) = stitched.ReadSheetEdgeEnds(seam[0]);
        if (!(Coincident(start, origin) && Coincident(end, joint) || Coincident(end, origin) && Coincident(start, joint)))
            throw new NotSupportedException("The sewn line does not span the common part of the continuations.");
        return stitched;

        bool Coincident(Point3d p, Point3d q) => p.OffsetFrom(q).Length <= gap;

        SheetCornerStrip ReadStrip(BrepFaceId face, BrepEdgeId picked)
        {
            var ring = panels[face.Index];
            var j = Array.FindIndex(ring, use => use.Source == picked);
            var reverse = ring[j].Vertex(true) == corner;
            var seam = ring[(j + (reverse ? 1 : ring.Length - 1)) % ring.Length];
            var top = ring[(j + (reverse ? ring.Length - 1 : 1)) % ring.Length];
            if (seam.Source is not { } join || !ReadIncidentSheetFaces(join).Contains(floor) ||
                top.Source is not { } far || !IsLaminaEdge(far) ||
                Math.Abs(ring[j].Direction(false).Dot(seam.Direction(false))) > 1e-9 ||
                seam.Direction(false).Dot(top.Direction(false)) > -1 + 1e-12)
                throw new NotSupportedException("A free end must join parallel base and top rails at right angles.");
            if (count == 3 && (!IsLaminaEdge(ring[(j + 2) % 4].Source!.Value) ||
                Math.Abs(ring[j].Direction(false).Dot(ring[(j + 2) % 4].Direction(false))) < 1 - 1e-12))
                throw new NotSupportedException("The opposite end must be free.");
            var across = ring[j].Point(!reverse).OffsetFrom(ring[j].Point(reverse));
            var grow = seam.Point(!reverse).OffsetFrom(seam.Point(reverse));
            var normal = planes[face.Index].AxisU.Cross(planes[face.Index].AxisV);
            return new(face, j, reverse, PlanarTrimDirection(across), PlanarTrimDirection(grow),
                PlanarTrimDirection(normal), across.Length);
        }

        // The continuation at a_strip_meets_two_others_at_both_its_corners
        // starts with a free end even when the far end has already been cut.
        // In the latter case the common strip can carry one extra free segment.
        void CheckThirdStrip(SheetCornerStrip a, SheetCornerStrip b)
        {
            var third = new BrepFaceId(6 - floor.Index - a.Face.Index - b.Face.Index);
            var rim = panels[third.Index];
            var ties = GetFaceEdgeIds(third).Intersect(GetFaceEdgeIds(floor)).ToArray();
            if (ties.Length != 1 || rim.Length != 4)
                throw new NotSupportedException("The third strip must share a single base edge.");
            var tie = GetEdge(ties[0]);
            var opposite = tie.StartVertex == Opposite(a) || tie.EndVertex == Opposite(a) ? a : b;
            var across = opposite == a ? b : a;
            var anchor = Opposite(opposite);
            if (tie.StartVertex != anchor && tie.EndVertex != anchor ||
                GetFaceEdgeIds(across.Face).Intersect(GetFaceEdgeIds(third)).Any())
                throw new NotSupportedException("The third strip must begin at the unused corner.");
            var oldJoint = GetFaceEdgeIds(third).Intersect(GetFaceEdgeIds(opposite.Face)).ToArray();
            var sharedRing = panels[opposite.Face.Index];
            if (oldJoint.Length > 1 || sharedRing.Length == 5 && oldJoint.Length != 1 ||
                panels[across.Face.Index].Length != 4 ||
                oldJoint.Length == 1 && GetEdge(oldJoint[0]).StartVertex != anchor && GetEdge(oldJoint[0]).EndVertex != anchor)
                throw new NotSupportedException("A previous meeting must use one joint from the opposite corner.");

            // The new triangles lie on or ahead of the picked end. Strict
            // separation along its run excludes contact with the third strip,
            // including the remaining length of the previous cutting trace.
            foreach (var use in rim)
                if (!(use.Point(false).OffsetFrom(origin).Dot(opposite.Grow) < -10 * Tolerance))
                    throw new NotSupportedException("The third strip reaches the selected corner.");
            foreach (var panel in new[] { opposite, across })
            {
                var ring = panels[panel.Face.Index];
                for (var i = 0; i < ring.Length; i++)
                {
                    var use = ring[i];
                    if (i != panel.End && use.Point(false).OffsetFrom(origin).Dot(panel.Grow) > 10 * Tolerance)
                        throw new NotSupportedException("A previous cut enters the new run.");
                    if (oldJoint.Contains(use.Source!.Value))
                        continue;
                    if (use.Source != ties[0] && !IsLaminaEdge(use.Source.Value) &&
                        !ReadIncidentSheetFaces(use.Source.Value).Contains(floor))
                        throw new NotSupportedException("A strip has an additional neighbor.");
                    if (oldJoint.Length == 0 || panel == across)
                    {
                        if (Math.Abs(use.Direction(false).Dot(ring[(i + 1) % ring.Length].Direction(false))) > 1e-9)
                            throw new NotSupportedException("An uncut strip must be rectangular.");
                    }
                }
            }

            BrepVertexId Opposite(SheetCornerStrip strip)
            {
                var ring = panels[strip.Face.Index];
                var seam = ring[(strip.End + (strip.Reverse ? 1 : ring.Length - 1)) % ring.Length];
                return seam.Vertex(strip.Reverse)!.Value;
            }
        }

        // edge_turn.rs::past_corner for rectangular corners. The only incident
        // faces here are the base and the other strip. Above the base the far
        // end is free by construction.
        void RequireFreeRun(SheetCornerStrip strip, SheetCornerStrip other)
        {
            const double angle = Math.PI / 360;
            var margin = Math.Sin(angle);
            var basePlane = planes[floor.Index];
            var normal = PlanarTrimDirection(basePlane.AxisU.Cross(basePlane.AxisV));
            if (normal.Cross(strip.Normal).Length <= Math.Tan(angle) * Math.Abs(normal.Dot(strip.Normal)))
                throw new NotSupportedException("The strip meets the base tangentially.");
            var q = strip.Grow;
            CheckCorner(normal, strip.Grow.Scale(-1), other.Grow.Scale(-1));
            CheckCorner(other.Normal, other.Grow.Scale(-1), other.Across);

            void CheckCorner(Vector3d faceNormal, Vector3d along, Vector3d into)
            {
                if (Math.Abs(q.Dot(faceNormal)) > margin)
                    return;
                var at = Math.Atan2(q.Dot(into), q.Dot(along));
                if (at < 0)
                    at += Math.Tau;
                if (at <= Math.PI / 2 + angle || at >= Math.Tau - angle)
                    throw new NotSupportedException("The extension would run across or along an adjacent face.");
            }
        }

        double Reach(SheetCornerStrip strip)
        {
            var rise = line.Dot(strip.Across);
            var run = line.Dot(strip.Grow);
            if (!(rise > 0 && run > 0))
                throw new NotSupportedException("The two faces do not meet across both strips past their ends.");
            var reach = strip.Width * run / rise;
            if (!(reach > gap && double.IsFinite(reach)))
                throw new NotSupportedException("The meeting is indistinguishable from an original edge.");
            return reach;
        }

        void Grow(SheetCornerStrip strip, Point3d top, bool taller)
        {
            var ring = panels[strip.Face.Index];
            var updated = new List<PlanarTrimUse>(ring.Length + 1);
            var seam = ring[strip.End];
            var far = ring[(strip.End + (strip.Reverse ? ring.Length - 1 : 1)) % ring.Length];
            for (var i = 0; i < ring.Length; i++)
            {
                if (i == strip.End)
                {
                    if (strip.Reverse && taller)
                        updated.Add(TrimSegment(top, joint, null));
                    updated.Add(strip.Reverse ? TrimSegment(joint, origin, seam, null, corner) :
                        TrimSegment(origin, joint, seam, corner));
                    if (!strip.Reverse && taller)
                        updated.Add(TrimSegment(joint, top, null));
                }
                else if (ring[i].Source == far.Source)
                    updated.Add(strip.Reverse ? TrimSegment(far.Point(false), top, far, far.Vertex(false)) :
                        TrimSegment(top, far.Point(true), far, null, far.Vertex(true)));
                else
                    updated.Add(ring[i]);
            }
            panels[strip.Face.Index] = updated.ToArray();
        }
    }

    private BrepFaceId FindCornerBase(BrepFaceId a, BrepFaceId b, BrepVertexId corner)
    {
        foreach (var edge in GetFaceEdgeIds(a))
        {
            var curve = GetEdge(edge);
            if (curve.StartVertex != corner && curve.EndVertex != corner)
                continue;
            foreach (var neighbor in ReadIncidentSheetFaces(edge))
                if (neighbor != a && GetFaceEdgeIds(neighbor).Intersect(GetFaceEdgeIds(b)).Any())
                    return neighbor;
        }
        throw new NotSupportedException("The selected strips must share a base.");
    }

    // surface_extend.rs::sewn_at_corner sews only the edge-connected part of
    // the selection. A remote component must not set the trial reach or supply a split.
    private Brep ExtendSeparateSheetCorner(ReadOnlySpan<BrepEdgeId> ends, BrepFaceId first, BrepFaceId second,
        CertifiedSurfaceContinuation continuation, CancellationToken token)
    {
        if (_regions is not [{ IsExterior: true }] || _shells.Any(s => s.Vertex is not null || !s.WireEdges.IsEmpty))
            throw new NotSupportedException("The corner needs sheet components without wires.");

        // Include the entire edge-connected component. The ordinary corner
        // checks below must also see a third strip and any earlier joint.
        var selected = new HashSet<BrepFaceId> { first };
        var stack = new Stack<BrepFaceId>();
        stack.Push(first);
        while (stack.TryPop(out var id))
        {
            token.ThrowIfCancellationRequested();
            foreach (var edge in ReadAllSheetEdges(GetFace(id)))
            {
                foreach (var use in GetRadialEdgeUses(edge))
                {
                    if (!selected.Add(use.Face))
                        continue;
                    if (selected.Count > 4)
                        throw new NotSupportedException("The selected component supports at most three strips on one base.");
                    stack.Push(use.Face);
                }
            }
        }
        if (selected.Count < 3 || !selected.Contains(second))
            throw new NotSupportedException("Both strips must belong to the same component with a shared base.");

        var active = selected.OrderBy(id => id.Index).ToArray();
        var included = new bool[_faces.Length];
        foreach (var id in active)
            included[id.Index] = true;
        var corner = BrepStitcher.KeepFaces(this, included, out var edgeIds, out _, keepRadialOrder: true);
        token.ThrowIfCancellationRequested();
        // Keep the other shells and their authored face-side prefixes verbatim.
        var spare = Array.ConvertAll(included, keep => !keep);
        var remainder = BrepStitcher.KeepFaces(this, spare, out var keptEdges, out var keptVertices, keepRadialOrder: true);
        if (!corner.IsSheet || corner.Faces.Length != selected.Count || corner.Edges.Length + keptEdges.Count != _edges.Length ||
            corner.Vertices.Length + keptVertices.Count != _vertices.Length)
            throw new NotSupportedException("The selected panels must be topologically separate from the other sheets.");

        var grown = corner.ExtendSheetCorner([edgeIds[ends[0]], edgeIds[ends[1]]], continuation, token);
        var joined = BrepStitcher.Compose([grown, remainder], preserveRadialOrder: true);

        // Compose appends the other components without a geometric stitch. Restore
        // the public face IDs in both shell uses and any authored edge rings.
        var ids = active.Concat(Enumerable.Range(0, spare.Length).Where(i => spare[i]).Select(i => new BrepFaceId(i))).ToArray();
        var faces = new BrepFace[ids.Length];
        for (var i = 0; i < ids.Length; i++)
            faces[ids[i].Index] = joined._faces[i];
        var shells = new BrepShell[joined._shells.Length];
        for (var i = 0; i < shells.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var shell = joined._shells[i];
            var uses = shell.Faces.ToArray();
            for (var j = 0; j < uses.Length; j++)
                uses[j] = uses[j] with { Face = ids[uses[j].Face.Index] };
            shells[i] = new(shell.Region, uses, [], null, shell.AuthoredFaces.Length);
        }
        var radial = new BrepEdgeUseReference[]?[joined._edges.Length];
        for (var i = 0; i < radial.Length; i++)
            if (joined.GetAuthoredRadialUses(i) is { } uses)
                radial[i] = Array.ConvertAll(uses, use => use with { Face = ids[use.Face.Index] });
        var result = new Brep(joined._vertices, joined._edges, joined._loops, faces, shells, joined._regions, radial, tolerance: Tolerance);
        if (result.CheckTopology(token).Length != 0)
            throw new NotSupportedException("The corner did not retain the disconnected sheet topology.");
        return result;
    }

    private readonly record struct SheetCornerStrip(BrepFaceId Face, int End, bool Reverse, Vector3d Across,
        Vector3d Grow, Vector3d Normal, double Width);
}
