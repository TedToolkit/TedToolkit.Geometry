// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts query/edge_turn.rs::past_corner and kernel-solidcore/src/surface_extend.rs::
// each_other, ends_run_free, cut_where_met, sewn_at_corner and closes_corner for flat strips.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Continues the two end edges of adjacent rectangular strips until their planes meet.</summary>
    /// <param name="ends">One free end edge on each strip, sharing the base corner.</param>
    /// <param name="continuation">Natural, tangent or curvature continuation. Each keeps the plane on itself.</param>
    /// <param name="cancellationToken">Cancels selection, cutting and result validation.</param>
    /// <returns>A sewn sheet with the same face order. The common edge reaches the nearer top.
    /// Any remaining length of the intersection bounds the taller strip alone.</returns>
    /// <remarks>The supported sheet has a planar rectangular base with one rectangular strip attached
    /// to each of two adjacent sides. Both strips must meet in front of their selected ends and
    /// within four times their combined bounding-box diagonal. An extension along or across an
    /// incident face is refused. The two continued faces keep their original plane charts.</remarks>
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
        if (!IsSheet || _faces.Length != 3 || _edges.Length != 10 || _vertices.Length != 8 || !(Tolerance > 0))
            throw new NotSupportedException("The corner requires a rectangular base and exactly two attached strips.");

        var floor = new BrepFaceId(3 - first[0].Index - second[0].Index);
        var panels = new PlanarTrimUse[3][];
        var planes = new PlanarSurface3d[3];
        for (var i = 0; i < 3; i++)
        {
            var face = _faces[i];
            planes[i] = face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface)
                ?? throw new NotSupportedException("Every corner face requires an affine plane.");
            if (face.Loops.Length != 1)
                throw new NotSupportedException("Each panel must have one outer loop.");
            var loop = GetLoop(face.Loops[0]);
            if (loop.TrimCount != 4 || loop.Edges.Length != 4)
                throw new NotSupportedException("Each panel must be rectangular.");
            var ring = panels[i] = new PlanarTrimUse[4];
            for (var j = 0; j < 4; j++)
            {
                var use = loop.Edges[j];
                var edge = GetEdge(use.Edge);
                if (!IsStraightTrim(edge) || edge.StartVertex is null || edge.EndVertex is null)
                    throw new NotSupportedException("The corner needs straight sides with endpoint vertices.");
                ring[j] = new(use.Edge, edge, use.IsReversed, use.ParameterCurve);
            }
            for (var j = 0; j < 4; j++)
            {
                var direction = ring[j].Direction(false);
                var next = ring[(j + 1) % 4].Direction(false);
                if (Math.Abs(direction.Dot(next)) > 1e-9 ||
                    ring[j].Point(true).OffsetFrom(ring[j].Point(false)).Length <= 10 * Tolerance)
                    throw new NotSupportedException("The four sides must form a nondegenerate rectangle.");
            }
        }

        var x = ReadStrip(first[0], ends[0]);
        var y = ReadStrip(second[0], ends[1]);
        var origin = GetVertex(corner).Point;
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

        var parts = new List<SheetSideContinuationPart>(3);
        for (var i = 0; i < 3; i++)
        {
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
            var seam = ring[(j + (reverse ? 1 : 3)) % 4];
            var top = ring[(j + (reverse ? 3 : 1)) % 4];
            if (seam.Source is not { } join || !ReadIncidentSheetFaces(join).Contains(floor) ||
                top.Source is not { } far || !IsLaminaEdge(far) || !IsLaminaEdge(ring[(j + 2) % 4].Source!.Value))
                throw new NotSupportedException("Each strip must share its base side alone and have a free far edge.");
            var across = ring[j].Point(!reverse).OffsetFrom(ring[j].Point(reverse));
            var grow = seam.Point(!reverse).OffsetFrom(seam.Point(reverse));
            var normal = planes[face.Index].AxisU.Cross(planes[face.Index].AxisV);
            return new(face, j, reverse, PlanarTrimDirection(across), PlanarTrimDirection(grow),
                PlanarTrimDirection(normal), across.Length);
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
            var updated = new List<PlanarTrimUse>(5);
            var seam = ring[strip.End];
            var far = ring[(strip.End + (strip.Reverse ? 3 : 1)) % 4];
            for (var i = 0; i < 4; i++)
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

    private readonly record struct SheetCornerStrip(BrepFaceId Face, int End, bool Reverse, Vector3d Across,
        Vector3d Grow, Vector3d Normal, double Width);
}
