// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts retained rim subdivision around rebuilt seams in boolean/merge/p1.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep PreservePeriodicBandBreaks(Brep boundary, IReadOnlyList<PeriodicBandDeparture> departures,
        HashSet<BrepEdgeId> removedRims, CancellationToken cancellationToken, List<BrepPeriodicSeamBreak>? seamEdits)
    {
        var vertices = boundary._vertices.ToList();
        var cuts = new Dictionary<BrepEdgeId, List<(double Parameter, BrepVertexId Vertex)>>();
        var sites = new List<(PeriodicBandDeparture Departure, double Parameter, BrepVertexId Vertex, bool Merged)>();
        foreach (var departure in departures)
        {
            cancellationToken.ThrowIfCancellationRequested();
            // An extended band keeps the primary seam. A crease retains both walls' original meridians.
            var merged = removedRims.Contains(departure.Rim);
            var id = merged ? departure.FarRim : departure.Rim;
            var point = merged ? departure.OriginalFar : departure.OriginalContact;
            var edge = boundary.GetEdge(id);
            if (FindInteriorRimParameter(edge, point, Tolerance) is not { } parameter)
                throw new NotSupportedException("The former seam could not be placed inside a retained Boolean rim.");
            var site = new BrepVertexId(vertices.Count);
            vertices.Add(new(edge.Curve.Evaluate(parameter)) { Tolerance = Math.Max(edge.Tolerance, Tolerance) });
            cuts.Add(id, [(parameter, site)]);
            sites.Add((departure, parameter, site, merged));
        }

        var (split, pieces) = boundary.ApplyBoundarySplits([.. vertices], cuts, cancellationToken, preserveMatchedTrimParameters: true);
        if (seamEdits is not null)
            foreach (var (departure, _, vertex, merged) in sites)
            {
                var rim = merged ? departure.FarRim : departure.Rim;
                bool keepLater;
                int originalVertex;
                if (merged)
                {
                    var band = ReadPeriodicBand(GetFace(departure.Face), departure.Rim)!;
                    // The native far rim starts at the former seam. In its increasing
                    // angular direction it reaches the new seam as the retained arc.
                    keepLater = band.FarRim.Increases;
                    originalVertex = GetEdge(rim).StartVertex!.Value.Index;
                }
                else
                {
                    var primary = GetRadialEdgeUses(rim).ToArray().Single(use => use.Face != departure.Face).Face;
                    keepLater = WalksRimBackward(rim, primary);
                    originalVertex = departure.OtherContactVertex.Index;
                }
                var rimPieces = pieces[rim];
                seamEdits.Add(new(departure.Rim.Index, departure.OtherRim.Index, rim.Index,
                    rimPieces[keepLater ? 1 : 0].Index, rimPieces[keepLater ? 0 : 1].Index,
                    originalVertex, vertex.Index, merged));
            }
        if (sites.All(site => site.Merged))
            return split;
        var points = split._vertices.ToArray();
        var edges = split._edges.ToArray();
        var faces = split._faces.ToArray();
        var loops = split._loops.ToArray();
        foreach (var (departure, parameter, vertex, _) in sites.Where(site => !site.Merged))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = GetFace(departure.Face);
            var originalRim = GetEdge(departure.Rim);
            if (ReadPeriodicBand(face, departure.Rim) is not { } band ||
                band.Surface.MoveClosedUSeam(GetBandParameter(band, originalRim.Interval, parameter)) is not { } surface)
                throw new NotSupportedException("The secondary Boolean wall could not restore its own seam at the crease.");
            var bounds = surface.ActiveSurfaceBounds;
            var contactStation = band.ContactRow == 0 ? bounds.V.Min : bounds.V.Max;
            var farStation = band.ContactRow == 0 ? bounds.V.Max : bounds.V.Min;
            var farRim = band.FarRim;
            var far = split.GetEdge(farRim.Edge);
            var farId = far.StartVertex!.Value;
            var replacement = WithPeriodicRimCurve(far, farRim, surface, farStation);
            if (!split.ReprojectPeriodicCapTrim(departure.Face, farRim.Edge, replacement, loops))
                throw new NotSupportedException("The restored wall seam requires an affine cap at its far rim.");
            edges[farRim.Edge.Index] = replacement;
            points[farId.Index] = points[farId.Index] with { Point = surface.Evaluate(bounds.U.Min, farStation) };

            var (start, end) = band.ContactRow == 0 ? (vertex, farId) : (farId, vertex);
            var seam = GetEdge(band.Seam);
            var line = new LineSegment3d(points[start.Index].Point, points[end.Index].Point).ToBSplineCurve().Reparameterize(seam.Interval);
            edges[band.Seam.Index] = seam with { Curve = line, StartVertex = start, EndVertex = end };

            var trims = CreatePeriodicBandTrims(surface, band.Swapped, band.Bottom, band.Top, band.Seam, seam.Interval).ToList();
            var index = trims.FindIndex(trim => trim.Edge == departure.Rim);
            var reversed = trims[index].IsReversed;
            var children = pieces[departure.Rim];
            if (!reversed)
                Array.Reverse(children);
            trims.RemoveAt(index);
            foreach (var child in children)
            {
                var range = split.GetEdge(child).Interval;
                var shift = GetBandParameter(band, originalRim.Interval, range.Midpoint) < bounds.U.Min ? bounds.U.Length : 0;
                var from = bounds.U.Clamp(GetBandParameter(band, originalRim.Interval, range.Min) + shift);
                var to = bounds.U.Clamp(GetBandParameter(band, originalRim.Interval, range.Max) + shift);
                Point3d uv0 = band.Swapped ? new(contactStation, from, 0) : new(from, contactStation, 0);
                Point3d uv1 = band.Swapped ? new(contactStation, to, 0) : new(to, contactStation, 0);
                var trim = new LineSegment3d(uv0, uv1).ToBSplineCurve().Reparameterize(range);
                trims.Insert(index++, new(child, null, reversed, trim));
            }
            var loop = face.Loops[0];
            loops[loop.Index] = new(trims.ToArray());
            faces[departure.Face.Index] = new(band.Swapped ? surface.SwapUV() : surface, [loop], face.FirstSideIsReversed,
                face.MassAttribute, surfaceLabel: face.SurfaceLabel);
        }
        return new(points, edges, loops, faces, split._shells, split._regions, tolerance: Tolerance);
    }
}
