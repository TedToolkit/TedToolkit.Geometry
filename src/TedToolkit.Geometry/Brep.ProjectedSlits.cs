// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the open imprints consumed by topology/brep/p10.rs::ends_inside.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep InstallProjectedSlits(BrepFaceId id, BrepProjectedCurve projection, double tolerance,
        HashSet<ICurve3d> slits, CancellationToken cancellationToken)
    {
        var support = GetFace(id).Surface;
        var trace = new CurveOnSurface(support, projection.FaceParameters);
        var classified = ClassifyFaceCurve(id, trace, tolerance, cancellationToken);
        var body = this;
        foreach (var part in classified.Intervals)
        {
            var startInside = part.Start.Classification.Location == BrepFacePointLocation.Interior;
            var endInside = part.End.Classification.Location == BrepFacePointLocation.Interior;
            if (part.Midpoint.Classification.Location != BrepFacePointLocation.Interior || !startInside && !endInside ||
                !startInside && !IsBoundary(part.Start) || !endInside && !IsBoundary(part.End))
                continue;
            var range = part.Parameters;
            var a = projection.Curve.Evaluate(range.Min, part.Start.Side);
            var b = projection.Curve.Evaluate(range.Max, part.End.Side);
            if (!(a.OffsetFrom(b).Length > tolerance))
                continue;
            var spatial = BrepCurveGeometry.ToBoundedSpline(projection.Curve, range, tolerance).Reparameterize(range);
            var uv = projection.FaceParameters.Extract(range);
            if (body.TryInstallProjectedSlit(id, part, spatial, uv, startInside, endInside, tolerance, cancellationToken) is { } edited)
            {
                slits.Add(spatial);
                body = edited;
            }
        }
        return body;

        static bool IsBoundary(BrepFaceCurveStation s) => s.Classification.Edge.HasValue || s.Classification.Vertex.HasValue;
    }

    private Brep? TryInstallProjectedSlit(BrepFaceId id, BrepFaceCurveInterval part, BSplineCurve spatial, BSplineCurve uv,
        bool startInside, bool endInside, double tolerance, CancellationToken cancellationToken)
    {
        var range = part.Parameters;
        var firstPoint = spatial.Evaluate(range.Min);
        var lastPoint = spatial.Evaluate(range.Max, SplineKnotSide.Left);
        var vertices = new List<BrepVertex>(_vertices);
        var splits = new Dictionary<BrepEdgeId, List<(double Parameter, BrepVertexId Vertex)>>();
        if (PlaceEndpoint(part.Start, firstPoint, startInside) is not { } first ||
            PlaceEndpoint(part.End, lastPoint, endInside) is not { } last || first == last)
            return null;
        var prepared = ApplyBoundarySplits(vertices.ToArray(), splits, cancellationToken,
            preserveMatchedTrimParameters: true, trimContactTolerance: tolerance).Body;
        var face = prepared.GetFace(id);
        var edge = new BrepEdgeId(prepared._edges.Length);
        BrepEdge[] edges = [.. prepared._edges, new(spatial, range, first, last) { Tolerance = tolerance }];
        var forward = new BrepTrim(edge, null, false, uv);
        var backward = forward with { IsReversed = true };
        var loops = (BrepLoop[])prepared._loops.Clone();
        var faces = prepared._faces;
        var radial = prepared._authoredRadialUses is not null ? new BrepEdgeUseReference[]?[edges.Length] : null;
        if (radial is not null)
            prepared._authoredRadialUses!.CopyTo(radial, 0);
        if (startInside && endInside)
        {
            faces = (BrepFace[])faces.Clone();
            faces[id.Index] = face.WithLoops([.. face.Loops, new(loops.Length)]);
            loops = [.. loops, new BrepLoop(new BrepTrim[] { forward, backward })];
        }
        else
        {
            var boundary = startInside ? part.End : part.Start;
            var anchor = startInside ? last : first;
            var resolution = new FaceUvRegion(prepared, face).Resolution;
            var sector = prepared.FindFaceSectionSector(face, anchor, boundary.SurfaceParameters, resolution);
            var loopId = face.Loops[sector.Loop];
            var loop = loops[loopId.Index];
            var trims = new List<BrepTrim>(loop.TrimCount + 2);
            for (var i = 0; i < loop.TrimCount; i++)
            {
                if (i == sector.Trim)
                {
                    trims.Add(startInside ? backward : forward);
                    trims.Add(startInside ? forward : backward);
                }
                trims.Add(loop.GetTrim(i));
            }
            loops[loopId.Index] = new(trims.ToArray(), loop.Vertex);
            if (radial is not null)
                for (var i = 0; i < radial.Length - 1; i++)
                    if (radial[i] is { } cycle)
                        radial[i] = Array.ConvertAll(cycle, use => use.Face == id && use.LoopIndex == sector.Loop &&
                            use.TrimIndex >= sector.Trim ? use with { TrimIndex = use.TrimIndex + 2 } : use);
        }
        return new Brep(vertices.ToArray(), edges, loops, faces, prepared._shells, prepared._regions, radial, tolerance: Tolerance)
            .ReanchorAuthoredRadialUses(cancellationToken);

        BrepVertexId? PlaceEndpoint(BrepFaceCurveStation station, Point3d point, bool inside)
        {
            if (inside)
            {
                var next = new BrepVertexId(vertices.Count);
                vertices.Add(new(point));
                return next;
            }
            if (station.Classification.Vertex is { } existing)
                return existing;
            var idOnBoundary = station.Classification.Edge!.Value;
            var boundary = GetEdge(idOnBoundary);
            var search = new CurvePointSearchOptions(CurvePointQuery.Intersect, Math.Max(boundary.Tolerance, tolerance), SingleResult: true);
            if (BrepCurveGeometry.SolvePoint(boundary, point, search) is not [var hit] ||
                !(boundary.Interval.Min < hit.Parameters.Min && hit.Parameters.Min < boundary.Interval.Max))
                return null;
            var created = new BrepVertexId(vertices.Count);
            var gap = hit.Point.OffsetFrom(point).Length;
            var rounding = 16 * (double.BitIncrement(1d) - 1) * Math.Max(hit.Point.MaximumMagnitude, point.MaximumMagnitude);
            // A vertex tolerance is a diameter. Leave room for evaluating both incident trims.
            var zone = boundary.Tolerance == 0 && gap <= rounding ? 0 : Math.Max(boundary.Tolerance, 2 * (gap + rounding));
            vertices.Add(new(hit.Point) { Tolerance = zone });
            splits.Add(idOnBoundary, [(hit.Parameters.Min, created)]);
            return created;
        }
    }
}
