// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the regular HCR imprint in blend/hcr.rs, query/face/p2.rs,
// intersect/curve_class/p5.rs and p9.rs, and intersect/point_class.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private const double NativeCurvedSweepImprintZone = .001;

    private readonly record struct NativeSweepGuideContact(BrepEdgeId Parent, double GuideParameter, double BoundaryParameter,
        Point3d GuidePoint, Point3d BoundaryPoint);

    internal readonly record struct NativeSweepSectionContact(BrepEdgeId Lower, BrepEdgeId Upper);
    internal readonly record struct NativeSweepSectionAuthority(NativeSweepSectionContact Start, NativeSweepSectionContact End);

    private bool TryPrepareNativeCurvedSweepSpatialImprint(out Brep scene, out BrepEdgeId[] outline,
        CancellationToken cancellationToken)
    {
        scene = this;
        outline = [];
        var id = new BrepFaceId(0);
        var face = GetFace(id);
        var surface = face.Surface;
        var domain = surface.ActiveSurfaceBounds;
        if (face.FirstSideIsReversed || (face.ModeledDomain ?? domain) != domain || face.Loops.IsEmpty ||
            surface.DegreeU < 2 || surface.DegreeV < 2 || surface.IsClosed(SurfaceParameterAxis.U) ||
            surface.IsClosed(SurfaceParameterAxis.V))
            return false;

        var view = new Vector3d(0, 0, 1);
        var projection = PlaneProjection3d.Parallel(default, view);
        var box = ReadNativeCurvedSceneBounds(face);
        var rayOffset = (box.Max.Z - box.Min.Z + 1) / 1000;
        var tracingTolerance = Math.Min(NativeCurvedSweepImprintZone, rayOffset / 100);
        var angleTolerance = 5 * (Math.PI / 180);
        if (!surface.TryFindSilhouetteBranches(projection, tracingTolerance, angleTolerance, out var detected,
                domain, cancellationToken) || detected is not [var candidate] ||
            (!surface.TryFindNativeSweepBoundarySeed(domain, tracingTolerance, out var seed, cancellationToken) &&
                !TryReadNativeSweepGuideSeed(candidate.Parameters, domain, out seed)) ||
            !surface.TryTraceNativeRegularSweepGuide(seed, domain, tracingTolerance, angleTolerance, out var guide, cancellationToken) ||
            guide.Curve is not BSplineCurve spatial || guide.Parameters is not BSplineCurve2d uv)
            return false;

        var trace = new CurveOnSurface(surface, uv.EmbeddedCurve.ToFiniteCartesianSpline());
        var contacts = ReadNativeCurvedSpatialContacts(face, spatial, trace, cancellationToken);
        if (contacts is null)
            return false;

        var vertices = new List<BrepVertex>(_vertices);
        var sites = new Dictionary<BrepEdgeId, List<(double Parameter, BrepVertexId Vertex)>>();
        var order = new List<BrepEdgeId>();
        var pointIds = new BrepVertexId[contacts.Length];
        for (var i = 0; i < contacts.Length; i++)
        {
            var hit = contacts[i];
            var edge = GetEdge(hit.Parent);
            var gap = Math.Sqrt(hit.GuidePoint.OffsetFrom(hit.BoundaryPoint).LengthSquared);
            // MergeIntoObject moves a newly split point to the guide when the source
            // neighbourhood contains the split point's zone and their separation.
            if (!(NativeCurvedSweepImprintZone >= Math.Max(Tolerance, edge.Tolerance) + gap))
                return false;
            var vertex = new BrepVertexId(vertices.Count);
            vertices.Add(new(hit.GuidePoint) { Tolerance = NativeCurvedSweepImprintZone });
            sites.Add(hit.Parent, [(hit.BoundaryParameter, vertex)]);
            order.Add(hit.Parent);
            pointIds[i] = vertex;
        }

        // The boundary pcurve is split in its own edge clock before the new vertex is
        // moved to the guide. Keep the raw guide pcurve independent of those boundary lifts.
        var prepared = ApplyBoundarySplits(vertices.ToArray(), sites, cancellationToken,
            preserveMatchedTrimParameters: true, orderedSweepSites: order);
        var body = prepared.Body;
        var guideEdges = new List<BrepEdgeId>();
        for (var i = 0; i < contacts.Length; i += 2)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var interval = new ParameterInterval(contacts[i].GuideParameter, contacts[i + 1].GuideParameter);
            var start = prepared.EdgePieces[contacts[i].Parent];
            var end = prepared.EdgePieces[contacts[i + 1].Parent];
            var section = new BrepEdge(spatial.Extract(interval), interval, pointIds[i], pointIds[i + 1])
                { Tolerance = NativeCurvedSweepImprintZone };
            var edit = body.InsertFaceSection(id, section, trace.ParameterCurve.Extract(interval), NativeCurvedSweepImprintZone,
                cancellationToken, nativeSweepGuideOrder: true,
                nativeSweepSection: new(new(start[0], start[1]), new(end[0], end[1])));
            var final = i + 2 == contacts.Length;
            if (edit.NewFace.HasValue != final)
                return false;
            body = edit.Body;
            guideEdges.Add(edit.Edge);
        }

        scene = body.TrySeatNativeSweepGuideTrims(_vertices.Length, cancellationToken) ?? body;
        outline = [.. body.GetSweepSilhouetteEdges(view, cancellationToken).Concat(guideEdges)
            .Distinct().OrderByDescending(edge => edge.Index)];
        return true;
    }

    private Bounds3d ReadNativeCurvedSceneBounds(BrepFace face)
    {
        // Nonlinear supports use the surface control hull; the face supplies the
        // inner and outer zone pads in query/face/p1.rs and query/brep.rs.
        var zone = face.Tolerance > 0 ? face.Tolerance : Tolerance;
        var bounds = PadBounds(face.Surface.GetControlNetBounds(zone), zone);
        for (var i = 0; i < _edges.Length; i++)
            bounds = bounds.Union(PadBounds(GetEdgeBounds(new(i)), _edges[i].Tolerance));
        foreach (var vertex in _vertices)
            bounds = bounds.Union(PadBounds(Bounds3d.Empty.Include(vertex.Point), vertex.Tolerance));
        return bounds;
    }

    private static bool TryReadNativeSweepGuideSeed(ICurve2d curve, Bounds2d domain, out Point2d seed)
    {
        var first = curve.Evaluate(curve.DomainStart, SplineKnotSide.Right);
        var last = curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left);
        var a = NaturalSide(first);
        var b = NaturalSide(last);
        seed = a > b ? first : last;

        // SurfaceTracer reads Umin, Vmin, Umax, Vmax and pops the start list.
        return a >= 0 && b >= 0 && a != b;

        int NaturalSide(Point2d uv)
        {
            const double effectiveZero = 1e-12;
            if (Math.Abs(uv.Y - domain.V.Max) <= effectiveZero)
                return 3;
            if (Math.Abs(uv.X - domain.U.Max) <= effectiveZero)
                return 2;
            if (Math.Abs(uv.Y - domain.V.Min) <= effectiveZero)
                return 1;
            return Math.Abs(uv.X - domain.U.Min) <= effectiveZero ? 0 : -1;
        }
    }

    private NativeSweepGuideContact[]? ReadNativeCurvedSpatialContacts(BrepFace face, BSplineCurve spatial, CurveOnSurface trace,
        CancellationToken cancellationToken)
    {
        var contacts = new List<NativeSweepGuideContact>();
        var boundary = GetFaceBoundary(face);
        foreach (var id in boundary.Edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(id);
            if (edge.Curve is not BSplineCurve support || GetRadialEdgeUses(id).Length != 1)
                return null;
            var limit = edge.Tolerance + NativeCurvedSweepImprintZone;
            var cross = spatial.IntersectCurve(support, limit, otherInterval: edge.Interval);
            if (cross.LinearOverlaps.Length != 0 || cross.CurvedOverlaps.Length != 0 || cross.Points.Length > 1)
                return null;
            if (cross.Points is not [var hit])
                continue;
            if (hit.Contact.Kind != CurveIntersectionContactKind.Crossing ||
                !(edge.Interval.Min < hit.SecondParameter && hit.SecondParameter < edge.Interval.Max) ||
                !(spatial.DomainStart < hit.FirstParameter && hit.FirstParameter < spatial.DomainEnd))
                return null;
            var (guideClock, boundaryClock, guideSide, boundarySide) =
                BSplineSurface.TryReplayNativeSweepCurveContact(spatial, support, edge.Interval, hit, limit, out var native,
                    cancellationToken)
                ? (native.Guide, native.Boundary, SplineKnotSide.Left, SplineKnotSide.Left)
                : (hit.FirstParameter, hit.SecondParameter, hit.FirstSide, hit.SecondSide);
            var guidePoint = spatial.Evaluate(guideClock, guideSide);
            var edgePoint = support.Evaluate(boundaryClock, boundarySide);
            var lift = trace.Evaluate(guideClock, guideSide);
            if (!(guidePoint.OffsetFrom(lift).Length <= NativeCurvedSweepImprintZone &&
                guidePoint.OffsetFrom(edgePoint).Length <= limit))
                return null;
            contacts.Add(new(id, guideClock, boundaryClock, guidePoint, edgePoint));
        }
        if (contacts.Count == 0 || contacts.Count % 2 != 0)
            return null;
        contacts.Sort(static (a, b) => a.GuideParameter.CompareTo(b.GuideParameter));

        // Only the ordinary transverse case is handled here. UV membership selects
        // interior runs, while the verified 3D intersection supplies the cut clocks.
        var intervals = ClassifyFaceTrace(face, trace, NativeCurvedSweepImprintZone, cancellationToken).Intervals;
        var next = 0;
        var wasInside = false;
        foreach (var interval in intervals)
        {
            var inside = interval.Midpoint.Classification.Location == BrepFacePointLocation.Interior;
            if (inside == wasInside)
                continue;
            if (next >= contacts.Count || interval.Start.Classification.Edge != contacts[next].Parent ||
                interval.Start.Classification.Vertex is not null)
                return null;
            if (next != 0 && !(contacts[next - 1].GuideParameter < contacts[next].GuideParameter))
                return null;
            next++;
            wasInside = inside;
        }
        return !wasInside && next == contacts.Count ? contacts.ToArray() : null;
    }

    private FaceSectionSector ReadNativeSweepBoundarySector(BrepFace face, BrepVertexId vertex, NativeSweepSectionContact pair)
    {
        for (var i = 0; i < face.Loops.Length; i++)
        {
            var loop = GetLoop(face.Loops[i]);
            for (var j = 0; j < loop.TrimCount; j++)
            {
                var outgoing = loop.GetTrim(j);
                var incoming = loop.GetTrim((j + loop.TrimCount - 1) % loop.TrimCount);
                if (outgoing.Edge is not { } edge ||
                    !(edge == pair.Lower && incoming.Edge == pair.Upper || edge == pair.Upper && incoming.Edge == pair.Lower))
                    continue;
                var current = GetEdge(edge);
                if ((outgoing.IsReversed ? current.EndVertex : current.StartVertex) == vertex)
                    return new(i, j);
            }
        }
        throw new InvalidOperationException("The split sweep-boundary children do not enclose the witnessed sector.");
    }
}
