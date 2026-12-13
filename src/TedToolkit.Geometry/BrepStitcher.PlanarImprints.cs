namespace TedToolkit.Geometry;

internal sealed record PlanarBooleanImprint(Brep Body, IReadOnlyList<(BrepFaceId Source, Point3d? Interior)> Fragments,
    int[]? EdgeSources);

public static partial class BrepStitcher
{
    internal sealed class SweepSourceSectors
    {
        internal Dictionary<BrepFaceId, List<(PlanarSegment Span, Point2d MissingSector)>> Refused { get; } = [];
    }

    internal static (PlanarBooleanImprint First, PlanarBooleanImprint Second)? ImprintPlanarBooleanPair(Brep first, Brep second,
        CancellationToken cancellationToken, bool imprintCoincidentContributors = false, bool trackOrigins = false,
        SweepSourceSectors? sweepSectors = null)
    {
        if (ReadPatches(first) is not { } left || ReadPatches(second) is not { } right)
            return null;
        foreach (var a in left.Values)
            foreach (var b in right.Values)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (BoundsMeet(a.Bounds, b.Bounds))
                    AddImprintTraces(a, b);
            }
        if (imprintCoincidentContributors)
        {
            var sheets = right.Values.ToArray();
            for (var i = 0; i < sheets.Length; i++)
            for (var j = i + 1; j < sheets.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var a = sheets[i];
                var b = sheets[j];
                if (BoundsMeet(a.Bounds, b.Bounds) && AreCoplanar(a, b))
                    AddImprintTraces(a, b);
            }
        }
        if (sweepSectors is not null && first.Regions is [{ IsExterior: true }] && first.Shells.Length == 1)
            RemoveSweepCutsWithoutSourceSectors(first, left, sweepSectors, cancellationToken);
        var imprintedLeft = Apply(first, left);
        var imprintedRight = Apply(second, right);
        return imprintedLeft is not null && imprintedRight is not null ? (imprintedLeft, imprintedRight) : null;

        Dictionary<BrepFaceId, PlanarImprintPatch>? ReadPatches(Brep body)
        {
            var patches = new Dictionary<BrepFaceId, PlanarImprintPatch>();
            for (var i = 0; i < body.Faces.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var face = new BrepFaceId(i);
                if (PlanarImprintPatch.TryCreate(body, face) is not { } patch)
                    return null;
                patches.Add(face, patch);
            }
            return patches;
        }

        PlanarBooleanImprint? Apply(Brep body, Dictionary<BrepFaceId, PlanarImprintPatch> all)
        {
            var patches = new Dictionary<BrepFaceId, PlanarImprintPatch>();
            var cells = new Dictionary<BrepFaceId, PlanarArrangement.Cell[]>();
            foreach (var (id, patch) in all)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (patch.Cuts.Count == 0)
                    continue;
                var pieces = new PlanarArrangement(patch.Boundary, patch.Cuts, patch.Epsilon).Build();
                if (pieces.Length == 0)
                    return null;
                patches.Add(id, patch);
                cells.Add(id, pieces);
            }
            if (patches.Count == 0)
            {
                var sources = new List<(BrepFaceId, Point3d?)>();
                for (var i = 0; i < body.Faces.Length; i++)
                    sources.Add((new(i), null));
                return new(body, sources, trackOrigins ? Enumerable.Range(0, body.Edges.Length).ToArray() : null);
            }
            return BuildPlanarBooleanImprint(body, null, patches, cells, [], trackOrigins, cancellationToken).Imprint;
        }
    }

    private static void RemoveSweepCutsWithoutSourceSectors(Brep body, Dictionary<BrepFaceId, PlanarImprintPatch> patches,
        SweepSourceSectors sectors, CancellationToken cancellationToken)
    {
        // topology/proto_topology/p2.rs::imprint_edge_definition_inner resolves coincident sections
        // at the related edge's vertex. topology/face/p4.rs::find_vertex_sector requires a use on
        // the target's upward face. Test the two subspans entering the actual incident faces of
        // that edge before dropping the overlapping definition with no sector at that station.
        var rejected = new List<(PlanarImprintPatch Patch, PlanarSegment Cut)>();
        foreach (var (face, patch) in patches)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var cut in patch.Cuts)
            {
                // The second C# pass restricts the original operation to retained rail fragments.
                // A shorter cut reaching an already refused sector is the same rejected definition.
                if (sectors.Refused.TryGetValue(face, out var refused) && refused.Any(candidate =>
                    candidate.Span.Contains(cut.Start, patch.Epsilon) && candidate.Span.Contains(cut.End, patch.Epsilon) &&
                    cut.Contains(candidate.MissingSector, patch.Epsilon)))
                {
                    rejected.Add((patch, cut));
                    continue;
                }
                var start = patch.Lift(cut.Start);
                var end = patch.Lift(cut.End);
                if (!PlanarArrangement.Segments(patch.Boundary).Any(edge => edge.Contains(cut.Start, patch.Epsilon)) ||
                    !PlanarArrangement.Segments(patch.Boundary).Any(edge => edge.Contains(cut.End, patch.Epsilon)))
                    continue;

                if (FindMissingSector(face, patch, cut, start, end) is { } station)
                {
                    if (!sectors.Refused.TryGetValue(face, out refused))
                        sectors.Refused.Add(face, refused = []);
                    refused.Add((cut, station));
                    rejected.Add((patch, cut));
                }
            }
        }
        foreach (var (patch, cut) in rejected)
            patch.Cuts.Remove(cut);

        Point2d? FindMissingSector(BrepFaceId face, PlanarImprintPatch patch, PlanarSegment cut, Point3d start, Point3d end)
        {
            foreach (var (donor, donorPatch) in patches)
            {
                if (donor == face || donorPatch.Cuts.Count == 0 || !AreCoplanar(donorPatch, patch))
                    continue;
                var epsilon = Math.Max(donorPatch.Epsilon, patch.Epsilon);
                foreach (var first in donorPatch.Cuts)
                {
                    var a = donorPatch.Lift(first.Start);
                    var b = donorPatch.Lift(first.End);
                    var station = Near(a, start, epsilon) ? b : Near(b, start, epsilon) ? a : (Point3d?)null;
                    if (station is not { } point || Near(point, start, epsilon) || Near(point, end, epsilon) ||
                        !PlanarArrangement.Contains(first.At(.5), donorPatch.Boundary, epsilon, false))
                        continue;
                    var uv = patch.Project(point);
                    if (cut.Contains(uv, epsilon) && PlanarArrangement.Contains(uv, patch.Boundary, epsilon, false) &&
                        HasAdjacentSourceSpan(body, patches, donor, donorPatch, face, point, end, epsilon))
                        return uv;
                }
            }
            return null;
        }

        static bool Near(Point3d a, Point3d b, double tolerance) => a.OffsetFrom(b).Length <= tolerance;

        static bool HasAdjacentSourceSpan(Brep body, Dictionary<BrepFaceId, PlanarImprintPatch> patches,
            BrepFaceId donor, PlanarImprintPatch donorPatch, BrepFaceId target, Point3d station, Point3d end, double epsilon)
        {
            foreach (var edgeId in body.GetFaceEdgeIds(donor))
            {
                var edge = body.GetEdge(edgeId);
                var boundary = new PlanarSegment(donorPatch.Project(EdgePoint(edge, 0)), donorPatch.Project(EdgePoint(edge, 1)));
                if (!boundary.Contains(donorPatch.Project(station), epsilon))
                    continue;
                var uses = body.GetRadialEdgeUses(edgeId);
                if (uses.Length != 2)
                    continue;
                foreach (var use in uses)
                {
                    if (use.Face == donor || use.Face == target || !patches.TryGetValue(use.Face, out var next) ||
                        !AreCoplanar(donorPatch, next))
                        continue;
                    var zone = Math.Max(epsilon, next.Epsilon);
                    foreach (var second in next.Cuts)
                    {
                        var a = next.Lift(second.Start);
                        var b = next.Lift(second.End);
                        if ((Near(a, station, zone) && Near(b, end, zone) || Near(b, station, zone) && Near(a, end, zone)) &&
                            PlanarArrangement.Contains(second.At(.5), next.Boundary, zone, false))
                            return true;
                    }
                }
            }
            return false;
        }
    }

    internal static bool[] SelectUniquePlanarFragments(Brep first, PlanarBooleanImprint second, CancellationToken cancellationToken,
        bool includeEarlierContributors)
    {
        var patches = Enumerable.Range(0, first.Faces.Length).Select(i =>
            PlanarImprintPatch.TryCreate(first, new(i)) ?? throw new InvalidOperationException("A receiving face lost its planar chart.")).ToList();
        var keep = new bool[second.Body.Faces.Length];
        for (var i = 0; i < keep.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepFaceId(i);
            var patch = PlanarImprintPatch.TryCreate(second.Body, id)
                ?? throw new InvalidOperationException("An imprinted face lost its planar chart.");
            var candidates = patches.Where(other => BoundsMeet(patch.Bounds, other.Bounds) && AreCoplanar(patch, other)).ToArray();
            keep[i] = true;
            if (candidates.Length != 0)
            {
                var point = second.Fragments[i].Interior;
                if (!point.HasValue && second.Body.TryGetFaceInteriorPoint(id, out var sample))
                    point = sample.Point;
                if (point is not { } witness)
                    throw new InvalidOperationException("A shared planar fragment has no interior witness.");
                keep[i] = !candidates.Any(other =>
                    PlanarArrangement.Contains(other.Project(witness), other.Boundary, other.Epsilon, false));
            }
            if (includeEarlierContributors && keep[i])
                patches.Add(patch);
        }
        return keep;
    }

    private static bool AreCoplanar(PlanarImprintPatch first, PlanarImprintPatch second) =>
        first.Frame.ZAxis.Cross(second.Frame.ZAxis).Length <= 32 * (double.BitIncrement(1d) - 1) &&
        Math.Abs(second.Frame.Origin.OffsetFrom(first.Frame.Origin).Dot(first.Frame.ZAxis)) <= Math.Max(first.Epsilon, second.Epsilon);

    internal static ((PlanarBooleanImprint Imprint, HashSet<BrepFaceId> Removed) First,
        (PlanarBooleanImprint Imprint, HashSet<BrepFaceId> Removed) Second)?
        ImprintPlanarInterface(Brep first, BrepFaceId firstFace, Brep second, BrepFaceId secondFace, CancellationToken cancellationToken,
            bool trackOrigins = false)
    {
        // Independently constructed coplanar faces can have disjoint zero-width bounds
        // along the normal. The trace construction still checks the actual plane separation.
        if (PlanarImprintPatch.TryCreate(first, firstFace) is not { } a ||
            PlanarImprintPatch.TryCreate(second, secondFace) is not { } b ||
            !BoundsMeet(a.Bounds.Expand(Math.Max(a.Epsilon, b.Epsilon)), b.Bounds) || !AddImprintTraces(a, b))
            return null;
        var left = Imprint(first, firstFace, a, b);
        var right = Imprint(second, secondFace, b, a);
        return left is { } l && right is { } r && l.Removed.Count > 0 && r.Removed.Count > 0 ? (l, r) : null;

        (PlanarBooleanImprint Imprint, HashSet<BrepFaceId> Removed)? Imprint(Brep body, BrepFaceId face, PlanarImprintPatch patch,
            PlanarImprintPatch other)
        {
            var cells = new PlanarArrangement(patch.Boundary, patch.Cuts, patch.Epsilon).Build();
            if (cells.Length == 0)
                return null;
            var patches = new Dictionary<BrepFaceId, PlanarImprintPatch> { [face] = patch };
            var fragments = new Dictionary<BrepFaceId, PlanarArrangement.Cell[]> { [face] = cells };
            return BuildPlanarBooleanImprint(body, face, patches, fragments, [other], trackOrigins, cancellationToken);
        }
    }

    private static (PlanarBooleanImprint Imprint, HashSet<BrepFaceId> Removed) BuildPlanarBooleanImprint(
        Brep body, BrepFaceId? selection, Dictionary<BrepFaceId, PlanarImprintPatch> patches,
        Dictionary<BrepFaceId, PlanarArrangement.Cell[]> cells, List<PlanarImprintPatch> sharingPlane,
        bool trackOrigins, CancellationToken cancellationToken)
    {
        List<(BrepFaceId, Point3d?)>? sources = selection is null || trackOrigins ? [] : null;
        Dictionary<BrepEdgeId, BrepEdgeId>? compactedEdges = trackOrigins ? [] : null;
        List<int>? splitOrigins = trackOrigins ? [] : null;
        var split = InsertImprintVertices(body, patches, cells, preserveMatchedTrimParameters: true, splitOrigins: splitOrigins);
        cancellationToken.ThrowIfCancellationRequested();
        var result = BuildImprintedBody(split, selection, patches, cells, sharingPlane, sources, compactedEdges);
        int[]? edgeSources = null;
        if (compactedEdges is not null)
        {
            edgeSources = new int[result.Body.Edges.Length];
            Array.Fill(edgeSources, -1);
            foreach (var (previous, mapped) in compactedEdges)
                if (previous.Index < splitOrigins!.Count)
                    edgeSources[mapped.Index] = splitOrigins[previous.Index];
        }
        return (new(result.Body, sources ?? [], edgeSources), result.Duplicates);
    }

    private static (Brep Body, HashSet<BrepFaceId> Selected, HashSet<BrepFaceId> Duplicates) ImprintSelectedFace(
        Brep source, BrepFaceId selected)
    {
        var selectedPatch = PlanarImprintPatch.TryCreate(source, selected);
        var selectedBounds = selectedPatch?.Bounds ?? SupportBounds(source.GetFace(selected));
        var patches = new Dictionary<BrepFaceId, PlanarImprintPatch>();
        var sharingPlane = new List<PlanarImprintPatch>();
        for (var i = 0; i < source.Faces.Length; i++)
        {
            var id = new BrepFaceId(i);
            if (id == selected || !BoundsMeet(selectedBounds, SupportBounds(source.Faces[i])))
                continue;
            var other = PlanarImprintPatch.TryCreate(source, id);
            if (selectedPatch is null || other is null)
            {
                var firstFace = source.GetFace(selected);
                var otherFace = source.GetFace(id);
                if (HasMatchedExtremalRim(source, firstFace, otherFace) || HasMatchedExtremalRim(source, otherFace, firstFace))
                    continue;
                throw new NotSupportedException("This selection requires curved face intersection or non-affine planar trimming.");
            }
            if (!BoundsMeet(selectedBounds, other.Bounds))
                continue;

            if (AddImprintTraces(selectedPatch, other))
                sharingPlane.Add(other);
            if (other.Cuts.Count > 0)
                patches.Add(id, other);
        }
        if (selectedPatch is not null && (selectedPatch.Cuts.Count > 0 || patches.Count > 0 && sharingPlane.Count > 0))
            patches.Add(selected, selectedPatch);
        if (patches.Count == 0)
            return (source, [selected], []);

        var cells = patches.ToDictionary(entry => entry.Key, entry =>
            new PlanarArrangement(entry.Value.Boundary, entry.Value.Cuts, entry.Value.Epsilon).Build());
        if (cells.Values.Any(result => result.Length == 0))
            throw new ArithmeticException("The face imprint could not recover a valid bounded region.");
        var split = InsertImprintVertices(source, patches, cells);
        return BuildImprintedBody(split, selected, patches, cells, sharingPlane);
    }

    private static bool AddImprintTraces(PlanarImprintPatch first, PlanarImprintPatch second)
    {
        var cross = first.Frame.ZAxis.Cross(second.Frame.ZAxis);
        var sine = cross.Length;
        var planeDelta = second.Frame.Origin.OffsetFrom(first.Frame.Origin);
        var epsilon = Math.Max(first.Epsilon, second.Epsilon);
        if (sine <= 32 * (double.BitIncrement(1d) - 1))
        {
            if (Math.Abs(planeDelta.Dot(first.Frame.ZAxis)) > epsilon)
                return false;
            AddProjectedBoundaries(first, second);
            AddProjectedBoundaries(second, first);
            return true;
        }

        var direction = cross.Divide(sine);
        var displacement = planeDelta.Dot(second.Frame.ZAxis) / sine;
        var origin = first.Frame.Origin.Along(direction.Cross(first.Frame.ZAxis), displacement);
        var min = double.PositiveInfinity;
        var max = double.NegativeInfinity;
        foreach (var loop in first.Boundary)
            foreach (var point in loop)
            {
                var along = first.Lift(point).OffsetFrom(origin).Dot(direction);
                min = Math.Min(min, along);
                max = Math.Max(max, along);
            }
        if (max - min <= epsilon)
            return false;

        var start = origin.Along(direction, min);
        var end = origin.Along(direction, max);
        var lineA = new PlanarSegment(first.Project(start), first.Project(end));
        var lineB = new PlanarSegment(second.Project(start), second.Project(end));
        var intervalsA = PlanarArrangement.Clip(lineA, first.Boundary, first.Epsilon);
        var intervalsB = PlanarArrangement.Clip(lineB, second.Boundary, second.Epsilon);
        foreach (var a in intervalsA)
            foreach (var b in intervalsB)
            {
                var from = Math.Max(a.Min, b.Min);
                var to = Math.Min(a.Max, b.Max);
                if ((to - from) * (max - min) <= epsilon)
                    continue;
                first.Cuts.Add(new(lineA.At(from), lineA.At(to)));
                second.Cuts.Add(new(lineB.At(from), lineB.At(to)));
            }
        return false;

        static void AddProjectedBoundaries(PlanarImprintPatch receiver, PlanarImprintPatch contributor)
        {
            foreach (var segment in PlanarArrangement.Segments(contributor.Boundary))
            {
                var projected = new PlanarSegment(receiver.Project(contributor.Lift(segment.Start)),
                    receiver.Project(contributor.Lift(segment.End)));
                foreach (var interval in PlanarArrangement.Clip(projected, receiver.Boundary, receiver.Epsilon))
                    receiver.Cuts.Add(new(projected.At(interval.Min), projected.At(interval.Max)));
            }
        }
    }

    private static Brep InsertImprintVertices(Brep source, Dictionary<BrepFaceId, PlanarImprintPatch> patches,
        Dictionary<BrepFaceId, PlanarArrangement.Cell[]> cells, bool preserveMatchedTrimParameters = false,
        List<int>? splitOrigins = null, Dictionary<BrepEdgeId, List<BrepEdgeId>>? edgePieces = null)
    {
        var vertices = source.Vertices.ToArray().ToList();
        var cuts = new Dictionary<BrepEdgeId, List<(double Parameter, BrepVertexId Vertex)>>();
        var precision = patches.Values.Min(patch => patch.Epsilon);
        foreach (var (face, patch) in patches)
        {
            var sites = cells[face].SelectMany(cell => cell.Loops).SelectMany(loop => loop).Distinct().ToArray();
            foreach (var id in source.GetFace(face).Loops)
                foreach (var use in source.GetLoop(id).Edges)
                {
                    var edge = source.GetEdge(use.Edge);
                    var segment = new PlanarSegment(patch.Project(EdgePoint(edge, 0)), patch.Project(EdgePoint(edge, 1)));
                    foreach (var site in sites)
                    {
                        if (!segment.Contains(site, patch.Epsilon) || Near(site, segment.Start, patch.Epsilon) ||
                            Near(site, segment.End, patch.Epsilon))
                            continue;
                        var point = patch.Lift(site);
                        // A prior cut can leave a segment with a restricted interval. Use the
                        // original segment clock when it evaluates exactly to this arrangement site.
                        // Remapping through the shortened interval can move an exact cut by one ulp.
                        var parameter = edge.Curve is LineSegment3d line &&
                            line.ClosestPointTo(point) is var foot && foot.Point == point && edge.Interval.Contains(foot.Parameter)
                            ? foot.Parameter : Drop(edge, point, .5)?.Parameters.Min ??
                                throw new ArithmeticException("An imprint vertex could not be located on its boundary edge.");
                        if (parameter <= edge.Interval.Min || parameter >= edge.Interval.Max)
                            continue;
                        if (!cuts.TryGetValue(use.Edge, out var locations))
                            cuts.Add(use.Edge, locations = []);
                        if (locations.Any(cut => vertices[cut.Vertex.Index].Point.OffsetFrom(point).Length <= patch.Epsilon))
                            continue;
                        locations.Add((parameter, new(vertices.Count)));
                        vertices.Add(new(edge.Curve.Evaluate(parameter)));
                    }
                }
        }
        if (cuts.Count == 0)
        {
            splitOrigins?.AddRange(Enumerable.Range(0, source.Edges.Length));
            return source;
        }
        var expanded = new Brep(vertices.ToArray(), source.Edges.ToArray(), source.Loops.ToArray(),
            source.Faces.ToArray(), source.Shells.ToArray(), source.Regions.ToArray(), tolerance: source.Tolerance);
        var state = new StitchState(expanded, solid: false, wellFormed: false, trackOrigins: splitOrigins is not null);
        var split = state.SplitImprintBoundaries(cuts, precision, preserveMatchedTrimParameters, edgePieces);
        splitOrigins?.AddRange(state.ReadEdgeOrigins().Select(origins => origins.Single()));
        return split;
    }

    private static (Brep Body, HashSet<BrepFaceId> Selected, HashSet<BrepFaceId> Duplicates) BuildImprintedBody(
        Brep source, BrepFaceId? selection, Dictionary<BrepFaceId, PlanarImprintPatch> patches,
        Dictionary<BrepFaceId, PlanarArrangement.Cell[]> cells, List<PlanarImprintPatch> sharingPlane,
        List<(BrepFaceId Source, Point3d? Interior)>? fragments = null,
        Dictionary<BrepEdgeId, BrepEdgeId>? compactedEdges = null,
        Dictionary<BrepVertexId, BrepVertexId>? compactedVertices = null)
    {
        var vertices = source.Vertices.ToArray().ToList();
        var edges = source.Edges.ToArray().ToList();
        var loops = source.Loops.ToArray().ToList();
        var faces = new List<BrepFace>();
        var faceIds = new List<BrepFaceId>[source.Faces.Length];
        var duplicates = new HashSet<BrepFaceId>();
        for (var i = 0; i < source.Faces.Length; i++)
        {
            var face = source.Faces[i];
            var ids = faceIds[i] = [];
            if (!patches.TryGetValue(new(i), out var patch))
            {
                ids.Add(new(faces.Count));
                faces.Add(face);
                fragments?.Add((new(i), null));
                continue;
            }

            var anchors = new List<(Point2d Point, BrepVertexId Vertex)>();
            var trims = new Dictionary<(int, int), BrepTrim>();
            foreach (var loopId in face.Loops)
            {
                var loop = source.GetLoop(loopId);
                for (var j = 0; j < loop.TrimCount; j++)
                {
                    var trim = loop.GetTrim(j);
                    var edge = source.GetEdge(trim.Edge!.Value);
                    var start = edge.StartVertex!.Value;
                    var end = edge.EndVertex!.Value;
                    anchors.Add((patch.Project(EdgePoint(edge, 0)), start));
                    anchors.Add((patch.Project(EdgePoint(edge, 1)), end));
                    trims[EdgeKey(start, end)] = trim;
                }
            }

            var boundaryAnchors = anchors.ToArray();
            foreach (var cell in cells[new(i)])
            {
                BrepFaceId id = new(faces.Count);
                ids.Add(id);
                if (i == selection?.Index && sharingPlane.Any(previous =>
                    PlanarArrangement.Contains(previous.Project(patch.Lift(cell.Interior)), previous.Boundary, previous.Epsilon, false)))
                    duplicates.Add(id);
                var boundaries = new BrepLoopId[cell.Loops.Length];
                for (var j = 0; j < boundaries.Length; j++)
                {
                    boundaries[j] = new(loops.Count);
                    var ring = IncludeBoundarySplits(cell.Loops[j]);
                    var corners = ring.Select(VertexAt).ToArray();
                    var uses = new BrepTrim[ring.Length];
                    for (var k = 0; k < uses.Length; k++)
                    {
                        var next = (k + 1) % uses.Length;
                        var start = corners[k];
                        var end = corners[next];
                        var key = EdgeKey(start, end);
                        if (!trims.TryGetValue(key, out var trim))
                        {
                            var edgeId = new BrepEdgeId(edges.Count);
                            var line = new LineSegment3d(ImprintEndpoint(start, ring[k]), ImprintEndpoint(end, ring[next]));
                            edges.Add(new(line, new(0, 1), start, end));
                            var uvStart = patch.ParameterPoint(ring[k]);
                            var uvEnd = patch.ParameterPoint(ring[next]);
                            trim = new(edgeId, null, false, new LineSegment3d(new(uvStart.X, uvStart.Y, 0), new(uvEnd.X, uvEnd.Y, 0)));
                            trims.Add(key, trim);
                        }
                        uses[k] = trim with { IsReversed = edges[trim.Edge!.Value.Index].StartVertex != start };
                    }
                    loops.Add(new(uses));
                }
                faces.Add(face.WithLoops(boundaries));
                fragments?.Add((new(i), patch.Lift(cell.Interior)));
            }

            Point3d ImprintEndpoint(BrepVertexId id, Point2d location)
            {
                // A zero-zone endpoint must equal its vertex exactly. A toleranced vertex can lie off the plane.
                var vertex = vertices[id.Index];
                return vertex.Tolerance == 0 ? vertex.Point : patch.Lift(location);
            }

            Point2d[] IncludeBoundarySplits(Point2d[] ring)
            {
                var refined = new List<Point2d>();
                foreach (var segment in PlanarArrangement.Segments([ring]))
                {
                    refined.Add(segment.Start);
                    var splitPoints = boundaryAnchors.Where(anchor => segment.Contains(anchor.Point, patch.Epsilon) &&
                        !Near(anchor.Point, segment.Start, patch.Epsilon) && !Near(anchor.Point, segment.End, patch.Epsilon))
                        .Select(anchor => anchor.Point).Distinct()
                        .OrderBy(point => PlanarSegment.Dot(PlanarSegment.Offset(point, segment.Start), segment.Direction));
                    foreach (var point in splitPoints)
                        if (!Near(point, refined[^1], patch.Epsilon))
                            refined.Add(point);
                }
                return refined.ToArray();
            }

            BrepVertexId VertexAt(Point2d point)
            {
                foreach (var anchor in anchors)
                    if (Near(anchor.Point, point, patch.Epsilon))
                        return anchor.Vertex;
                BrepVertexId id = new(vertices.Count);
                anchors.Add((point, id));
                vertices.Add(new(patch.Lift(point)));
                return id;
            }
        }

        var shells = new BrepShell[source.Shells.Length];
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = source.Shells[i];
            var sides = shell.Faces.ToArray().SelectMany(side => faceIds[side.Face.Index]
                .Select(id => side with { Face = id })).ToArray();
            shells[i] = new(shell.Region, sides, shell.WireEdges.ToArray(), shell.Vertex);
        }
        var body = new Brep(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(), shells, source.Regions.ToArray(),
            tolerance: source.Tolerance);
        // Remove superseded loop storage while preserving the new face indices.
        body = KeepFaces(body, Enumerable.Repeat(true, faces.Count).ToArray(), out var edgeMap, out var vertexMap);
        if (compactedEdges is not null)
            foreach (var (previous, mapped) in edgeMap)
                compactedEdges.Add(previous, mapped);
        if (compactedVertices is not null)
            foreach (var (previous, mapped) in vertexMap)
                compactedVertices.Add(previous, mapped);
        return (body, selection is { } chosen ? faceIds[chosen.Index].ToHashSet() : [], duplicates);
    }

    private static (int, int) EdgeKey(BrepVertexId a, BrepVertexId b) =>
        (Math.Min(a.Index, b.Index), Math.Max(a.Index, b.Index));

    private static bool Near(Point2d a, Point2d b, double epsilon) =>
        PlanarSegment.LengthOf(PlanarSegment.Offset(a, b)) <= epsilon;

    private static Bounds3d SupportBounds(BrepFace face)
    {
        var bounds = Bounds3d.Empty;
        foreach (var point in face.Surface.ControlPoints)
            bounds = bounds.Include(point);
        return bounds;
    }

    private static bool BoundsMeet(Bounds3d a, Bounds3d b) =>
        a.Min.X <= b.Max.X && b.Min.X <= a.Max.X && a.Min.Y <= b.Max.Y && b.Min.Y <= a.Max.Y &&
        a.Min.Z <= b.Max.Z && b.Min.Z <= a.Max.Z;

    internal static bool HasMatchedExtremalRim(Brep source, BrepFace planeFace, BrepFace other)
    {
        if (!planeFace.Surface.IsPlanar(out var plane, out _))
            return false;
        var surface = other.Surface;
        var epsilon = 1e-12 * Math.Max(1, SupportBounds(other).MaximumLength);
        var contacts = new List<int>();
        var side = 0;
        for (var i = 0; i < surface.ControlPoints.Length; i++)
        {
            var height = surface.ControlPoints[i].OffsetFrom(plane.Origin).Dot(plane.Normal);
            if (Math.Abs(height) <= epsilon)
                contacts.Add(i);
            else if (side != 0 && side != Math.Sign(height))
                return false;
            else
                side = Math.Sign(height);
        }
        if (contacts.Count == 0 || side == 0)
            return false;

        // A one-sided control hull can meet the plane only at a clamped side whose controls touch it.
        var countV = surface.ControlPointCountV;
        BSplineCurve? rim = null;
        if (contacts.All(i => i / countV == 0) && surface.KnotsU[0] == surface.DomainU.Start)
            rim = surface.CreateIsoCurveAtU(surface.DomainU.Start);
        else if (contacts.All(i => i / countV == surface.ControlPointCountU - 1) && surface.KnotsU[^1] == surface.DomainU.End)
            rim = surface.CreateIsoCurveAtU(surface.DomainU.End);
        else if (contacts.All(i => i % countV == 0) && surface.KnotsV[0] == surface.DomainV.Start)
            rim = surface.CreateIsoCurveAtV(surface.DomainV.Start);
        else if (contacts.All(i => i % countV == countV - 1) && surface.KnotsV[^1] == surface.DomainV.End)
            rim = surface.CreateIsoCurveAtV(surface.DomainV.End);
        return rim is not null && CoversRim(other, rim) && CoversRim(planeFace, rim);

        bool CoversRim(BrepFace face, BSplineCurve reference)
        {
            var interval = new ParameterInterval(reference.DomainStart, reference.DomainEnd);
            var covered = new List<ParameterInterval>();
            foreach (var loopId in face.Loops)
                foreach (var use in source.GetLoop(loopId).Edges)
                {
                    var edge = source.GetEdge(use.Edge);
                    var start = EdgePoint(edge, 0);
                    var end = EdgePoint(edge, 1);
                    if (Math.Abs(start.OffsetFrom(plane.Origin).Dot(plane.Normal)) > epsilon ||
                        Math.Abs(end.OffsetFrom(plane.Origin).Dot(plane.Normal)) > epsilon)
                        continue;
                    var candidate = BrepCurveGeometry.ToBoundedSpline(edge, epsilon / 8);
                    var candidateRange = new ParameterInterval(candidate.DomainStart, candidate.DomainEnd);
                    if (reference.FitsAlignedCurve(candidate, epsilon) || reference.FitsAlignedCurve(candidate.Reverse(), epsilon))
                        return true;
                    var ranges = reference.FindCoincidentSpans(candidate, interval, candidateRange, epsilon).ToArray();
                    if (Covers(candidateRange, ranges.Select(span => new ParameterInterval(span.SecondStartParameter, span.SecondEndParameter)).ToList()))
                        covered.AddRange(ranges.Select(span => span.FirstParameters));
                }
            return Covers(interval, covered);
        }
    }

    private sealed class PlanarImprintPatch(AffineSurfaceChart chart, Point2d[][] boundary, Bounds3d bounds)
    {
        internal Frame3d Frame => chart.Frame;
        internal Point2d[][] Boundary => boundary;
        internal Bounds3d Bounds => bounds;
        internal double Epsilon => chart.Resolution;
        internal List<PlanarSegment> Cuts { get; } = [];

        internal Point2d Project(Point3d point)
        {
            var local = Frame.ToLocal(point);
            return new(local.X, local.Y);
        }

        internal Point3d Lift(Point2d point) => Frame.ToWorld(new Point3d(point.X, point.Y, 0));

        internal Point2d ParameterPoint(Point2d point)
        {
            var uv = chart.ParametersOf(point);
            return new(chart.U.Clamp(uv.X), chart.V.Clamp(uv.Y));
        }

        internal static PlanarImprintPatch? TryCreate(Brep source, BrepFaceId id)
        {
            var face = source.GetFace(id);
            if (face.Loops.IsEmpty || !AffineSurfaceChart.TryCreate(face.Surface, out var chart))
                return null;

            var boundary = new Point2d[face.Loops.Length][];
            var bounds = Bounds3d.Empty;
            for (var i = 0; i < boundary.Length; i++)
            {
                var loop = source.GetLoop(face.Loops[i]);
                if (loop.TrimCount < (i == 0 ? 3 : 2) || loop.TrimCount != loop.Edges.Length)
                    return null;
                var ring = boundary[i] = new Point2d[loop.Edges.Length];
                for (var j = 0; j < ring.Length; j++)
                {
                    var use = loop.Edges[j];
                    var edge = source.GetEdge(use.Edge);
                    if (edge.StartVertex is null || edge.EndVertex is null || !IsStraight(edge.Curve))
                        return null;
                    var start = EdgePoint(edge, use.IsReversed ? 1 : 0);
                    var local = chart.Frame.ToLocal(start);
                    if (Math.Abs(local.Z) > chart.Resolution)
                        return null;
                    bounds = bounds.Include(start);
                    ring[j] = new(local.X, local.Y);
                }
            }
            return new(chart, boundary, bounds);
        }
    }
}
