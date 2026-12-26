// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the placement, track collection, and hidden-line geometry in solidcore/src/hlr.rs.

using System.Collections.Immutable;
using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

/// <summary>A rigid instance of a B-rep definition.</summary>
/// <param name="Body">The index of the definition in the scene's body list.</param>
/// <param name="Frame">The frame mapping definition coordinates to world coordinates.</param>
public readonly record struct OrthographicPlacement(int Body, Frame3d Frame = default);

/// <summary>Controls which geometric tracks and face supports participate in a scene projection.</summary>
/// <param name="OmitTangentEdges">Whether to omit edges joining different supports tangentially.</param>
/// <param name="IncludeFreeform">Whether to trace and classify freeform spline supports.</param>
public readonly record struct OrthographicSceneOptions(bool OmitTangentEdges = false, bool IncludeFreeform = false)
{
    /// <summary>Gets the placements whose lines the projection should draw, in input order.</summary>
    /// <remarks>Default or empty draws every placement. Otherwise supply one flag per placement.
    /// Placements with a false flag can still occlude, split and cover other lines. Their lines
    /// are omitted or returned with empty pieces to preserve source indices.</remarks>
    public ImmutableArray<bool> DrawLines { get; init; }

    /// <summary>Gets the maximum number of edge and silhouette tracks before line filtering. Null allows 100,000.</summary>
    public int? MaximumTracks { get; init; }

    /// <summary>Gets the maximum number of visibility samples per scene query. Null allows 20,000,000.</summary>
    /// <remarks>Depth samples taken while bisecting visibility transitions count toward this limit.</remarks>
    public int? MaximumRays { get; init; }
    /// <summary>Gets the number of boundary chords per curve span, from 1 through 4,096. Null uses 256.</summary>
    /// <remarks>The largest sampled chord deviation expands the band of uncertain boundary hits.</remarks>
    public int? TrimSamplesPerSpan { get; init; }

    /// <summary>Gets the worker limit. Null and one run on the calling thread. Zero selects the limit automatically.</summary>
    /// <remarks>Positive values are capped at 64. Automatic mode keeps small phases on the calling thread.</remarks>
    public int? MaximumWorkers { get; init; }

    /// <summary>Gets the scheduler used by parallel phases. Null uses the .NET thread pool.</summary>
    public TaskScheduler? WorkerScheduler { get; init; }
}

/// <summary>The work limit reached by an orthographic scene query.</summary>
public enum OrthographicSceneLimit
{
    /// <summary>The number of supplied rigid placements.</summary>
    Placements,
    /// <summary>The number of output edge and silhouette tracks.</summary>
    Tracks,
    /// <summary>The number of visibility rays used to classify the tracks.</summary>
    Rays,
    /// <summary>The number of projected straight chord entries across the crossing grid.</summary>
    CrossingGrid,
    /// <summary>The number of candidate visits listed by the straight chord crossing grid.</summary>
    CrossingPairs,
}

/// <summary>Reports that the scene query exceeded one of its work limits.</summary>
public sealed class OrthographicSceneLimitException : InvalidOperationException
{
    internal OrthographicSceneLimitException(OrthographicSceneLimit limit, int maximum)
        : base($"The orthographic scene exceeded its {limit.ToString().ToLowerInvariant()} limit of {maximum}.")
    {
        Limit = limit;
        Maximum = maximum;
    }

    /// <summary>Gets the kind of work that reached its limit.</summary>
    public OrthographicSceneLimit Limit { get; }

    /// <summary>Gets the maximum count allowed for that work.</summary>
    public int Maximum { get; }
}

/// <summary>The original topology identified by a projected line.</summary>
public abstract record OrthographicSceneSource
{
    private OrthographicSceneSource() { }

    /// <summary>An edge of the definition.</summary>
    /// <param name="Id">The original edge index.</param>
    /// <param name="IsTangent">Whether its two supports meet tangentially.</param>
    public sealed record Edge(BrepEdgeId Id, bool IsTangent) : OrthographicSceneSource;

    /// <summary>A silhouette within a curved face or a group of faces on one support.</summary>
    /// <param name="Face">The original face, or the first face of the support group.</param>
    public sealed record Silhouette(BrepFaceId Face) : OrthographicSceneSource;
}

/// <summary>A projected portion of a placed edge or silhouette.</summary>
/// <param name="Interval">The portion's interval on its spatial source curve.</param>
/// <param name="Visibility">The sampled depth classification.</param>
/// <param name="Geometry">The planar geometry in the requested projection frame.</param>
/// <param name="MaximumSampledDeviation">The measured spatial source deviation, or null for analytic or exact spline geometry.</param>
public sealed record OrthographicScenePiece(ParameterInterval Interval, OrthographicVisibility Visibility,
    ImmutableArray<PlanarCurvePiece> Geometry, double? MaximumSampledDeviation)
{
    /// <summary>Gets whether coincident pieces cover the projected geometry over this entire portion.</summary>
    /// <remarks>A visible piece can cover a hidden or uncertain piece. Earlier lines can also cover
    /// duplicates of the same definite visibility. The source portion and its visibility are retained.</remarks>
    public bool IsCovered { get; init; }

    internal bool IsAnalyticProjection { get; init; }
}

/// <summary>The projected portions of one source track, in traversal order.</summary>
/// <param name="Placement">The index of the rigid instance in the scene.</param>
/// <param name="Source">The source topology on the body definition.</param>
/// <param name="Pieces">The portions in intrinsic parameter order.</param>
public sealed record OrthographicSceneLine(int Placement, OrthographicSceneSource Source, ImmutableArray<OrthographicScenePiece> Pieces);

/// <summary>A face excluded from silhouette tracing or depth classification.</summary>
/// <param name="Placement">The index of the face's placed body.</param>
/// <param name="Face">The face on the original definition.</param>
public readonly record struct OrthographicUnsupportedFace(int Placement, BrepFaceId Face);

/// <summary>Geometric output of an orthographic scene query.</summary>
/// <param name="Lines">Projected edge and silhouette tracks in placement order.</param>
/// <param name="UnsupportedFaces">Faces excluded from the supported silhouette search.</param>
public sealed record OrthographicSceneProjection(ImmutableArray<OrthographicSceneLine> Lines,
    ImmutableArray<OrthographicUnsupportedFace> UnsupportedFaces);

/// <summary>Projects the edge and silhouette geometry of rigidly placed B-reps.</summary>
public static class OrthographicScene
{
    private const int MaximumPlacements = 100_000;
    private const int DefaultMaximumRays = 20_000_000;
    private const double MaximumCoordinate = 1e12;

    /// <summary>Returns placed source tracks, projected pieces, and sampled visibility in an orthographic frame.</summary>
    /// <param name="definitions">The reusable B-rep definitions.</param>
    /// <param name="placements">The rigid instances in output order.</param>
    /// <param name="view">The orthographic frame whose Z axis points toward the observer.</param>
    /// <param name="options">Track selection, preparation and execution options.</param>
    /// <param name="cancellationToken">Cancels preparation, tracing, depth classification and geometry readback.</param>
    /// <returns>The projected scene and excluded face IDs.</returns>
    /// <remarks>Seams are omitted. Shared support silhouettes retain their first face ID. Each source interval
    /// uses the original edge parameters or the spatial silhouette's parameters. Computation is centered
    /// on the scene and the geometry is returned relative to the supplied view origin.</remarks>
    /// <exception cref="ArgumentException">The drawing flag count is invalid, a placement, definition or view is invalid, or a placed
    /// body enclosure exceeds 10¹² model units in absolute value along any world axis.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A placement names a definition outside the supplied list,
    /// a track, ray, or worker limit is negative, or the trim sample count is outside 1 through 4,096.</exception>
    /// <exception cref="OrthographicSceneLimitException">The scene exceeds a placement, track, straight crossing or ray limit. No partial result is returned.</exception>
    /// <exception cref="ArithmeticException">A required preparation or projection exceeds available precision.</exception>
    /// <exception cref="NotSupportedException">A source curve has no supported bounded projection.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static OrthographicSceneProjection Project(ReadOnlySpan<Brep> definitions, ReadOnlySpan<OrthographicPlacement> placements,
        Frame3d view, OrthographicSceneOptions options = default, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (placements.Length > MaximumPlacements)
            throw new OrthographicSceneLimitException(OrthographicSceneLimit.Placements, MaximumPlacements);
        if (options.MaximumTracks is < 0 || options.MaximumRays is < 0)
            throw new ArgumentOutOfRangeException(nameof(options), "The track and ray limits must be nonnegative.");
        if (options.TrimSamplesPerSpan is < 1 or > OrthographicTrimBoundary.MaximumSamples)
            throw new ArgumentOutOfRangeException(nameof(options), "Trim samples per span must be between 1 and 4,096.");
        if (options.MaximumWorkers is < 0)
            throw new ArgumentOutOfRangeException(nameof(options), "The worker limit must be nonnegative.");
        if (!view.Origin.IsFinite || !view.IsValid())
            throw new ArgumentException("The projection frame must be finite and orthonormal.", nameof(view));
        var draw = options.DrawLines;
        if (!draw.IsDefaultOrEmpty && draw.Length != placements.Length)
            throw new ArgumentException("Supply one drawing flag per placement or an empty selection.", nameof(options));
        if (!draw.IsDefaultOrEmpty && !draw.Contains(false))
            draw = default;
        var localViewFrame = view.Translate(default(Point3d).OffsetFrom(view.Origin));
        var screens = draw.IsDefaultOrEmpty ? null : new Bounds2d[placements.Length];
        var prepared = new Dictionary<int, CenteredDefinition>();
        var center = PrepareScene(definitions, placements, prepared, localViewFrame, screens, cancellationToken, out var scale);
        var apart = SeparatePlacements(screens, draw, scale, cancellationToken, out var wanted);
        var screenShift = view.DropToPlane(center);
        var maximumTracks = options.MaximumTracks ?? MaximumPlacements;
        var workers = new OrthographicWorkers(options.MaximumWorkers, options.WorkerScheduler);
        var bodies = new Brep[placements.Length];
        var transforms = new Transform3d[placements.Length];
        var edgeTracks = new List<OrthographicOcclusionTrack>();
        var edgeSources = new List<OrthographicSceneSource>();
        var edgeOffsets = new int[placements.Length + 1];
        var mapped = new Dictionary<OrthographicPlacement, Brep>();
        for (var i = 0; i < placements.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var placement = placements[i];
            var definition = prepared[placement.Body];
            var translation = placement.Frame.Origin.OffsetFrom(center)
                .Add(placement.Frame.ToWorld(definition.Anchor.OffsetFrom(default)));
            var transform = transforms[i] = Transform3d.FromFrame(placement.Frame).WithOrigin(translation.AsPoint());
            if (!mapped.TryGetValue(placement, out var body))
            {
                body = definition.Body.Transform(transform);
                mapped.Add(placement, body);
            }
            bodies[i] = body;
            edgeOffsets[i] = edgeTracks.Count;
            body.AddSceneEdgeTracks(i, options.OmitTangentEdges, maximumTracks, edgeTracks, edgeSources, cancellationToken);
        }
        edgeOffsets[^1] = edgeTracks.Count;

        var requestIndices = new Dictionary<(int Body, Vector3d Direction), int>();
        var requests = new List<SilhouetteRequest>();
        var placementRequests = new int[placements.Length];
        var sampled = new Dictionary<int, OrthographicTrimBoundary?[]>();
        var placedTrims = new PlacedOrthographicTrims[placements.Length];
        var trimSamples = options.TrimSamplesPerSpan ?? OrthographicTrimBoundary.DefaultSamples;
        for (var i = 0; i < placements.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var placement = placements[i];
            var definition = prepared[placement.Body].Body;
            if (!sampled.TryGetValue(placement.Body, out var trims))
            {
                trims = definition.SampleOrthographicTrims(trimSamples, cancellationToken);
                sampled.Add(placement.Body, trims);
            }
            placedTrims[i] = new(trims, transforms[i]);
            // Every face remains a ray blocker. Disjoint muted instances need only the support dispositions.
            var direction = placement.Frame.ToLocal(view.ZAxis);
            if (!requestIndices.TryGetValue((placement.Body, direction), out var request))
            {
                request = requests.Count;
                requestIndices.Add((placement.Body, direction), request);
                requests.Add(new(placement.Body, direction, 0));
            }
            placementRequests[i] = request;
            var current = requests[request];
            requests[request] = current with { Placements = current.Placements + (apart?[i] == true ? 0 : 1) };
        }

        // hlr.rs::silhouette_sets and trace_silhouette_set. A definition seen along one direction
        // shares its supports across placements. Submit each support once, even for a single body.
        var plans = workers.Map(requests.Count, 16, (i, token) =>
        {
            var request = requests[i];
            if (!Frame3d.TryCreateFromStep(default, request.Direction, default, out var localView))
                throw new ArithmeticException("A placed view direction exceeds available precision.");
            var faces = new List<BrepFaceId>();
            var sets = prepared[request.Body].Body.PrepareSilhouetteSets(localView, options.IncludeFreeform,
                token, faces, sampled[request.Body], trace: request.Placements > 0);
            return (Sets: sets, Faces: faces, Tracks: new List<SpatialSilhouetteTrack>());
        }, cancellationToken);

        long trackCount = edgeTracks.Count;
        var jobs = plans.SelectMany((plan, i) => plan.Sets.Select(set => (Request: i, Trace: set))).ToArray();
        var results = workers.Map(jobs.Length, 1, (i, token) =>
        {
            var job = jobs[i];
            var spatial = new List<SpatialSilhouetteTrack>();
            var output = new Brep.SilhouetteOutput(spatial);
            job.Trace(output, token);
            var count = (long)spatial.Count * requests[job.Request].Placements;
            if (Interlocked.Add(ref trackCount, count) > maximumTracks)
                throw new OrthographicSceneLimitException(OrthographicSceneLimit.Tracks, maximumTracks);
            return (Tracks: spatial, Faces: output.Unsupported);
        }, cancellationToken);

        // Only the ordered reduction writes shared per-request results.
        for (var i = 0; i < jobs.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var plan = plans[jobs[i].Request];
            plan.Tracks.AddRange(results[i].Tracks);
            plan.Faces.AddRange(results[i].Faces);
        }
        foreach (var plan in plans)
            plan.Faces.Sort(static (a, b) => a.Index.CompareTo(b.Index));

        var tracks = new List<OrthographicOcclusionTrack>((int)trackCount);
        var sources = new List<(OrthographicSceneSource Source, bool IsCertifiedSphere)>((int)trackCount);
        var unsupported = ImmutableArray.CreateBuilder<OrthographicUnsupportedFace>();
        for (var i = 0; i < placements.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var silhouettes = plans[placementRequests[i]];
            foreach (var face in silhouettes.Faces)
                unsupported.Add(new(i, face));
            if (apart?[i] == true)
                continue;
            for (var j = edgeOffsets[i]; j < edgeOffsets[i + 1]; j++)
            {
                tracks.Add(edgeTracks[j]);
                sources.Add((edgeSources[j], false));
            }

            var transform = transforms[i];
            foreach (var silhouette in silhouettes.Tracks)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var source = transform == Transform3d.Identity ? silhouette.Source :
                    new ProjectedCurveTrack(Brep.MapCurve(silhouette.Source.Curve, transform), silhouette.Source.Interval);
                tracks.Add(new(source, i, silhouette.IncidentFaces)
                    { SampledDeviation = silhouette.SampledDeviation.GetValueOrDefault(), IsSilhouette = true });
                sources.Add((new OrthographicSceneSource.Silhouette(silhouette.Face), silhouette.IsCertifiedSphere));
            }
        }

        var excludedFaces = unsupported.ToImmutable();
        OrthographicChordWork.Check(tracks, localViewFrame, scale, wanted, draw, localViewFrame.DropToPlane(center),
            cancellationToken);
        var needed = OrthographicSceneCoverage.NeededTracks(CollectionsMarshal.AsSpan(tracks), draw,
            localViewFrame, scale, workers, cancellationToken);
        var spans = OrthographicOcclusion.Classify(CollectionsMarshal.AsSpan(tracks), bodies, localViewFrame, options.IncludeFreeform,
            addBodyBoundaries: false, excludedFaces, options.MaximumRays ?? DefaultMaximumRays, placedTrims, workers,
            cancellationToken, out var sceneSize, needed);
        var lines = ImmutableArray.CreateBuilder<OrthographicSceneLine>(tracks.Count);
        for (var i = 0; i < tracks.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var track = tracks[i];
            var placement = track.Body!.Value;
            var pieces = ImmutableArray.CreateBuilder<OrthographicScenePiece>(spans[i].Length);
            var (source, isCertifiedSphere) = sources[i];
            var deviation = track.SampledDeviation != 0 || source is OrthographicSceneSource.Silhouette &&
                track.Source.Curve is Polyline3d ? (double?)track.SampledDeviation : null;
            foreach (var span in spans[i])
            {
                var (geometry, isAnalytic) = ProjectPiece(track.Source.Curve, span.Interval, source, isCertifiedSphere,
                    source is OrthographicSceneSource.Edge edge ? bodies[placement].GetEdge(edge.Id).CurveLabel : null,
                    localViewFrame, bodies[placement].Tolerance);
                pieces.Add(new(span.Interval, span.Visibility, geometry, deviation) { IsAnalyticProjection = isAnalytic });
            }
            lines.Add(new(placement, source, pieces.MoveToImmutable()));
        }
        var covered = OrthographicSceneCoverage.Mark(lines.MoveToImmutable(), CollectionsMarshal.AsSpan(tracks), localViewFrame,
            sceneSize, workers, cancellationToken, draw);
        if (screenShift != default)
            covered = ShiftDrawing(covered, screenShift, cancellationToken);
        return new(covered, excludedFaces);
    }

    // solidcore-hlr/src/hlr.rs::WantedBoxes. Use the same placed bounds
    // for the scene scale and for each body's projected range.
    private static bool[]? SeparatePlacements(Bounds2d[]? screens, ImmutableArray<bool> draw,
        double scale, CancellationToken token, out List<Bounds2d>? grown)
    {
        grown = null;
        if (screens is null)
            return null;

        grown = [];
        for (var i = 0; i < screens.Length; i++)
            if (draw[i])
                grown.Add(screens[i].Expand(1e-4 * scale));

        var apart = new bool[screens.Length];
        for (var i = 0; i < screens.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            if (draw[i])
                continue;
            apart[i] = true;
            foreach (var box in grown)
            {
                var screen = screens[i];
                if (screen.Min.X <= box.Max.X && box.Min.X <= screen.Max.X &&
                    screen.Min.Y <= box.Max.Y && box.Min.Y <= screen.Max.Y)
                {
                    apart[i] = false;
                    break;
                }
            }
        }
        return apart;
    }

    private static Point3d PrepareScene(ReadOnlySpan<Brep> definitions, ReadOnlySpan<OrthographicPlacement> placements,
        Dictionary<int, CenteredDefinition> prepared, Frame3d view, Bounds2d[]? screens, CancellationToken cancellationToken, out double scale)
    {
        var scene = Bounds3d.Empty;
        for (var index = 0; index < placements.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var placement = placements[index];
            if ((uint)placement.Body >= definitions.Length)
                throw new ArgumentOutOfRangeException(nameof(placements), "A placement names an unavailable definition.");
            if (!placement.Frame.Origin.IsFinite || !placement.Frame.IsValid())
                throw new ArgumentException("A placement requires a finite rigid frame.", nameof(placements));
            if (!prepared.TryGetValue(placement.Body, out var definition))
            {
                var body = definitions[placement.Body] ??
                    throw new ArgumentException("A referenced definition is null.", nameof(definitions));
                var vertices = Bounds3d.Empty;
                foreach (var vertex in body.Vertices)
                    vertices = vertices.Include(vertex.Point);
                var anchor = vertices.IsInitial ? default : vertices.Midpoint;
                var centered = body.Translate(default(Point3d).OffsetFrom(anchor));
                definition = new(centered, anchor, centered.GetBounds(modelTolerance: 0));
                prepared.Add(placement.Body, definition);
            }
            var (min, max) = definition.Bounds.IsInitial
                ? (definition.Anchor, definition.Anchor)
                : (definition.Bounds.Min.Along(definition.Anchor.OffsetFrom(default), 1),
                   definition.Bounds.Max.Along(definition.Anchor.OffsetFrom(default), 1));
            for (var corner = 0; corner < 8; corner++)
            {
                var p = placement.Frame.ToWorld(new Point3d((corner & 1) == 0 ? min.X : max.X,
                    (corner & 2) == 0 ? min.Y : max.Y, (corner & 4) == 0 ? min.Z : max.Z));
                if (!(Math.Abs(p.X) <= MaximumCoordinate && Math.Abs(p.Y) <= MaximumCoordinate && Math.Abs(p.Z) <= MaximumCoordinate))
                    throw new ArgumentException("A placed body exceeds the orthographic scene coordinate range.", nameof(placements));
                scene = scene.Include(p);
                if (screens is not null)
                    screens[index] = screens[index].Include(view.DropToPlane(p));
            }
        }
        scale = scene.IsInitial ? 1 : Math.Max(scene.Size.Length, 1e-6);
        return scene.IsInitial ? default : scene.Midpoint;
    }

    private static ImmutableArray<OrthographicSceneLine> ShiftDrawing(ImmutableArray<OrthographicSceneLine> lines,
        Point2d offset, CancellationToken cancellationToken)
    {
        var result = ImmutableArray.CreateBuilder<OrthographicSceneLine>(lines.Length);
        foreach (var line in lines)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var pieces = ImmutableArray.CreateBuilder<OrthographicScenePiece>(line.Pieces.Length);
            foreach (var piece in line.Pieces)
                pieces.Add(piece with { Geometry = [.. piece.Geometry.Select(ShiftPiece)] });
            result.Add(line with { Pieces = pieces.MoveToImmutable() });
        }
        return result.MoveToImmutable();

        Point2d Move(Point2d point)
        {
            var shifted = new Point2d(point.X + offset.X, point.Y + offset.Y);
            return double.IsFinite(shifted.X) && double.IsFinite(shifted.Y) ? shifted :
                throw new ArithmeticException("The projected geometry exceeds the finite coordinate range.");
        }

        PlanarCurvePiece ShiftPiece(PlanarCurvePiece piece) => piece switch
        {
            PlanarCurvePiece.Point point => new PlanarCurvePiece.Point(Move(point.Position)),
            PlanarCurvePiece.Circle circle => circle with { Center = Move(circle.Center) },
            PlanarCurvePiece.Arc arc => arc with { Center = Move(arc.Center), Start = Move(arc.Start), End = Move(arc.End) },
            PlanarCurvePiece.Ellipse ellipse => ellipse with { Center = Move(ellipse.Center), MajorEnd = Move(ellipse.MajorEnd) },
            PlanarCurvePiece.Spline spline => spline with { Controls = [.. spline.Controls.Select(Move)] },
            PlanarCurvePiece.Segment { Geometry: ProfileLine line } => new PlanarCurvePiece.Segment(new ProfileLine(Move(line.Start), Move(line.End))),
            PlanarCurvePiece.Segment { Geometry: ProfileArc arc } => new PlanarCurvePiece.Segment(arc with { Center = Move(arc.Center) }),
            PlanarCurvePiece.Segment { Geometry: ProfileConic conic } => new PlanarCurvePiece.Segment(
                conic with { First = Move(conic.First), Apex = Move(conic.Apex), Last = Move(conic.Last) }),
            PlanarCurvePiece.Segment { Geometry: ProfileBezier bezier } => new PlanarCurvePiece.Segment(
                new ProfileBezier([.. bezier.Controls.Select(Move)])),
            _ => throw new NotSupportedException("A projected piece has no planar translation."),
        };
    }

    private readonly record struct CenteredDefinition(Brep Body, Point3d Anchor, Bounds3d Bounds);
    private readonly record struct SilhouetteRequest(int Body, Vector3d Direction, int Placements);

    private static (ImmutableArray<PlanarCurvePiece> Geometry, bool IsAnalytic) ProjectPiece(ICurve3d curve,
        ParameterInterval interval, OrthographicSceneSource source, bool isCertifiedSphere, ICurve3d? label, Frame3d frame, double tolerance)
    {
        var first = curve.Evaluate(interval.Min);
        var last = curve.Evaluate(interval.Max, SplineKnotSide.Left);
        if (curve is Line3d or LineSegment3d)
        {
            var a = frame.ToLocal(first);
            var b = frame.ToLocal(last);
            var start = new Point2d(a.X, a.Y);
            var end = new Point2d(b.X, b.Y);
            if (!(double.IsFinite(start.X) && double.IsFinite(start.Y) && double.IsFinite(end.X) && double.IsFinite(end.Y)))
                throw new ArithmeticException("A projected line exceeds available precision.");
            PlanarCurvePiece projectedLine = start == end
                ? new PlanarCurvePiece.Point(start)
                : new PlanarCurvePiece.Segment(new ProfileLine(start, end));
            return ([projectedLine], true);
        }
        if (source is OrthographicSceneSource.Silhouette)
        {
            var silhouette = curve switch
            {
                Circle3d circle => Brep.ProjectSilhouetteCircle(circle, interval.Min, interval.Max, frame),
                Polyline3d polyline => Brep.ProjectSilhouetteChords(polyline, interval.Min, interval.Max, frame),
                _ => null,
            };
            if (silhouette is not null)
            {
                var isAnalyticSphere = isCertifiedSphere && silhouette is (PlanarCurvePiece.Circle or PlanarCurvePiece.Arc) &&
                    curve is Circle3d sphereCircle && HasUnitCircleProjection(sphereCircle.Frame, frame);
                return ([silhouette], isAnalyticSphere);
            }
        }
        var readingTolerance = Math.Max(tolerance, 1e-7);
        var edge = new BrepEdge(curve, interval, null, null) { CurveLabel = label };
        var projected = PlanarProfileEdgeReader.Project(edge, frame, readingTolerance, reversed: false, parallelOnly: false,
            (first, last), readingTolerance) ?? throw new NotSupportedException("A scene source interval could not be projected.");
        if (source is OrthographicSceneSource.Edge && projected is not PlanarCurvePiece.Point)
            return (PlanarOutline.TidyStretch([projected]), false);
        return ([projected], false);
    }

    private static bool HasUnitCircleProjection(Frame3d circle, Frame3d view)
    {
        // The circle path retains the source radius. Its two projected unit axes must preserve lengths and angles.
        var x = new Vector2d(circle.XAxis.Dot(view.XAxis), circle.XAxis.Dot(view.YAxis));
        var y = new Vector2d(circle.YAxis.Dot(view.XAxis), circle.YAxis.Dot(view.YAxis));
        var roundoff = CertifiedGeometry.Gamma(64);
        return Math.Abs(x.LengthSquared - 1) <= roundoff && Math.Abs(y.LengthSquared - 1) <= roundoff &&
            Math.Abs(x.Dot(y)) <= roundoff;
    }
}
