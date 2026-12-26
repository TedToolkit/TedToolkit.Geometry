// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the ray depth margins and visibility interval classification in solidcore/src/hlr.rs.

using System.Collections.Immutable;
using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

/// <summary>The geometric visibility of a projected source interval.</summary>
public enum OrthographicVisibility
{
    /// <summary>No closer face occludes the interval at the query samples.</summary>
    Visible,
    /// <summary>A closer face occludes the interval at the query samples.</summary>
    Hidden,
    /// <summary>A boundary, grazing, near-depth, or unavailable support prevents a definite decision.</summary>
    Uncertain,
}

/// <summary>A spatial track to classify in an orthographic projection.</summary>
/// <param name="Source">The original curve and its interval.</param>
/// <param name="Body">The optional index of the owning body in the supplied scene.</param>
/// <param name="IncidentFaces">Faces on that body that supply the track's own-surface ray margin.</param>
public readonly record struct OrthographicOcclusionTrack(ProjectedCurveTrack Source, int? Body = null,
    ImmutableArray<BrepFaceId> IncidentFaces = default)
{
    internal double SampledDeviation { get; init; }
    internal bool IsSilhouette { get; init; }
}

/// <summary>A source interval having one sampled visibility classification.</summary>
/// <param name="Interval">The interval in the curve's intrinsic parameterization.</param>
/// <param name="Visibility">The geometric visibility state.</param>
public readonly record struct OrthographicOcclusionSpan(ParameterInterval Interval, OrthographicVisibility Visibility);

/// <summary>Classifies the visibility of spatial curves against faces in an orthographic projection.</summary>
public static class OrthographicOcclusion
{
    /// <summary>Partitions each spatial track by visibility against the supplied bodies.</summary>
    /// <param name="tracks">The bounded spatial tracks to classify.</param>
    /// <param name="bodies">The occluding B-reps in world coordinates.</param>
    /// <param name="frame">The orthonormal projection frame whose Z axis points toward the observer.</param>
    /// <param name="includeFreeform">Whether regular freeform spline faces can establish definite occlusion.</param>
    /// <param name="cancellationToken">Cancels track preparation, contact searches and ray evaluation.</param>
    /// <returns>Ordered visibility intervals in each track's source parameters.</returns>
    /// <remarks>Projected boundaries and silhouettes provide cut candidates. A trimmed silhouette endpoint
    /// on an owned incident edge also cuts it at the nearest spatial parameter. Five interior depth samples classify
    /// each cut interval, and changes between samples are bisected. Excluded face bounds cut the tracks into
    /// additional potential occlusion intervals. Boundaries, grazing hits, and very close hits contribute
    /// uncertainty unless a later test proves occlusion.</remarks>
    /// <exception cref="ArgumentException">A supplied body or track is invalid, or the frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A track interval, owner, or incident face index is invalid.</exception>
    /// <exception cref="ArithmeticException">The scene or a required projection exceeds the available precision.</exception>
    /// <exception cref="NotSupportedException">A track or boundary cannot be prepared for projected intersection.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static ImmutableArray<ImmutableArray<OrthographicOcclusionSpan>> Classify(ReadOnlySpan<OrthographicOcclusionTrack> tracks,
        ReadOnlySpan<Brep> bodies, Frame3d frame, bool includeFreeform = false, CancellationToken cancellationToken = default) =>
        Classify(tracks, bodies, frame, includeFreeform, addBodyBoundaries: true, [], maximumRays: null, [], default, cancellationToken, out _);

    internal static ImmutableArray<ImmutableArray<OrthographicOcclusionSpan>> Classify(ReadOnlySpan<OrthographicOcclusionTrack> tracks,
        ReadOnlySpan<Brep> bodies, Frame3d frame, bool includeFreeform, bool addBodyBoundaries,
        ImmutableArray<OrthographicUnsupportedFace> excludedFaces, int? maximumRays, ReadOnlySpan<PlacedOrthographicTrims> placedTrims,
        OrthographicWorkers workers, CancellationToken cancellationToken, out double sceneSize, bool[]? needed = null)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!frame.Origin.IsFinite || !frame.IsValid())
            throw new ArgumentException("The projection frame must be finite and orthonormal.", nameof(frame));
        var boundaries = new List<ProjectedCurveTrack>(tracks.Length);
        var contacts = new OrthographicSilhouetteContacts();
        foreach (var track in tracks)
        {
            if (track.Body is { } owner)
            {
                if ((uint)owner >= bodies.Length)
                    throw new ArgumentOutOfRangeException(nameof(tracks), "The track owner is outside the scene.");
                var body = bodies[owner] ?? throw new ArgumentException("The scene contains a null body.", nameof(bodies));
                if (!track.IncidentFaces.IsDefaultOrEmpty)
                    foreach (var face in track.IncidentFaces)
                        if ((uint)face.Index >= body.Faces.Length)
                            throw new ArgumentOutOfRangeException(nameof(tracks), "An incident face is outside its owner.");
            }
            else if (!track.IncidentFaces.IsDefaultOrEmpty)
                throw new ArgumentException("Incident faces require an owning body.", nameof(tracks));
            contacts.Register(boundaries.Count, track);
            boundaries.Add(track.Source);
        }

        var faces = new List<OcclusionFace>();
        var bounds = Bounds3d.Empty;
        for (var i = 0; i < bodies.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var body = bodies[i] ?? throw new ArgumentException("The scene contains a null body.", nameof(bodies));
            var trims = placedTrims.IsEmpty ? default : placedTrims[i];
            foreach (var face in body.PrepareOcclusionFaces(i, includeFreeform, trims, cancellationToken))
            {
                bounds = bounds.Union(face.Bounds);
                faces.Add(face);
            }
        }
        if (faces.Count == 0)
        {
            sceneSize = 1;
            // Validate the input curves and their ranges through the shared preparation path.
            ProjectedCurveTracks.FindCuts(CollectionsMarshal.AsSpan(boundaries), 0, frame, 0, cancellationToken, workers);
            var emptyScene = ImmutableArray.CreateBuilder<ImmutableArray<OrthographicOcclusionSpan>>(tracks.Length);
            foreach (var track in tracks)
                emptyScene.Add([new(track.Source.Interval, OrthographicVisibility.Visible)]);
            return emptyScene.MoveToImmutable();
        }

        var size = Math.Max(1e-6, bounds.Size.Length);
        if (!double.IsFinite(size))
            throw new ArithmeticException("The occluding scene exceeds available precision.");
        sceneSize = size;
        var unsupported = new HashSet<OrthographicUnsupportedFace>(excludedFaces);
        if (addBodyBoundaries)
            AddBodyBoundaries(bodies, frame, includeFreeform, size, boundaries, unsupported, contacts, cancellationToken);

        var cuts = ProjectedCurveTracks.FindCuts(CollectionsMarshal.AsSpan(boundaries), tracks.Length, frame,
            1e-9 * size, cancellationToken, workers, needed, contacts.IsIncidentSilhouette);
        var classifier = new VisibilityClassifier(faces, frame.ZAxis, size, maximumRays);
        var shadows = new OrthographicShadowIndex(faces, frame, unsupported, cancellationToken);
        var results = workers.Map(tracks, 16, (i, track, token) =>
            needed?[i] == false ? ImmutableArray<OrthographicOcclusionSpan>.Empty :
            classifier.Classify(track, contacts.Split(track, cuts[i], size, token),
                shadows.Intervals(track.Source, frame, token), token), cancellationToken);
        return ImmutableCollectionsMarshal.AsImmutableArray(results);
    }

    private static void AddBodyBoundaries(ReadOnlySpan<Brep> bodies, Frame3d frame, bool includeFreeform, double size,
        List<ProjectedCurveTrack> boundaries, HashSet<OrthographicUnsupportedFace> unsupported,
        OrthographicSilhouetteContacts contacts, CancellationToken cancellationToken)
    {
        for (var bodyIndex = 0; bodyIndex < bodies.Length; bodyIndex++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var body = bodies[bodyIndex];
            if (body.Faces.IsEmpty)
                continue;
            foreach (var edge in body.Edges)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (edge.Interval.Length > 0)
                    boundaries.Add(ReadBoundary(edge, Math.Max(body.Tolerance / 8, size * 1e-10)));
            }
            var silhouettes = new List<SpatialSilhouetteTrack>();
            foreach (var face in body.AddSpatialSilhouetteTracks(frame, includeFreeform, silhouettes, cancellationToken))
                unsupported.Add(new(bodyIndex, face));
            foreach (var silhouette in silhouettes)
            {
                cancellationToken.ThrowIfCancellationRequested();
                contacts.Register(boundaries.Count, new(silhouette.Source, bodyIndex, silhouette.IncidentFaces) { IsSilhouette = true });
                boundaries.Add(silhouette.Source);
            }
        }
    }

    private static ProjectedCurveTrack ReadBoundary(BrepEdge edge, double tolerance)
    {
        if (ExactCurveSplineForm.Read(edge.Curve, edge.Interval) is not null)
            return new(edge.Curve, edge.Interval);
        var spline = BrepCurveGeometry.ToBoundedSpline(edge.Curve, edge.Interval, tolerance);
        return new(spline, new(spline.DomainStart, spline.DomainEnd));
    }

    private sealed class VisibilityClassifier(List<OcclusionFace> faces, Vector3d toward, double sceneSize, int? maximumRays)
    {
        private const double GrazingAngle = 1e-6;
        private readonly double _rounding = 1e-12 * sceneSize;
        private readonly double _near = 1e-6 * sceneSize;
        private long _rays;

        internal ImmutableArray<OrthographicOcclusionSpan> Classify(OrthographicOcclusionTrack track, ImmutableArray<double> cuts,
            ImmutableArray<ParameterInterval> shadows, CancellationToken cancellationToken)
        {
            var spans = ImmutableArray.CreateBuilder<OrthographicOcclusionSpan>();
            if (!shadows.IsEmpty)
            {
                var divided = new SortedSet<double>(cuts);
                foreach (var shadow in shadows)
                {
                    divided.Add(shadow.Min);
                    divided.Add(shadow.Max);
                }
                cuts = [.. divided];
            }
            var shadowIndex = 0;
            Span<double> stations = stackalloc double[5];
            Span<OrthographicVisibility> values = stackalloc OrthographicVisibility[5];
            for (var i = 1; i < cuts.Length; i++)
            {
                var start = cuts[i - 1];
                var end = cuts[i];
                for (var j = 0; j < stations.Length; j++)
                {
                    stations[j] = double.Lerp(start, end, (2 * j + 1) / 10d);
                    values[j] = At(track, stations[j], cancellationToken);
                }
                for (var j = 1; j < stations.Length; j++)
                {
                    var preceding = values[j - 1];
                    if (values[j] == preceding)
                        continue;
                    var lower = stations[j - 1];
                    var upper = stations[j];
                    for (var k = 0; k < 40; k++)
                    {
                        var middle = double.Lerp(lower, upper, .5);
                        if (At(track, middle, cancellationToken) == preceding)
                            lower = middle;
                        else
                            upper = middle;
                    }
                    var cut = double.Lerp(lower, upper, .5);
                    Add(start, cut, preceding);
                    start = cut;
                }
                Add(start, end, values[^1]);
            }
            return spans.ToImmutable();

            void Add(double start, double end, OrthographicVisibility state)
            {
                if (!(end > start))
                    return;
                var middle = double.Lerp(start, end, .5);
                while (shadowIndex < shadows.Length && shadows[shadowIndex].Max <= middle)
                    shadowIndex++;
                if (state == OrthographicVisibility.Visible && shadowIndex < shadows.Length && shadows[shadowIndex].Min <= middle)
                    state = OrthographicVisibility.Uncertain;
                if (spans.Count > 0 && spans[^1].Visibility == state)
                    spans[^1] = new(new(spans[^1].Interval.Min, end), state);
                else
                    spans.Add(new(new(start, end), state));
            }
        }

        private OrthographicVisibility At(OrthographicOcclusionTrack track, double t, CancellationToken cancellationToken)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (maximumRays is { } limit && Interlocked.Increment(ref _rays) > limit)
                throw new OrthographicSceneLimitException(OrthographicSceneLimit.Rays, limit);
            var origin = track.Source.Curve.Evaluate(t);
            var ray = new Line3d(origin, toward);
            var uncertain = false;
            Span<OrthographicRayRoot> roots = stackalloc OrthographicRayRoot[16];
            Span<SurfacePointDrop> coneWitnesses = stackalloc SurfacePointDrop[OrthographicConeChart.MaximumWitnessCount];
            foreach (var face in faces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (face.Region is not { } region)
                    continue;
                var own = track.Body == face.Body && !track.IncidentFaces.IsDefaultOrEmpty && track.IncidentFaces.Contains(face.Id);
                var step = own ? Math.Max(Math.Max(1e-9 * sceneSize, 1e-6 * face.Size),
                    2 * Math.Sqrt(2 * face.Size * track.SampledDeviation)) : _rounding;
                var planeDepth = double.NaN;
                var alignment = 0d;
                if (face.Plane is { } plane)
                {
                    alignment = plane.Normal.Dot(toward);
                    if (Math.Abs(alignment) < 1e-12)
                        continue;
                    planeDepth = plane.Origin.OffsetFrom(origin).Dot(plane.Normal) / alignment;
                    if (planeDepth + face.PlaneDeviation / Math.Abs(alignment) < step)
                        continue;
                }
                var precision = Math.Max(_rounding, 1e-10 * face.Size);
                if (!TryReadRayInterval(origin, toward, face.Bounds, step, precision, out var range))
                    continue;
                try
                {
                    // The supporting plane can be hit just outside the trim's UV box.
                    // There the sampled boundary still determines whether the hit is uncertain.
                    if (face.AffineChart is { } chart)
                    {
                        if (!range.Contains(planeDepth))
                            continue;
                        var hit = origin.Along(toward, planeDepth);
                        var uv = chart.ParametersOf(hit);
                        if (face.IsNearBoundary(region, uv, hit))
                            uncertain = true;
                        else
                        {
                            var location = region.Classify(uv, out _);
                            if (location == FaceUvRegion.UvLocation.Boundary ||
                                location == FaceUvRegion.UvLocation.Inside && (Math.Abs(alignment) < GrazingAngle || !own && planeDepth < _near))
                                uncertain = true;
                            else if (location == FaceUvRegion.UvLocation.Inside)
                                return OrthographicVisibility.Hidden;
                        }
                        continue;
                    }
                    if (face.Analytic is { } analytic &&
                        OrthographicAnalyticRays.TryFind(analytic, ray, range, roots, out var count, cancellationToken))
                    {
                        for (var i = 0; i < count; i++)
                        {
                            var root = roots[i];
                            var point = origin.Along(toward, root.Depth);
                            var tolerance = Math.Max(precision, 1e-7 * (1 + face.Size));
                            if (face.ConeChart is { } cone)
                            {
                                if (!cone.TryFindWitnesses(point, tolerance, coneWitnesses, out var witnessCount))
                                    uncertain = true;
                                foreach (var candidate in coneWitnesses[..witnessCount])
                                    if (IsDefiniteHit(candidate))
                                        return OrthographicVisibility.Hidden;
                            }
                            else if (face.Surface.TryDropPoint(point, out var hit, mode: SurfacePointDropMode.OnSurface,
                                distanceTolerance: tolerance) && IsDefiniteHit(hit))
                                return OrthographicVisibility.Hidden;

                            bool IsDefiniteHit(SurfacePointDrop candidate)
                            {
                                var uv = candidate.Parameters;
                                if (face.IsNearBoundary(region, uv, candidate.Point))
                                {
                                    uncertain = true;
                                    return false;
                                }
                                var location = region.Classify(uv, out _);
                                if (location == FaceUvRegion.UvLocation.Outside)
                                    return false;
                                var grazing = root.Grazing || !face.Surface.TryEvaluateNormal(uv.X, uv.Y, out var normal) ||
                                    Math.Abs(normal.Dot(toward)) < GrazingAngle;
                                if (location == FaceUvRegion.UvLocation.Boundary || grazing || !own && root.Depth < _near)
                                {
                                    uncertain = true;
                                    return false;
                                }
                                return true;
                            }
                        }
                        continue;
                    }
                    var hits = face.Surface.FindCurveContacts(ray, precision, range, region.Domain, includePoints: true, cancellationToken);
                    foreach (var hit in hits.Points)
                    {
                        var depth = hit.SurfacePoint.OffsetFrom(origin).Dot(toward);
                        if (depth < step)
                            continue;
                        var uv = hit.SurfaceParameters;
                        var location = region.Classify(uv, out _);
                        if (location == FaceUvRegion.UvLocation.Boundary || face.IsNearBoundary(region, uv, hit.SurfacePoint))
                        {
                            uncertain = true;
                            continue;
                        }
                        if (location != FaceUvRegion.UvLocation.Inside)
                            continue;
                        if (!face.Surface.TryEvaluateNormal(uv.X, uv.Y, out var normal, hit.SurfaceUSide, hit.SurfaceVSide) ||
                            Math.Abs(normal.Dot(toward)) < GrazingAngle || !own && depth < _near)
                            uncertain = true;
                        else
                            return OrthographicVisibility.Hidden;
                    }
                    foreach (var overlap in hits.Overlaps)
                    {
                        var interval = overlap.CurveParameters;
                        var uv = overlap.Trace.EvaluateUv(double.Lerp(interval.Min, interval.Max, .5));
                        if (region.Classify(uv, out _) != FaceUvRegion.UvLocation.Outside)
                            uncertain = true;
                    }
                }
                catch (Exception ex) when (ex is ArithmeticException or NotSupportedException)
                {
                    uncertain = true;
                }
            }
            return uncertain ? OrthographicVisibility.Uncertain : OrthographicVisibility.Visible;
        }
    }

    private static bool TryReadRayInterval(Point3d origin, Vector3d direction, Bounds3d bounds, double minimum, double pad,
        out ParameterInterval interval)
    {
        var lower = minimum;
        var upper = double.PositiveInfinity;
        interval = default;
        if (!Clip(origin.X, direction.X, bounds.Min.X, bounds.Max.X) ||
            !Clip(origin.Y, direction.Y, bounds.Min.Y, bounds.Max.Y) ||
            !Clip(origin.Z, direction.Z, bounds.Min.Z, bounds.Max.Z) || !(upper >= lower && double.IsFinite(upper)))
            return false;
        interval = new(lower, upper);
        return true;

        bool Clip(double point, double speed, double min, double max)
        {
            if (Math.Abs(speed) < 1e-300)
                return min - pad <= point && point <= max + pad;
            var a = (min - point - pad) / speed;
            var b = (max - point + pad) / speed;
            lower = Math.Max(lower, Math.Min(a, b));
            upper = Math.Min(upper, Math.Max(a, b));
            return lower <= upper;
        }
    }
}

internal sealed record OcclusionFace(int Body, BrepFaceId Id, BSplineSurface Surface, FaceUvRegion? Region,
    Bounds3d Bounds, double Size, Plane3d? Plane, double PlaneDeviation, ISurface3d? Analytic, PlacedOrthographicTrims? Trims,
    AffineSurfaceChart? AffineChart, OrthographicConeChart? ConeChart)
{
    internal bool IsNearBoundary(FaceUvRegion region, Point2d uv, Point3d hit) => Trims?.Faces[Id.Index] is { } boundary
        ? boundary.IsNear(Trims.ToDefinition(hit), 1e-7 * Size)
        : region.IsNearBoundary(uv, hit, 1e-7 * Size);

}

public sealed partial class Brep
{
    internal List<OcclusionFace> PrepareOcclusionFaces(int body, bool includeFreeform, PlacedOrthographicTrims? trims,
        CancellationToken cancellationToken)
    {
        var faces = new List<OcclusionFace>(_faces.Length);
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = _faces[i];
            var surface = face.Surface;
            var id = new BrepFaceId(i);
            var bounds = surface.GetControlNetBounds();
            var plane = surface.IsPlanar(out var planar, out var deviation) ? (Plane3d?)planar : null;
            FaceUvRegion? region = null;
            ISurface3d? analytic = null;
            AffineSurfaceChart? affine = null;
            OrthographicConeChart? coneChart = null;
            try
            {
                if (face.ProceduralBlend is null)
                {
                    analytic = plane.HasValue ? null :
                        ReadAnalyticFootSupport(face)?.Surface ?? surface.RecognizeAnalyticSupport(torusClearance: 0);
                    if (plane.HasValue || includeFreeform || analytic is not null)
                        region = new(this, face);
                    if (analytic is ConeSurface3d cone && region is not null &&
                        !OrthographicConeChart.TryPrepare(surface, cone, region.Domain, out coneChart))
                    {
                        analytic = null;
                        if (!includeFreeform)
                            region = null;
                    }
                    if (plane.HasValue && trims?.Faces[i] is not null && AffineSurfaceChart.TryCreate(surface, out var chart))
                        affine = chart;
                }
            }
            catch (Exception ex) when (ex is ArithmeticException or NotSupportedException)
            {
                // An unreadable trim can affect visibility within its support bounds.
            }
            faces.Add(new(body, id, surface, region, bounds, bounds.Size.Length, plane, deviation, analytic, trims, affine, coneChart));
        }
        return faces;
    }
}
