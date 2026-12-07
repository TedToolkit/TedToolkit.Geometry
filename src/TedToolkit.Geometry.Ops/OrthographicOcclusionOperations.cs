using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>A portable spatial track with optional ownership in the occluder list.</summary>
/// <param name="Source">The curve record and its intrinsic interval.</param>
/// <param name="Body">The optional index of the owning body.</param>
/// <param name="IncidentFaces">The incident faces in the owning body's record order.</param>
public readonly record struct OrthographicOcclusionTrackRecord(ProjectedCurveTrackRecord Source, int? Body = null,
    ImmutableArray<BrepFaceId> IncidentFaces = default);

/// <summary>Queries geometric occlusion of portable orthographic tracks.</summary>
public static class OrthographicOcclusionOperations
{
    /// <summary>Partitions each portable curve by visibility against the supplied portable bodies.</summary>
    /// <param name="tracks">The portable curves and their intrinsic intervals.</param>
    /// <param name="bodies">The portable occluding B-reps in world coordinates.</param>
    /// <param name="frame">The portable projection frame whose Z axis points toward the observer.</param>
    /// <param name="includeFreeform">Whether regular freeform spline faces can establish definite occlusion.</param>
    /// <param name="cancellationToken">Cancels conversion, track preparation, contact searches and ray evaluation.</param>
    /// <returns>The visibility intervals in each track's original parameterization.</returns>
    /// <inheritdoc cref="OrthographicOcclusion.Classify" path="/remarks|/exception"/>
    public static ImmutableArray<ImmutableArray<OrthographicOcclusionSpan>> Classify(
        ReadOnlySpan<OrthographicOcclusionTrackRecord> tracks, ReadOnlySpan<BrepRecord> bodies, FrameRecord frame,
        bool includeFreeform = false, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var worldTracks = new OrthographicOcclusionTrack[tracks.Length];
        for (var i = 0; i < tracks.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var track = tracks[i];
            worldTracks[i] = new(new(CurveConverter.ToKernel(track.Source.Curve), track.Source.Interval), track.Body, track.IncidentFaces);
        }
        var worldBodies = new Brep[bodies.Length];
        for (var i = 0; i < bodies.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            worldBodies[i] = BrepConverter.ToKernel(bodies[i]);
        }
        return OrthographicOcclusion.Classify(worldTracks, worldBodies, FrameConverter.ToKernel(frame), includeFreeform, cancellationToken);
    }
}
