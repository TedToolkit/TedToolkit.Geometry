using System.Collections.Immutable;
using System.Text.Json.Serialization;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>A portable rigid instance of a B-rep definition.</summary>
/// <param name="Body">The index of the definition in the supplied record list.</param>
/// <param name="Frame">The rigid frame mapping the definition to world coordinates.</param>
public readonly record struct OrthographicPlacementRecord(int Body, FrameRecord Frame);

/// <summary>A portable geometric portion of a projected scene track.</summary>
/// <param name="Interval">The interval in the source curve's original parameters.</param>
/// <param name="Visibility">The sampled depth classification.</param>
/// <param name="Geometry">Planar curve records in the projection frame.</param>
/// <param name="MaximumSampledDeviation">The measured spatial source deviation, or null for exact geometry.</param>
public sealed record OrthographicScenePieceRecord(ParameterInterval Interval, OrthographicVisibility Visibility,
    ImmutableArray<PlanarCurvePieceRecord> Geometry, double? MaximumSampledDeviation)
{
    /// <inheritdoc cref="OrthographicScenePiece.IsCovered"/>
    public bool IsCovered { get; init; }

    /// <summary>Gets the explicit projection accuracy when classified.</summary>
    /// <remarks>Direct line projections, including point images, and exact circular images of certified spherical
    /// silhouettes are analytic. Unclassified projections retain their spatial deviation where available.</remarks>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public CurveAccuracyRecord? Accuracy { get; init; }
}

/// <summary>A projected track belonging to one placement.</summary>
/// <param name="Placement">The index of the placed definition.</param>
/// <param name="Source">The original edge or face ID.</param>
/// <param name="Pieces">The projected portions in intrinsic parameter order.</param>
public sealed record OrthographicSceneLineRecord(int Placement, OrthographicSceneSource Source,
    ImmutableArray<OrthographicScenePieceRecord> Pieces);

/// <summary>The portable geometry and support status of an orthographic scene.</summary>
/// <param name="Lines">Projected tracks in scene order.</param>
/// <param name="UnsupportedFaces">Faces excluded from the supported silhouette search.</param>
public sealed record OrthographicSceneProjectionRecord(ImmutableArray<OrthographicSceneLineRecord> Lines,
    ImmutableArray<OrthographicUnsupportedFace> UnsupportedFaces);

/// <summary>Projects a scene described by portable B-rep and placement records.</summary>
public static class OrthographicSceneOperations
{
    /// <summary>Returns the projected geometry and visibility of the placeable definitions.</summary>
    /// <param name="definitions">The portable B-rep definitions.</param>
    /// <param name="placements">The rigid placements in output order.</param>
    /// <param name="view">The projection frame whose Z axis points toward the observer.</param>
    /// <param name="options">Track selection, preparation and execution options.</param>
    /// <param name="cancellationToken">Cancels conversion or the scene query.</param>
    /// <returns>The portable projected outlines and excluded faces.</returns>
    /// <inheritdoc cref="OrthographicScene.Project" path="/remarks|/exception"/>
    public static OrthographicSceneProjectionRecord Project(ReadOnlySpan<BrepRecord> definitions,
        ReadOnlySpan<OrthographicPlacementRecord> placements, FrameRecord view, OrthographicSceneOptions options = default,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var bodies = new Brep[definitions.Length];
        for (var i = 0; i < definitions.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            bodies[i] = BrepConverter.ToKernel(definitions[i]);
        }
        var pose = new OrthographicPlacement[placements.Length];
        for (var i = 0; i < placements.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            pose[i] = new(placements[i].Body, FrameConverter.ToKernel(placements[i].Frame));
        }
        var projection = OrthographicScene.Project(bodies, pose, FrameConverter.ToKernel(view), options, cancellationToken);
        return new([.. projection.Lines.Select(line => new OrthographicSceneLineRecord(line.Placement, line.Source,
            [.. line.Pieces.Select(piece => new OrthographicScenePieceRecord(piece.Interval, piece.Visibility,
                [.. piece.Geometry.Select(PlanarProfileConverter.ToRecord)], piece.MaximumSampledDeviation)
                {
                    IsCovered = piece.IsCovered,
                    Accuracy = piece.IsAnalyticProjection ? new CurveAccuracyRecord.Analytic() : null,
                })]))],
            projection.UnsupportedFaces);
    }
}
