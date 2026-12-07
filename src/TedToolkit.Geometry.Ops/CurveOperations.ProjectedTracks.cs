using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>A portable curve and the source interval to partition in projection.</summary>
/// <param name="Curve">The record defining the spatial curve.</param>
/// <param name="Interval">The bounded interval in the record's intrinsic parameters.</param>
public readonly record struct ProjectedCurveTrackRecord(CurveRecord Curve, ParameterInterval Interval);

public static partial class CurveOperations
{
    /// <summary>Finds source-parameter cuts at the projected contacts of bounded portable curves.</summary>
    /// <param name="tracks">The portable curves, in result order.</param>
    /// <param name="frame">The orthographic projection frame.</param>
    /// <param name="tolerance">The finite nonnegative positional tolerance in the projection plane.</param>
    /// <param name="cancellationToken">Cancels conversion or contact search between curve pairs.</param>
    /// <returns>One array of cuts per track, including its two interval endpoints.</returns>
    /// <inheritdoc cref="ProjectedCurveTracks.FindCuts" path="/remarks|/exception"/>
    public static ImmutableArray<ImmutableArray<double>> FindProjectedTrackCuts(ReadOnlySpan<ProjectedCurveTrackRecord> tracks,
        FrameRecord frame, double tolerance = 1e-8, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var spatial = new ProjectedCurveTrack[tracks.Length];
        for (var i = 0; i < tracks.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            spatial[i] = new(CurveConverter.ToKernel(tracks[i].Curve), tracks[i].Interval);
        }
        return ProjectedCurveTracks.FindCuts(spatial, FrameConverter.ToKernel(frame), tolerance, cancellationToken);
    }
}
