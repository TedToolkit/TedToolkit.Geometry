using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Partitions a record face by curves on its support.</summary>
    /// <param name="body">The source body record.</param>
    /// <param name="face">The face ID in the source record.</param>
    /// <param name="curves">The bounded cutter records.</param>
    /// <param name="tolerance">The distance tolerance in model units, from 1e-9 through 1000.</param>
    /// <param name="cancellationToken">Cancels conversion and partitioning.</param>
    /// <returns>The edited record and its face fragments, or null if the curves do not partition the face.</returns>
    /// <inheritdoc cref="Brep.SplitFaceByCurves" path="/exception"/>
    public static (BrepRecord Body, ImmutableArray<BrepTrimRegion> Regions)? SplitFaceByCurves(BrepRecord body,
        BrepFaceId face, ReadOnlySpan<CurveRecord> curves, double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (curves.Length is < 1 or > 4096)
            throw new ArgumentException("Supply between one and 4096 curves.", nameof(curves));
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        var cutters = new ICurve3d[curves.Length];
        for (var i = 0; i < cutters.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            cutters[i] = CurveConverter.ToKernel(curves[i]);
        }
        return source.SplitFaceByCurves(face, cutters, tolerance, cancellationToken) is { } split
            ? (BrepConverter.ToRecordWithRadialUses(split.Body), split.Regions) : null;
    }

    /// <summary>Removes selected faces and their exclusively used topology from a new record.</summary>
    /// <param name="body">The source body record.</param>
    /// <param name="faces">The distinct face IDs in the source record.</param>
    /// <param name="cancellationToken">Cancels conversion and removal.</param>
    /// <returns>The remaining body as a portable record.</returns>
    /// <inheritdoc cref="Brep.RemoveFaces" path="/exception"/>
    public static BrepRecord RemoveFaces(BrepRecord body, ReadOnlySpan<BrepFaceId> faces, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        return BrepConverter.ToRecordWithRadialUses(source.RemoveFaces(faces, cancellationToken));
    }
}
