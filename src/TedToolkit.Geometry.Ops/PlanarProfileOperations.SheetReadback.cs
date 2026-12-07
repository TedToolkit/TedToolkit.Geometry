using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>The portable regions read from a planar sheet.</summary>
/// <param name="Regions">The canonically ordered regions with oriented holes.</param>
/// <param name="Touching">Whether distinct input faces share a topological vertex.</param>
public sealed record PlanarSheetProfileRecords(ImmutableArray<PlanarProfileRegionRecord> Regions, bool Touching);

public static partial class PlanarProfileOperations
{
    /// <summary>Reads the portable sheet's spatial boundaries as exact profile segments in the given frame.</summary>
    /// <param name="sheet">The portable sheet body.</param>
    /// <param name="frame">The frame supplying the plane axes and coordinate origin.</param>
    /// <param name="tolerance">The positive reading distance in model units.</param>
    /// <param name="cancellationToken">Cancels the face and edge traversal.</param>
    /// <returns>The portable planar regions and whether the sheet contains faces that share a vertex.</returns>
    /// <inheritdoc cref="Brep.ReadPlanarSheetProfiles" path="/exception"/>
    public static PlanarSheetProfileRecords ReadSheetProfiles(BrepRecord sheet, FrameRecord frame, double tolerance = 1e-7,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var profiles = BrepConverter.ToKernel(sheet).ReadPlanarSheetProfiles(FrameConverter.ToKernel(frame), tolerance, cancellationToken);
        return new([.. profiles.Regions.Select(PlanarProfileConverter.ToRecord)], profiles.Touching);
    }
}
