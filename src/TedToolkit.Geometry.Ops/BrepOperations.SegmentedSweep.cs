using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Sweeps portable section records along a certified chain of lines and turns.</summary>
    /// <param name="profile">The section curves in world coordinates.</param>
    /// <param name="segments">The directed segments in traversal order.</param>
    /// <param name="capEnds">Whether to require a closed, capped solid.</param>
    /// <param name="modelTolerance">The positive finite profile and sewing tolerance.</param>
    /// <returns>The portable swept body and three placement motions.</returns>
    public static (BrepRecord Body, SweepPathPlacements Placements) SweepSegmented(ReadOnlySpan<CurveRecord> profile,
        ReadOnlySpan<SweepPathSegment> segments, bool capEnds = true, double modelTolerance = 1e-5)
    {
        var result = BrepPrimitives.CreateSegmentedSweep(ReadSweepSection(profile), segments, capEnds, modelTolerance);
        return (BrepConverter.ToRecord(result.Body), result.Placements);
    }

    private static ICurve3d[] ReadSweepSection(ReadOnlySpan<CurveRecord> profile)
    {
        var section = new ICurve3d[profile.Length];
        for (var i = 0; i < section.Length; i++)
            section[i] = CurveConverter.ToKernel(profile[i]);
        return section;
    }
}
