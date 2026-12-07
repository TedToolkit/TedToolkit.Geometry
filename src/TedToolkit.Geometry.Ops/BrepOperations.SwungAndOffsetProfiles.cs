using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Builds normalized swung sheet faces from portable trajectories and profiles.</summary>
    /// <param name="trajectories">The ordered XY trajectory curves.</param>
    /// <param name="profiles">The ordered radial profiles.</param>
    /// <param name="scale">The finite nonzero horizontal multiplier.</param>
    /// <param name="modelTolerance">The positive model tolerance for contact and assembly.</param>
    /// <param name="cancellationToken">Cancels curve preparation and surface assembly.</param>
    /// <returns>The portable sheet record.</returns>
    /// <seealso cref="BrepPrimitives.CreateSwungSheets"/>
    public static BrepRecord CreateSwungSheets(ReadOnlySpan<CurveRecord> trajectories, ReadOnlySpan<CurveRecord> profiles,
        double scale = 1, double modelTolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default) =>
        BrepConverter.ToRecord(BrepPrimitives.CreateSwungSheets(ReadSweepSection(trajectories), ReadSweepSection(profiles),
            scale, modelTolerance, cancellationToken));

    /// <summary>Builds the offset of a closed planar profile supplied as portable curves.</summary>
    /// <param name="curves">Bounded curves forming closed planar loops.</param>
    /// <param name="distance">The finite signed distance to offset.</param>
    /// <param name="side">The side or sides to offset.</param>
    /// <param name="roundCorners">Whether expanding corners use circular fillets.</param>
    /// <param name="shellRegion">Whether to retain the area between a one-sided offset and the source.</param>
    /// <param name="modelTolerance">The positive model tolerance for joins and offset intersections.</param>
    /// <param name="cancellationToken">Cancels curve preparation and face assembly.</param>
    /// <returns>The portable planar sheet record.</returns>
    /// <seealso cref="BrepPrimitives.CreateOffsetProfile"/>
    public static BrepRecord CreateOffsetProfile(ReadOnlySpan<CurveRecord> curves, double distance,
        CurveOffsetSide side = CurveOffsetSide.Left, bool roundCorners = false, bool shellRegion = false,
        double modelTolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default) =>
        BrepConverter.ToRecord(BrepPrimitives.CreateOffsetProfile(ReadSweepSection(curves), distance, side, roundCorners,
            shellRegion, modelTolerance, cancellationToken));
}
