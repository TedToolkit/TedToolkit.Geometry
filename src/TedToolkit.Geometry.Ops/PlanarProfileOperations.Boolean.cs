using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class PlanarProfileOperations
{
    /// <summary>Combines two sets of portable planar regions while retaining exact portions of their boundaries.</summary>
    /// <param name="first">The first operand's regions and their holes.</param>
    /// <param name="second">The second operand's regions and their holes.</param>
    /// <param name="operation">Union, intersection, or subtraction of the second operand from the first.</param>
    /// <param name="tolerance">The planar reading tolerance in model units, from 10⁻⁹ through 1.</param>
    /// <param name="cancellationToken">Cancels boundary traversal and classification.</param>
    /// <returns>The resulting portable regions, or an empty array when no material remains.</returns>
    /// <inheritdoc cref="PlanarProfileBoolean.Combine" path="/exception"/>
    public static ImmutableArray<PlanarProfileRegionRecord> Boolean(ReadOnlySpan<PlanarProfileRegionRecord> first,
        ReadOnlySpan<PlanarProfileRegionRecord> second, PlanarBooleanOperation operation, double tolerance = 1e-7,
        CancellationToken cancellationToken = default) => BooleanCore(first, second, operation, tolerance, cancellationToken, maximumWork: null);

    /// <summary>Combines two sets of portable planar regions within a caller-specified work limit.</summary>
    /// <param name="first">The first operand's regions and their holes.</param>
    /// <param name="second">The second operand's regions and their holes.</param>
    /// <param name="operation">Union, intersection, or subtraction of the second operand from the first.</param>
    /// <param name="tolerance">The planar reading tolerance in model units, from 10⁻⁹ through 1.</param>
    /// <param name="cancellationToken">Cancels boundary traversal and classification.</param>
    /// <param name="maximumWork">The nonnegative number of arrangement checkpoints permitted for this call.</param>
    /// <returns>The resulting portable regions, or an empty array when no material remains.</returns>
    /// <remarks>One unit is charged for each normalized input region, region combination, outer contact edge,
    /// candidate contact pair in the X sweep, classified source edge, classified edge interval, indexed boundary fragment,
    /// assembled loop start, and traversed boundary fragment. The conversion and initial profile validation precede
    /// those checkpoints. Valid empty-operand operations can complete at zero work.</remarks>
    /// <inheritdoc cref="PlanarProfileBoolean.Combine" path="/exception"/>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="maximumWork"/> is negative.</exception>
    /// <exception cref="PlanarBooleanWorkLimitException">The operation reached its first checkpoint beyond the limit.</exception>
    public static ImmutableArray<PlanarProfileRegionRecord> Boolean(ReadOnlySpan<PlanarProfileRegionRecord> first,
        ReadOnlySpan<PlanarProfileRegionRecord> second, PlanarBooleanOperation operation, double tolerance,
        CancellationToken cancellationToken, long maximumWork) => BooleanCore(first, second, operation, tolerance, cancellationToken, maximumWork);

    private static ImmutableArray<PlanarProfileRegionRecord> BooleanCore(ReadOnlySpan<PlanarProfileRegionRecord> first,
        ReadOnlySpan<PlanarProfileRegionRecord> second, PlanarBooleanOperation operation, double tolerance,
        CancellationToken cancellationToken, long? maximumWork)
    {
        var geometry = PlanarProfileBoolean.CombineCore(ReadRegions(first), ReadRegions(second), operation, tolerance, cancellationToken, maximumWork);
        // Empty operands retain the authored segment order, winding, and record representations.
        ImmutableArray<PlanarProfileRegionRecord> result = (first.IsEmpty || second.IsEmpty) &&
            operation is PlanarBooleanOperation.Union or PlanarBooleanOperation.Difference
            ? [.. (operation == PlanarBooleanOperation.Union && first.IsEmpty ? second : first)]
            : [.. geometry.Select(PlanarProfileConverter.ToRecord)];
        cancellationToken.ThrowIfCancellationRequested();
        return result;
    }

    /// <summary>Unites portable planar regions in their own coordinates and extrudes the resulting material.</summary>
    /// <param name="regions">The portable regions and their holes.</param>
    /// <param name="frame">The placement frame whose normal is the extrusion direction.</param>
    /// <param name="lowerLevel">The signed normal level of the lower cap.</param>
    /// <param name="upperLevel">The signed normal level of the upper cap.</param>
    /// <param name="cancellationToken">Cancels region normalization and solid assembly.</param>
    /// <returns>A portable manifold body with every separated solid.</returns>
    /// <inheritdoc cref="BrepPrimitives.CreateCompoundProfilePrism" path="/exception"/>
    public static BrepRecord ExtrudeRegions(ReadOnlySpan<PlanarProfileRegionRecord> regions, FrameRecord frame, double lowerLevel,
        double upperLevel, CancellationToken cancellationToken = default) =>
        BrepConverter.ToRecord(BrepPrimitives.CreateCompoundProfilePrism(ReadRegions(regions), FrameConverter.ToKernel(frame),
            lowerLevel, upperLevel, cancellationToken));

    private static PlanarProfileRegion[] ReadRegions(ReadOnlySpan<PlanarProfileRegionRecord> regions)
    {
        var result = new PlanarProfileRegion[regions.Length];
        for (var i = 0; i < result.Length; i++)
            result[i] = PlanarProfileConverter.ToKernel(regions[i]);
        return result;
    }
}
