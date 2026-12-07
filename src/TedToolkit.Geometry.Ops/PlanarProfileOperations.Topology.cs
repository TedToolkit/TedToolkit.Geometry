using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class PlanarProfileOperations
{
    /// <summary>Lifts a portable segment to an exact spatial curve in the supplied frame.</summary>
    /// <param name="segment">The planar segment definition.</param>
    /// <param name="frame">The orthonormal placement frame.</param>
    /// <param name="level">The signed normal offset of the placed curve.</param>
    /// <returns>The portable support curve and its forward interval.</returns>
    /// <inheritdoc cref="PlanarProfilePlacement.Lift" path="/exception"/>
    public static PlacedProfileCurveRecord LiftSegment(ProfileSegmentRecord segment, FrameRecord frame, double level = 0)
    {
        var placed = PlanarProfilePlacement.Lift(PlanarProfileConverter.ToKernel(segment), FrameConverter.ToKernel(frame), level);
        return new(CurveConverter.ToRecord(placed.Curve), new(placed.Interval.Min, placed.Interval.Max));
    }

    /// <summary>Splits a portable region into its simple material and hole loops.</summary>
    /// <param name="region">The oriented planar region in either winding.</param>
    /// <param name="joinTolerance">The positive base distance. Repeated vertices match below ten times this distance.</param>
    /// <returns>The material and hole loops, each counterclockwise.</returns>
    /// <inheritdoc cref="PlanarProfileTopology.PrepareLoops" path="/exception"/>
    public static (ImmutableArray<PlanarProfileLoopRecord> Material, ImmutableArray<PlanarProfileLoopRecord> Holes)
        PrepareTopologyLoops(PlanarProfileRegionRecord region, double joinTolerance)
    {
        var (material, holes) = PlanarProfileTopology.PrepareLoops(PlanarProfileConverter.ToKernel(region), joinTolerance);
        return ([.. material.Select(PlanarProfileConverter.ToRecord)], [.. holes.Select(PlanarProfileConverter.ToRecord)]);
    }

    /// <summary>Extrudes a portable planar region to a capped boundary representation.</summary>
    /// <param name="region">The closed material loop with its interior hole loops.</param>
    /// <param name="frame">The orthonormal placement frame whose normal is the extrusion direction.</param>
    /// <param name="lowerLevel">The signed normal level of the lower cap.</param>
    /// <param name="upperLevel">The signed normal level of the upper cap.</param>
    /// <param name="joinTolerance">The positive base tolerance for matching profile joints.</param>
    /// <param name="zoneTolerance">The positive distance for circular edge construction.</param>
    /// <returns>The resulting manifold solid in portable form.</returns>
    /// <inheritdoc cref="BrepPrimitives.CreateProfilePrism" path="/exception"/>
    public static BrepRecord ExtrudeRegion(PlanarProfileRegionRecord region, FrameRecord frame, double lowerLevel,
        double upperLevel, double joinTolerance = 1e-7, double zoneTolerance = Brep.DefaultTolerance) =>
        BrepConverter.ToRecord(BrepPrimitives.CreateProfilePrism(PlanarProfileConverter.ToKernel(region),
            FrameConverter.ToKernel(frame), lowerLevel, upperLevel, joinTolerance, zoneTolerance));
}
