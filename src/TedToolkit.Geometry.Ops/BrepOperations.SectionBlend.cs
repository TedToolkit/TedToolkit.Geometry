using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Reads section blend frames from an ordered chain of edges in a portable body.</summary>
    /// <param name="record">The body containing the edges and their incident faces.</param>
    /// <param name="chain">The edge IDs in traversal order.</param>
    /// <param name="leave">The finite direction, with length at least 1e-12, to project onto the support face at each station.</param>
    /// <param name="stations">The number of evenly spaced arc-length stations, from two through 257.</param>
    /// <param name="minimumInPlaneShare">The minimum part of the unit direction kept by the tangent plane at the first edge's midpoint.</param>
    /// <returns>The frames in chain order, including both endpoints.</returns>
    /// <seealso cref="Brep.GetSectionBlendFrames"/>
    public static ImmutableArray<SectionBlendFrame> GetSectionBlendFrames(BrepRecord record, ReadOnlySpan<BrepEdgeId> chain,
        Vector3d leave, int stations, double minimumInPlaneShare = 0) =>
        BrepConverter.ToKernel(record).GetSectionBlendFrames(chain, leave, stations, minimumInPlaneShare);

    /// <summary>Reads section blend frames leaving outward from a support face across the selected edge chain.</summary>
    /// <param name="record">The body containing the edges and their incident faces.</param>
    /// <param name="chain">The edge IDs in traversal order.</param>
    /// <param name="toward">The finite direction, with length at least 1e-12, used to choose the support face.</param>
    /// <param name="stations">The number of evenly spaced arc-length stations, from two through 257.</param>
    /// <returns>The frames in chain order, including both endpoints.</returns>
    /// <seealso cref="Brep.GetOutwardSectionBlendFrames"/>
    public static ImmutableArray<SectionBlendFrame> GetOutwardSectionBlendFrames(BrepRecord record, ReadOnlySpan<BrepEdgeId> chain,
        Vector3d toward, int stations) =>
        BrepConverter.ToKernel(record).GetOutwardSectionBlendFrames(chain, toward, stations);

    /// <summary>Builds a single spline sheet through the supplied blend sections and end conditions.</summary>
    /// <param name="definition">The portable sections, end conditions and motions.</param>
    /// <param name="tolerance">The finite nonnegative model-space tolerance for the boundary topology.</param>
    /// <returns>The sheet with its original definition attached to the face.</returns>
    /// <exception cref="ArgumentNullException">The definition is null.</exception>
    /// <exception cref="ArgumentException">The definition or tolerance is invalid.</exception>
    public static BrepRecord CreateSectionBlendSheet(SectionBlendDefinitionRecord definition, double tolerance = Brep.DefaultTolerance) =>
        BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateSectionBlendSheet(SurfaceConverter.ToSectionBlendDefinition(definition), tolerance));
}
