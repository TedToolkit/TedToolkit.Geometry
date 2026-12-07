using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

/// <summary>Identifies the same named source edge in the old sketch and the replacement projection.</summary>
/// <param name="Previous">The old curve address in the authored sketch.</param>
/// <param name="Replacement">The address in the replacement projection's local curve collections.</param>
/// <param name="Reversed">The directed edge reversal when the endpoints have no unique geometric correspondence.</param>
public readonly record struct SketchLinkedCurveMatch2d(SketchCurveRef2d Previous, SketchCurveRef2d Replacement,
    bool Reversed = false);

/// <summary>Records how an old curve reference follows a projected link rebuild.</summary>
/// <param name="Previous">The old curve address.</param>
/// <param name="Current">The corresponding curve address in the rebuilt request.</param>
/// <param name="IsPartial">Whether only a surviving span or the supporting circle matched.</param>
/// <param name="IsReversed">Whether the stored traversal changed direction.</param>
/// <param name="RetainsIdentity">Whether the new curve inherits this old curve's identity.</param>
public readonly record struct SketchLinkCurveRebinding2d(SketchCurveRef2d Previous, SketchCurveRef2d Current,
    bool IsPartial, bool IsReversed, bool RetainsIdentity);

/// <summary>Contains a rebuilt sketch and its correspondence to the previous addresses.</summary>
public readonly ref struct SketchLinkRebuild2d
{
    internal SketchLinkRebuild2d(SketchSolveRequest2d request, ImmutableArray<int> pointMap,
        ImmutableArray<SketchLinkCurveRebinding2d> curves, ImmutableArray<SketchConstraintRef2d> removedConstraints,
        ImmutableArray<int> linkedPoints, ImmutableArray<SketchCurveRef2d> linkedCurves)
    {
        Request = request;
        PointMap = pointMap;
        Curves = curves;
        RemovedConstraints = removedConstraints;
        LinkedPoints = linkedPoints;
        LinkedCurves = linkedCurves;
    }

    /// <summary>Gets the geometry and retained constraints ready for solving.</summary>
    public SketchSolveRequest2d Request { get; }

    /// <summary>Gets the new point address for each old point. An unmatched, retired point maps to −1.</summary>
    public ImmutableArray<int> PointMap { get; }

    /// <summary>Gets the retained curve references, including attached curves outside the link.</summary>
    public ImmutableArray<SketchLinkCurveRebinding2d> Curves { get; }

    /// <summary>Gets the original addresses of constraints whose operands or extents no longer exist.</summary>
    public ImmutableArray<SketchConstraintRef2d> RemovedConstraints { get; }

    /// <summary>Gets the point addresses owned by the rebuilt link for a later refresh.</summary>
    public ImmutableArray<int> LinkedPoints { get; }

    /// <summary>Gets the curve addresses owned by the rebuilt link, including newly projected curves.</summary>
    public ImmutableArray<SketchCurveRef2d> LinkedCurves { get; }

    /// <summary>Rebinds an offset source to a surviving whole edge and adjusts its traversal.</summary>
    /// <param name="source">The previous source address and direction.</param>
    /// <param name="rebound">The updated source when its whole edge survives.</param>
    /// <returns>Whether the offset can continue using the source.</returns>
    public bool TryRebindOffsetSource(SketchOffsetSource2d source, out SketchOffsetSource2d rebound)
    {
        foreach (var match in Curves)
            if (match.Previous == source.Curve && match.RetainsIdentity && !match.IsPartial)
            {
                rebound = new(match.Current, source.Forward != match.IsReversed);
                return true;
            }
        rebound = default;
        return false;
    }
}
