namespace TedToolkit.Geometry.Record;

/// <summary>A source plane and its inward direction specifying a half-space.</summary>
public readonly record struct FacetHalfSpaceRecord(Coordinate3 Origin, Coordinate3 Inward)
{
    /// <summary>Builds a half-space from a placement's origin and its local Z direction.</summary>
    /// <param name="plane">The source placement for the plane.</param>
    /// <param name="reversed">Whether inward follows the opposite of the local Z direction.</param>
    public static FacetHalfSpaceRecord FromPlacement(FacetPlacementRecord plane, bool reversed = false) =>
        new(plane.Origin, reversed ? new(-plane.ZAxis.X, -plane.ZAxis.Y, -plane.ZAxis.Z) : plane.ZAxis);
}
