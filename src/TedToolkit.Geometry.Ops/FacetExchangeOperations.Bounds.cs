using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class FacetExchangeOperations
{
    /// <summary>Returns the smallest axis-aligned source box containing both supplied boxes.</summary>
    public static FacetMeshBoundsRecord UnionBounds(FacetMeshBoundsRecord first, FacetMeshBoundsRecord second)
    {
        var union = ReadBounds(first).Union(ReadBounds(second));
        return new(Write(union.Min), Write(union.Max));
    }

    /// <summary>Gets a direction's signed heading in radians from global positive X.</summary>
    public static double GetHeading(Coordinate2 direction) => Math.Atan2(direction.Y, direction.X);
}
