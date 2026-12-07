using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>An affine map specified by the images of the origin and each coordinate axis.</summary>
public readonly record struct FacetAxisMapRecord(Coordinate3 Origin, Coordinate3 XAxis, Coordinate3 YAxis, Coordinate3 ZAxis);

/// <summary>An inner placement, an optional affine map and an outer placement, applied in that order.</summary>
public readonly record struct FacetMappedFrameRecord(FacetPlacementRecord? Outer, FacetAxisMapRecord? Map, FacetPlacementRecord? Inner);

/// <summary>The right-handed placement, scaled direction and depth of an orthogonally mapped sweep.</summary>
public sealed record FacetMappedSweepRecord(FacetPlacementRecord Placement, Coordinate3 Direction, double Depth, double ScaleX, double ScaleY)
{
    /// <summary>Expresses planar section points in the mapped right-handed frame, including any reflected sense.</summary>
    public ImmutableArray<Coordinate2> TransformRing(ReadOnlySpan<Coordinate2> points)
    {
        var mapped = ImmutableArray.CreateBuilder<Coordinate2>(points.Length);
        foreach (var point in points)
            mapped.Add(new(point.X * ScaleX, point.Y * ScaleY));
        return mapped.MoveToImmutable();
    }
}
