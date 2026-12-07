using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

/// <summary>Pairs one directed segment or arc in an offset chain with its existing output binding.</summary>
/// <param name="Source">The source curve in traversal order.</param>
/// <param name="Output">The matching output curve. An arc shares its source center.</param>
/// <param name="Forward">Whether to traverse the stored segment direction or the counterclockwise arc.</param>
public readonly record struct SketchOffsetChainPiece2d(SketchCurveRef2d Source, SketchCurveRef2d Output, bool Forward = true);

/// <summary>Associates an existing round with a joint in an offset chain.</summary>
/// <param name="AfterPiece">The zero-based piece before the round.</param>
/// <param name="Arc">The zero-based output arc index. Its center is the endpoint of the preceding source piece.</param>
public readonly record struct SketchOffsetChainRound2d(int AfterPiece, int Arc);

/// <summary>Associates a directed chain with stable output bindings that share one signed distance.</summary>
/// <param name="Pieces">The source and output pairs in traversal order.</param>
/// <param name="Distance">The signed distance, positive to the left of the traversal.</param>
/// <param name="Closed">Whether the last offset piece joins the first.</param>
public sealed record SketchOffsetChain2d(ImmutableArray<SketchOffsetChainPiece2d> Pieces, double Distance, bool Closed = false)
{
    /// <summary>Gets the explicitly bound rounds between adjacent pieces. Other joints use the supporting curves' intersections.</summary>
    public ImmutableArray<SketchOffsetChainRound2d> Rounds { get; init; } = [];
}
