using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Creates a portable planar sheet bounded by closed loops of spatial curves.</summary>
    /// <param name="curves">The coplanar boundary curve records in arbitrary order and orientation.</param>
    /// <param name="modelTolerance">The positive model distance for planarity and endpoint joins.</param>
    /// <param name="cancellationToken">Cancels conversion and face construction.</param>
    /// <returns>The planar faces, including holes and nested islands.</returns>
    /// <inheritdoc cref="BrepPrimitives.CreatePlanarFaces" path="/exception"/>
    public static BrepRecord CreatePlanarFaces(ReadOnlySpan<CurveRecord> curves, double modelTolerance = Brep.DefaultTolerance,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        return BrepConverter.ToRecord(BrepPrimitives.CreatePlanarFaces(ReadSweepSection(curves), modelTolerance, cancellationToken));
    }

    /// <summary>Creates portable planar faces and identifies the input curve that produced each edge.</summary>
    /// <param name="curves">The coplanar boundary curve records in arbitrary order and orientation.</param>
    /// <param name="modelTolerance">The positive model distance for planarity and endpoint joins.</param>
    /// <param name="cancellationToken">Cancels conversion and face construction.</param>
    /// <returns>The portable body and mappings in boundary construction order. Each edge ID indexes the returned edge
    /// table. Each curve index is zero-based in <paramref name="curves"/>.</returns>
    /// <inheritdoc cref="BrepPrimitives.CreatePlanarFacesWithEdges" path="/exception"/>
    public static (BrepRecord Body, (BrepEdgeId Edge, int CurveIndex)[] Edges) CreatePlanarFacesWithEdges(
        ReadOnlySpan<CurveRecord> curves, double modelTolerance = Brep.DefaultTolerance,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var (body, edges) = BrepPrimitives.CreatePlanarFacesWithEdges(ReadSweepSection(curves), modelTolerance, cancellationToken);
        return (BrepConverter.ToRecord(body), edges);
    }
}
