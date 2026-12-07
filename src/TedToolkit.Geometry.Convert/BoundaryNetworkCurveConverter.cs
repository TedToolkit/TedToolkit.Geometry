using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

/// <summary>Prepares portable boundary curves for spline fitting.</summary>
public static class BoundaryNetworkCurveConverter
{
    /// <summary>Converts a portable chain, point list, or collapsed side to a measured kernel boundary curve.</summary>
    /// <param name="source">The portable boundary source.</param>
    /// <param name="cancellationToken">Cancels conversion and chain measurement.</param>
    /// <returns>The prepared kernel boundary curve.</returns>
    /// <exception cref="ArgumentNullException">The source or a curve in its chain is null.</exception>
    /// <exception cref="ArgumentException">The source definition, interval, or chain is invalid.</exception>
    /// <exception cref="NotSupportedException">A curve in the chain has no exact supported spline form.</exception>
    /// <exception cref="ArithmeticException">A length, interpolation or joined parameter cannot be represented.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static BoundaryNetworkCurve ToKernel(BoundaryNetworkCurveRecord source, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(source);
        cancellationToken.ThrowIfCancellationRequested();
        switch (source)
        {
            case BoundaryNetworkCurveRecord.Chain chain when !chain.Pieces.IsDefaultOrEmpty:
                return BoundaryNetworkCurve.FromChain(ReadChainPieces(chain.Pieces, cancellationToken), cancellationToken);
            case BoundaryNetworkCurveRecord.EdgeChain chain when !chain.Pieces.IsDefaultOrEmpty:
                return BoundaryNetworkCurve.FromSampledEdgeChain(ReadChainPieces(chain.Pieces, cancellationToken), cancellationToken);
            case BoundaryNetworkCurveRecord.Points wire when !wire.Coordinates.IsDefaultOrEmpty:
                var points = new Point3d[wire.Coordinates.Length];
                for (var i = 0; i < points.Length; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var point = wire.Coordinates[i];
                    points[i] = new(point.X, point.Y, point.Z);
                }
                return BoundaryNetworkCurve.FromPoints(points);
            case BoundaryNetworkCurveRecord.Point apex:
                return BoundaryNetworkCurve.FromPoint(new(apex.Position.X, apex.Position.Y, apex.Position.Z));
            case BoundaryNetworkCurveRecord.TangentChain conditioned when !conditioned.Sides.IsDefaultOrEmpty:
                return ReadConditionedSides(conditioned.Sides, conditioned.Strength, matchCurvature: false, cancellationToken);
            case BoundaryNetworkCurveRecord.CurvatureChain conditioned when !conditioned.Sides.IsDefaultOrEmpty:
                return ReadConditionedSides(conditioned.Sides, conditioned.Strength, matchCurvature: true, cancellationToken);
            default:
                throw new ArgumentException("A boundary source requires a directed chain, spatial points, or a collapsed side.", nameof(source));
        }
    }

    private static SurfaceBoundaryEdge[] ReadChainPieces(ImmutableArray<BoundaryNetworkPieceRecord> pieces,
        CancellationToken cancellationToken)
    {
        var edges = new SurfaceBoundaryEdge[pieces.Length];
        for (var i = 0; i < edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            edges[i] = ReadPiece(pieces[i]);
        }
        return edges;
    }

    private static BoundaryNetworkCurve ReadConditionedSides(ImmutableArray<BoundaryNetworkFaceEdgeRecord> sides, double strength,
        bool matchCurvature, CancellationToken cancellationToken)
    {
        var edges = new SurfaceBoundaryEdge[sides.Length];
        var faces = new BoundaryNetworkEdgeSide[sides.Length];
        for (var i = 0; i < edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edgeSide = sides[i];
            var edge = ReadPiece(edgeSide.Piece);
            var surface = (BSplineSurface)SurfaceConverter.ToKernel(edgeSide.Surface);
            var domain = edgeSide.Domain;
            edges[i] = edge;
            faces[i] = new(edge, surface, new(domain.UStart, domain.VStart, domain.UEnd, domain.VEnd), edgeSide.AlongFaceLoop);
        }
        var curve = BoundaryNetworkCurve.FromSampledEdgeChain(edges, cancellationToken);
        var faceChain = new BoundaryNetworkFaceChain(faces, cancellationToken);
        return matchCurvature ? curve.WithCurvatureContinuity(faceChain, strength) : curve.WithTangentContinuity(faceChain, strength);
    }

    private static SurfaceBoundaryEdge ReadPiece(BoundaryNetworkPieceRecord piece) =>
        new(CurveConverter.ToKernel(piece.Curve), new(piece.Interval.Start, piece.Interval.End), piece.IsReversed);
}
