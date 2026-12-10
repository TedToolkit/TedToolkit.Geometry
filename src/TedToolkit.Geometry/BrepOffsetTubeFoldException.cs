namespace TedToolkit.Geometry;

/// <summary>Represents a rounded offset refusal when an edge tube folds or has insufficient certified clearance.</summary>
public sealed class BrepOffsetTubeFoldException : NotSupportedException
{
    internal BrepOffsetTubeFoldException(BrepEdgeId edge, double distance, bool isProvenFold, double? provedRegularRetryDistance)
        : base(isProvenFold
            ? FormattableString.Invariant($"The rounded offset tube at E{edge.Index} folds at distance {distance:R}.")
            : FormattableString.Invariant($"The rounded offset tube at E{edge.Index} lacks certified clearance at distance {distance:R}."))
    {
        Edge = edge;
        Distance = distance;
        IsProvenFold = isProvenFold;
        ProvedRegularRetryDistance = provedRegularRetryDistance;
    }

    /// <summary>Gets the edge ID in the source snapshot.</summary>
    public BrepEdgeId Edge { get; }

    /// <summary>Gets the requested positive offset distance in model units.</summary>
    public double Distance { get; }

    /// <summary>Gets whether the tube was proved to reach or cross its axis at the requested distance.</summary>
    /// <value>False when the available geometry cannot certify enough clearance at the modeling tolerance.</value>
    public bool IsProvenFold { get; }

    /// <summary>Gets a smaller distance in model units for which this edge tube was proved regular, when available.</summary>
    /// <remarks>Regularity of this tube leaves construction and validation of the full solid to the retry.</remarks>
    public double? ProvedRegularRetryDistance { get; }
}
