namespace TedToolkit.Geometry;

/// <summary>Represents a planar cap offset beyond the proved extent of its stationary spherical side.</summary>
public sealed class BrepOffsetPastSideException : NotSupportedException
{
    internal BrepOffsetPastSideException(string message, BrepFaceId face, double distance, double largestDistance)
        : base(message)
    {
        Face = face;
        Distance = distance;
        LargestDistance = largestDistance;
    }

    /// <summary>Gets the selected cap's face ID in the source solid.</summary>
    public BrepFaceId Face { get; }

    /// <summary>Gets the requested outward offset in model units.</summary>
    public double Distance { get; }

    /// <summary>Gets the distance from the original cap to the limiting pole in model units.</summary>
    public double LargestDistance { get; }
}
