namespace TedToolkit.Geometry;

/// <summary>A spherical sheet cap offset collapses its radius or moves it past its center.</summary>
public sealed class BrepOffsetRadiusCollapseException : InvalidOperationException
{
    internal BrepOffsetRadiusCollapseException(BrepFaceId face, double distance, double radius)
        : base("The offset would collapse or invert the face radius.")
    {
        Face = face;
        Distance = distance;
        Radius = radius;
    }

    /// <summary>Gets the spherical face in the source sheet.</summary>
    public BrepFaceId Face { get; }

    /// <summary>Gets the signed offset of the failed cap from the source along its natural normal, in model units.</summary>
    public double Distance { get; }

    /// <summary>Gets the radius of the source spherical support, in model units.</summary>
    public double Radius { get; }
}
