namespace TedToolkit.Geometry;

/// <summary>Represents a sheet offset that collapses or inverts the radius of a spherical cap or cylindrical bend.</summary>
public sealed class BrepOffsetRadiusCollapseException : InvalidOperationException
{
    internal BrepOffsetRadiusCollapseException(BrepFaceId face, double distance, double radius)
        : base("The offset would collapse or invert the face radius.")
    {
        Face = face;
        Distance = distance;
        Radius = radius;
    }

    /// <summary>Gets the affected face in the source sheet.</summary>
    public BrepFaceId Face { get; }

    /// <summary>Gets the requested signed offset of the affected sheet face in model units.</summary>
    public double Distance { get; }

    /// <summary>Gets the radius of the source support in model units.</summary>
    public double Radius { get; }
}
