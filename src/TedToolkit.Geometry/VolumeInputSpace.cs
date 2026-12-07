namespace TedToolkit.Geometry;

/// <summary>Identifies the coordinates used for geometry embedded in a volume map.</summary>
public enum VolumeInputSpace
{
    /// <summary>Each source point supplies the three local volume parameters.</summary>
    Parameters,
    /// <summary>Each source point is in model space and uses the volume frame for input conversion.</summary>
    Model,
}
