// Follows SolidCore's distinction between a face's named surface and its NURBS form.

namespace TedToolkit.Geometry;

/// <summary>Describes the named geometry of a B-rep face with a spline support.</summary>
public interface IBrepFaceLabel
{
}

/// <summary>Represents the frame and radius of a cylindrical face.</summary>
public sealed record CylinderFaceLabel(Frame3d Frame, double Radius) : IBrepFaceLabel
{
    /// <summary>Gets the certified straight round carried by this cylinder, when present.</summary>
    public ExactRoundFaceLabel? RoundDefinition { get; internal init; }

    /// <summary>Compares the cylindrical support geometry.</summary>
    public bool Equals(CylinderFaceLabel? other) =>
        other is not null && Frame.Equals(other.Frame) && Radius.Equals(other.Radius);

    /// <inheritdoc/>
    public override int GetHashCode() => HashCode.Combine(Frame, Radius);
}

/// <summary>Represents a cone label, including limiting half angles near zero.</summary>
public sealed record ConeFaceLabel(Frame3d Frame, double RadiusAtOrigin, double HalfAngleRadians) : IBrepFaceLabel;

/// <summary>Represents the frame and radius of a spherical face.</summary>
public sealed record SphereFaceLabel(Frame3d Frame, double Radius) : IBrepFaceLabel;

/// <summary>Represents a torus label with its tube phase, including horn and spindle tori.</summary>
public sealed record TorusFaceLabel(Frame3d Frame, double MajorRadius, double MinorRadius, double TubeStartRadians) : IBrepFaceLabel;

/// <summary>Represents the generating geometry of a placed surface of revolution.</summary>
public sealed record RevolutionFaceLabel(PlacedRevolutionSurface3d Revolution) : IBrepFaceLabel;

/// <summary>Identifies the swept geometry and source chart used to build an extrusion face.</summary>
/// <param name="Extrusion">The generating profile and translation.</param>
/// <param name="AnalyticDomain">The generating rectangle in profile and translation coordinates.</param>
/// <param name="SplineAxesSwapped">Whether the face spline stores the profile in V.</param>
public sealed record LinearExtrusionFaceLabel(LinearExtrusionSurface3d Extrusion, Bounds2d AnalyticDomain, bool SplineAxesSwapped)
    : IBrepFaceLabel;
