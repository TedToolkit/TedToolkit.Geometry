namespace TedToolkit.Geometry.Sketch;

/// <summary>Identifies a driving dimension on an arc.</summary>
public enum ArcConstraintKind
{
    /// <summary>Holds the radius equal to the driving value.</summary>
    Radius,

    /// <summary>Holds twice the radius equal to the driving value.</summary>
    Diameter,

    /// <summary>Holds the signed sweep in radians. A negative sweep traverses clockwise.</summary>
    Sweep,

    /// <summary>Holds the length along the arc equal to the driving value.</summary>
    Length,
}

/// <summary>Represents a dimension addressed to an arc in one solve request.</summary>
/// <param name="Kind">The quantity to constrain.</param>
/// <param name="Arc">The zero-based index of the arc.</param>
/// <param name="Value">The driving sweep in radians or the driving distance in sketch units.</param>
public readonly record struct ArcConstraint2d(ArcConstraintKind Kind, int Arc, double Value);
