namespace TedToolkit.Geometry.Sketch;

/// <summary>Specifies which edges a gap dimension between round curves measures.</summary>
public enum RoundGapKind
{
    /// <summary>Measures the distance between separated supporting circles.</summary>
    Apart,

    /// <summary>Measures the depth of overlap between the supporting circles.</summary>
    Crossing,

    /// <summary>Measures the smallest gap when one supporting circle is inside the other.</summary>
    Nested,
}

/// <summary>Identifies a dimension or geometric relation between two curve bindings.</summary>
public enum CurvePairConstraintKind
{
    /// <summary>Constrains a signed gap between a supporting line and a supporting circle.</summary>
    LineRoundDistance,

    /// <summary>Constrains the selected gap between two supporting circles.</summary>
    RoundDistance,

    /// <summary>Constrains center distance plus both cap radii.</summary>
    SlotOverallLength,

    /// <summary>Constrains tangency between curves, with an optional contact located by existing point bindings.</summary>
    Tangent,

    /// <summary>Constrains the radii of two supporting circles to agree.</summary>
    EqualRadius,

    /// <summary>Constrains the centers of two supporting circles to coincide.</summary>
    Concentric,

    /// <summary>Constrains two ellipses' corresponding semiaxis lengths to agree.</summary>
    EqualEllipseAxes,

    /// <summary>Matches tangent lines and curvature vectors at a shared endpoint.</summary>
    Smooth,
    /// <summary>Constrains two ellipses' perpendicular semiaxis lengths to agree.</summary>
    EqualEllipseMinorRadius,
}

/// <summary>Addresses two curve bindings in one planar solve request.</summary>
/// <param name="Kind">The relation to satisfy.</param>
/// <param name="First">The first curve address.</param>
/// <param name="Second">The second curve address.</param>
public readonly record struct CurvePairConstraint2d(CurvePairConstraintKind Kind, SketchCurveRef2d First, SketchCurveRef2d Second)
{
    /// <summary>Gets the nonnegative gap or slot length in sketch units when the relation is a dimension.</summary>
    public double Value { get; init; }

    /// <summary>Gets whether a positive line-to-round gap places the line inside the supporting circle.</summary>
    public bool Inside { get; init; }

    /// <summary>Gets the branch used for a round-to-round gap.</summary>
    public RoundGapKind GapKind { get; init; }
}
