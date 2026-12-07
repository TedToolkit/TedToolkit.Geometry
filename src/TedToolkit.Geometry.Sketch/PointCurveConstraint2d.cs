namespace TedToolkit.Geometry.Sketch;

/// <summary>Identifies the planar curve collection addressed by a constraint.</summary>
public enum SketchCurveKind2d
{
    /// <summary>Addresses a binding in the request's segment collection.</summary>
    Segment,

    /// <summary>Addresses a binding in the request's arc collection.</summary>
    Arc,

    /// <summary>Addresses a binding in the request's circle collection.</summary>
    Circle,

    /// <summary>Addresses a binding in the request's conic collection.</summary>
    Conic,

    /// <summary>Addresses a binding in the request's ellipse collection.</summary>
    Ellipse,

    /// <summary>Addresses a binding in the request's control spline collection.</summary>
    ControlSpline,

    /// <summary>Addresses a binding in the request's fit spline collection.</summary>
    FitSpline,
}

/// <summary>Addresses one curve in a planar solve request or result.</summary>
/// <param name="Kind">The curve collection.</param>
/// <param name="Index">The zero-based index within that collection.</param>
public readonly record struct SketchCurveRef2d(SketchCurveKind2d Kind, int Index);

/// <summary>Identifies a relation between a sketch point and a curve.</summary>
public enum PointCurveConstraintKind
{
    /// <summary>Holds a point on a supporting line or circle, or on a bounded free-form curve.</summary>
    OnCurve,

    /// <summary>Holds a point at the supplied fraction of the curve's stored span.</summary>
    PointAlong,

    /// <summary>Holds a point at the midpoint of the curve's stored span.</summary>
    Midpoint,

    /// <summary>Holds the unsigned distance from a point to the supporting line of a segment.</summary>
    LineDistance,

    /// <summary>Holds twice the unsigned distance from a point to the supporting line of a segment.</summary>
    LinearDiameter,

    /// <summary>Holds a pair of points symmetric about the supporting line of a segment.</summary>
    Symmetric,

    /// <summary>Holds a directed gap from the point to a circle or an arc's supporting circle.</summary>
    RoundDistance,
}

/// <summary>Addresses a point and a curve within the same solve request.</summary>
/// <param name="Kind">The relation to satisfy.</param>
/// <param name="Point">The zero-based point index.</param>
/// <param name="Curve">The addressed curve.</param>
public readonly record struct PointCurveConstraint2d(PointCurveConstraintKind Kind, int Point, SketchCurveRef2d Curve)
{
    /// <summary>Gets the second point index for a symmetry constraint.</summary>
    public int OtherPoint { get; init; } = -1;

    /// <summary>Gets the target distance, diameter or fraction, according to the relation kind.</summary>
    public double Value { get; init; }

    /// <summary>Gets whether a positive round distance places the point inside its supporting circle.</summary>
    public bool Inside { get; init; }
}
