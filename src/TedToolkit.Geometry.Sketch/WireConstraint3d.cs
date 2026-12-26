namespace TedToolkit.Geometry.Sketch;

/// <summary>Identifies an axis of the wire coordinates.</summary>
public enum WireAxis3d
{
    /// <summary>The X axis.</summary>
    X,
    /// <summary>The Y axis.</summary>
    Y,
    /// <summary>The Z axis.</summary>
    Z,
}

/// <summary>Identifies a segment or arc endpoint by its authored order.</summary>
public enum WireEnd3d
{
    /// <summary>The start of the wire.</summary>
    Start,
    /// <summary>The end of the wire.</summary>
    End,
}

/// <summary>Identifies the operands and equation of a spatial wire constraint.</summary>
public enum WireConstraintKind
{
    /// <summary>Holds two point indices at one position.</summary>
    Coincident,
    /// <summary>Holds the first point at the supplied fixed position.</summary>
    Fix,
    /// <summary>Holds a point on the supporting line of a segment.</summary>
    PointOnLine,
    /// <summary>Holds a segment parallel to a coordinate axis.</summary>
    AlongAxis,
    /// <summary>Sets the distance between two points.</summary>
    Distance,
    /// <summary>Sets the oriented distance between two points along an axis.</summary>
    AxisDistance,
    /// <summary>Holds two segments parallel in either orientation.</summary>
    Parallel,
    /// <summary>Holds two segments perpendicular.</summary>
    Perpendicular,
    /// <summary>Holds two segments on the same supporting line.</summary>
    Collinear,
    /// <summary>Holds two segments at equal length.</summary>
    EqualLength,
    /// <summary>Sets the angle between two directed segments in radians.</summary>
    Angle,
    /// <summary>Holds a segment parallel to a plane.</summary>
    ParallelToPlane,
    /// <summary>Holds a point on a plane.</summary>
    OnPlane,
    /// <summary>Sets the oriented distance from a plane to a point.</summary>
    PlaneDistance,
    /// <summary>Sets the angle from a plane to a segment in radians.</summary>
    PlaneAngle,
    /// <summary>Sets the radius of the arc addressed by the first index.</summary>
    ArcRadius,
    /// <summary>Holds two arcs at the same radius.</summary>
    EqualRadius,
    /// <summary>Holds a point on a moving arc's supporting circle or a fixed reference circle.</summary>
    PointOnArc,
    /// <summary>Holds a segment and arc at a shared endpoint with outgoing tangent continuity.</summary>
    Tangent,
    /// <summary>Holds a segment parallel to the plane normal in either direction.</summary>
    PerpendicularToPlane,
    /// <summary>Places both ends of a segment on the plane.</summary>
    TangentSegmentToPlane,
    /// <summary>Places the selected arc endpoint on the plane with its tangent in that plane.</summary>
    TangentArcToPlane,
    /// <summary>Places the selected endpoint of a clamped control spline and its first control leg in the plane.</summary>
    TangentSplineToPlane,
    /// <summary>Holds the selected segment endpoint and the direction to its far endpoint in a plane.</summary>
    TangentSegmentEndToPlane,
    /// <summary>Holds a segment's infinite line in the target circle plane at one radius from its center.</summary>
    TangentSegmentToArc,
    /// <summary>Holds the selected segment endpoint on the target circle with a tangent direction there.</summary>
    TangentSegmentEndToArc,
    /// <summary>Holds the selected arc endpoint on the target line with a tangent parallel to that line.</summary>
    TangentArcToSegment,
    /// <summary>Holds the selected arc endpoint on the second supporting circle with a common tangent line.</summary>
    TangentArcToArc,
    /// <summary>Holds the selected control spline endpoint and its adjacent control point on the target line.</summary>
    TangentSplineToSegment,
    /// <summary>Holds the selected control spline endpoint on the target circle with its control leg tangent there.</summary>
    TangentSplineToArc,
}

/// <summary>Addresses a spatial wire constraint or reference dimension by index.</summary>
/// <param name="Kind">The kind of relation.</param>
/// <param name="First">The first index in the applicable point, segment, arc or spline collection.</param>
/// <param name="Second">The target segment or arc index for curve relations, or a slot in the fixed reference list when selected.</param>
/// <remarks>Curve contacts use the full supporting line or circle of the second operand. Select the
/// source tip with <see cref="ArcEnd"/> or <see cref="SegmentEnd"/>. A control spline uses the control
/// point next to that tip. <see cref="WireConstraintKind.Tangent"/> joins endpoints and also matches
/// their outgoing directions.</remarks>
public readonly record struct WireConstraint3d(WireConstraintKind Kind, int First, int Second = -1)
{
    /// <summary>Gets or initializes the fixed position for <see cref="WireConstraintKind.Fix"/>.</summary>
    public Point3d Position { get; init; }

    /// <summary>Gets or initializes the axis for an axis alignment or directed axis distance.</summary>
    public WireAxis3d Axis { get; init; }

    /// <summary>Gets or initializes the fixed plane in the wire's coordinate frame.</summary>
    public Plane3d Plane { get; init; }

    /// <summary>Gets or initializes a model-plane reference slot to use in place of <see cref="Plane"/>.</summary>
    public int? PlaneReference { get; init; }

    /// <summary>Gets or initializes whether the first operand addresses a reference slot instead of a fit point or line.</summary>
    public bool FirstIsReference { get; init; }

    /// <summary>Gets or initializes whether the second operand addresses a reference slot instead of a fit point or curve.</summary>
    public bool SecondIsReference { get; init; }

    /// <summary>Gets or initializes the driving distance in model units or angle in radians.</summary>
    public double Value { get; init; }

    /// <summary>Gets or initializes whether to reverse the first line direction, axis, or plane normal.</summary>
    public bool Reversed { get; init; }

    /// <summary>Gets or initializes whether to reverse the second line direction of a line angle.</summary>
    public bool SecondReversed { get; init; }

    /// <summary>Gets or initializes the segment or control spline endpoint used by a tangent relation.</summary>
    public WireEnd3d SegmentEnd { get; init; }

    /// <summary>Gets or initializes the arc endpoint used by a tangent relation.</summary>
    public WireEnd3d ArcEnd { get; init; }

    /// <summary>Gets or initializes whether the dimension measures the result without driving the solve.</summary>
    public bool IsDriven { get; init; }
}
