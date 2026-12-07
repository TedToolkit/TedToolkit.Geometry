namespace TedToolkit.Geometry.Sketch;

/// <summary>Identifies the coordinate space of a spatial wire operand.</summary>
public enum WireSpace3d
{
    /// <summary>Geometry expressed in the owning component's coordinates.</summary>
    Component,
    /// <summary>Geometry expressed in world coordinates.</summary>
    World,
}

/// <summary>Identifies the shape supplied by a fixed reference slot.</summary>
public enum WireReferenceKind
{
    /// <summary>A single point, such as the endpoint of an included edge.</summary>
    Point,
    /// <summary>An infinite supporting line.</summary>
    Line,
    /// <summary>A supporting circle.</summary>
    Circle,
    /// <summary>A model plane in component coordinates.</summary>
    ModelPlane,
}

/// <summary>Supplies the current, fixed geometry of an external operand used by a spatial wire solve.</summary>
public readonly record struct WireReference3d
{
    private WireReference3d(WireReferenceKind kind, WireSpace3d space, bool resolved,
        Point3d first = default, Point3d second = default, Point3d third = default, Plane3d plane = default)
    {
        Kind = kind;
        Space = space;
        IsResolved = resolved;
        First = first;
        Second = second;
        Third = third;
        Plane = plane;
    }

    /// <summary>Gets the expected kind of geometry even while the source is unavailable.</summary>
    public WireReferenceKind Kind { get; }

    /// <summary>Gets the coordinate space of the fixed geometry.</summary>
    public WireSpace3d Space { get; }

    /// <summary>Gets whether the caller supplied geometry for this reference.</summary>
    public bool IsResolved { get; }

    internal Point3d First { get; }
    internal Point3d Second { get; }
    internal Point3d Third { get; }
    internal Plane3d Plane { get; }

    /// <summary>Retains a reference slot when the source cannot be resolved for this solve.</summary>
    public static WireReference3d Unresolved(WireReferenceKind kind, WireSpace3d space = WireSpace3d.Component) =>
        new(kind, space, resolved: false);

    /// <summary>Creates an immutable reference to an included or independently fixed point.</summary>
    public static WireReference3d FromPoint(Point3d point, WireSpace3d space = WireSpace3d.Component) =>
        new(WireReferenceKind.Point, space, resolved: true, first: point);

    /// <summary>Creates a reference to the supporting line of an included edge.</summary>
    public static WireReference3d FromLine(Point3d start, Point3d end, WireSpace3d space = WireSpace3d.Component) =>
        new(WireReferenceKind.Line, space, resolved: true, first: start, second: end);

    /// <summary>Creates a reference to the full supporting circle of an included round edge.</summary>
    public static WireReference3d FromCircle(Circle3d circle, WireSpace3d space = WireSpace3d.Component) =>
        FromCirclePoints(ConstraintGeometry3d.CirclePoints(circle.Center, circle.Frame.XAxis, circle.Frame.YAxis, circle.Radius, 0), space);

    /// <summary>Creates a reference to the current location of a model plane or planar model face.</summary>
    public static WireReference3d FromModelPlane(Plane3d plane) =>
        new(WireReferenceKind.ModelPlane, WireSpace3d.Component, resolved: true, plane: plane);

    /// <summary>Maps a planar sketch point to the component, or records an unavailable placement.</summary>
    public static WireReference3d FromPlanarPoint(Point2d point, Frame3d? frame) =>
        frame is { } at ? FromPoint(at.EvaluatePlane(point)) : Unresolved(WireReferenceKind.Point);

    /// <summary>Uses a curve from the supplied planar result as fixed component geometry.</summary>
    /// <param name="sketch">The planar points and curve bindings to read.</param>
    /// <param name="curve">The segment, circle or arc address in the planar result.</param>
    /// <param name="frame">The sketch's component-space placement, or null when unresolved.</param>
    /// <returns>A line or full supporting circle reference.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="sketch"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The curve address is invalid.</exception>
    public static WireReference3d FromPlanarCurve(SketchSolveResult2d sketch, SketchCurveRef2d curve, Frame3d? frame)
    {
        ArgumentNullException.ThrowIfNull(sketch);
        switch (curve.Kind)
        {
            case SketchCurveKind2d.Segment when (uint)curve.Index < (uint)sketch.Segments.Length:
                var line = sketch.Segments[curve.Index];
                return frame is { } lineFrame
                    ? FromLine(lineFrame.EvaluatePlane(sketch.Points[line.Start].Position), lineFrame.EvaluatePlane(sketch.Points[line.End].Position))
                    : Unresolved(WireReferenceKind.Line);
            case SketchCurveKind2d.Circle when (uint)curve.Index < (uint)sketch.Circles.Length:
                var circle = sketch.Circles[curve.Index];
                return frame is { } circleFrame
                    ? FromCirclePoints(ConstraintGeometry3d.CirclePoints(circleFrame.EvaluatePlane(sketch.Points[circle.Center].Position),
                        circleFrame.XAxis, circleFrame.YAxis, circle.Radius, 0), WireSpace3d.Component)
                    : Unresolved(WireReferenceKind.Circle);
            case SketchCurveKind2d.Arc when (uint)curve.Index < (uint)sketch.Arcs.Length:
                var arc = sketch.Arcs[curve.Index];
                return frame is { } arcFrame
                    ? FromCirclePoints(ConstraintGeometry3d.ArcCirclePoints(sketch.Points[arc.Center].Position,
                        sketch.Points[arc.Start].Position, arcFrame), WireSpace3d.Component)
                    : Unresolved(WireReferenceKind.Circle);
            default:
                throw new ArgumentOutOfRangeException(nameof(curve));
        }
    }

    private static WireReference3d FromCirclePoints((Point3d First, Point3d Second, Point3d Third) points, WireSpace3d space) =>
        new(WireReferenceKind.Circle, space, resolved: true, points.First, points.Second, points.Third);
}
