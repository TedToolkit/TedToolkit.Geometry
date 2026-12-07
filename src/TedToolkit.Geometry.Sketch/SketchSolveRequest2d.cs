namespace TedToolkit.Geometry.Sketch;

/// <summary>Describes the entities and driving constraints in a single planar solve.</summary>
public readonly ref struct SketchSolveRequest2d
{
    /// <summary>Creates a request over the supplied points.</summary>
    /// <param name="points">The starting positions and fixed flags in stable index order.</param>
    public SketchSolveRequest2d(ReadOnlySpan<SketchPoint2d> points) => Points = points;

    /// <summary>Gets the points addressed by the entity bindings and point constraints.</summary>
    public ReadOnlySpan<SketchPoint2d> Points { get; }

    /// <summary>Gets or initializes the finite segments in request order.</summary>
    public ReadOnlySpan<SketchSegment2d> Segments { get; init; }

    /// <summary>Gets or initializes the circles in request order.</summary>
    public ReadOnlySpan<SketchCircle2d> Circles { get; init; }

    /// <summary>Gets or initializes the arcs in request order.</summary>
    public ReadOnlySpan<SketchArc2d> Arcs { get; init; }

    /// <summary>Gets or initializes the rational quadratic spans in request order.</summary>
    public ReadOnlySpan<SketchConic2d> Conics { get; init; }

    /// <summary>Gets or initializes the ellipses in request order.</summary>
    public ReadOnlySpan<SketchEllipse2d> Ellipses { get; init; }

    /// <summary>Gets or initializes the driving dimensions for the perpendicular semiaxes.</summary>
    public ReadOnlySpan<EllipseRadiusConstraint2d> EllipseRadii { get; init; }

    /// <summary>Gets or initializes the control splines in request order.</summary>
    public ReadOnlySpan<SketchControlSpline2d> ControlSplines { get; init; }

    /// <summary>Gets or initializes the interpolating cubic splines in request order.</summary>
    public ReadOnlySpan<SketchFitSpline2d> FitSplines { get; init; }

    /// <summary>Gets or initializes the driving point relations.</summary>
    public ReadOnlySpan<PointConstraint2d> PointConstraints { get; init; }

    /// <summary>Gets or initializes the driving segment relations.</summary>
    public ReadOnlySpan<SegmentConstraint2d> SegmentConstraints { get; init; }

    /// <summary>Gets or initializes the relations between pairs of segments.</summary>
    public ReadOnlySpan<SegmentRelation2d> SegmentRelations { get; init; }

    /// <summary>Gets or initializes the driving circle relations.</summary>
    public ReadOnlySpan<CircleConstraint2d> CircleConstraints { get; init; }

    /// <summary>Gets or initializes the driving arc dimensions.</summary>
    public ReadOnlySpan<ArcConstraint2d> ArcConstraints { get; init; }

    /// <summary>Gets or initializes the relations between points and curve bindings.</summary>
    public ReadOnlySpan<PointCurveConstraint2d> PointCurveConstraints { get; init; }

    /// <summary>Gets or initializes dimensions and relations between curve bindings.</summary>
    public ReadOnlySpan<CurvePairConstraint2d> CurvePairConstraints { get; init; }

    /// <summary>Gets or initializes the driving point relations between pattern seeds and their copies.</summary>
    public ReadOnlySpan<SketchPatternPoint2d> PatternPoints { get; init; }

    /// <summary>Gets or initializes the authored order used by redundancy analysis and explanation.</summary>
    /// <remarks>
    /// An empty span uses constraint family and input index order. A supplied order must contain each driving
    /// constraint address exactly once. It affects which constraint in a dependent set is reported.
    /// </remarks>
    public ReadOnlySpan<SketchConstraintRef2d> ConstraintOrder { get; init; }
}
