namespace TedToolkit.Geometry.Sketch;

/// <summary>Identifies the request collection that owns a driving constraint.</summary>
public enum SketchConstraintFamily2d
{
    /// <summary>Identifies <see cref="SketchSolveRequest2d.PointConstraints"/>.</summary>
    Point,

    /// <summary>Identifies <see cref="SketchSolveRequest2d.SegmentConstraints"/>.</summary>
    Segment,

    /// <summary>Identifies <see cref="SketchSolveRequest2d.SegmentRelations"/>.</summary>
    SegmentRelation,

    /// <summary>Identifies <see cref="SketchSolveRequest2d.CircleConstraints"/>.</summary>
    Circle,

    /// <summary>Identifies <see cref="SketchSolveRequest2d.ArcConstraints"/>.</summary>
    Arc,

    /// <summary>Identifies <see cref="SketchSolveRequest2d.PointCurveConstraints"/>.</summary>
    PointCurve,

    /// <summary>Identifies <see cref="SketchSolveRequest2d.CurvePairConstraints"/>.</summary>
    CurvePair,

    /// <summary>Identifies <see cref="SketchSolveRequest2d.PatternPoints"/>.</summary>
    PatternPoint,

    /// <summary>Identifies <see cref="SketchSolveRequest2d.EllipseRadii"/>.</summary>
    EllipseRadius,
}

/// <summary>Addresses a driving constraint in the original planar solve request.</summary>
/// <param name="Family">The constraint collection.</param>
/// <param name="Index">The zero-based index in that collection.</param>
public readonly record struct SketchConstraintRef2d(SketchConstraintFamily2d Family, int Index);
