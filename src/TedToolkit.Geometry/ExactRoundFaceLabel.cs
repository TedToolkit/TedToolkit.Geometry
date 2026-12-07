// Adapts ExactRoundDefinition in SolidCore's surface/procedural_blend/record.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>Identifies the spine class that determines an exact round.</summary>
public enum ExactRoundClass
{
    /// <summary>A straight spine.</summary>
    Line,
    /// <summary>A circular spine about a common axis.</summary>
    Circle,
    /// <summary>A stationary center.</summary>
    Point,
    /// <summary>A straight chamfer between planes.</summary>
    Chord,
    /// <summary>A conic spine.</summary>
    Conic,
    /// <summary>One branch of a pair of conics.</summary>
    ConicPair,
    /// <summary>A nodal quartic spine.</summary>
    NodalQuartic,
}

/// <summary>Identifies the geometric kind of a blend support.</summary>
public enum BlendSupportKind
{
    /// <summary>A free-form spline.</summary>
    Free,
    /// <summary>A plane.</summary>
    Plane,
    /// <summary>A cylinder.</summary>
    Cylinder,
    /// <summary>A cone.</summary>
    Cone,
    /// <summary>A sphere.</summary>
    Sphere,
    /// <summary>A torus.</summary>
    Torus,
}

/// <summary>Identifies the geometric kind of the exact result's spline form.</summary>
public enum ExactRoundNetKind
{
    /// <summary>A plane.</summary>
    Plane,
    /// <summary>A cylinder.</summary>
    Cylinder,
    /// <summary>A cone.</summary>
    Cone,
    /// <summary>A sphere.</summary>
    Sphere,
    /// <summary>A torus.</summary>
    Torus,
    /// <summary>A section revolved about its spine axis.</summary>
    Revolution,
    /// <summary>A rational patch on the stationary ball.</summary>
    BallPatch,
    /// <summary>An exact rational spline.</summary>
    BSpline,
}

/// <summary>A support and the sample used to classify the round.</summary>
/// <param name="Kind">The support's analytic classification, when known.</param>
/// <param name="Form">The support's spline in its original parameterization.</param>
/// <param name="Parameters">The support coordinates at the classification sample.</param>
/// <param name="CenterOffset">The signed displacement toward the ball center along the support's normal.</param>
public sealed record ExactRoundContact(BlendSupportKind Kind, ISurface3d Form, Point2d Parameters, double CenterOffset);

/// <summary>Describes the affine relation between a surface parameter and its leader parameter.</summary>
/// <param name="Offset">The leader parameter at the chosen surface coordinate zero.</param>
/// <param name="Scale">The nonzero derivative of the leader parameter with respect to the chosen coordinate.</param>
/// <param name="Axis">The surface coordinate used by the map.</param>
public readonly record struct ExactRoundLeaderMap(double Offset, double Scale, SurfaceParameterAxis Axis);

/// <summary>Stores the requested chamfer dimensions and the wedge at which they were measured.</summary>
/// <param name="WedgeAngleRadians">The angle between the original supports in radians.</param>
public abstract partial record ExactChamfer(double WedgeAngleRadians);

/// <summary>Stores the setback along each support.</summary>
public sealed record SetbackChamfer(double FirstDistance, double SecondDistance, double WedgeAngleRadians) : ExactChamfer(WedgeAngleRadians);

/// <summary>Stores the setback and angle relative to the first support.</summary>
public sealed record AngledChamfer(double Distance, double AngleRadians, double WedgeAngleRadians) : ExactChamfer(WedgeAngleRadians);

/// <summary>Stores the length of the cross-section chord between the supports.</summary>
public sealed record ChordChamfer(double Length, double WedgeAngleRadians) : ExactChamfer(WedgeAngleRadians);

/// <summary>Retains the defining data of an exact rolling-ball round or straight chamfer.</summary>
/// <param name="Class">The class of its spine.</param>
/// <param name="First">The first support and its classification sample.</param>
/// <param name="Second">The second support and its classification sample.</param>
/// <param name="Radius">The positive ball radius, or zero for a chamfer.</param>
/// <param name="ClassificationCenter">The ball center used to determine the class.</param>
/// <param name="ClassificationTolerance">The distance tolerance used to determine the class.</param>
/// <param name="BallOnCollapsedSupport">Whether a support offset that collapses can supply a patch of the ball.</param>
/// <param name="RadiiCanChange">Whether classification permits the radii to change along the edge.</param>
/// <param name="Leader">The center-line spline when the class has a leader.</param>
/// <param name="LeaderMap">The map from the face's spline chart to the leader.</param>
/// <param name="NetKind">The geometric kind of the face's spline form.</param>
/// <param name="Chamfer">The original sizes for a chord section.</param>
/// <remarks>The face evaluates in its spline chart. This label carries its construction data.</remarks>
public sealed record ExactRoundFaceLabel(ExactRoundClass Class, ExactRoundContact First, ExactRoundContact Second,
    double Radius, Point3d ClassificationCenter, double ClassificationTolerance, bool BallOnCollapsedSupport, bool RadiiCanChange,
    ICurve3d? Leader, ExactRoundLeaderMap LeaderMap, ExactRoundNetKind NetKind, ExactChamfer? Chamfer = null) : IBrepFaceLabel
{
    /// <summary>Gets the signed height of an order-zero weld face above its chord.</summary>
    public double Sagitta { get; init; }

    /// <summary>Gets zero for a chord or one for a circular section.</summary>
    public int SectionOrder => Class == ExactRoundClass.Chord ? 0 : 1;
}
