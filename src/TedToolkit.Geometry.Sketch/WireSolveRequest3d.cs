using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

/// <summary>Connects two fit points as a straight spatial wire.</summary>
/// <param name="Start">The index of the start point.</param>
/// <param name="End">The index of the end point.</param>
public readonly record struct WireSegment3d(int Start, int End);

/// <summary>Connects three fit points as an oriented spatial arc.</summary>
/// <param name="Start">The index of the arc's start point.</param>
/// <param name="Through">The index of a point between the start and end along the arc.</param>
/// <param name="End">The index of the arc's end point.</param>
public readonly record struct WireArc3d(int Start, int Through, int End);

/// <summary>Specifies a temporary target for one spatial fit point.</summary>
/// <param name="Point">The zero-based point index.</param>
/// <param name="Position">The desired position in the point's own coordinate space.</param>
public readonly record struct WirePointTarget3d(int Point, Point3d Position);

/// <summary>Connects ordered spatial points as a fit-point or control-point spline.</summary>
/// <param name="Points">Three to 500 point indices in spline order.</param>
/// <param name="ControlDegree">The authored clamped control degree from one through nine, or null for a fit-point spline.</param>
/// <remarks>A control degree greater than the number of points minus one reduces to that number.</remarks>
public readonly record struct WireSpline3d(ImmutableArray<int> Points, int? ControlDegree = null);

/// <summary>Describes a spatial wire solve and its fixed operands.</summary>
public readonly ref struct WireSolveRequest3d
{
    /// <summary>Creates a request over the fit points in their stable index order.</summary>
    public WireSolveRequest3d(ReadOnlySpan<Point3d> points) => Points = points;

    /// <summary>Gets the starting positions of the spatial fit points.</summary>
    public ReadOnlySpan<Point3d> Points { get; }

    /// <summary>Gets or initializes the straight wires bound to the fit points.</summary>
    public ReadOnlySpan<WireSegment3d> Segments { get; init; }

    /// <summary>Gets or initializes the oriented arcs bound to the fit points.</summary>
    public ReadOnlySpan<WireArc3d> Arcs { get; init; }

    /// <summary>Gets or initializes the spatial spline bindings.</summary>
    public ReadOnlySpan<WireSpline3d> Splines { get; init; }

    /// <summary>Gets or initializes a coordinate space per fit point. An empty span means all points use component coordinates.</summary>
    public ReadOnlySpan<WireSpace3d> PointSpaces { get; init; }

    /// <summary>Gets or initializes the fixed reference slots. Replace their geometry when resolving a new source state.</summary>
    public ReadOnlySpan<WireReference3d> References { get; init; }

    /// <summary>Gets or initializes a position preferred during this solve. Driving constraints take precedence.</summary>
    public WirePointTarget3d? PointTarget { get; init; }

    /// <summary>Gets or initializes the stable order of constraints and reference dimensions.</summary>
    public ReadOnlySpan<WireConstraint3d> Constraints { get; init; }
}
