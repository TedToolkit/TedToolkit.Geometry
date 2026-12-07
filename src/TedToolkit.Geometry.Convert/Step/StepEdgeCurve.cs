namespace TedToolkit.Geometry.Convert.Step;

/// <summary>A topological STEP vertex and its position in millimeters.</summary>
/// <param name="Id">The VERTEX_POINT instance ID.</param>
/// <param name="Point">The vertex position.</param>
public readonly record struct StepVertex(ulong Id, Point3d Point);

/// <summary>A shared spatial edge bounded by STEP vertices, in increasing curve-parameter order.</summary>
public sealed class StepEdgeCurve
{
    internal StepEdgeCurve(ulong id, ICurve3d curve, ParameterInterval interval, StepVertex start, StepVertex end,
        bool isReversed, bool senseMismatch)
    {
        Id = id;
        Curve = curve;
        Interval = interval;
        Start = start;
        End = end;
        IsReversed = isReversed;
        HasSenseMismatch = senseMismatch;
    }

    /// <summary>Gets the EDGE_CURVE instance ID.</summary>
    public ulong Id { get; }

    /// <summary>Gets the spatial support. A line edge uses the bounded segment selected during import.</summary>
    public ICurve3d Curve { get; }

    /// <summary>Gets the curve parameters of <see cref="Start"/> and <see cref="End"/>.</summary>
    public ParameterInterval Interval { get; }

    /// <summary>Gets the vertex at the interval minimum.</summary>
    public StepVertex Start { get; }

    /// <summary>Gets the vertex at the interval maximum.</summary>
    public StepVertex End { get; }

    /// <summary>Gets whether the authored edge runs from <see cref="End"/> to <see cref="Start"/>.</summary>
    public bool IsReversed { get; }

    /// <summary>Gets whether the authored same-sense flag disagrees with the vertex order on an open support.</summary>
    public bool HasSenseMismatch { get; }

    // Keep the line's STEP parameter scale for exact comparison during assembly.
    internal (Point3d Start, Point3d UnitParameterEnd, double ParameterSpan)? LineForm { get; init; }

    // Face assembly may use a common circular chart while the edge reader retains the source spline parameters.
    internal (Circle3d Circle, ParameterInterval Angles)? CircularForm { get; init; }
}

/// <summary>A directed occurrence of a shared STEP edge.</summary>
/// <param name="Edge">The shared edge in increasing curve-parameter order.</param>
/// <param name="IsReversed">Whether this occurrence runs from the edge's end to its start.</param>
public readonly record struct StepEdgeUse(StepEdgeCurve Edge, bool IsReversed)
{
    /// <summary>Gets the starting vertex of this occurrence.</summary>
    public StepVertex Start => IsReversed ? Edge.End : Edge.Start;

    /// <summary>Gets the ending vertex of this occurrence.</summary>
    public StepVertex End => IsReversed ? Edge.Start : Edge.End;
}
