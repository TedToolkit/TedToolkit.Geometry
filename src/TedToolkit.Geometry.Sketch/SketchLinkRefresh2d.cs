namespace TedToolkit.Geometry.Sketch;

/// <summary>Identifies the state of a planar source during a link refresh.</summary>
public enum SketchLinkState2d
{
    /// <summary>The source supplied its current geometry.</summary>
    Resolved,
    /// <summary>The source is unavailable and the last geometry is retained.</summary>
    Lost,
    /// <summary>The source is frozen and the last geometry is retained.</summary>
    Frozen,
}

/// <summary>Supplies one fixed planar point from a linked source.</summary>
/// <param name="Point">The stable point index in the sketch.</param>
/// <param name="Position">The new position for a resolved source.</param>
/// <param name="State">The source state during this refresh.</param>
public readonly record struct SketchLinkedPoint2d(int Point, Point2d Position, SketchLinkState2d State = SketchLinkState2d.Resolved);

/// <summary>Supplies the radius of a fixed planar circle from a linked source.</summary>
/// <param name="Circle">The stable circle index in the sketch.</param>
/// <param name="Radius">The new radius for a resolved source.</param>
/// <param name="State">The source state during this refresh.</param>
public readonly record struct SketchLinkedRadius2d(int Circle, double Radius, SketchLinkState2d State = SketchLinkState2d.Resolved);
