namespace TedToolkit.Geometry.Sketch;

/// <summary>Represents an arc bound to three sketch points.</summary>
/// <param name="Center">The zero-based index of the center point.</param>
/// <param name="Start">The zero-based index of the start of the stored counterclockwise span.</param>
/// <param name="End">The zero-based index of the end of the stored counterclockwise span.</param>
/// <param name="IsReversed">Whether the span is traversed clockwise from <paramref name="End"/> to <paramref name="Start"/>.</param>
/// <param name="IsFixed">Whether all three points are held during solving.</param>
public readonly record struct SketchArc2d(int Center, int Start, int End, bool IsReversed = false, bool IsFixed = false)
{
    internal static double CounterclockwiseSweep(Vector2d start, Vector2d end) =>
        SketchAngles2d.Positive(Math.Atan2(end.Y, end.X) - Math.Atan2(start.Y, start.X));

    internal static double LengthSweep(double sweep) => sweep <= 1e-12 ? sweep + Math.Tau : sweep;
}
