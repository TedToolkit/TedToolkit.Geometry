using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class PlanarProfileOperations
{
    /// <summary>Recognizes the common circle of one uninterrupted turn in a portable arc loop.</summary>
    /// <param name="loop">The authored circular arc loop.</param>
    /// <returns>The circle, or null when a common support and single turn cannot be proved.</returns>
    public static ProfileCircle? RecognizeCircle(PlanarProfileLoopRecord loop) =>
        PlanarProfileRecognition.RecognizeCircle(PlanarProfileConverter.ToKernel(loop));

    /// <summary>Recognizes one ellipse turn in the stored conics of a portable loop.</summary>
    /// <param name="loop">The authored rational quadratic loop.</param>
    /// <returns>The common ellipse or null if reconstruction within the stored rounding cells fails.</returns>
    public static ProfileEllipse? RecognizeEllipse(PlanarProfileLoopRecord loop) =>
        PlanarProfileRecognition.RecognizeEllipse(PlanarProfileConverter.ToKernel(loop));

    /// <summary>Recognizes an ellipse arc and its traversal from a portable rational quadratic.</summary>
    /// <param name="conic">A conic with endpoint weights of one.</param>
    /// <returns>The directed arc or null if the stored conic does not resolve to an ellipse arc.</returns>
    public static ProfileEllipseArc? RecognizeEllipseArc(ProfileConicRecord conic)
    {
        ArgumentNullException.ThrowIfNull(conic);
        return PlanarProfileRecognition.RecognizeEllipseArc(new(new(conic.Start.X, conic.Start.Y),
            new(conic.Apex.X, conic.Apex.Y), new(conic.End.X, conic.End.Y), conic.Weight));
    }

    /// <summary>Reads the single directed turn of portable points already admitted to a circular support.</summary>
    /// <param name="points">The ordered perimeter points, without a closing duplicate.</param>
    /// <param name="center">The common circular support center.</param>
    /// <returns>One signed turn in radians, or null for an unresolved or multiple winding.</returns>
    public static double? GetRoundWallTurn(ReadOnlySpan<Coordinate2> points, Coordinate2 center)
    {
        if (points.Length is < 3 or > 200_000)
            return null;
        var geometry = new Point2d[points.Length];
        for (var i = 0; i < points.Length; i++)
            geometry[i] = new(points[i].X, points[i].Y);
        return PlanarProfileRecognition.GetRoundWallTurn(geometry, new(center.X, center.Y));
    }

    /// <summary>Classifies a portable line and arc loop against another in the same coordinate frame.</summary>
    /// <param name="loop">The first loop.</param>
    /// <param name="other">The comparison loop.</param>
    /// <param name="tolerance">The positive finite distance at which boundaries meet.</param>
    /// <returns>The relation or null for an empty, unsupported, or undecidable loop.</returns>
    public static PlanarLoopPlacement? GetLoopPlacement(PlanarProfileLoopRecord loop, PlanarProfileLoopRecord other, double tolerance) =>
        PlanarProfileConverter.ToKernel(loop).GetPlacement(PlanarProfileConverter.ToKernel(other), tolerance);
}
