using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class PlanarProfileOperations
{
    /// <inheritdoc cref="PlanarProfileTopology.GetTaperedFlangeThicknesses"/>
    public static (double Toe, double Root) GetTaperedFlangeThicknesses(double insideLength, double midpointThickness, double slopeDegrees) =>
        PlanarProfileTopology.GetTaperedFlangeThicknesses(insideLength, midpointThickness, slopeDegrees);

    /// <summary>Fits a cyclic set of section points to a full circle or to the polygon formed by its straight runs.</summary>
    /// <param name="points">The ordered sampled boundary without a duplicated final point.</param>
    /// <param name="tolerance">The allowable chord deviation for a circular fit.</param>
    /// <param name="epsilon">The base node distance for the circle and straight-run tests.</param>
    /// <returns>The fitted portable loop.</returns>
    /// <inheritdoc cref="PlanarProfileFitting.FitLoop" path="/exception"/>
    public static PlanarProfileLoopRecord FitLoop(ReadOnlySpan<Coordinate2> points, double tolerance, double epsilon)
    {
        var geometry = new Point2d[points.Length];
        for (var i = 0; i < geometry.Length; i++)
            geometry[i] = new(points[i].X, points[i].Y);
        return PlanarProfileConverter.ToRecord(PlanarProfileFitting.FitLoop(geometry, tolerance, epsilon));
    }
}
