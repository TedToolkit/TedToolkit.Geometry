using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Computes Hermite approximation geometry from portable curve data.</summary>
public static class HermiteApproximationOperations
{
    /// <summary>Gets the bounded smooth spans of a portable spatial curve.</summary>
    /// <param name="curve">The curve and its parameterization. A segment supplies its supporting line.</param>
    /// <param name="parameters">The interval to cover in the curve's parameters.</param>
    /// <returns>The smooth spans, or an empty array when the curve or interval cannot be bounded.</returns>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentException">The spatial curve record is invalid.</exception>
    public static ImmutableArray<HermiteSmoothSpan> GetSmoothSpans(CurveRecord curve, ParameterInterval parameters)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (curve is SurfaceIntersectionCurveRecord or SplineCurve2dRecord or HomogeneousSplineCurve2dRecord)
            return [];
        return HermiteCurveApproximation.GetSmoothSpans(CurveConverter.ToKernel(curve), parameters);
    }

    /// <summary>Creates a portable planar cubic matching two endpoints and their derivatives.</summary>
    /// <param name="start">The first position.</param>
    /// <param name="startDerivative">The derivative at the first position.</param>
    /// <param name="end">The second position.</param>
    /// <param name="endDerivative">The derivative at the second position.</param>
    /// <param name="step">The signed difference between the source parameters.</param>
    /// <returns>The four planar controls in traversal order.</returns>
    public static ProfileBezierRecord CreateCubic(Coordinate2 start, Coordinate2 startDerivative, Coordinate2 end,
        Coordinate2 endDerivative, double step)
    {
        var cubic = HermiteCurveApproximation.CreateCubic(new(start.X, start.Y), new(startDerivative.X, startDerivative.Y),
            new(end.X, end.Y), new(endDerivative.X, endDerivative.Y), step);
        return new([.. cubic.Controls.Select(p => new Coordinate2(p.X, p.Y))]);
    }
}
