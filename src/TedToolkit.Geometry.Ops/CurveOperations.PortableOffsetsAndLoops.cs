using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class CurveOperations
{
    /// <summary>Creates the signed offset of a portable line segment, circle, ellipse, or spline.</summary>
    /// <param name="curve">The portable source curve in traversal order.</param>
    /// <param name="distance">The finite distance, positive to the right of traversal in the inferred plane.</param>
    /// <param name="tolerance">The positive finite model-space fitting tolerance.</param>
    /// <returns>The portable offset geometry and its maximum sampled fitting deviation.</returns>
    /// <exception cref="ArgumentException">The record, distance, or tolerance is invalid.</exception>
    /// <exception cref="InvalidOperationException">The offset has an invalid circle radius or a discontinuous spline tangent.</exception>
    /// <exception cref="ArithmeticException">The result cannot be represented.</exception>
    /// <exception cref="NotSupportedException">The supplied record does not describe a supported curve.</exception>
    public static (CurveRecord Curve, double MaximumSampledDeviation) OffsetCurve(
        CurveRecord curve, double distance, double tolerance = .001)
    {
        var result = CurveOffsets.CreateSimple(CurveConverter.ToKernel(curve), distance, tolerance);
        return (CurveConverter.ToRecord(result.Curve), result.MaximumSampledDeviation);
    }

    /// <summary>Orders portable curves into closed planar loops.</summary>
    /// <param name="curves">At least two curve records, in arbitrary order.</param>
    /// <param name="ordering">The original indices, orientations, loop sizes, and common plane on success, otherwise null.</param>
    /// <param name="tolerance">A positive finite distance used for joins and the plane test.</param>
    /// <returns>True when the input forms one or more closed coplanar loops.</returns>
    public static bool TryOrderLoops(ReadOnlySpan<CurveRecord?> curves,
        [NotNullWhen(true)] out CurveLoopOrdering? ordering, double tolerance = 1e-5)
    {
        ordering = null;
        if (curves.Length < 2 || !(tolerance > 0 && double.IsFinite(1000 * tolerance)))
            return false;

        var sources = new ICurve3d[curves.Length];
        try
        {
            for (var i = 0; i < curves.Length; i++)
            {
                if (curves[i] is not { } record)
                    return false;
                sources[i] = CurveConverter.ToKernel(record);
            }
        }
        catch (ArgumentException)
        {
            return false;
        }
        catch (NotSupportedException)
        {
            return false;
        }
        return CurveLoops.TryOrderBounded(sources, out ordering, tolerance);
    }
}
