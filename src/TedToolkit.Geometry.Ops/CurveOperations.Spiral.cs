using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class CurveOperations
{
    /// <summary>Fits a conical spiral and returns its portable spline and midpoint diagnostics.</summary>
    /// <inheritdoc cref="BSplineCurve.ApproximateSpiral" path="/param|/remarks|/exception"/>
    /// <returns>The spline record, actual interpolation point count, largest midpoint radial deviation, and refinement limit status.</returns>
    public static (SplineCurveRecord Curve, int InterpolationPointCount, double MaximumMidpointRadialDeviation, bool ReachedRefinementLimit)
        ApproximateSpiral(double height, double startRadius, double endRadius, double turns, bool rightHanded = true,
            int? interpolationPointCount = null, double tolerance = 1e-6)
    {
        var fit = BSplineCurve.ApproximateSpiral(height, startRadius, endRadius, turns, rightHanded, interpolationPointCount, tolerance);
        return ((SplineCurveRecord)CurveConverter.ToRecord(fit.Curve), fit.InterpolationPointCount, fit.MaximumMidpointRadialDeviation,
            fit.ReachedRefinementLimit);
    }
}
