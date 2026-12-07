using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class SurfaceOperations
{
    /// <summary>Projects a portable spline onto a bounded spline surface.</summary>
    /// <param name="surface">The target surface record.</param>
    /// <param name="curve">The source spline record.</param>
    /// <param name="liftTolerance">The positive finite tolerance for an optional standalone spatial spline.</param>
    /// <returns>Each parameter spline paired with its optional spatial spline, in source parameter order.</returns>
    /// <inheritdoc cref="BSplineSurface.ProjectCurve" path="/exception"/>
    public static (SplineCurveRecord ParameterCurve, SplineCurveRecord? SpatialSpline)[] ProjectCurve(
        SplineSurfaceRecord surface, SplineCurveRecord curve, double? liftTolerance = null)
    {
        var target = (BSplineSurface)SurfaceConverter.ToKernel(surface);
        var projections = target.ProjectCurve((BSplineCurve)CurveConverter.ToKernel(curve), liftTolerance);
        return Array.ConvertAll(projections, projection => ((SplineCurveRecord)CurveConverter.ToRecord(projection.Trace.ParameterCurve),
            projection.SpatialSpline is { } spline ? (SplineCurveRecord)CurveConverter.ToRecord(spline) : null));
    }
}
