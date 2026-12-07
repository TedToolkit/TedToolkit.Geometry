using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

/// <summary>Maps portable UV curves to and from the planar spline types.</summary>
public static class UvCurveConverter
{
    /// <summary>Copies a planar spline to its portable UV representation.</summary>
    /// <param name="curve">The polynomial or homogeneous planar spline.</param>
    /// <returns>The curve with its original degree, controls, and knots.</returns>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="NotSupportedException">The curve type has no UV representation.</exception>
    public static UvCurveRecord ToRecord(ICurve2d curve)
    {
        ArgumentNullException.ThrowIfNull(curve);
        return curve switch
        {
            BSplineCurve2d spline => Write(spline),
            HomogeneousBSplineCurve2d spline => Write(spline),
            _ => throw new NotSupportedException($"Unsupported planar curve {curve.GetType().Name}."),
        };
    }

    /// <summary>Constructs a planar spline from the exact controls and expanded knots.</summary>
    /// <param name="record">The UV curve definition.</param>
    /// <returns>The evaluated planar spline.</returns>
    /// <exception cref="ArgumentNullException">The record is null.</exception>
    /// <exception cref="ArgumentException">The data has invalid dimensions, knots, or controls.</exception>
    /// <exception cref="NotSupportedException">The record kind has no kernel representation.</exception>
    public static ICurve2d ToKernel(UvCurveRecord record)
    {
        ArgumentNullException.ThrowIfNull(record);
        record.ValidateStructure();
        return ReadCurve(record);
    }

    internal static ICurve2d ReadCurve(UvCurveRecord record) =>
        record switch
        {
            SplineCurve2dRecord spline => new BSplineCurve2d(spline.Degree,
                spline.Controls.Select(point => new Point2d(point.X, point.Y)).ToArray(), spline.Knots.AsSpan()),
            HomogeneousSplineCurve2dRecord spline => new HomogeneousBSplineCurve2d(spline.Degree,
                spline.Controls.Select(point => new HomogeneousPoint2d(
                    new(point.Numerator.X, point.Numerator.Y), point.Weight)).ToArray(), spline.Knots.AsSpan()),
            _ => throw new NotSupportedException($"Unsupported UV curve record {record.GetType().Name}."),
        };

    private static SplineCurve2dRecord Write(BSplineCurve2d spline)
    {
        var controls = ImmutableArray.CreateBuilder<Coordinate2>(spline.ControlPoints.Length);
        foreach (var point in spline.ControlPoints)
            controls.Add(new(point.X, point.Y));
        return new(spline.Degree, controls.MoveToImmutable(), [.. spline.Knots]);
    }

    private static HomogeneousSplineCurve2dRecord Write(HomogeneousBSplineCurve2d spline)
    {
        var controls = ImmutableArray.CreateBuilder<HomogeneousCoordinate2>(spline.ControlPoints.Length);
        foreach (var point in spline.ControlPoints)
            controls.Add(new(new(point.Numerator.X, point.Numerator.Y), point.Weight));
        return new(spline.Degree, controls.MoveToImmutable(), [.. spline.Knots]);
    }
}
