using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

/// <summary>Reconstructs spatial curves from portable curve records.</summary>
public static class CurveConverter
{
    /// <summary>Copies a spatial curve to its portable representation.</summary>
    /// <param name="curve">The curve in its modeled parameterization.</param>
    /// <returns>A record describing the curve.</returns>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="NotSupportedException">The curve has no portable representation.</exception>
    public static CurveRecord ToRecord(ICurve3d curve)
    {
        ArgumentNullException.ThrowIfNull(curve);
        return BrepConverter.WriteCurve(curve);
    }

    /// <summary>Validates and converts a spatial curve record to its kernel geometry.</summary>
    /// <param name="record">The spatial curve record.</param>
    /// <returns>The curve in the parameters specified by the record.</returns>
    /// <exception cref="ArgumentNullException">The record is null.</exception>
    /// <exception cref="ArgumentException">The curve data is invalid.</exception>
    /// <exception cref="NotSupportedException">The record has no spatial curve representation.</exception>
    public static ICurve3d ToKernel(CurveRecord record)
    {
        ArgumentNullException.ThrowIfNull(record);
        record.ValidateStructure();
        return BrepConverter.ReadCurve(record);
    }

    /// <summary>Converts a circle record to an equivalent arc over the supplied angular interval.</summary>
    /// <param name="record">The original circle record with its source axes.</param>
    /// <param name="startAngleRadians">The record's starting angle in radians.</param>
    /// <param name="endAngleRadians">The record's ending angle in radians.</param>
    /// <param name="arc">The equivalent arc on success.</param>
    /// <returns>False when the source axes, radius, or angular interval cannot define the same arc.</returns>
    /// <exception cref="ArgumentNullException">The record is null.</exception>
    public static bool TryToCircularArc(CircleRecord record, double startAngleRadians, double endAngleRadians, out CircularArc3d arc)
    {
        ArgumentNullException.ThrowIfNull(record);
        var center = record.Center;
        var x = record.XAxis;
        var y = record.YAxis;
        return CircularArc3d.TryCreateFromCircleFrame(new(center.X, center.Y, center.Z), new(x.X, x.Y, x.Z),
            new(y.X, y.Y, y.Z), record.Radius, startAngleRadians, endAngleRadians, out arc);
    }

    /// <summary>Converts an ellipse record and angular interval to an exact rational sweep spline.</summary>
    /// <exception cref="ArgumentNullException">The record is null.</exception>
    /// <exception cref="ArgumentException">The original frame, radii, or angular interval are invalid.</exception>
    /// <exception cref="ArithmeticException">The spline or its parameter interval could not be represented.</exception>
    public static BSplineCurve ToEllipticalSweepSpline(EllipseRecord record, double startAngleRadians, double endAngleRadians)
    {
        ArgumentNullException.ThrowIfNull(record);
        return EllipticalArc3d.CreateSweepSpline(CoordinateConversion.Read(record.Center), CoordinateConversion.ReadVector(record.XAxis),
            CoordinateConversion.ReadVector(record.YAxis), record.XRadius, record.YRadius, startAngleRadians, endAngleRadians);
    }
}
