// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class CurveOperations
{
    /// <summary>Measures a portable curve's arc length and the point halfway along that length.</summary>
    /// <param name="curve">The portable curve record.</param>
    /// <param name="interval">The finite interval in the record's parameter chart. Lines use their supporting curve and conics allow a single turn across the seam.</param>
    /// <param name="cancellationToken">Cancels length certification and the station search.</param>
    /// <returns>The measured length and midpoint, or null for zero or nonfinite length or nonfinite midpoint.</returns>
    public static (double Length, Point3d Midpoint)? GetLengthAndMidpoint(CurveRecord curve, ParameterInterval interval,
        CancellationToken cancellationToken = default)
    {
        var kernel = CurveConverter.ToKernel(curve);
        if (!(double.IsFinite(interval.Min) && double.IsFinite(interval.Max) && interval.Min <= interval.Max &&
              double.IsFinite(interval.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval));
        cancellationToken.ThrowIfCancellationRequested();
        return kernel switch
        {
            LineSegment3d line => new Line3d(line.Start, line.End.OffsetFrom(line.Start)).GetLengthAndMidpoint(interval, cancellationToken),
            Circle3d circle => new CircularArc3d(circle, interval.Min, interval.Max).GetLengthAndMidpoint(interval, cancellationToken),
            Ellipse3d ellipse => new EllipticalArc3d(ellipse, interval.Min, interval.Length).GetLengthAndMidpoint(new(0, 1), cancellationToken),
            _ => kernel.GetLengthAndMidpoint(interval, cancellationToken),
        };
    }
}
