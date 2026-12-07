// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/curve.rs::extend_curve. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Selects which ends of an open spline to extend.</summary>
public enum CurveExtensionEnds
{
    /// <summary>Extend the lower parameter endpoint.</summary>
    Start,
    /// <summary>Extend the upper parameter endpoint.</summary>
    End,
    /// <summary>Extend the start and then the end, each by the specified distance.</summary>
    Both,
}

/// <summary>Selects how an open spline is lengthened.</summary>
public enum CurveExtensionStyle
{
    /// <summary>Continue the endpoint span.</summary>
    Natural,
    /// <summary>Append a straight piece along the endpoint tangent.</summary>
    Linear,
    /// <summary>Stretch the control polygon along itself, retaining the knot vector and weights.</summary>
    Proportion,
}

public static partial class CurveOperations
{
    /// <summary>Lengthens a portable open spline at the selected ends.</summary>
    /// <param name="curve">A clamped, polynomial or positive-weight rational spatial spline record.</param>
    /// <param name="distance">The finite positive length to add at each selected end.</param>
    /// <param name="ends">The ends to extend.</param>
    /// <param name="style">The extension construction.</param>
    /// <param name="extended">The extended record on success, or null on refusal.</param>
    /// <param name="cancellationToken">Cancels the proportional length search and certificate.</param>
    /// <returns>True when the selected construction could lengthen every requested end.</returns>
    /// <exception cref="ArgumentException">The curve or extension options are invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryExtend(CurveRecord curve, double distance, CurveExtensionEnds ends, CurveExtensionStyle style,
        [NotNullWhen(true)] out CurveRecord? extended, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!(distance > 0 && double.IsFinite(distance)))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (ends is not (CurveExtensionEnds.Start or CurveExtensionEnds.End or CurveExtensionEnds.Both))
            throw new ArgumentOutOfRangeException(nameof(ends));
        if (style is not (CurveExtensionStyle.Natural or CurveExtensionStyle.Linear or CurveExtensionStyle.Proportion))
            throw new ArgumentOutOfRangeException(nameof(style));
        if (curve is not (SplineCurveRecord or HomogeneousSplineCurveRecord))
            throw new ArgumentException("A spatial spline record is required.", nameof(curve));
        var kernel = CurveConverter.ToKernel(curve);
        var spline = kernel as BSplineCurve;
        if (kernel is HomogeneousBSplineCurve homogeneous && homogeneous.TryToBSplineCurve(out var positive))
            spline = positive;
        if (spline is not { IsClamped: true } || !IsOpen(spline.ControlPoints[0], spline.ControlPoints[^1]))
            throw new ArgumentException("Extension requires a clamped, open spatial spline with positive weights.", nameof(curve));

        extended = null;
        if (ends != CurveExtensionEnds.End && !TryExtendOne(spline, CurveEnd.Start, out spline))
            return false;
        if (ends != CurveExtensionEnds.Start && !TryExtendOne(spline, CurveEnd.End, out spline))
            return false;
        extended = CurveConverter.ToRecord(spline);
        return true;

        static bool IsOpen(Point3d first, Point3d last) =>
            new Vector3d(last.X - first.X, last.Y - first.Y, last.Z - first.Z).Length >= 1e-7;

        bool TryExtendOne(BSplineCurve source, CurveEnd end, [NotNullWhen(true)] out BSplineCurve? result)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (style == CurveExtensionStyle.Proportion)
                return source.TryExtendKeepingProportion(distance, end, out result, out _, cancellationToken);
            try
            {
                result = source.ExtendByDistance(distance, end,
                    style == CurveExtensionStyle.Natural ? CurveExtensionMode.MaximumContinuity : CurveExtensionMode.Tangent);
                return true;
            }
            catch (ArithmeticException)
            {
                result = null;
                return false;
            }
        }
    }
}
