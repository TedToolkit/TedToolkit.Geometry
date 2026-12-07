// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/curve_plane.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Geometry operations on portable spatial curve records.</summary>
public static partial class CurveOperations
{
    /// <summary>Encloses the parameter reached by traveling a signed arc length on a portable curve.</summary>
    /// <param name="curve">The spatial curve record.</param>
    /// <param name="interval">The finite search interval in the record's parameter chart.</param>
    /// <param name="start">The initial parameter.</param>
    /// <param name="distance">The model-space travel distance. Negative values move toward lower parameters.</param>
    /// <param name="accuracy">The finite positive limit on the returned error bound.</param>
    /// <param name="station">The certified station on success.</param>
    /// <param name="cancellationToken">Cancels the length proofs or parameter search.</param>
    /// <returns>True when the station or overrun can be certified.</returns>
    public static bool TryEncloseParameterAtLength(CurveRecord curve, ParameterInterval interval, double start, double distance,
        double accuracy, out CurveLengthStation station, CancellationToken cancellationToken = default) =>
        CurveConverter.ToKernel(curve).TryEncloseParameterAtLength(interval, start, distance, accuracy, out station, cancellationToken);

    /// <summary>Lists the knots whose multiplicity is at least the degree, in knot order.</summary>
    /// <param name="curve">The portable polynomial or rational spatial spline.</param>
    /// <param name="start">The excluded lower endpoint of the search interval.</param>
    /// <param name="end">The excluded upper endpoint of the search interval.</param>
    /// <returns>One parameter per joint strictly between the two endpoints.</returns>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentException">The record is invalid or describes another type of curve.</exception>
    public static double[] GetJointParameters(CurveRecord curve, double start, double end)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (curve is not (SplineCurveRecord or HomogeneousSplineCurveRecord))
            throw new ArgumentException("A spatial spline record is required.", nameof(curve));
        return CurveConverter.ToKernel(curve) switch
        {
            BSplineCurve spline => spline.GetJointParameters(start, end),
            HomogeneousBSplineCurve spline => spline.GetJointParameters(start, end),
            _ => throw new ArgumentException("A spatial spline record is required.", nameof(curve)),
        };
    }

    /// <summary>Certifies the common plane of a set of portable curves.</summary>
    /// <param name="curves">The spatial curve records.</param>
    /// <param name="certificate">The plane and deviation bound on success.</param>
    /// <param name="maximumDeviation">The finite positive tolerance in model units. The default matches SolidCore's zone tolerance.</param>
    /// <returns>True when the records span a plane and their entire curve hulls lie within the tolerance.</returns>
    /// <exception cref="ArgumentException">The set is empty, a record is invalid, or a record denotes a traced intersection.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">A record has no supported spatial hull.</exception>
    /// <exception cref="ArithmeticException">The geometry cannot be enclosed at double precision.</exception>
    public static bool TryGetPlane(ReadOnlySpan<CurveRecord> curves, out CurvePlaneCertificate certificate,
        double maximumDeviation = 1e-5)
    {
        var geometry = new ICurve3d[curves.Length];
        for (var i = 0; i < curves.Length; i++)
        {
            if (curves[i] is SurfaceIntersectionCurveRecord)
                throw new ArgumentException("A traced intersection does not have a supported curve hull.", nameof(curves));
            geometry[i] = CurveConverter.ToKernel(curves[i]);
        }
        return CurvePlanarity.TryGetPlane(geometry, maximumDeviation, out certificate);
    }
}
