// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the portable comb entry points and curve/from_parameters.rs of SolidCore.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class CurveOperations
{
    /// <summary>Samples the curvature of a portable curve at evenly spaced curve parameters.</summary>
    /// <param name="curve">The spatial curve record.</param>
    /// <param name="start">The finite start of the interval in the record's parameters.</param>
    /// <param name="end">The finite end of the interval, at or beyond the start.</param>
    /// <param name="sampleCount">The count of sampling stations, from 2 through 2,000.</param>
    /// <returns>Positions and curvature vectors in parameter order, omitting stations with a vanishing tangent.</returns>
    /// <remarks>
    /// Both endpoints are requested. Analytic circle and ellipse bounds are angles in radians.
    /// Stations on those arcs are spaced in the generated quadratic rational form's parameter.
    /// </remarks>
    public static CurvatureSample3d[] SampleCurvature(CurveRecord curve, double start, double end, int sampleCount)
    {
        CurvatureSampling.ValidateCount(sampleCount);
        if (!double.IsFinite(start))
            throw new ArgumentOutOfRangeException(nameof(start));
        if (!(double.IsFinite(end) && start <= end))
            throw new ArgumentOutOfRangeException(nameof(end), "The end must be finite and at or beyond the start.");
        if (curve is SurfaceIntersectionCurveRecord)
            throw new NotSupportedException("The portable curve comb requires a detached curve support.");

        var geometry = CurveConverter.ToKernel(curve);
        return CurvatureSampling.Sample(geometry, curve, new(start, end), sampleCount, isClosed: false);
    }
}

public static partial class BrepOperations
{
    /// <summary>Samples the curvature of an edge in a portable B-rep.</summary>
    /// <param name="record">The body containing the edge.</param>
    /// <param name="edge">The index of the edge in the record's edge table.</param>
    /// <param name="sampleCount">The count of sampling stations, from 2 through 2,000.</param>
    /// <returns>Samples in edge parameter order, omitting singular stations and the repeated end of a closed edge.</returns>
    public static CurvatureSample3d[] SampleEdgeCurvature(BrepRecord record, BrepEdgeId edge, int sampleCount)
    {
        CurvatureSampling.ValidateCount(sampleCount);
        var body = BrepConverter.ToKernel(record);
        if ((uint)edge.Index >= body.Edges.Length)
            throw new ArgumentOutOfRangeException(nameof(edge));

        var entity = body.GetEdge(edge);
        return CurvatureSampling.Sample(entity.Curve, record.Edges[edge.Index].Curve, entity.Interval, sampleCount,
            entity.StartVertex.HasValue && entity.StartVertex == entity.EndVertex);
    }

    /// <summary>Samples the normal curvature along an isoparametric line on a recorded face support.</summary>
    /// <param name="record">The body containing the face.</param>
    /// <param name="face">The index of the face in the record's face table.</param>
    /// <param name="axis">The parameter that varies.</param>
    /// <param name="fixedParameter">The finite value on the other axis.</param>
    /// <param name="start">The finite first value on the running axis.</param>
    /// <param name="end">The finite last value. The span may run in either direction.</param>
    /// <param name="sampleCount">The count of sampling stations, from 2 through 2,000.</param>
    /// <returns>Positions and normal curvature vectors in sampling order, with poles omitted.</returns>
    public static CurvatureSample3d[] SampleFaceIsoCurvature(BrepRecord record, BrepFaceId face, SurfaceParameterAxis axis,
        double fixedParameter, double start, double end, int sampleCount)
    {
        CurvatureSampling.ValidateCount(sampleCount);
        return BrepConverter.ToKernel(record).SampleFaceIsoCurvature(face, axis, fixedParameter, start, end, sampleCount);
    }
}

internal static class CurvatureSampling
{
    private const double FullTurnDegrees = 360;
    private const double ArcClosureToleranceDegrees = .01;
    private const double ConicAngleToleranceDegrees = 1e-6;
    private const double QuarterSnapDegrees = 1e-9;

    internal static void ValidateCount(int sampleCount)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(sampleCount, 2);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(sampleCount, 2000);
    }

    internal static CurvatureSample3d[] Sample(ICurve3d curve, CurveRecord record, ParameterInterval interval,
        int sampleCount, bool isClosed)
    {
        switch (record)
        {
            case CircleRecord circle when curve is Circle3d geometry:
                if (!(geometry.Radius > 1e-12))
                    throw new ArgumentException("An analytic circle needs a positive radius above the kernel zero tolerance.", nameof(record));
                ValidateFrame(circle.XAxis, circle.YAxis);
                (curve, interval) = ConicArc(new(geometry.Frame, geometry.Radius, geometry.Radius), interval);
                break;
            case EllipseRecord ellipse when curve is Ellipse3d geometry:
                ValidateFrame(ellipse.XAxis, ellipse.YAxis);
                (curve, interval) = ConicArc(geometry, interval);
                break;
        }

        if (curve is HomogeneousBSplineCurve spline)
        {
            if (spline.Degree == 0)
                throw new ArgumentException("The portable curvature query requires a positive spline degree.", nameof(record));
            foreach (var point in spline.ControlPoints)
                if (!(point.Weight > 0))
                    throw new ArgumentException("The portable curvature query requires positive weights.", nameof(record));
        }

        return curve.SampleCurvature(interval, sampleCount, isClosed);
    }

    private static (BSplineCurve Curve, ParameterInterval Interval) ConicArc(Ellipse3d ellipse, ParameterInterval angles)
    {
        var shift = angles.Max > Math.Tau ? -Math.Tau * Math.Ceiling((angles.Max - Math.Tau) / Math.Tau)
            : angles.Min < -Math.Tau ? Math.Tau * Math.Ceiling((-Math.Tau - angles.Min) / Math.Tau) : 0;
        var start = SnapQuarter(double.RadiansToDegrees(angles.Min + shift));
        var end = SnapQuarter(double.RadiansToDegrees(angles.Max + shift));
        var width = end - start;
        if (!(width > 0 && width <= FullTurnDegrees * (1 << 20)))
            throw new ArgumentOutOfRangeException(nameof(angles), "The conic interval cannot be represented in the rational arc chart.");

        var sweep = width % FullTurnDegrees;
        var remaining = FullTurnDegrees - sweep;
        if (sweep < ConicAngleToleranceDegrees || remaining < ConicAngleToleranceDegrees)
            sweep = FullTurnDegrees;
        else if (remaining < ArcClosureToleranceDegrees)
            throw new ArgumentException("Closing the near-full arc would change its exact conic geometry.", nameof(angles));

        var arc = new EllipticalArc3d(ellipse, double.DegreesToRadians(start), double.DegreesToRadians(sweep));
        var interval = new ParameterInterval(start, end);
        return (arc.ToBSplineCurve().Reparameterize(interval), interval);
    }

    private static double SnapQuarter(double angle)
    {
        var quarter = 90 * Math.Round(angle / 90);
        return Math.Abs(quarter) <= FullTurnDegrees && Math.Abs(angle - quarter) <= QuarterSnapDegrees ? quarter : angle;
    }

    private static void ValidateFrame(Coordinate3 xAxis, Coordinate3 yAxis)
    {
        var x = new Vector3d(xAxis.X, xAxis.Y, xAxis.Z);
        var y = new Vector3d(yAxis.X, yAxis.Y, yAxis.Z);
        var tolerance = 8 * (double.BitIncrement(1) - 1);
        if (Math.Abs(x.Length - 1) > tolerance || Math.Abs(y.Length - 1) > tolerance || Math.Abs(x.Dot(y)) > tolerance)
            throw new ArgumentException("The conic frame axes must be unit and orthogonal.");
    }
}
