// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmApiCreateHelix, SmBSplineCurve::CreateHelixSegment, and N_CrvApproxSpiral, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>The outcome of fitting a spline to a helix.</summary>
public enum HelixFitStatus
{
    /// <summary>The fitted spline passed the deviation check.</summary>
    Success,
    /// <summary>One or more inputs are outside the supported range.</summary>
    InvalidInput,
    /// <summary>The fit could not be represented in finite precision.</summary>
    NumericalFailure,
    /// <summary>The fitted curve exceeded the requested deviation.</summary>
    NotWithinTolerance,
}

public sealed partial class BSplineCurve
{
    private const int MaximumHelixSeedSpans = 994;
    private const int MaximumHelixSpans = 1 << 16;
    private const double MinimumHelixDimension = 1e-7;
    private const double MinimumHelixTolerance = 1e-6;
    private const double HelixMagnitudeLimit = 1e18;
    private const double MaximumHelixTurns = MaximumHelixSeedSpans / 8d;
    private const double UndefinedHelixCoordinate = 1.23456e-61;

    /// <summary>Fits a clamped cubic helix in the world XY orientation with axis parallel to positive Z.</summary>
    /// <param name="origin">The base of the axis within the native coordinate range, with room for the derived extents.</param>
    /// <param name="height">The axial length in [1e-7, 1e18].</param>
    /// <param name="startRadius">The base radius in [1e-7, 1e18].</param>
    /// <param name="endRadius">The final radius in [1e-7, 1e18]. Radius varies linearly with height.</param>
    /// <param name="turns">The number of revolutions in [1e-7, 124.25]. Fractional turns are allowed.</param>
    /// <param name="rightHanded">Whether the curve winds from positive X toward positive Y as height increases.</param>
    /// <param name="tolerance">The maximum sampled deviation at matching axial height, in [1e-6, 1e18].</param>
    /// <param name="curve">The spline on [0, 1] on success, otherwise null.</param>
    public static HelixFitStatus FitHelix(Point3d origin, double height, double startRadius, double endRadius,
        double turns, bool rightHanded, double tolerance, out BSplineCurve? curve)
    {
        curve = null;
        if (!InHelixRange(startRadius, MinimumHelixDimension, HelixMagnitudeLimit) ||
            !InHelixRange(endRadius, MinimumHelixDimension, HelixMagnitudeLimit) ||
            !HasHelixDimensions(height, turns, tolerance))
            return HelixFitStatus.InvalidInput;

        var radius = Math.Max(startRadius, endRadius);
        if (!IsDefinedHelixCoordinate(origin.X) || !IsDefinedHelixCoordinate(origin.Y) ||
            !IsDefinedHelixCoordinate(origin.Z) || !IsHelixCoordinate(origin.Z + height) ||
            !IsHelixCoordinate(origin.X + radius) || !IsHelixCoordinate(origin.X - radius) ||
            !IsHelixCoordinate(origin.Y + radius) || !IsHelixCoordinate(origin.Y - radius) ||
            !Frame3d.TryCreate(origin, new(1, 0, 0), new(0, 1, 0), out var frame))
            return HelixFitStatus.InvalidInput;

        return FitPlacedHelix(frame, height, startRadius, endRadius, turns, rightHanded, tolerance, out curve);
    }

    /// <summary>Fits a clamped cubic helix through a right-handed frame, including a conical tip at either end.</summary>
    /// <param name="frame">The base and local axes. The helix starts on local positive X and progresses along local positive Z.</param>
    /// <param name="height">The axial length in [1e-7, 1e18].</param>
    /// <param name="startRadius">The finite nonnegative base radius, at most 1e18.</param>
    /// <param name="endRadius">The finite nonnegative final radius, at most 1e18. At least one radius must be 1e-7 or greater.</param>
    /// <param name="turns">The number of revolutions in [1e-7, 124.25].</param>
    /// <param name="rightHanded">Whether the curve winds from local positive X toward local positive Y.</param>
    /// <param name="tolerance">The maximum sampled deviation at matching local axial height, in [1e-6, 1e18].</param>
    /// <param name="curve">The spline on [0, 1] on success, otherwise null.</param>
    /// <remarks>As in the native spiral fitter, radii below 1e-7 are treated as zero at a conical tip.</remarks>
    public static HelixFitStatus FitHelixSegment(Frame3d frame, double height, double startRadius, double endRadius,
        double turns, bool rightHanded, double tolerance, out BSplineCurve? curve)
    {
        curve = null;
        if (!InHelixRange(startRadius, 0, HelixMagnitudeLimit) || !InHelixRange(endRadius, 0, HelixMagnitudeLimit) ||
            Math.Max(startRadius, endRadius) < MinimumHelixDimension || !HasHelixDimensions(height, turns, tolerance))
            return HelixFitStatus.InvalidInput;

        return FitPlacedHelix(frame, height, startRadius < MinimumHelixDimension ? 0 : startRadius,
            endRadius < MinimumHelixDimension ? 0 : endRadius, turns, rightHanded, tolerance, out curve);
    }

    private static HelixFitStatus FitPlacedHelix(Frame3d frame, double height, double startRadius, double endRadius,
        double turns, bool rightHanded, double tolerance, out BSplineCurve? curve)
    {
        curve = null;
        var axialEnd = frame.ToWorld(new Point3d(0, 0, height));
        if (!axialEnd.IsFinite)
            return HelixFitStatus.NumericalFailure;
        if (!(frame.ToLocal(axialEnd).Z > 0))
            return HelixFitStatus.NotWithinTolerance;

        var helix = new HelixParameters(height, startRadius, endRadius, (rightHanded ? Math.Tau : -Math.Tau) * turns);
        var spans = Math.Max(1, (int)(8 * turns + .99));
        BSplineCurve local;
        try
        {
            while (true)
            {
                local = InterpolateHelix(helix, spans);
                var radialError = ReadHelixRadialError(local, helix, spans);
                if (double.IsNaN(radialError) || radialError < tolerance || spans == MaximumHelixSpans)
                    break;

                // solidcore-kernel/nurbs/b_spline_curve_n_lib.rs::create_helix_segment.
                // After the seed fit reaches its span ceiling, cubic interpolation error
                // falls as spans^-4. Aim at half the tolerance between the sample stations.
                if (spans < MaximumHelixSeedSpans)
                    spans = Math.Min(2 * spans, MaximumHelixSeedSpans);
                else
                {
                    var scale = Math.Sqrt(Math.Sqrt(2 * radialError / tolerance));
                    var requested = Math.Ceiling(spans * scale);
                    spans = (int)Math.Clamp(requested, spans + 1d, MaximumHelixSpans);
                }
            }
        }
        catch (ArithmeticException)
        {
            return HelixFitStatus.NumericalFailure;
        }

        var controls = local.ControlPoints.ToArray();
        for (var i = 0; i < controls.Length; i++)
        {
            // The axial coordinate is affine in the parameter and its controls are the scaled Greville abscissae.
            controls[i] = frame.ToWorld(controls[i] with { Z = height * local.GetGrevilleAbscissa(i) });
            if (!controls[i].IsFinite)
                return HelixFitStatus.NumericalFailure;
        }

        var positioned = new BSplineCurve(3, controls, local.Knots);
        var sampleCount = Math.Max(Math.Clamp((int)(200 * turns) + 16, 1024, 20000), 24 * spans);
        if (!IsHelixWithinTolerance(positioned, frame, helix, sampleCount, tolerance))
            return HelixFitStatus.NotWithinTolerance;

        curve = positioned;
        return HelixFitStatus.Success;
    }

    private static BSplineCurve InterpolateHelix(HelixParameters helix, int spans)
    {
        var points = new Point3d[spans + 1];
        var parameters = new double[points.Length];
        var knots = new double[spans + 7];
        knots.AsSpan(spans + 3).Fill(1);
        for (var i = 0; i <= spans; i++)
        {
            var parameter = i / (double)spans;
            parameters[i] = parameter;
            points[i] = helix.Evaluate(parameter);
            if (i > 0 && i < spans)
                knots[i + 3] = parameter;
        }
        return SolveInterpolatingCurve(points, parameters, knots, 3,
            [helix.Derivative(0)], [helix.Derivative(1)], halfBand: 2);
    }

    private static double ReadHelixRadialError(BSplineCurve curve, HelixParameters helix, int spans)
    {
        var maximum = 0d;
        for (var i = 0; i < spans; i++)
            maximum = Math.Max(maximum, HelixMidpointRadialDeviation(curve, helix, i, spans));
        return maximum;
    }

    private static double HelixMidpointRadialDeviation(BSplineCurve curve, HelixParameters helix, int span, int spanCount)
    {
        var point = curve.Evaluate((span + .5) / spanCount);
        var expectedRadius = helix.RadiusAt(Math.Min(1, point.Z / helix.Height));
        return Math.Abs(double.Hypot(point.X, point.Y) - expectedRadius);
    }

    private static bool IsHelixWithinTolerance(BSplineCurve curve, Frame3d frame, HelixParameters helix,
        int sampleCount, double tolerance)
    {
        for (var i = 0; i <= sampleCount; i++)
        {
            var local = frame.ToLocal(curve.Evaluate(i / (double)sampleCount));
            var expected = helix.Evaluate(Math.Clamp(local.Z / helix.Height, 0, 1));
            if (!(local.OffsetFrom(expected).Length <= tolerance))
                return false;
        }
        return true;
    }

    private static bool HasHelixDimensions(double height, double turns, double tolerance) =>
        InHelixRange(height, MinimumHelixDimension, HelixMagnitudeLimit) &&
        InHelixRange(turns, MinimumHelixDimension, MaximumHelixTurns) &&
        InHelixRange(tolerance, MinimumHelixTolerance, HelixMagnitudeLimit);

    private static bool InHelixRange(double value, double min, double max) => value >= min && value <= max;

    private static bool IsDefinedHelixCoordinate(double value) => IsHelixCoordinate(value) && value != UndefinedHelixCoordinate;

    private static bool IsHelixCoordinate(double value) => Math.Abs(value) <= HelixMagnitudeLimit;

    private readonly record struct HelixParameters(double Height, double StartRadius, double EndRadius, double Sweep)
    {
        internal double RadiusAt(double parameter) => StartRadius * (1 - parameter) + EndRadius * parameter;

        internal Point3d Evaluate(double parameter)
        {
            var radius = RadiusAt(parameter);
            var (sin, cos) = Math.SinCos(Sweep * parameter);
            return new(radius * cos, radius * sin, Height * parameter);
        }

        internal Vector3d Derivative(double parameter)
        {
            var radius = RadiusAt(parameter);
            var slope = EndRadius - StartRadius;
            var (sin, cos) = Math.SinCos(Sweep * parameter);
            return new(slope * cos - Sweep * radius * sin, slope * sin + Sweep * radius * cos, Height);
        }
    }
}
