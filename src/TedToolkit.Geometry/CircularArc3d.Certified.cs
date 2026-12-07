// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts a record's circle as an arc in curve/arc_of.rs and its bounded evaluation in curve/arc.rs.

namespace TedToolkit.Geometry;

public readonly partial record struct CircularArc3d
{
    private const double MinimumArc = 1e-9;
    private const double AxisReferenceTolerance = 1e-9;
    private static double FrameError => 32 * CertifiedGeometry.UnitComponentError;

    /// <summary>Constructs an arc from a circle's originally supplied XY axes and angular interval.</summary>
    /// <param name="center">The finite circle center.</param>
    /// <param name="xAxis">The original angle-zero direction.</param>
    /// <param name="yAxis">The original direction at a quarter turn.</param>
    /// <param name="radius">The finite radius, at least 1e-9.</param>
    /// <param name="startAngleRadians">The finite starting angle.</param>
    /// <param name="endAngleRadians">The finite end angle, at least 1e-9 later and at most one turn from the start.</param>
    /// <param name="arc">The equivalent circular arc on success.</param>
    /// <remarks>The axes must be proved unit length and mutually perpendicular within the frame's rounding allowance.</remarks>
    /// <returns>False when the input cannot be represented as the same circle in an arc frame.</returns>
    public static bool TryCreateFromCircleFrame(Point3d center, Vector3d xAxis, Vector3d yAxis, double radius,
        double startAngleRadians, double endAngleRadians, out CircularArc3d arc)
    {
        arc = default;
        if (!center.IsFinite || !HasValidArcInterval(radius, startAngleRadians, endAngleRadians) ||
            !ProvesUnitLength(xAxis) || !ProvesUnitLength(yAxis) ||
            !ProvesPerpendicular(xAxis, yAxis, 0, FrameError))
            return false;
        return TryCreateFromAxis(center, xAxis.Cross(yAxis), xAxis, radius, startAngleRadians, endAngleRadians, out arc);
    }

    /// <summary>Constructs an oriented arc from its axis and angle-zero reference direction.</summary>
    /// <param name="center">The finite circle center.</param>
    /// <param name="axis">The nonnegligible oriented axis.</param>
    /// <param name="reference">The nonnegligible reference perpendicular to the axis within the certified angular tolerance.</param>
    /// <param name="radius">The finite radius, at least 1e-9.</param>
    /// <param name="startAngleRadians">The finite starting angle.</param>
    /// <param name="endAngleRadians">The finite end angle, at least 1e-9 later and at most one turn from the start.</param>
    /// <param name="arc">The arc on success.</param>
    /// <returns>False when an input is invalid or the axis and reference cannot define a frame.</returns>
    public static bool TryCreateFromAxis(Point3d center, Vector3d axis, Vector3d reference, double radius,
        double startAngleRadians, double endAngleRadians, out CircularArc3d arc)
    {
        arc = default;
        if (!center.IsFinite || !HasValidArcInterval(radius, startAngleRadians, endAngleRadians) ||
            !CertifiedGeometry.TryGetUnitDirection(axis, out var unitAxis) ||
            !CertifiedGeometry.TryGetUnitDirection(reference, out var unitReference) ||
            !ProvesPerpendicular(unitAxis, unitReference, CertifiedGeometry.UnitComponentError, AxisReferenceTolerance) ||
            !Frame3d.TryCreateFromStep(center, axis, reference, out var frame))
            return false;

        arc = new(new Circle3d(frame, radius), startAngleRadians, endAngleRadians);
        return true;
    }

    /// <summary>Evaluates the supporting circle at an angle with a bound on the point's spatial error.</summary>
    /// <param name="angleRadians">The finite angle in radians.</param>
    /// <param name="angleError">A finite nonnegative absolute error bound for the supplied angle.</param>
    /// <param name="point">The evaluated point on success.</param>
    /// <param name="errorBound">The bound accounting for frame, evaluation, and angular error.</param>
    /// <returns>False for invalid arguments or an unrepresentable point or bound.</returns>
    public bool TryEvaluateWithErrorBound(double angleRadians, double angleError, out Point3d point, out double errorBound)
    {
        point = default;
        errorBound = 0;
        var frame = Circle.Frame;
        if (!double.IsFinite(angleRadians) || !(angleError >= 0 && double.IsFinite(angleError)) || !HasCertifiedFrame())
            return false;

        var evaluated = Circle.Evaluate(angleRadians);
        var radius = Circle.Radius;
        var originMagnitude = Circle.Center.OffsetFrom(default).MaximumMagnitude;
        var size = originMagnitude + 2 * radius;
        var evaluationRoundoff = double.IsFinite(size) ? 2 * CertifiedGeometry.Gamma(4) * size
            : 2 * CertifiedGeometry.Gamma(4) * originMagnitude + 4 * CertifiedGeometry.Gamma(4) * radius;
        var bound = (evaluationRoundoff + 2 * CertifiedGeometry.Gamma(3) * radius + 2 * FrameError * radius + radius * angleError)
            * (1 + CertifiedGeometry.Gamma(2));
        if (!evaluated.IsFinite || !double.IsFinite(bound))
            return false;
        point = evaluated;
        errorBound = bound;
        return true;
    }

    private static bool HasValidArcInterval(double radius, double start, double end)
    {
        var sweep = end - start;
        return radius >= MinimumArc && double.IsFinite(radius) && double.IsFinite(start) && double.IsFinite(end) &&
               sweep >= MinimumArc && sweep <= Math.Tau;
    }

    private static bool ProvesUnitLength(Vector3d axis)
    {
        var length = CertifiedGeometry.Distance(default, axis.AsPoint());
        var difference = CertifiedGeometry.AbsoluteDifference(length.Value, 1);
        return new BoundedScalar(difference.Value, difference.ErrorBound + length.ErrorBound).AtMost(FrameError) == ToleranceVerdict.Yes;
    }

    private static bool ProvesPerpendicular(Vector3d first, Vector3d second, double componentError, double tolerance)
    {
        var dot = CertifiedGeometry.DotUnitVectors(first, second, componentError, componentError);
        return new BoundedScalar(Math.Abs(dot.Value), dot.ErrorBound).AtMost(tolerance) == ToleranceVerdict.Yes;
    }
}
