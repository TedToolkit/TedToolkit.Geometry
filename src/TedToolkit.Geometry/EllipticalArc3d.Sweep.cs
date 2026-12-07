// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the record ellipse frame and angle interval in curve/from_parameters.rs and the
// positive quadratic conic sweep in nurbs/crv_common.rs.

namespace TedToolkit.Geometry;

public readonly partial record struct EllipticalArc3d
{
    /// <summary>Builds a quadratic rational sweep curve from an ellipse's original analytic data.</summary>
    /// <param name="center">The finite ellipse center.</param>
    /// <param name="xAxis">The original angle-zero axis.</param>
    /// <param name="yAxis">The original quarter-turn axis.</param>
    /// <param name="xRadius">The positive finite semiaxis length along X.</param>
    /// <param name="yRadius">The positive finite semiaxis length along Y.</param>
    /// <param name="startAngleRadians">The requested eccentric start angle.</param>
    /// <param name="endAngleRadians">The requested eccentric end angle, strictly greater than the start.</param>
    /// <remarks>The spline uses the turned interval in radian units. Its parameter is rational and is not the
    /// eccentric angle inside a span. The analytic construction drops excess full turns as in SolidCore.</remarks>
    /// <exception cref="ArgumentException">The original ellipse frame, radii, or angular interval are invalid.</exception>
    /// <exception cref="ArithmeticException">The conic or its parameter interval could not be represented.</exception>
    public static BSplineCurve CreateSweepSpline(Point3d center, Vector3d xAxis, Vector3d yAxis, double xRadius, double yRadius,
        double startAngleRadians, double endAngleRadians)
    {
        const double frameAllowance = 1.7763568394002505e-15; // Eight double epsilons at one.
        if (!(Math.Abs(Math.Sqrt(xAxis.LengthSquared) - 1) <= frameAllowance &&
              Math.Abs(Math.Sqrt(yAxis.LengthSquared) - 1) <= frameAllowance && Math.Abs(xAxis.Dot(yAxis)) <= frameAllowance) ||
            !Frame3d.TryReadOrthonormalAxes(center, xAxis, yAxis, out var frame))
            throw new ArgumentException("A sweep ellipse requires the original unit and perpendicular axes.");
        if (!(xRadius > 0 && yRadius > 0 && double.IsFinite(xRadius) && double.IsFinite(yRadius)))
            throw new ArgumentException("The ellipse must have finite positive semiaxis lengths.");
        if (!(double.IsFinite(startAngleRadians) && double.IsFinite(endAngleRadians) && startAngleRadians < endAngleRadians))
            throw new ArgumentException("The sweep interval must have finite increasing angles.");

        var shift = endAngleRadians > Math.Tau ? -Math.Tau * Math.Ceiling((endAngleRadians - Math.Tau) / Math.Tau)
            : startAngleRadians < -Math.Tau ? Math.Tau * Math.Ceiling((-Math.Tau - startAngleRadians) / Math.Tau) : 0;
        var startDegrees = ToRecordDegrees(startAngleRadians + shift);
        var endDegrees = ToRecordDegrees(endAngleRadians + shift);
        var sweepDegrees = endDegrees - startDegrees;
        if (!(double.IsFinite(sweepDegrees) && sweepDegrees > 0))
            throw new ArithmeticException("The analytic interval cannot be represented after quarter-turn snapping.");

        // The ellipse construction first removes excess turns, then handles a near-closed conic as a full turn.
        if (sweepDegrees >= 360.1)
        {
            var excessTurns = Math.Floor((sweepDegrees - .1) / 360);
            if (excessTurns > 1 << 20)
                throw new ArgumentOutOfRangeException(nameof(endAngleRadians), "The ellipse interval spans too many turns.");
            sweepDegrees -= 360 * excessTurns;
        }
        const double conicAngleTolerance = 1e-6;
        if (sweepDegrees < conicAngleTolerance || sweepDegrees > 360 - conicAngleTolerance)
            sweepDegrees = 360;

        var start = startDegrees * (Math.PI / 180);
        var end = endDegrees * (Math.PI / 180);
        var sweep = sweepDegrees == 360 ? Math.Tau : sweepDegrees * (Math.PI / 180);
        var ellipse = new Ellipse3d(frame, xRadius, yRadius);
        var form = new EllipticalArc3d(ellipse, start, sweep).ToBSplineCurve();
        if (sweepDegrees < 360 && sweepDegrees > 360 - .01)
            form = form.WithControlPoint(form.ControlPoints.Length - 1, form.ControlPoints[0]);
        if (!HomogeneousBSplineCurve.MatchesConic(form, frame, xRadius, yRadius))
            throw new ArithmeticException("The sweep spline could not be verified on the source ellipse.");
        return form.Reparameterize(new(start, end));

        static double ToRecordDegrees(double radians)
        {
            var degrees = radians * (180 / Math.PI);
            var quarter = Math.Round(degrees / 90);
            var value = quarter * 90;
            return Math.Abs(quarter) <= 4 && Math.Abs(degrees - value) <= 1e-9 ? value : degrees;
        }
    }
}
