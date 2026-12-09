// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmApiCreateEllipse, SmEllipse::EvaluateSTEP, and smgu_LineCoPlanarEllipseIntersect, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>A minimum radius of curvature of a whole ellipse and one angle at which it is attained.</summary>
/// <param name="Parameter">The first attaining angle in radians from the ellipse's X axis toward its Y axis.</param>
/// <param name="Radius">The positive curvature radius in model units.</param>
public readonly record struct EllipseCurvatureRadiusMinimum(double Parameter, double Radius);

/// <summary>An ellipse in the XY plane of a right-handed frame.</summary>
public readonly record struct Ellipse3d : ICurve3d
{
    /// <summary>Creates an ellipse with independent positive radii along the X and Y axes.</summary>
    /// <exception cref="ArgumentOutOfRangeException">Either radius is nonpositive or non-finite.</exception>
    public Ellipse3d(Frame3d frame, double xRadius, double yRadius)
    {
        if (!(xRadius > 0) || !double.IsFinite(xRadius))
            throw new ArgumentOutOfRangeException(nameof(xRadius), "An ellipse requires a finite positive X radius.");
        if (!(yRadius > 0) || !double.IsFinite(yRadius))
            throw new ArgumentOutOfRangeException(nameof(yRadius), "An ellipse requires a finite positive Y radius.");
        Frame = frame;
        XRadius = xRadius;
        YRadius = yRadius;
    }

    /// <summary>The frame whose origin and XY axes define the ellipse.</summary>
    public Frame3d Frame { get; }

    /// <summary>The center in world coordinates.</summary>
    public Point3d Center => Frame.Origin;

    /// <summary>The radius along the frame's X axis.</summary>
    public double XRadius { get; }

    /// <summary>The radius along the frame's Y axis.</summary>
    public double YRadius { get; }

    /// <summary>Creates a regular ellipse parallel to the world XY plane under the native ellipse bounds.</summary>
    /// <param name="center">The center within the native coordinate range of ±1e18.</param>
    /// <param name="xRadius">The X semiaxis length, greater than 1e-12.</param>
    /// <param name="yRadius">The Y semiaxis length, greater than 1e-12.</param>
    /// <param name="ellipse">The ellipse on success, otherwise the default value.</param>
    /// <returns>Whether each semiaxis produces distinct, in-range extents along its corresponding axis.</returns>
    public static bool TryCreate(Point3d center, double xRadius, double yRadius, out Ellipse3d ellipse)
    {
        ellipse = default;
        if (!PlanarConic.TryCreateWorldXYFrame(center, xRadius, yRadius, out var frame))
            return false;
        ellipse = new(frame, xRadius, yRadius);
        return true;
    }

    /// <summary>Evaluates the ellipse at an angle in radians, measured from X toward Y in the scaled frame.</summary>
    public Point3d Evaluate(double angleRadians)
    {
        var (sin, cos) = PlanarConic.SinCos(angleRadians);
        return Frame.EvaluatePlane(new(XRadius * cos, YRadius * sin));
    }

    double ICurve3d.DomainStart => 0;

    double ICurve3d.DomainEnd => Math.Tau;

    CurveDerivatives3d ICurve3d.EvaluateJet(double parameter, SplineKnotSide side) => EvaluateJet(parameter);

    /// <summary>Evaluates the point and the first three derivatives with respect to the ellipse angle in radians.</summary>
    /// <param name="angleRadians">The angle from the X axis toward Y in the scaled frame.</param>
    public CurveDerivatives3d EvaluateJet(double angleRadians) =>
        PlanarConic.EvaluateAngularJet(Frame, XRadius, YRadius, angleRadians);

    /// <summary>Finds the smallest radius of curvature over the whole ellipse.</summary>
    /// <returns>A minimum, or <see langword="null"/> if the placement is invalid or the minimum cannot be represented as a positive double.</returns>
    /// <remarks>The radius is attained at both major-axis ends, which are π radians apart. For equal semiaxes every angle attains it and the result reports zero.</remarks>
    public EllipseCurvatureRadiusMinimum? FindMinimumCurvatureRadius()
    {
        if (!(XRadius > 0 && YRadius > 0) || Frame.CheckAxes() != FrameAxisIssues.None)
            return null;
        if (XRadius == YRadius)
            return new(0, XRadius);

        // The native curvature quotient at a major-axis end gives the square of the minor semiaxis divided by the major semiaxis.
        var minor = ScaledNumber.From(Math.Min(XRadius, YRadius));
        var major = ScaledNumber.From(Math.Max(XRadius, YRadius));
        var radius = minor.Multiply(minor).Divide(major).ToDouble();
        return radius > 0 && double.IsFinite(radius)
            ? new(XRadius > YRadius ? 0 : Math.PI / 2, radius)
            : null;
    }

    /// <summary>Converts the ellipse to an exact rational spline traversing one turn from its X axis toward Y.</summary>
    /// <param name="degree">The degree and parameterization of the circular basis before affine scaling.</param>
    /// <returns>A closed rational spline on [0, 1].</returns>
    /// <exception cref="InvalidOperationException">The ellipse is the default value.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The degree is unsupported.</exception>
    /// <exception cref="ArithmeticException">The Cartesian control net exceeds the finite coordinate range.</exception>
    public BSplineCurve ToBSplineCurve(CircularSplineDegree degree = CircularSplineDegree.Quadratic) =>
        XRadius > 0 && YRadius > 0
            ? new EllipticalArc3d(this, 0, Math.Tau).ToBSplineCurve(degree)
            : throw new InvalidOperationException("A placed ellipse with positive radii is required.");

    /// <summary>Projects an infinite line onto the ellipse plane and writes up to two natural line parameters in order.</summary>
    /// <remarks>The radial tolerance applies after scaling X by YRadius / XRadius, as in SMLib.</remarks>
    /// <returns>False for a default ellipse, negligible projected direction, or non-finite calculation.</returns>
    /// <exception cref="ArgumentException">The destination has fewer than two entries.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The radial tolerance is negative or non-finite.</exception>
    public bool TryIntersectProjectedLine(Line3d line, Span<double> parameters, out int count, double tolerance = 0) =>
        CircularLineIntersection.TryIntersectProjected(Frame, line, YRadius / XRadius, YRadius, parameters, out count, tolerance);
}
