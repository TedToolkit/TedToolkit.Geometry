// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the three-point circle construction in SmGeomUtility.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>A circle in the XY plane of a right-handed frame. A zero radius represents its center point.</summary>
public readonly partial record struct Circle3d : ICurve3d
{
    /// <summary>Creates a circle with angle zero along the X axis of its frame.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The radius is negative or non-finite.</exception>
    public Circle3d(Frame3d frame, double radius)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(radius);
        if (!double.IsFinite(radius))
            throw new ArgumentOutOfRangeException(nameof(radius), "A circle requires a finite radius.");

        Frame = frame;
        Radius = radius;
    }

    /// <summary>The frame whose origin and XY axes define the circle.</summary>
    public Frame3d Frame { get; }

    /// <summary>The center in world coordinates.</summary>
    public Point3d Center => Frame.Origin;

    /// <summary>The nonnegative radius.</summary>
    public double Radius { get; }

    /// <summary>Evaluates the circle at an angle in radians, measured from X toward Y.</summary>
    public Point3d Evaluate(double angleRadians)
    {
        var (sin, cos) = Math.SinCos(angleRadians);
        return Frame.EvaluatePlane(new(Radius * cos, Radius * sin));
    }

    double ICurve3d.DomainStart => 0;

    double ICurve3d.DomainEnd => Math.Tau;

    CurveDerivatives3d ICurve3d.EvaluateJet(double parameter, SplineKnotSide side) => EvaluateAngularJet(parameter);

    internal CurveDerivatives3d EvaluateAngularJet(double parameter) =>
        PlanarConic.EvaluateAngularJet(Frame, Radius, Radius, parameter);

    /// <summary>Converts the circle to a clamped rational B-spline making one turn from the frame's X axis toward Y.</summary>
    /// <param name="degree">The degree and parameterization of the rational representation.</param>
    /// <returns>A closed spline on the unit interval. A zero radius produces a constant spline.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The degree is unsupported.</exception>
    /// <exception cref="ArithmeticException">The Cartesian control net exceeds the finite coordinate range.</exception>
    public BSplineCurve ToBSplineCurve(CircularSplineDegree degree = CircularSplineDegree.Quadratic) =>
        new CircularArc3d(this, 0, Math.Tau).ToBSplineCurve(degree);

    /// <summary>Constructs the circle through three ordered points, with angle zero at the first point.</summary>
    /// <returns>False for collinear, coincident, non-finite, or numerically unrepresentable inputs.</returns>
    public static bool TryCreateThroughPoints(Point3d first, Point3d second, Point3d third, out Circle3d circle)
    {
        circle = default;
        if (!TryGetCircumcenter(first, second, third, out var center, out var normal))
            return false;

        var radial = first.OffsetFrom(center);
        var radius = radial.Length;
        if (!(radius > 0) || !double.IsFinite(radius) ||
            !Frame3d.TryCreateFromStep(center, normal, radial.Divide(radius), out var frame))
            return false;

        circle = new(frame, radius);
        return true;
    }

    internal static bool TryGetCircumcenter(Point3d first, Point3d second, Point3d third,
        out Point3d center, out Vector3d normal)
    {
        center = default;
        normal = default;
        var u = second.OffsetFrom(first);
        var v = third.OffsetFrom(first);
        if (!u.IsFinite || !v.IsFinite)
            return false;

        var scale = Math.Max(u.MaximumMagnitude, v.MaximumMagnitude);
        if (scale == 0)
            return false;

        u = u.Divide(scale);
        v = v.Divide(scale);
        var cross = u.Cross(v);
        var crossLength = cross.Length;
        const double relativeTolerance = 8 * 2.220446049250313e-16;
        if (crossLength <= relativeTolerance * u.Length * v.Length)
            return false;

        // In the plane of the points, intersect the two chord perpendicular bisectors.
        normal = cross.Divide(crossLength);
        var offset = v.Cross(normal).Scale(u.LengthSquared)
            .Add(normal.Cross(u).Scale(v.LengthSquared)).Divide(2 * crossLength);
        center = first.Along(offset, scale);
        return center.IsFinite;
    }
}
