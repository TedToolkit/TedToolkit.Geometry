// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the polar conversion tables in curve/ellipse/p1.rs and p2.rs.

namespace TedToolkit.Geometry.Convert;

/// <summary>The parameter correspondence retained by a legacy circle or ellipse.</summary>
public sealed class LegacyPolarConversion
{
    private readonly double[] _knots;
    private readonly double[] _angles;
    private readonly bool[] _exact;

    internal LegacyPolarConversion(bool initialized, double[] knots, double[] angles, bool[] exact)
    {
        IsInitialized = initialized;
        _knots = knots;
        _angles = angles;
        _exact = exact;
    }

    /// <summary>Gets whether the source marked the conversion table initialized.</summary>
    public bool IsInitialized { get; }

    /// <summary>Gets the stored spline span boundaries.</summary>
    public ReadOnlySpan<double> Knots => _knots;

    /// <summary>Gets the angles in degrees at the stored span boundaries.</summary>
    public ReadOnlySpan<double> AnglesDegrees => _angles;

    /// <summary>Gets the exact quadratic conversion flag for each recorded span.</summary>
    public ReadOnlySpan<bool> ExactSpans => _exact;

    internal static LegacyPolarConversion Build(ICurve3d spline, Frame3d frame, ParameterInterval angles,
        double radiusX, double radiusY, bool reversed)
    {
        var source = spline is BSplineCurve cartesian ? cartesian.Knots : ((HomogeneousBSplineCurve)spline).Knots;
        var knots = new List<double>();
        foreach (var knot in source)
            if (spline.DomainStart <= knot && knot <= spline.DomainEnd && (knots.Count == 0 || knots[^1] != knot))
                knots.Add(knot);
        var angular = new double[knots.Count];
        var exact = new bool[knots.Count - 1];
        angular[0] = reversed ? angles.Max : angles.Min;
        angular[^1] = reversed ? angles.Min : angles.Max;
        for (var i = 1; i < angular.Length - 1; i++)
        {
            var angle = ReadAngle(frame, radiusX, radiusY, spline.Evaluate(knots[i]));
            angles.ContainsPeriodic(angle, 360, out var mapped);
            angular[i] = mapped.Value;
        }
        if (spline is BSplineCurve { Degree: 2 } curve && curve.Weights.Length == 2 * exact.Length + 1)
        {
            for (var i = 0; i < exact.Length; i++)
            {
                var weights = curve.Weights;
                var expected = Math.Cos((angular[i + 1] - angular[i]) * (Math.PI / 360));
                exact[i] = Math.Abs(weights[2 * i] - weights[2 * i + 2]) <= 1e-12 &&
                    Math.Abs(weights[2 * i + 1] / weights[2 * i + 2] - expected) <= 1e-12;
            }
        }
        return new(true, knots.ToArray(), angular, exact);
    }

    internal static double ReadAngle(Frame3d frame, double radiusX, double radiusY, Point3d point)
    {
        var coordinates = frame.DropToPlane(point);
        var angle = Math.Atan2(coordinates.Y / radiusY, coordinates.X / radiusX) * (180 / Math.PI);
        return angle < 0 ? angle + 360 : angle;
    }
}
