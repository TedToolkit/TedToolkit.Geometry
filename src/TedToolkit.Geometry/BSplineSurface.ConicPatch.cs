// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cyl_cone in nurbs/srf_common.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Builds the exact circular spline wall of a cone, frustum, or cylinder.</summary>
    /// <param name="frame">The base center and the oriented radial and axial directions.</param>
    /// <param name="baseRadius">The finite starting radius. A radius at most 1e-7 collapses to the base center.</param>
    /// <param name="topRadius">The finite ending radius. A radius at most 1e-7 collapses to the top center.</param>
    /// <param name="height">The finite signed distance from base to top along the frame's Z axis.</param>
    /// <param name="startAngleRadians">The finite starting angle from the frame's X direction.</param>
    /// <param name="endAngleRadians">The finite ending angle, wrapped to a positive sweep.
    /// An angular difference within 1e-6 degrees of a whole turn gives one full turn.</param>
    /// <param name="degree">The rational spline representation of the circular arc.</param>
    /// <param name="angularAxis">The surface parameter along the circular sections.</param>
    /// <returns>A rational surface with a linear axial parameter on [0, 1], and the arc spline's domain along the angular axis.</returns>
    /// <exception cref="ArgumentException">The frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A dimension, angle, degree or parameter axis is invalid,
    /// or both circular sections collapse.</exception>
    /// <exception cref="ArithmeticException">The control net exceeds double precision.</exception>
    public static BSplineSurface CreateConicPatch(Frame3d frame, double baseRadius, double topRadius, double height,
        double startAngleRadians = 0, double endAngleRadians = Math.Tau, CircularSplineDegree degree = CircularSplineDegree.Quadratic,
        SurfaceParameterAxis angularAxis = SurfaceParameterAxis.U)
    {
        const double modelTolerance = 1e-7;
        if (!(frame.IsValid() && frame.Origin.IsFinite))
            throw new ArgumentException("The conic patch requires a finite orthonormal frame.", nameof(frame));
        if (!double.IsFinite(baseRadius))
            throw new ArgumentOutOfRangeException(nameof(baseRadius));
        if (!double.IsFinite(topRadius) || Math.Max(baseRadius, topRadius) <= modelTolerance)
            throw new ArgumentOutOfRangeException(nameof(topRadius), "At least one circular section must exceed the model tolerance.");
        if (!double.IsFinite(height))
            throw new ArgumentOutOfRangeException(nameof(height));
        if (!double.IsFinite(startAngleRadians))
            throw new ArgumentOutOfRangeException(nameof(startAngleRadians));
        var difference = endAngleRadians - startAngleRadians;
        if (!double.IsFinite(difference))
            throw new ArgumentOutOfRangeException(nameof(endAngleRadians));
        if (angularAxis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V))
            throw new ArgumentOutOfRangeException(nameof(angularAxis));

        var sweep = NormalizeRevolutionSweep(difference);
        var unit = new CircularArc3d(new(Frame3d.Identity, 1), 0, sweep).ToBSplineCurve(degree);
        var (sin, cos) = Math.SinCos(startAngleRadians);
        var bottom = Ring(baseRadius > modelTolerance ? baseRadius : 0, 0);
        var top = Ring(topRadius > modelTolerance ? topRadius : 0, height);
        var surface = CreateRuledBand(bottom, top);
        return angularAxis == SurfaceParameterAxis.U ? surface.SwapUV() : surface;

        BSplineCurve Ring(double radius, double elevation)
        {
            Span<Point3d> controls = stackalloc Point3d[unit.ControlPoints.Length];
            for (var i = 0; i < controls.Length; i++)
            {
                var point = unit.ControlPoints[i];
                controls[i] = frame.ToWorld(new Point3d(radius * (point.X * cos - point.Y * sin),
                    radius * (point.X * sin + point.Y * cos), elevation));
                if (!controls[i].IsFinite)
                    throw new ArithmeticException("A circular surface control exceeds the finite coordinate range.");
            }
            return new(unit.Degree, controls, unit.Knots, unit.Weights);
        }
    }
}
