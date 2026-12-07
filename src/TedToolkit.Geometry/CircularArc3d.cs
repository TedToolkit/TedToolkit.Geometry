// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the circle constructions and arc distance in SmGeomUtility.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>A forward interval of at most one turn on an oriented circle, with angles in radians.</summary>
public readonly partial record struct CircularArc3d : ICurve3d
{
    /// <summary>Creates an arc from the circle and its inclusive angular bounds.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The bounds are non-finite, reversed, or more than one turn apart.</exception>
    public CircularArc3d(Circle3d circle, double startAngleRadians, double endAngleRadians)
    {
        if (!double.IsFinite(startAngleRadians))
            throw new ArgumentOutOfRangeException(nameof(startAngleRadians), "The start angle must be finite.");
        if (!double.IsFinite(endAngleRadians) || endAngleRadians < startAngleRadians ||
            endAngleRadians - startAngleRadians > Math.Tau)
            throw new ArgumentOutOfRangeException(nameof(endAngleRadians), "The angular interval must be finite and between zero and one turn.");

        Circle = circle;
        StartAngleRadians = startAngleRadians;
        EndAngleRadians = endAngleRadians;
    }

    /// <summary>The circle supporting the arc.</summary>
    public Circle3d Circle { get; }

    /// <summary>The minimum angle in radians.</summary>
    public double StartAngleRadians { get; }

    /// <summary>The maximum angle in radians.</summary>
    public double EndAngleRadians { get; }

    double ICurve3d.DomainStart => StartAngleRadians;

    double ICurve3d.DomainEnd => EndAngleRadians;

    CurveDerivatives3d ICurve3d.EvaluateJet(double parameter, SplineKnotSide side) => Circle.EvaluateAngularJet(parameter);

    /// <summary>Constructs the oriented arc starting at the first point, passing through the intermediate point, and ending at the third.</summary>
    /// <returns>False when the points cannot define a circle and a positive sweep angle.</returns>
    public static bool TryCreateThroughPoints(Point3d start, Point3d intermediate, Point3d end, out CircularArc3d arc)
    {
        arc = default;
        if (!Circle3d.TryCreateThroughPoints(start, intermediate, end, out var circle))
            return false;

        var local = circle.Frame.DropToPlane(end);
        var sweep = Math.Atan2(local.Y, local.X);
        if (sweep < 0)
            sweep += Math.Tau;
        if (!(sweep > 0))
            return false;

        arc = new(circle, 0, sweep);
        return true;
    }

    /// <summary>Returns an angle in the arc interval, the closest point, and its distance from the target.</summary>
    /// <remarks>An axial target uses the middle of the angular interval.</remarks>
    public (double AngleRadians, Point3d Point, double Distance) ClosestPointTo(Point3d target) => Project(target, farthest: false);

    /// <summary>Returns an angle in the arc interval, the farthest point, and its distance from the target.</summary>
    /// <remarks>An axial target uses the middle of the angular interval.</remarks>
    public (double AngleRadians, Point3d Point, double Distance) FarthestPointFrom(Point3d target) => Project(target, farthest: true);

    private (double AngleRadians, Point3d Point, double Distance) Project(Point3d target, bool farthest)
    {
        var local = Circle.Frame.DropToPlane(target);
        var width = EndAngleRadians - StartAngleRadians;
        double angle;
        if ((local.X == 0 && local.Y == 0) || Circle.Radius == 0)
        {
            angle = StartAngleRadians + width / 2;
        }
        else
        {
            var targetAngle = Math.Atan2(local.Y, local.X);
            var desired = farthest ? targetAngle + Math.PI : targetAngle;
            var (sinStart, cosStart) = Math.SinCos(StartAngleRadians);
            var principalStart = Math.Atan2(sinStart, cosStart);
            var offset = (desired - principalStart) % Math.Tau;
            if (offset < 0)
                offset += Math.Tau;

            if (offset <= width)
            {
                angle = Math.Min(StartAngleRadians + offset, EndAngleRadians);
            }
            else
            {
                var relativeTarget = targetAngle - principalStart;
                var startDot = Math.Cos(relativeTarget);
                var endDot = Math.Cos(width - relativeTarget);
                var useStart = farthest ? startDot < endDot : startDot > endDot;
                angle = useStart ? StartAngleRadians : EndAngleRadians;
            }
        }

        var point = Circle.Evaluate(angle);
        return (angle, point, point.OffsetFrom(target).Length);
    }
}
