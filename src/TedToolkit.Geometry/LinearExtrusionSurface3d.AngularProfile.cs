// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the planar profile and tangent checks in surface/surf_of_extrusion/p1.rs
// and surface/surface/assert_valid.rs, with the ellipse geometry in curve/ellipse/p1.rs.

namespace TedToolkit.Geometry;

public sealed partial class LinearExtrusionSurface3d
{
    private bool IsWithinProfileRange(ParameterInterval interval) =>
        Profile is Circle3d or Ellipse3d || interval.Min >= Profile.DomainStart && interval.Max <= Profile.DomainEnd;

    private bool TryReadAngularProfile(ParameterInterval interval, out EllipticalArc3d arc)
    {
        var start = interval.Min;
        var sweep = Math.Min(interval.Length, Math.Tau);
        Ellipse3d ellipse;
        switch (Profile)
        {
            case Circle3d { Radius: > 0 } circle:
                ellipse = new(circle.Frame, circle.Radius, circle.Radius);
                break;
            case CircularArc3d { Circle.Radius: > 0 } circular:
                ellipse = new(circular.Circle.Frame, circular.Circle.Radius, circular.Circle.Radius);
                break;
            case Ellipse3d { XRadius: > 0, YRadius: > 0 } full:
                ellipse = full;
                break;
            case EllipticalArc3d { Ellipse.XRadius: > 0, Ellipse.YRadius: > 0 } trimmed:
                ellipse = trimmed.Ellipse;
                start = Math.FusedMultiplyAdd(interval.Min, trimmed.SweepRadians, trimmed.StartAngleRadians);
                sweep = interval.Length * trimmed.SweepRadians;
                break;
            default:
                arc = default;
                return false;
        }
        arc = new(ellipse, start, sweep);
        return true;
    }

    private bool HasParallelAngularTangent(EllipticalArc3d arc, double angleTolerance)
    {
        var parameterRate = Profile is EllipticalArc3d authored ? Math.Abs(authored.SweepRadians) : 1;
        if (parameterRate == 0 || !TranslationPerUnit.TryNormalizeDirection(out var sweep))
            return false;

        var ellipse = arc.Ellipse;
        var frame = ellipse.Frame;
        var range = new ParameterInterval(arc.StartAngleRadians, arc.StartAngleRadians + arc.SweepRadians).Ordered();
        if (AcceptEndpoint(range.Min) || AcceptEndpoint(range.Max))
            return true;

        // The tangent (-a sin θ, b cos θ) is closest to the sweep axis when it follows
        // the projection of the sweep into the ellipse plane, in either sense.
        var x = sweep.Dot(frame.XAxis);
        var y = sweep.Dot(frame.YAxis);
        var inPlane = new Vector2d(x, y).Length;
        var angle = Math.Atan2(Math.Abs(sweep.Dot(frame.ZAxis)), inPlane);
        if (angle > angleTolerance)
            return false;
        var magnitude = Math.Max(ellipse.XRadius, ellipse.YRadius);
        var phase = inPlane == 0
            ? (ellipse.XRadius >= ellipse.YRadius ? Math.PI / 2 : 0)
            : Math.Atan2(-x * (ellipse.YRadius / magnitude), y * (ellipse.XRadius / magnitude));
        var parameter = phase + Math.PI * Math.Round((range.Midpoint - phase) / Math.PI);
        return range.Contains(parameter) && IsRegular(parameter, out _);

        bool AcceptEndpoint(double parameter) => IsRegular(parameter, out var tangent) &&
            Math.Atan2(tangent.Cross(sweep).Length, Math.Abs(tangent.Dot(sweep))) <= angleTolerance;

        bool IsRegular(double parameter, out Vector3d tangent)
        {
            var derivative = ellipse.EvaluateJet(parameter).FirstDerivative;
            return derivative.TryGetLengthAndDirection(out var speed, out tangent) &&
                speed > Line3d.EffectiveZero / parameterRate;
        }
    }
}
