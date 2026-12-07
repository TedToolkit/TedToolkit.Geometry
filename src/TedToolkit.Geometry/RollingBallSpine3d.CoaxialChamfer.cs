// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Revolves the linear cross section of SolidCore's torus_fillet_geom_parts.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class RollingBallSpine3d
{
    internal bool TryCreateCoaxialChamferSheet(ExactChamfer sizes, bool forward, double deviation, out Frame3d frame,
        [NotNullWhen(true)] out Brep? sheet)
    {
        frame = default;
        sheet = null;
        var source = _guide.Curve switch
        {
            BSplineCurve spline => spline,
            HomogeneousBSplineCurve homogeneous when homogeneous.TryToBSplineCurve(out var spline) => spline,
            _ => null,
        };
        if (source is null || deviation < 8 * _tolerance ||
            !source.TryReadOffsetCircle(_tolerance, out var circle, out _) ||
            !HomogeneousBSplineCurve.MatchesConic(source, circle.Frame, circle.Radius, circle.Radius) ||
            !HasCommonRoundAxis(_first, circle) || !HasCommonRoundAxis(_second, circle) ||
            !TryEvaluate(DomainStart, out var section) || !TryCreateChamferDefinition(sizes, forward, out var definition))
            return false;

        var guide = source.Extract(new(DomainStart, DomainEnd));
        var axis = circle.Frame.ZAxis;
        var origin = circle.Center;
        if (!Frame3d.TryCreateFromStep(origin, axis, guide.Evaluate(DomainStart).OffsetFrom(origin), out frame))
            return false;
        var a = frame.ToLocal(forward ? section.FirstContact : section.SecondContact);
        var b = frame.ToLocal(forward ? section.SecondContact : section.FirstContact);
        if (!(a.X > deviation && b.X > deviation) || Math.Abs(a.Y) > _tolerance || Math.Abs(b.Y) > _tolerance ||
            a.OffsetFrom(b).Length <= deviation)
            return false;

        var points = new Point3d[checked(guide.ControlPoints.Length * 2)];
        var weights = new double[points.Length];
        for (var i = 0; i < guide.ControlPoints.Length; i++)
        {
            var value = guide.ControlPoints[i].OffsetFrom(origin);
            var radial = value.Subtract(axis.Scale(value.Dot(axis))).Divide(circle.Radius);
            points[2 * i] = origin.Along(axis, a.Z).Along(radial, a.X);
            points[2 * i + 1] = origin.Along(axis, b.Z).Along(radial, b.X);
            weights[2 * i] = weights[2 * i + 1] = guide.Weights.IsEmpty ? 1 : guide.Weights[i];
        }
        var form = new BSplineSurface(guide.Degree, 1, points, guide.Knots, [0, 0, 1, 1], weights);
        if (!SplineClosure.GetClosedAxes(form).U)
            return false;
        sheet = BrepPrimitives.CreateCircularRoundSheet(form, null).WithProceduralBlend(new(0), definition, deviation);
        return true;
    }
}
