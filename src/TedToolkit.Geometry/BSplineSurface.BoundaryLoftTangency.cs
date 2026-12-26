// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the natural derivative fields in solidcore/src/nurbs/network.rs::EndCondition.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const int BoundaryFieldFitSteps = 32;
    private const double BoundaryFieldFitTolerance = 1e-4;

    private static BSplineSurface FitConditionedBoundaryLoft(BSplineCurve[] curves, double[] sites,
        BoundaryNetworkEndCondition? start, BoundaryNetworkEndCondition? end, bool alongU, double crossingTolerance,
        CancellationToken cancellationToken)
    {
        BoundaryLoftFields? first = start is null ? null : FitBoundaryFields(curves[0], curves[1], start,
            sites[1] - sites[0], atStart: true, alongU, index: 0, cancellationToken);
        BoundaryLoftFields? last = end is null ? null : FitBoundaryFields(curves[^1], curves[^2], end,
            sites[^1] - sites[^2], atStart: false, alongU, index: curves.Length - 1, cancellationToken);
        var axis = alongU ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;
        var surface = first is { Order: 2 } || last is { Order: 2 }
            ? FitPolynomialBoundaryLoft(curves, sites, first, last, alongU, cancellationToken)
            : CreateLoftWithBoundaryContinuity(curves, sites, start: AsHomogeneousBoundaryField(first?.First),
                end: AsHomogeneousBoundaryField(last?.First), options: new(Axis: axis, IntersectionTolerance: crossingTolerance));
        if (start is not null)
            VerifyBoundaryFields(surface, curves[0], curves[1], start, sites[1] - sites[0],
                atStart: true, alongU, index: 0, cancellationToken);
        if (end is not null)
            VerifyBoundaryFields(surface, curves[^1], curves[^2], end, sites[^1] - sites[^2],
                atStart: false, alongU, index: curves.Length - 1, cancellationToken);
        if ((start is { Strength: > 1 } || end is { Strength: > 1 }) &&
            surface.CheckOffsetRegularity(0, cancellationToken: cancellationToken).Status != SurfaceOffsetRegularity.Regular)
            throw BoundaryLoftRefusal(GordonNetworkFailure.StrengthRegularity, alongU, start is { Strength: > 1 } ? 0 : curves.Length - 1);
        return surface;
    }

    private static BoundaryLoftFields FitBoundaryFields(BSplineCurve boundary, BSplineCurve neighbor,
        BoundaryNetworkEndCondition condition, double gap, bool atStart, bool alongU, int index, CancellationToken cancellationToken)
    {
        var points = new Point3d[BoundaryFieldFitSteps + 1];
        var second = condition.Order == 2 ? new Point3d[points.Length] : null;
        var sites = new double[points.Length];
        for (var i = 0; i < points.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var t = i / (double)BoundaryFieldFitSteps;
            sites[i] = t;
            var tangent = ReadBoundaryTangent(boundary, neighbor, condition, gap, atStart, alongU, index, t, out var frame);
            points[i] = tangent.AsPoint();
            if (second is not null)
            {
                var curvature = ReadBoundaryCurvature(tangent, frame);
                if (!curvature.IsFinite)
                    throw BoundaryLoftRefusal(GordonNetworkFailure.BoundaryCurvature, alongU, index);
                second[i] = curvature.AsPoint();
            }
        }
        return new(FitNetworkSamples(points, sites, alongU, index, crossTangent: true),
            second is null ? null : FitNetworkSamples(second, sites, alongU, index, crossTangent: true));
    }

    private static SurfaceLoftBoundaryConstraint? AsHomogeneousBoundaryField(BSplineCurve? field)
    {
        if (field is null)
            return null;
        var controls = new HomogeneousPoint3d[field.ControlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = new(field.ControlPoints[i].OffsetFrom(default), 0);
        return new SurfaceLoftBoundaryConstraint(new HomogeneousBSplineCurve(field.Degree, controls, field.Knots));
    }

    private static void VerifyBoundaryFields(BSplineSurface surface, BSplineCurve boundary, BSplineCurve neighbor,
        BoundaryNetworkEndCondition condition, double gap, bool atStart, bool alongU, int index, CancellationToken cancellationToken)
    {
        var s = atStart ? 0d : 1d;
        var knotSide = atStart ? SplineKnotSide.Right : SplineKnotSide.Left;
        for (var i = 0; i <= 2 * BoundaryFieldFitSteps; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var t = i / (2d * BoundaryFieldFitSteps);
            var side = t < 1 ? SplineKnotSide.Right : SplineKnotSide.Left;
            var target = ReadBoundaryTangent(boundary, neighbor, condition, gap, atStart, alongU, index, t, out var frame);
            var jet = alongU ? surface.EvaluateJet(t, s, side, knotSide) : surface.EvaluateJet(s, t, knotSide, side);
            var direction = alongU ? jet.DerivativeV : jet.DerivativeU;
            if (!(direction.Subtract(target).Length <= BoundaryFieldFitTolerance * target.Length &&
                Math.Abs(direction.Dot(frame.Normal)) <= BoundaryFieldFitTolerance * direction.Length &&
                (atStart ? 1 : -1) * direction.Dot(frame.Outward) > 0))
                throw BoundaryLoftRefusal(GordonNetworkFailure.BoundaryTangency, alongU, index);
            if (condition.Order == 2)
            {
                var expected = ReadBoundaryCurvature(target, frame);
                var actual = alongU ? jet.DerivativeVV : jet.DerivativeUU;
                var scale = Math.Max(expected.Length, Math.Max(target.Length * 1e-3, 1e-9));
                if (!(actual.Subtract(expected).Length <= BoundaryFieldFitTolerance * scale))
                    throw BoundaryLoftRefusal(GordonNetworkFailure.BoundaryCurvature, alongU, index);
            }
        }
    }

    private static Vector3d ReadBoundaryCurvature(Vector3d tangent, BoundaryNetworkFaceFrame frame)
    {
        var along = tangent.Dot(frame.Tangent);
        var across = tangent.Dot(frame.Outward);
        var form = frame.SecondForm;
        return frame.Normal.Scale(form.UU * along * along + 2 * form.UV * along * across + form.VV * across * across);
    }

    private static Vector3d ReadBoundaryTangent(BSplineCurve boundary, BSplineCurve neighbor,
        BoundaryNetworkEndCondition condition, double gap, bool atStart, bool alongU, int index, double parameter,
        out BoundaryNetworkFaceFrame frame)
    {
        var side = parameter < 1 ? SplineKnotSide.Right : SplineKnotSide.Left;
        var edge = boundary.EvaluateJet(parameter, side);
        if (!condition.Faces.TryEvaluateFrame(edge.Position, edge.FirstDerivative, out frame))
            throw BoundaryLoftRefusal(GordonNetworkFailure.BoundaryTangency, alongU, index);
        var fromBoundary = neighbor.Evaluate(parameter, side).OffsetFrom(edge.Position);
        var advance = atStart ? fromBoundary : fromBoundary.Scale(-1);
        var step = condition.Strength / Math.Max(gap, 1e-12);
        var outward = (atStart ? 1 : -1) * advance.Length * step;
        var tangent = frame.Outward.Scale(outward).Add(frame.Tangent.Scale(advance.Dot(frame.Tangent) * step));
        if (!(tangent.IsFinite && tangent.Length > 0))
            throw BoundaryLoftRefusal(GordonNetworkFailure.BoundaryTangency, alongU, index);
        return tangent;
    }
}
