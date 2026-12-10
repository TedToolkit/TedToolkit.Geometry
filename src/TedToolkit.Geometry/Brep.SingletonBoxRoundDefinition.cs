// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic definition retained on the #2489 exact box-edge round.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep RetainSingletonBoxRoundDefinition(Brep source, BrepEdgeId selected, double tolerance)
    {
        try
        {
            return RetainSingletonBoxRoundDefinitionCore(source, selected, tolerance);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            return this;
        }
    }

    private Brep RetainSingletonBoxRoundDefinitionCore(Brep source, BrepEdgeId selected, double tolerance)
    {
        if (source.GetRadialEdgeUses(selected) is not [var firstUse, var secondUse] || firstUse.Face == secondUse.Face)
            return this;

        var index = Array.FindIndex(_faces, face => face.SurfaceLabel is CylinderFaceLabel);
        if (index < 0 || _faces[index] is not { SurfaceLabel: CylinderFaceLabel cylinder } roundFace)
            return this;
        var form = roundFace.Surface;
        var chart = form.ActiveSurfaceBounds;
        var axis = cylinder.Frame.ZAxis;
        var origin = cylinder.Frame.Origin;
        var start = ProjectToAxis(form.Evaluate(chart.U.Min, chart.V.Min));
        var end = ProjectToAxis(form.Evaluate(chart.U.Max, chart.V.Min));
        var center = start.Midpoint(end);
        if (start == end || !ReadContact(firstUse.Face, out var first) || !ReadContact(secondUse.Face, out var second))
            return this;

        var leader = new LineSegment3d(start, end).ToBSplineCurve().Reparameterize(chart.U);
        var definition = new ExactRoundFaceLabel(ExactRoundClass.Line, first!, second!, cylinder.Radius, center, tolerance,
            false, false, leader, new(0, 1, SurfaceParameterAxis.U), ExactRoundNetKind.Cylinder);
        var labeled = cylinder with { RoundDefinition = definition };
        if (!ExactRoundBuilder.CertifyCylindricalRoundDefinition(labeled, form))
            return this;

        var faces = (BrepFace[])_faces.Clone();
        faces[index] = roundFace.WithSurfaceLabel(labeled);
        return new(_vertices, _edges, _loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);

        Point3d ProjectToAxis(Point3d point) => origin.Along(axis, point.OffsetFrom(origin).Dot(axis));

        bool ReadContact(BrepFaceId id, out ExactRoundContact? contact)
        {
            contact = null;
            var face = source.GetFace(id);
            if (face.Plane is not { } plane || !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal))
                return false;
            var offset = center.OffsetFrom(plane.Origin).Dot(normal);
            var foot = center.Along(normal, -offset);
            if (!source.TryGetFaceParametersAtPoint(id, foot, tolerance, out var parameter))
                return false;
            var (point, du, dv) = face.NurbsForm.EvaluateWithDerivatives(parameter.X, parameter.Y);
            if (!du.Cross(dv).TryNormalizeDirection(out normal))
                return false;
            contact = new(BlendSupportKind.Plane, face.NurbsForm, parameter, center.OffsetFrom(point).Dot(normal));
            return true;
        }
    }
}

public static partial class ExactRoundBuilder
{
    internal static bool CertifyCylindricalRoundDefinition(CylinderFaceLabel cylinder, BSplineSurface form)
    {
        if (cylinder.RoundDefinition is not
                { Class: ExactRoundClass.Line, NetKind: ExactRoundNetKind.Cylinder, First.Kind: BlendSupportKind.Plane,
                    Second.Kind: BlendSupportKind.Plane, BallOnCollapsedSupport: false, RadiiCanChange: false, Chamfer: null,
                    Leader: BSplineCurve { Degree: 1, ControlPoints.Length: 2, Weights.IsEmpty: true } leader } definition ||
            definition.Radius != cylinder.Radius || definition.LeaderMap.Offset != 0 || definition.LeaderMap.Scale != 1)
            return false;

        var axialIsU = definition.LeaderMap.Axis == SurfaceParameterAxis.U;
        if (axialIsU ? form.DegreeU != 1 || form.ControlPointCountU != 2 : form.DegreeV != 1 || form.ControlPointCountV != 2)
            return false;
        var bounds = form.ActiveSurfaceBounds;
        var axial = axialIsU ? bounds.U : bounds.V;
        if (leader.DomainStart != axial.Min || leader.DomainEnd != axial.Max)
            return false;

        var firstCenter = leader.ControlPoints[0];
        var lastCenter = leader.ControlPoints[1];
        var displacement = lastCenter.OffsetFrom(firstCenter);
        var scale = Math.Max(cylinder.Radius, Math.Max(firstCenter.MaximumMagnitude, lastCenter.MaximumMagnitude));
        foreach (var point in form.ControlPoints)
            scale = Math.Max(scale, point.MaximumMagnitude);
        var slack = CertifiedGeometry.Gamma(128) * scale;
        var axis = cylinder.Frame.ZAxis;
        if (!(slack > 0 && slack < cylinder.Radius / 64 && displacement.Length > slack) ||
            firstCenter.OffsetFrom(cylinder.Frame.Origin).Cross(axis).Length > slack ||
            lastCenter.OffsetFrom(cylinder.Frame.Origin).Cross(axis).Length > slack ||
            definition.ClassificationCenter.OffsetFrom(firstCenter.Midpoint(lastCenter)).Length > slack ||
            !ContactMatches(definition.First, out var firstNormal, out var firstFoot) ||
            !ContactMatches(definition.Second, out var secondNormal, out var secondFoot) ||
            Math.Abs(firstNormal.Dot(secondNormal)) > CertifiedGeometry.Gamma(128) ||
            !form.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)) ||
            !CertifyExactRoundForm(definition, form))
            return false;

        var section = axialIsU ? form.CreateIsoCurveAtU(axial.Midpoint) : form.CreateIsoCurveAtV(axial.Midpoint);
        var transverse = axialIsU ? bounds.V : bounds.U;
        if (section.DomainStart != transverse.Min || section.DomainEnd != transverse.Max)
            return false;
        var startRail = section.Evaluate(transverse.Min, SplineKnotSide.Right);
        var endRail = section.Evaluate(transverse.Max, SplineKnotSide.Left);
        if (!(Near(firstFoot, startRail) && Near(secondFoot, endRail)) &&
            !(Near(firstFoot, endRail) && Near(secondFoot, startRail)))
            return false;

        // Orient the witness from the actual first endpoint toward the second by the
        // shorter turn. Measure every span on the original clock in that direction.
        var middle = firstCenter.Midpoint(lastCenter);
        var startRadial = startRail.OffsetFrom(middle);
        var endRadial = endRail.OffsetFrom(middle);
        var shortAxis = startRadial.Cross(endRadial).Dot(axis) < 0 ? axis.Scale(-1) : axis;
        if (!Frame3d.TryCreateFromStep(middle, shortAxis, startRadial, out var sectionFrame) ||
            !HomogeneousBSplineCurve.TryMeasureConicSweep(section, sectionFrame, cylinder.Radius, cylinder.Radius, out var sweep) ||
            Math.Abs(sweep - Math.PI / 2) > 8 * (slack / cylinder.Radius))
            return false;

        // A two-row degree-one net with common row weights has an affine axial
        // station everywhere on the chart, including its rational transverse spans.
        var transverseCount = axialIsU ? form.ControlPointCountV : form.ControlPointCountU;
        var controls = form.ControlPoints;
        var weights = form.Weights;
        for (var i = 0; i < transverseCount; i++)
        {
            var low = axialIsU ? i : 2 * i;
            var high = axialIsU ? transverseCount + i : low + 1;
            if ((!weights.IsEmpty && weights[low] != weights[high]) ||
                Math.Abs(controls[low].OffsetFrom(firstCenter).Dot(axis)) > slack ||
                controls[high].OffsetFrom(controls[low]).Subtract(displacement).Length > slack)
                return false;
        }
        return true;

        bool Near(Point3d first, Point3d second) => first.OffsetFrom(second).Length <= slack;

        bool ContactMatches(ExactRoundContact contact, out Vector3d normal, out Point3d foot)
        {
            normal = default;
            foot = default;
            if (contact.Form is not BSplineSurface support || !support.IsPlanar() ||
                !support.ActiveSurfaceBounds.Contains(contact.Parameters))
                return false;
            var (point, du, dv) = support.EvaluateWithDerivatives(contact.Parameters.X, contact.Parameters.Y);
            foot = point;
            return du.Cross(dv).TryNormalizeDirection(out normal) &&
                Math.Abs(Math.Abs(contact.CenterOffset) - cylinder.Radius) <= slack && Math.Abs(normal.Dot(axis)) <= CertifiedGeometry.Gamma(128) &&
                Near(point.Along(normal, contact.CenterOffset), definition.ClassificationCenter);
        }
    }
}
