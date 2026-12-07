// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Retains an affine cap chart for coplanar contacts in boolean/topology_intersector/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal PlanarSurface3d? TryReadBooleanCylinderCapPlane(BrepFaceId id, double tolerance,
        CancellationToken cancellationToken = default)
    {
        var face = GetFace(id);
        var form = face.NurbsForm;
        if (face.Plane is not null || face.SurfaceLabel is not null || face.ProceduralBlend is not null ||
            face.ProceduralSweep is not null || face.DraftedSurface is not null || !ReferenceEquals(form, face.Surface) ||
            form is not { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2, Weights.IsEmpty: true } ||
            face.Loops is not [var loopId])
            return null;

        var loop = GetLoop(loopId);
        if (loop.TrimCount != 1 || loop.GetTrim(0) is not { Edge: { } rim } trim)
            return null;
        var edge = GetEdge(rim);
        var radial = GetRadialEdgeUses(rim);
        if (edge.StartVertex is not { } vertex || edge.EndVertex != vertex ||
            edge.Curve is not BSplineCurve { Degree: 2, Weights.IsEmpty: false } spatial ||
            !edge.Interval.HasSameBounds(spatial.DomainStart, spatial.DomainEnd) ||
            !edge.Interval.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd) ||
            radial is not [var first, var second] || first.Face == second.Face ||
            first.Face != id && second.Face != id)
            return null;

        var capUse = first.Face == id ? first : second;
        var wallUse = first.Face == id ? second : first;
        if (capUse.LoopIndex != 0 || capUse.TrimIndex != 0 ||
            GetFace(wallUse.Face).SurfaceLabel is not CylinderFaceLabel { Radius: > 0 } wall ||
            wall.Frame.CheckAxes() != FrameAxisIssues.None)
            return null;

        var radius = wall.Radius;
        var roundoff = CertifiedGeometry.Gamma(256);
        var maximumError = Math.Min(radius * roundoff, tolerance / 64);
        var domain = form.ActiveSurfaceBounds;
        if (!(maximumError > 0 && double.IsFinite(maximumError)) ||
            domain != new Bounds2d(-radius, -radius, radius, radius) ||
            form.KnotsU is not [var u0, var u1, var u2, var u3] ||
            form.KnotsV is not [var v0, var v1, var v2, var v3] ||
            u0 != u1 || u2 != u3 || v0 != v1 || v2 != v3)
            return null;

        var controls = form.ControlPoints;
        var origin = wall.Frame.Origin;
        var z = wall.Frame.ZAxis;
        var midpoint = controls[0].Midpoint(controls[3]);
        var center = origin.Along(z, midpoint.OffsetFrom(origin).Dot(z));
        if (!center.IsFinite)
            return null;
        var u = controls[2].OffsetFrom(controls[0]);
        var v = controls[1].OffsetFrom(controls[0]);
        var wallX = wall.Frame.XAxis;
        var wallY = wall.Frame.YAxis;
        var swap = Math.Abs(u.Dot(wallX)) < Math.Abs(u.Dot(wallY));
        var axisU = swap ? wallY : wallX;
        var axisV = swap ? wallX : wallY;
        if (u.Dot(axisU) < 0)
            axisU = axisU.Scale(-1);
        if (v.Dot(axisV) < 0)
            axisV = axisV.Scale(-1);

        // The same-parameter error is bilinear. Its norm is bounded by the largest corner error.
        for (var i = 0; i < 4; i++)
        {
            var coordinateU = i < 2 ? -radius : radius;
            var coordinateV = (i & 1) == 0 ? -radius : radius;
            var error = (new RoundedVector3d(center) - new RoundedVector3d(controls[i])) +
                new RoundedVector3d(axisU) * coordinateU + new RoundedVector3d(axisV) * coordinateV;
            if (!(error.ScaledLength().High <= maximumError))
                return null;
        }

        try
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!Frame3d.TryReadOrthonormalAxes(center, wallX, wallY, out var frame) ||
                ConicSectionForm.FromSpline(new Circle3d(frame, radius), spatial) is not { Angles.Length: >= Math.Tau - 1e-9 })
                return null;
            var limit = tolerance / 32;
            var parameters = trim.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : trim.ParameterCurve;
            if (parameters is not BSplineCurve uv || uv.Degree != spatial.Degree ||
                !uv.Knots.SequenceEqual(spatial.Knots) || !uv.Weights.SequenceEqual(spatial.Weights))
                return null;

            // Equal positive rational bases make the affine lift residual a convex combination
            // of these control residuals. The UV hull can graze the rectangle at a cardinal point.
            for (var i = 0; i < uv.ControlPoints.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var point = uv.ControlPoints[i];
                var excess = ((RoundedInterval)Math.Max(Math.Abs(point.X), Math.Abs(point.Y))).TightSubtract(radius);
                if (point.Z != 0 || !(excess.High <= maximumError))
                    return null;
                var error = (new RoundedVector3d(center) - new RoundedVector3d(spatial.ControlPoints[i])) +
                    new RoundedVector3d(axisU) * point.X + new RoundedVector3d(axisV) * point.Y;
                if (!(error.ScaledLength().High <= limit))
                    return null;
            }
            return new PlanarSurface3d(center, axisU, axisV);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return null;
        }
    }
}
