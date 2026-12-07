// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts curve-on-surface and seam contacts in topology/face/curve_on.rs and topology/brep/p10.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static FaceCutGuide[]? ReadPeriodicCircleCuts(BrepFace face, ICurve3d cutter, double tolerance,
        CancellationToken cancellationToken)
    {
        if (face.SurfaceLabel is not (CylinderFaceLabel or ConeFaceLabel))
            return null;
        Circle3d circle;
        double angle;
        switch (cutter)
        {
            case Circle3d value:
                circle = value;
                angle = Math.Tau;
                break;
            case CircularArc3d arc:
                circle = arc.Circle;
                angle = arc.EndAngleRadians - arc.StartAngleRadians;
                break;
            case BSplineCurve { Degree: 2 } spline when spline.TryReadOffsetCircle(tolerance / 32, out circle, out angle):
                break;
            default:
                return null;
        }
        if (!(circle.Radius > 0))
            return null;

        var surface = face.Surface;
        var choice = surface.IsPeriodic(SurfaceParameterAxis.U) ? SurfaceParameterAxis.U :
            surface.IsPeriodic(SurfaceParameterAxis.V) ? SurfaceParameterAxis.V : (SurfaceParameterAxis?)null;
        if (choice is not { } axis)
            return null;

        cancellationToken.ThrowIfCancellationRequested();
        var point = cutter.Evaluate(cutter.DomainStart);
        if (!surface.TryDropPoint(point, out var drop, mode: SurfacePointDropMode.OnSurface, distanceTolerance: tolerance))
            return null;
        var alongU = axis == SurfaceParameterAxis.U;
        var station = alongU ? drop.Parameters.Y : drop.Parameters.X;
        var spatial = alongU ? surface.CreateIsoCurveAtV(station) : surface.CreateIsoCurveAtU(station);
        if (!spatial.TryReadOffsetCircle(tolerance, out var modeled, out var sweep) || sweep != Math.Tau ||
            modeled.Center.OffsetFrom(circle.Center).Length + Math.Abs(modeled.Radius - circle.Radius) +
            modeled.Frame.ZAxis.Cross(circle.Frame.ZAxis).Length * circle.Radius > tolerance)
            return null;

        var range = new ParameterInterval(spatial.DomainStart, spatial.DomainEnd);
        var reversed = modeled.Frame.ZAxis.Dot(circle.Frame.ZAxis) < 0;
        if (reversed)
            spatial = spatial.Reverse();
        var seam = spatial.Evaluate(range.Min);
        if (!TryLocate(point, range.Min, out var first))
            return null;
        if (angle == Math.Tau)
        {
            // A full circle may start away from the face seam. Keep its start as a vertex after partitioning the chart.
            return [MakeGuide(range, first == range.Min ? null : first)];
        }

        if (!TryLocate(cutter.Evaluate(cutter.DomainEnd, SplineKnotSide.Left), range.Max, out var last) || first == last)
            return null;
        if (first < last)
            return [MakeGuide(new(first, last))];
        // A partial arc that wraps is continuous in space but has two separate traces in this chart.
        return [MakeGuide(new(first, range.Max)), MakeGuide(new(range.Min, last))];

        FaceCutGuide MakeGuide(ParameterInterval section, double? circleStart = null)
        {
            var uv = new LineSegment3d(At(section.Min), At(section.Max)).ToBSplineCurve().Reparameterize(section);
            return new(spatial.Extract(section), new(surface, uv), circleStart);
        }

        Point3d At(double parameter)
        {
            var varying = reversed ? range.Max - (parameter - range.Min) : parameter;
            return alongU ? new(varying, station, 0) : new(station, varying, 0);
        }

        bool TryLocate(Point3d contact, double seamRepresentative, out double parameter)
        {
            if (seam.OffsetFrom(contact).Length <= tolerance)
            {
                parameter = seamRepresentative;
                return true;
            }
            var hits = spatial.SolvePoint(contact, new(CurvePointQuery.Intersect, tolerance, SingleResult: true), range);
            parameter = hits.Length == 0 ? default : hits[0].Parameters.Min;
            return hits.Length != 0 && range.Min < parameter && parameter < range.Max;
        }
    }

    private Brep RestorePeriodicCutStart(BrepEdgeId id, double start, CancellationToken cancellationToken)
    {
        var edge = GetEdge(id);
        var vertex = new BrepVertexId(_vertices.Length);
        BrepVertex[] vertices = [.. _vertices, new(edge.Curve.Evaluate(start)) { Tolerance = edge.Tolerance }];
        return ApplyBoundarySplits(vertices, new() { [id] = [(start, vertex)] }, cancellationToken,
            preserveMatchedTrimParameters: true).Body;
    }
}
