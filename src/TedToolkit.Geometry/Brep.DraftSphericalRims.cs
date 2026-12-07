// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Extends the incident spherical charts without moving their stationary trims.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private void RebuildSphericalRim(BrepFaceId faceId, BrepEdgeId rim, SphereFaceLabel label, double height, Frame3d axis,
        double tolerance, Action<BrepEdgeId, BSplineCurve, bool, ICurve3d?> moveEdge, BrepLoop[] loops, BrepFace[] faces)
    {
        var face = GetFace(faceId);
        var support = new SphereSurface3d(label.Frame, label.Radius);
        if (face.Loops.Length != 1 || label.Frame.ZAxis.Cross(axis.ZAxis).Length > 1e-12 || !face.Surface.LiesOnAnalyticSupport(support))
            throw new NotSupportedException("The drafted rim requires one certified coaxial spherical chart.");
        var loopId = face.Loops[0];
        var loop = GetLoop(loopId);
        var rimUse = loop.Edges.ToArray().Single(use => use.Edge == rim);
        var (a, b) = ReadDraftUv(rimUse.ParameterCurve);
        var alongU = Math.Abs(a.X - b.X) < Math.Abs(a.Y - b.Y);
        var form = face.Surface;
        var bounds = form.ActiveSurfaceBounds;
        var axial = DraftAxisDomain(bounds, alongU);
        var across = DraftAxisDomain(bounds, !alongU);
        var epsilon = 1e-12 * Math.Max(1, axial.Length);
        var old = DraftCoordinate(a, alongU);
        var atStart = Math.Abs(old - axial.Min) <= epsilon;
        if (Math.Abs(DraftCoordinate(b, alongU) - old) > epsilon || !atStart && Math.Abs(old - axial.Max) > epsilon)
            throw new NotSupportedException("The spherical rim must lie on a chart side.");
        old = atStart ? axial.Min : axial.Max;
        var fixedAngle = across.Clamp(DraftCoordinate(a, !alongU));
        var near = DraftIso(form, !alongU, fixedAngle);
        if (height < Math.Min(Height(near.ControlPoints[0]), Height(near.ControlPoints[^1])) ||
            height > Math.Max(Height(near.ControlPoints[0]), Height(near.ControlPoints[^1])))
        {
            var extended = old + (atStart ? -.25 : .25) * axial.Length;
            form = form.ExtendToParameter(extended, alongU ? SurfaceParameterAxis.U : SurfaceParameterAxis.V);
            near = DraftIso(form, !alongU, fixedAngle);
        }
        var low = near.DomainStart;
        var high = near.DomainEnd;
        var startHeight = Height(near.ControlPoints[0]);
        var endHeight = Height(near.ControlPoints[^1]);
        var sign = Math.Sign(endHeight - startHeight);
        if (sign == 0 || (height - startHeight) * sign < 0 || (height - endHeight) * sign > 0)
            throw new InvalidOperationException("The new spherical rim is outside the adjacent meridian.");
        var previous = startHeight;
        foreach (var control in near.ControlPoints)
        {
            var next = Height(control);
            if ((next - previous) * sign < 0)
                throw new NotSupportedException("The adjacent spherical meridian turns inside the continuation.");
            previous = next;
        }
        for (var step = 0; step < 64; step++)
        {
            var middle = double.Lerp(low, high, .5);
            if (middle == low || middle == high)
                break;
            if ((Height(near.Evaluate(middle)) - height) * sign < 0)
                low = middle;
            else
                high = middle;
        }
        var station = double.Lerp(low, high, .5);
        var target = atStart ? new ParameterInterval(station, axial.Max) : new ParameterInterval(axial.Min, station);
        form = form.Extract(DraftBounds(alongU, target, across));
        if (!form.LiesOnAnalyticSupport(support))
            throw new InvalidOperationException("The continued chart does not certify on the original sphere.");

        var rimEdge = GetEdge(rim);
        if (rimEdge.StartVertex is not { } startVertex || rimEdge.EndVertex is not { } endVertex)
            throw new NotSupportedException("The spherical rim needs topological vertices.");
        var trims = new BrepTrim[loop.TrimCount];
        for (var i = 0; i < trims.Length; i++)
        {
            var trim = trims[i] = loop.GetTrim(i);
            if (trim.Edge is not { } id)
                throw new NotSupportedException("The spherical rim cannot reach a singular trim.");
            var edge = GetEdge(id);
            if (id == rim || IsRimVertex(edge.StartVertex) || IsRimVertex(edge.EndVertex))
            {
                var (from, to) = ReadDraftUv(trim.ParameterCurve);
                var u = across.Clamp(DraftCoordinate(from, !alongU));
                var v = across.Clamp(DraftCoordinate(to, !alongU));
                var start = AtRim(from) ? station : DraftCoordinate(from, alongU);
                var end = AtRim(to) ? station : DraftCoordinate(to, alongU);
                BSplineCurve curve;
                bool reverse;
                if (id == rim)
                {
                    if (start != station || end != station || u == v)
                        throw new InvalidOperationException("The spherical rim does not have a nonzero angular interval.");
                    curve = DraftIso(form, alongU, station).Extract(new(Math.Min(u, v), Math.Max(u, v)));
                    reverse = u > v;
                }
                else
                {
                    if (Math.Abs(u - v) > epsilon || atStart && Math.Max(start, end) <= station ||
                        !atStart && Math.Min(start, end) >= station || (start == station) == (end == station))
                        throw new InvalidOperationException("The new rim crosses an incident spherical boundary.");
                    curve = DraftIso(form, !alongU, u).Extract(new(Math.Min(start, end), Math.Max(start, end)));
                    reverse = start > end;
                    v = u;
                }
                moveEdge(id, curve, reverse, id == rim ? null : edge.CurveLabel);
                trims[i] = trim with { ParameterCurve = DraftUvLine(alongU, start, end, u, v, edge.Interval) };
            }
            else
            {
                var span = new ParameterInterval(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd);
                if (ReadBooleanSpline(trim.ParameterCurve, span) is not { } controls)
                    throw new NotSupportedException("The stationary spherical trim has no spline enclosure.");
                foreach (var point in controls.ControlPoints)
                {
                    var parameter = DraftCoordinate(point, alongU);
                    if (atStart ? parameter <= station : parameter >= station)
                        throw new InvalidOperationException("The new rim crosses a stationary spherical boundary.");
                }
            }
        }
        loops[loopId.Index] = new(trims);
        faces[faceId.Index] = new BrepFace(form, [loopId], face.FirstSideIsReversed, face.MassAttribute, surfaceLabel: label).WithTolerance(face.Tolerance);

        double Height(Point3d point) => point.OffsetFrom(axis.Origin).Dot(axis.ZAxis);
        bool IsRimVertex(BrepVertexId? id) => id == startVertex || id == endVertex;
        bool AtRim(Point3d p) => Math.Abs(DraftCoordinate(p, alongU) - old) <= epsilon;
    }
}
