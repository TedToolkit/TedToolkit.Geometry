// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the planar splice and pcurve recovery paths of SolidCore's solidcore-ops/src/surface_cvs.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private ICurve3d RechartKeptControlEdge(BrepEdge edge, BSplineCurve uv, BSplineSurface surface, BrepEdgeId id)
    {
        var range = edge.Interval;
        var tolerance = Math.Max(Tolerance, edge.Tolerance);
        var affine = uv.Reparameterize(range);
        var spatial = edge.Curve is Line3d or LineSegment3d
            ? BrepCurveGeometry.ToBoundedSpline(edge, 0).Reparameterize(range)
            : edge.Curve;
        if (spatial.TryBoundLiftGap(affine, surface, out var gap, range, resolution: tolerance, sufficientBound: tolerance) && gap <= tolerance)
            return affine;
        var recoveryTolerance = Math.Clamp(tolerance, 1e-12, SurfaceParameterCurves.MaximumTolerance);
        if (SurfaceParameterCurves.TryRecoverFittedEdge(surface, new(edge.Curve, range, false), out var recovered,
                recoveryTolerance, surface.ActiveSurfaceBounds))
        {
            var curve = (ICurve3d)recovered;
            // With a spline source the fitted parameters must meet the whole-edge bound.
            if (spatial is not (BSplineCurve or HomogeneousBSplineCurve) ||
                spatial.TryBoundLiftGap(curve, surface, out gap, range, resolution: tolerance, sufficientBound: tolerance) && gap <= tolerance)
                return curve;
        }
        throw new NotSupportedException($"Edge {id.Index} could not be recharted on the edited planar face.");
    }

    private void RebuildPlanarControlNeighbors(BrepFace[] faces, BrepEdge[] edges, BrepVertex[] vertices, BrepLoop[] loops,
        ICollection<int> edited, Dictionary<BrepEdgeId, int> edgeUses, HashSet<BrepVertexId> movedVertices,
        bool allowAffineSupport = false)
    {
        var planes = new Dictionary<int, PlanarSurface3d>();
        for (var i = 0; i < edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var edge = edges[i];
            if (edgeUses.ContainsKey(id) || edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
                (!HasShifted(start) && !HasShifted(end)))
                continue;
            var uses = GetRadialEdgeUses(id);
            if (uses.IsEmpty || edge.Curve is not (Line3d or LineSegment3d) ||
                !CanExtendThroughPlanes(uses) || vertices[start.Index].Point == vertices[end.Index].Point)
                throw new NotSupportedException($"Edge {id.Index} cannot follow a moved vertex.");
            edges[i] = new(new LineSegment3d(vertices[start.Index].Point, vertices[end.Index].Point), new(0, 1), start, end)
            {
                Tolerance = edge.Tolerance,
            };
            edgeUses.Add(id, 0);
        }

        var neighbors = new HashSet<int>();
        foreach (var (edge, splineCount) in edgeUses)
        {
            var uses = GetRadialEdgeUses(edge);
            var fitted = 0;
            foreach (var use in uses)
            {
                var face = use.Face.Index;
                if (edited.Contains(face))
                    continue;
                if (!ReadPlane(face))
                    throw new NotSupportedException($"Moving edge {edge.Index} requires a planar or compatible spline neighbor.");
                neighbors.Add(face);
                fitted++;
            }
            if (uses.Length != splineCount + fitted)
                throw new NotSupportedException($"Moving edge {edge.Index} requires compatible trims on all its uses.");
        }
        foreach (var index in neighbors)
        {
            var face = faces[index];
            var plane = planes[index];
            var chart = Bounds2d.Empty;
            foreach (var loopId in face.Loops)
            {
                var loop = loops[loopId.Index];
                if (loop.Vertex is { } vertex)
                {
                    chart = chart.Include(plane.GetParameters(vertices[vertex.Index].Point));
                    continue;
                }
                var trims = new BrepTrim[loop.TrimCount];
                var changed = false;
                for (var i = 0; i < trims.Length; i++)
                {
                    var trim = loop.GetTrim(i);
                    if (trim.Edge is { } edge && edgeUses.ContainsKey(edge))
                    {
                        var projected = ProjectControlBoundary(edges[edge.Index], plane, face.Surface.ActiveSurfaceBounds, edge);
                        trim = trim with { ParameterCurve = projected };
                        changed = true;
                    }
                    var bounds = GetControlTrimBounds(trim);
                    chart = chart.Include(new(bounds.Min.X, bounds.Min.Y)).Include(new(bounds.Max.X, bounds.Max.Y));
                    trims[i] = trim;
                }
                if (changed)
                    loops[loopId.Index] = new(trims);
            }
            faces[index] = new(plane, chart, face.Loops.ToArray(), face.FirstSideIsReversed);
        }

        bool HasShifted(BrepVertexId vertex) =>
            movedVertices.Contains(vertex) && vertices[vertex.Index].Point != _vertices[vertex.Index].Point;

        bool CanExtendThroughPlanes(ReadOnlySpan<BrepEdgeUseReference> uses)
        {
            foreach (var use in uses)
                if (edited.Contains(use.Face.Index) || !ReadPlane(use.Face.Index))
                    return false;
            return true;
        }

        bool IsConicEnd(int index)
        {
            var cap = faces[index];
            if (cap.Loops.Length != 1 || cap.Surface is not { DegreeU: 1, DegreeV: 1,
                    ControlPointCountU: 2, ControlPointCountV: 2, Weights.IsEmpty: true })
                return false;

            foreach (var use in GetLoop(cap.Loops[0]).Edges)
            {
                if (!edgeUses.ContainsKey(use.Edge))
                    continue;
                foreach (var adjacent in GetRadialEdgeUses(use.Edge))
                {
                    if (!edited.Contains(adjacent.Face.Index))
                        continue;
                    var axis = _faces[adjacent.Face.Index].SurfaceLabel switch
                    {
                        CylinderFaceLabel cylinder => cylinder.Frame.ZAxis,
                        ConeFaceLabel cone => cone.Frame.ZAxis,
                        _ => default,
                    };
                    if (axis == default)
                        continue;
                    // A planar contact running along the generator is a wall, not a cap.
                    var chart = cap.Surface;
                    var o = chart.ControlPoints[0];
                    var endU = chart.ControlPoints[2].OffsetFrom(o);
                    var endV = chart.ControlPoints[1].OffsetFrom(o);
                    if (Math.Abs(endU.Dot(axis)) <= Tolerance && Math.Abs(endV.Dot(axis)) <= Tolerance)
                        return true;
                }
            }
            return false;
        }

        bool ReadPlane(int index)
        {
            if (planes.ContainsKey(index))
                return true;
            var face = faces[index];
            if (face.SurfaceLabel is not null || face.ProceduralBlend is not null || face.ProceduralSweep is not null)
                return false;
            // surface_cvs.rs::planar checks the authored support. An affine spline
            // can follow through its control row, but a cropped one has no such row.
            var found = face.Plane;
            // The conic primitives and the parallel round builder store their end
            // planes as affine patches. Recover that role from the original wall
            // and the shared rim, before the edited wall loses its analytic label.
            if (found is null && (allowAffineSupport || IsConicEnd(index)))
                found = SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0);
            if (found is null)
                return false;
            planes.Add(index, found);
            return true;
        }
    }

    private BSplineCurve ProjectControlBoundary(BrepEdge edge, PlanarSurface3d plane, Bounds2d existingChart, BrepEdgeId id)
    {
        var spatial = BrepCurveGeometry.ToBoundedSpline(edge, 0);
        if (spatial.DomainStart != edge.Interval.Min || spatial.DomainEnd != edge.Interval.Max)
            spatial = spatial.Reparameterize(edge.Interval);
        var controls = new Point3d[spatial.ControlPoints.Length];
        var bounds = existingChart;
        var deviation = 0d;
        for (var i = 0; i < controls.Length; i++)
        {
            var p = spatial.ControlPoints[i];
            var uv = plane.GetParameters(p);
            controls[i] = new(uv.X, uv.Y, 0);
            bounds = bounds.Include(uv);
            deviation = Math.Max(deviation, plane.Evaluate(uv.X, uv.Y).OffsetFrom(p).Length);
        }
        var parameters = BSplineCurve.FromControlNet(spatial.Degree, controls, spatial.Knots, spatial.Weights);
        var tolerance = Math.Max(Tolerance, edge.Tolerance);
        // Affine lifting gives both splines the same weights and knots, so the maximum
        // control gap encloses the curve gap. A tighter certificate can admit near-plane curves.
        if (deviation > tolerance &&
            (!spatial.TryBoundLiftGap(parameters, plane.CreatePatch(bounds), out var bound, edge.Interval,
                 resolution: tolerance, sufficientBound: tolerance) || bound > tolerance))
            throw new NotSupportedException($"Moving edge {id.Index} leaves the plane of a face it bounds.");
        return parameters;
    }

    private static Bounds3d GetControlTrimBounds(BrepTrim trim)
    {
        if (trim.ParameterCurve is not { } curve)
            throw new NotSupportedException("A planar neighbor needs its boundary trims.");
        var interval = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        if (curve is NormalizedCurveSpan span)
            (curve, interval, _) = span.ReadSourceWindow();
        var spline = BrepCurveGeometry.ToBoundedSpline(curve, interval, 0);
        // Fix the stored rectangle from the control hull, including the rounded
        // UV coefficients that subsequent paired-lift queries use.
        var bounds = Bounds3d.Empty;
        foreach (var point in spline.ControlPoints)
            bounds = bounds.Include(point);
        return bounds;
    }
}
