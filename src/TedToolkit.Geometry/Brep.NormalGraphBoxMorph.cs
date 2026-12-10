// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Carries the exact Cartesian box in SolidCore's deform/brep.rs along the certified normal graph.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryRefitNormalGraphBox(SurfaceMorphMap.NormalGraph graph, Bounds3d hull, double fitLimit, double gapLimit,
        CancellationToken token)
    {
        if ((_faces.Length, _edges.Length, _vertices.Length, _loops.Length) != (6, 12, 8, 6) ||
            !TryReadNormalBoxStock(hull, out var corners, out var charts) ||
            !graph.TryFitBoxCaps(hull, fitLimit / 2, token, out var target, out var upper) ||
            !TryRepresentNormalBoxBottom(target, upper, fitLimit / 2, token, out var lower) ||
            !ProveNormalBoxInterpolation(lower, upper, hull, token))
            return null;

        var parallels = new BSplineSurface[6];
        parallels[4] = lower;
        parallels[5] = upper;
        for (var side = 0; side < 4; side++)
        {
            token.ThrowIfCancellationRequested();
            // The caps have the same polynomial basis. Each side is an exact boundary restriction
            // of the volume interpolation, with height as its first parameter.
            parallels[side] = BSplineSurface.CreateRuledBand(Rim(lower, side), Rim(upper, side));
        }

        var vertices = (BrepVertex[])_vertices.Clone();
        for (var i = 0; i < vertices.Length; i++)
        {
            var corner = corners[i];
            var cap = (corner & 4) == 0 ? lower : upper;
            var row = (corner & 1) == 0 ? 0 : cap.ControlPointCountU - 1;
            var column = (corner & 2) == 0 ? 0 : cap.ControlPointCountV - 1;
            vertices[i] = vertices[i] with { Point = cap.ControlPoints[row * cap.ControlPointCountV + column] };
        }
        var edges = (BrepEdge[])_edges.Clone();
        for (var i = 0; i < edges.Length; i++)
        {
            var edge = edges[i];
            var a = edge.StartVertex!.Value.Index;
            var b = edge.EndVertex!.Value.Index;
            var first = corners[a];
            var mask = first ^ corners[b];
            if (mask == 4)
            {
                edges[i] = edge with { Curve = new LineSegment3d(vertices[a].Point, vertices[b].Point) };
                continue;
            }

            var cap = (first & 4) == 0 ? lower : upper;
            var side = mask == 1 ? 2 + ((first >> 1) & 1) : first & 1;
            var curve = Rim(cap, side);
            if ((first & mask) != 0 && !TryReverseNormalBoxRim(curve, out curve))
                return null;
            if (curve.ControlPoints[0] != vertices[a].Point || curve.ControlPoints[^1] != vertices[b].Point)
                return null;
            edges[i] = edge with { Curve = curve };
        }

        var faces = new BrepFace[_faces.Length];
        for (var i = 0; i < faces.Length; i++)
        {
            var original = _faces[i];
            var mapped = parallels[charts[i].Side];
            if (charts[i].Swap)
                mapped = mapped.SwapUV();
            var domain = original.Surface.ActiveSurfaceBounds;
            var chart = mapped.Reparameterize(domain);
            if (!KeepsNormalBoxClock(mapped.KnotsU, chart.KnotsU, domain.U.Length) ||
                !KeepsNormalBoxClock(mapped.KnotsV, chart.KnotsV, domain.V.Length))
                return null;
            faces[i] = new BrepFace(chart, original.Loops.ToArray(), original.FirstSideIsReversed, original.MassAttribute,
                original.ModeledDomain).WithTolerance(original.Tolerance);
        }

        var body = new Brep(vertices, edges, _loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
        for (var i = 0; i < edges.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            if (!body.TryBoundEdgeTrimGap(new(i), gapLimit, out var lift, token) || !(lift <= gapLimit))
                return null;
            edges[i] = edges[i] with { Tolerance = Math.Max(edges[i].Tolerance, 2 * lift) };
        }
        return body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid &&
            body.CheckOutwardSolid(cancellationToken: token).IsOutward ? body : null;

        static BSplineCurve Rim(BSplineSurface cap, int side) => side < 2 ? cap.CreateIsoCurveAtU(side) : cap.CreateIsoCurveAtV(side - 2);

    }

    private readonly record struct NormalBoxChart(int Side, bool Swap);

    private bool TryReadNormalBoxStock(Bounds3d hull, out int[] corners, out NormalBoxChart[] charts)
    {
        var (min, max) = (hull.Min, hull.Max);
        var bottom = new[] { min.X, min.Y, min.Z };
        var top = new[] { max.X, max.Y, max.Z };
        corners = new int[_vertices.Length];
        charts = new NormalBoxChart[_faces.Length];
        var seenCorners = 0;
        for (var i = 0; i < corners.Length; i++)
        {
            var point = _vertices[i].Point;
            var corner = 0;
            for (var axis = 0; axis < 3; axis++)
            {
                var coordinate = Coordinate(point, axis);
                if (coordinate == top[axis])
                    corner |= 1 << axis;
                else if (coordinate != bottom[axis])
                    return false;
            }
            if ((seenCorners & (1 << corner)) != 0)
                return false;
            seenCorners |= 1 << corner;
            corners[i] = corner;
        }

        var seenEdges = new HashSet<(int First, int Last)>();
        var unit = new ParameterInterval(0, 1);
        foreach (var edge in _edges)
        {
            if (edge.Interval != unit || edge.CurveLabel is not null || edge.NativeLineBasis is not null || edge.IsNativeBareLine is true ||
                edge.StartVertex is not { } a || edge.EndVertex is not { } b ||
                (corners[a.Index] ^ corners[b.Index]) is not (1 or 2 or 4) ||
                !seenEdges.Add((Math.Min(a.Index, b.Index), Math.Max(a.Index, b.Index))) ||
                !IsExactNormalBoxLine(edge.Curve, _vertices[a.Index].Point, _vertices[b.Index].Point))
                return false;
        }

        var seenFaces = 0;
        for (var i = 0; i < charts.Length; i++)
        {
            var face = _faces[i];
            var surface = face.Surface;
            if (face.Plane is not { } plane || face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
                face.DraftedSurface is not null || face.OffsetDefinition is not null || face.ScrewSweepDefinition is not null ||
                face.SurfaceLabel is not null || face.Loops.Length != 1 ||
                surface.DegreeU != 1 || surface.DegreeV != 1 || !surface.Weights.IsEmpty || surface.ControlPoints.Length != 4)
                return false;
            var u = PositiveAxis(plane.AxisU);
            var v = PositiveAxis(plane.AxisV);
            if (u < 0 || v < 0 || u == v || Coordinate(plane.Origin, u) != bottom[u] || Coordinate(plane.Origin, v) != bottom[v])
                return false;
            var fixedAxis = 3 - u - v;
            var fixedCoordinate = Coordinate(plane.Origin, fixedAxis);
            if (fixedCoordinate != bottom[fixedAxis] && fixedCoordinate != top[fixedAxis])
                return false;
            var side = 2 * fixedAxis + (fixedCoordinate == top[fixedAxis] ? 1 : 0);
            if ((seenFaces & (1 << side)) != 0 ||
                surface.ActiveSurfaceBounds != new Bounds2d(0, 0, top[u] - bottom[u], top[v] - bottom[v]))
                return false;
            seenFaces |= 1 << side;
            charts[i] = new(side, u != (fixedAxis == 2 ? 0 : 2));

            var points = surface.ControlPoints;
            if (points[0] != plane.Origin || points[1] != SetCoordinate(plane.Origin, v, top[v]) ||
                points[2] != SetCoordinate(plane.Origin, u, top[u]) ||
                points[3] != SetCoordinate(points[1], u, top[u]))
                return false;
            var loop = GetLoop(face.Loops[0]);
            if (loop.TrimCount != 4 || loop.Vertex is not null)
                return false;
            var seenTrims = new HashSet<BrepEdgeId>();
            for (var j = 0; j < loop.TrimCount; j++)
            {
                var trim = loop.GetTrim(j);
                if (trim.Edge is not { } id || !seenTrims.Add(id) || !unit.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd))
                    return false;
                var edge = _edges[id.Index];
                var a = _vertices[edge.StartVertex!.Value.Index].Point;
                var b = _vertices[edge.EndVertex!.Value.Index].Point;
                if (Coordinate(a, fixedAxis) != fixedCoordinate || Coordinate(b, fixedAxis) != fixedCoordinate)
                    return false;
                var first = new Point3d(Coordinate(a, u) - bottom[u], Coordinate(a, v) - bottom[v], 0);
                var last = new Point3d(Coordinate(b, u) - bottom[u], Coordinate(b, v) - bottom[v], 0);
                if (BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, unit) is not { } uv ||
                    !IsExactNormalBoxLine(uv, first, last))
                    return false;
            }
        }
        return true;

        static int PositiveAxis(Vector3d axis) => axis == new Vector3d(1, 0, 0) ? 0 :
            axis == new Vector3d(0, 1, 0) ? 1 : axis == new Vector3d(0, 0, 1) ? 2 : -1;

        static double Coordinate(Point3d p, int axis) => axis == 0 ? p.X : axis == 1 ? p.Y : p.Z;

        static Point3d SetCoordinate(Point3d p, int axis, double value) => axis == 0 ? new(value, p.Y, p.Z) :
            axis == 1 ? new(p.X, value, p.Z) : new(p.X, p.Y, value);
    }

    private static bool IsExactNormalBoxLine(ICurve3d curve, Point3d a, Point3d b) => curve switch
    {
        LineSegment3d segment => segment.Start == a && segment.End == b,
        BSplineCurve { Degree: 1, ControlPoints.Length: 2, Weights.IsEmpty: true, DomainStart: 0, DomainEnd: 1 } spline =>
            spline.ControlPoints[0] == a && spline.ControlPoints[1] == b,
        _ => false,
    };

    private static bool TryReverseNormalBoxRim(BSplineCurve source, out BSplineCurve reversed)
    {
        reversed = source.Reverse();
        for (var i = 0; i < source.Knots.Length; i++)
        {
            var knot = source.Knots[^(i + 1)];
            var value = reversed.Knots[i];
            var sum = knot + value;
            var share = sum - knot;
            if (sum != 1 || (knot - (sum - share)) + (value - share) != 0)
                return false;
        }
        return true;
    }

    private static bool KeepsNormalBoxClock(ReadOnlySpan<double> original, ReadOnlySpan<double> mapped, double length)
    {
        // Scale the exact product residual away from underflow before looking for zero.
        var ex = Math.ILogB(length);
        var a = Math.ScaleB(length, -ex);
        for (var i = 0; i < original.Length; i++)
        {
            var knot = original[i];
            if (knot is 0 or 1)
            {
                if (mapped[i] != (knot == 0 ? 0 : length))
                    return false;
                continue;
            }
            var ek = Math.ILogB(knot);
            if (Math.FusedMultiplyAdd(a, Math.ScaleB(knot, -ek), -Math.ScaleB(mapped[i], -(ex + ek))) != 0)
                return false;
        }
        return true;
    }
}
