// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/swept_volume.rs::{sort, assemble} for a convex polyhedron in translation.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Constructs the solid swept by translating this body along a segment.</summary>
    /// <param name="displacement">The finite, nonzero displacement in model coordinates.</param>
    /// <param name="cancellationToken">Cancels validation, classification and boundary assembly.</param>
    /// <returns>A closed solid with separate faces for the swept walls.</returns>
    /// <remarks>Supports a convex polyhedron with one outward shell and up to 4096 straight edges,
    /// or a complete circular cylinder with planar caps moving perpendicular to its axis.
    /// Polyhedral slides retain coplanar walls. Beyond the usual tolerance-to-size limit they need
    /// an exact translation and certified supporting planes. The original solid and its topology IDs
    /// remain unchanged.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The displacement has zero or nonfinite length.</exception>
    /// <exception cref="NotSupportedException">The solid or motion is outside the supported subset
    /// or a nearly tangent face has no resolvable direction of motion.</exception>
    /// <exception cref="ArithmeticException">The slide cannot preserve its geometry at the available resolution.</exception>
    /// <exception cref="InvalidOperationException">No front face was found or the boundary failed solid validation.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public Brep SweptVolume(Vector3d displacement, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var length = Math.Sqrt(displacement.LengthSquared);
        if (!(length > 0 && double.IsFinite(length)))
            throw new ArgumentOutOfRangeException(nameof(displacement));

        // On this closed polyhedron, V and F are each bounded by E. This managed limit
        // bounds the convexity test to 4096² vertex/support pairs and the output to 3E edges.
        const int maxEdges = 4096;
        if (_edges.Length > maxEdges || _vertices.Length > maxEdges || _faces.Length > maxEdges ||
            _regions.Length != 2 || _shells.Length != 2 || GetMaterialCensus() != (1, 0) ||
            !CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
            throw new NotSupportedException("A slide requires a single outward solid within the work limit.");

        var tolerance = Tolerance > 0 ? Tolerance : DefaultTolerance;
        if (_faces.Length == 3 && _edges.Length == 3 && _vertices.Length == 2)
            return SlideCircularCylinder(displacement, length, tolerance, cancellationToken);

        var bounds = Bounds3d.Empty;
        foreach (var vertex in _vertices)
            bounds = bounds.Include(vertex.Point);
        var origin = bounds.Midpoint;
        // Only the input's extent contributes to the plane and convexity tests.
        // A long travel cannot make a recess in the source polyhedron convex.
        var resolution = Math.ScaleB(bounds.MaximumLength, -43);
        if (!origin.IsFinite || !(resolution > 0 && length > resolution))
            throw new ArithmeticException("The slide cannot be resolved at the body's scale.");
        var exact = Math.Max(resolution, Math.ScaleB(length, -43)) >= tolerance / 8;
        if (exact)
            resolution = 0;
        var front = new bool[_faces.Length];
        var planes = ReadPlanarFaceSupports(front, origin, resolution, cancellationToken);
        if (!IsConvexCell(planes, origin, resolution, cancellationToken) ||
            !CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            throw new NotSupportedException("A slide requires a valid convex polyhedron.");

        // Motion::side has a wider tangent band than plane_slid. Between the two limits
        // side_inside cannot find an off-characteristic point on a constant-normal plane.
        var direction = displacement.Scale(1 / length);
        var sideTolerance = 1e-9 * length;
        for (var i = 0; i < planes.Length; i++)
        {
            var normal = planes[i].Normal;
            var facing = normal.Dot(displacement);
            if (Math.Abs(facing) <= sideTolerance && Math.Abs(normal.Dot(direction)) > 1e-12)
                throw new NotSupportedException("A nearly tangent slide leaves the motion of a face unresolved.");
            if (exact && facing != 0 && Math.Abs(facing) <= sideTolerance)
                throw new ArithmeticException("The slide requires a decisive or exactly tangent direction on each face.");
            front[i] = facing > sideTolerance;
        }
        cancellationToken.ThrowIfCancellationRequested();
        if (!front.Contains(true))
            throw new InvalidOperationException("The slide has no resolvable front face.");
        var moved = Translate(displacement);
        CheckSlidePrecision(moved, displacement, planes, exact, tolerance, cancellationToken);
        var result = AssembleSlide(moved, front, cancellationToken);
        if (!result.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward ||
            !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            throw new InvalidOperationException("The swept boundary does not enclose a valid outward solid.");
        return result;
    }

    private void CheckSlidePrecision(Brep moved, Vector3d displacement, PlanarCellSupport[] supports, bool exact,
        double tolerance, CancellationToken cancellationToken)
    {
        for (var i = 0; i < _vertices.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            CheckPoint(_vertices[i].Point, displacement, moved._vertices[i].Point);
        }
        if (!exact)
            return;

        // Beyond the scale limit, accept only a translation of exact segments
        // on certified supporting planes. Check the vertices directly in each
        // plane's chart, avoiding cancellation through a far-away body origin.
        foreach (var edge in _edges)
        {
            if (edge.Curve is not LineSegment3d line || edge.Interval != new ParameterInterval(0, 1) ||
                line.Start != GetVertex(edge.StartVertex!.Value).Point || line.End != GetVertex(edge.EndVertex!.Value).Point)
                throw new ArithmeticException("The slide needs exactly represented line endpoints at this scale.");
            CheckPoint(line.Start, line.End.OffsetFrom(line.Start), line.End);
        }

        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = _faces[i];
            if (face.Plane is not { } plane || moved._faces[i].Plane is not { } carried ||
                plane.AxisU != carried.AxisU || plane.AxisV != carried.AxisV)
                throw new ArithmeticException("The slide needs preserved affine charts at this scale.");
            CheckPoint(plane.Origin, displacement, carried.Origin);
            var corners = face.Surface.ControlPoints;
            for (var j = 0; j < corners.Length; j++)
                CheckPoint(corners[j], displacement, moved._faces[i].Surface.ControlPoints[j]);
            var normal = new RoundedVector3d(plane.AxisU).Cross(new(plane.AxisV));
            var sign = normal.Dot(new(supports[i].Normal));
            if (!sign.IsFinite || !(sign.Low > 0 || sign.High < 0))
                throw new ArithmeticException("The slide cannot resolve a supporting normal.");
            foreach (var use in GetLoop(face.Loops[0]).Edges)
                if (Height(GetVertex(GetEdge(use.Edge).StartVertex!.Value).Point) != default ||
                    Height(GetVertex(GetEdge(use.Edge).EndVertex!.Value).Point) != default)
                    throw new ArithmeticException("The slide cannot certify a boundary on its supporting plane.");
            foreach (var vertex in _vertices)
            {
                var height = Height(vertex.Point);
                if (!height.IsFinite || (sign.Low > 0 ? height.High > 0 : height.Low < 0))
                    throw new ArithmeticException("The slide cannot certify convexity at this scale.");
            }

            RoundedInterval Height(Point3d p) => normal.Dot(new(
                ((RoundedInterval)p.X).TightSubtract(plane.Origin.X),
                ((RoundedInterval)p.Y).TightSubtract(plane.Origin.Y),
                ((RoundedInterval)p.Z).TightSubtract(plane.Origin.Z)));
        }

        void CheckPoint(Point3d from, Vector3d step, Point3d to)
        {
            var error = new Vector3d(Residual(from.X, step.X, to.X),
                Residual(from.Y, step.Y, to.Y), Residual(from.Z, step.Z, to.Z));
            if (!error.IsFinite || (exact ? error != default : error.Length >= tolerance / 8))
                throw new ArithmeticException("The slide loses displacement at the available coordinate precision.");
        }

        // TwoSum recovers the rounding residual even when subtracting the
        // requested displacement back from the endpoint would lose the error.
        static double Residual(double start, double step, double end)
        {
            if (end != start + step)
                return double.NaN;
            var part = end - start;
            return (start - (end - part)) + (step - part);
        }
    }

    private Brep AssembleSlide(Brep moved, bool[] front, CancellationToken cancellationToken)
    {
        var sides = ReadOutwardSides();
        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        var loops = new List<BrepLoop>();
        var faces = new List<BrepFace>();
        var exterior = new List<BrepFaceUse>();
        var reverseWall = new bool[_edges.Length];

        // Keep the original chart, trim and edge parameters at both stations. Shared source
        // IDs identify each wall even when it is coplanar with the adjacent retained face.
        var start = CopyStation(this, carried: false);
        var end = CopyStation(moved, carried: true);
        var paths = new BrepEdgeId?[_vertices.Length];
        for (var i = 0; i < paths.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (start.Vertices[i] is not { } a || end.Vertices[i] is not { } b)
                continue;
            var path = new LineSegment3d(vertices[a.Index].Point, vertices[b.Index].Point);
            if (path.Start == path.End)
                throw new ArithmeticException("A slide path collapsed at the available coordinate precision.");
            paths[i] = new BrepEdgeId(edges.Count);
            edges.Add(new(path, new(0, 1), a, b) { Tolerance = Math.Max(Tolerance, _vertices[i].Tolerance) });
        }

        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (start.Edges[i] is not { } bottom || end.Edges[i] is not { } top)
                continue;
            var edge = _edges[i];
            var a = edge.StartVertex!.Value.Index;
            var b = edge.EndVertex!.Value.Index;
            var p = _vertices[a].Point;
            var u = _vertices[b].Point.OffsetFrom(p);
            var v = moved._vertices[a].Point.OffsetFrom(p);
            if (!u.TryNormalizeDirection(out var x) || !v.TryNormalizeDirection(out var y) || x.Cross(y) == default)
                throw new ArithmeticException("A slide wall has no resolvable plane.");

            // The affine wall uses the source edge from a to b and the path from a to a'.
            // Its shell side follows the carried face along the original edge.
            var plane = new PlanarSurface3d(p, u, v);
            var wall = new BrepFace(plane, new(0, 0, 1, 1), [new(loops.Count)]);
            BrepEdgeUse[] rim =
            [
                new(bottom, false, AlongEdge(0)),
                new(paths[b]!.Value, false, new LineSegment3d(new(1, 0, 0), new(1, 1, 0))),
                new(top, true, AlongEdge(1)),
                new(paths[a]!.Value, true, new LineSegment3d(default, new(0, 1, 0))),
            ];
            exterior.Add(new(new(faces.Count), reverseWall[i]));
            faces.Add(wall);
            loops.Add(new(rim));

            ICurve3d AlongEdge(double t)
            {
                var interval = edge.Interval;
                var line = new LineSegment3d(new(0, t, 0), new(1, t, 0));
                return interval.Min == 0 && interval.Max == 1 ? line : new BSplineCurve(1, [line.Start, line.End],
                    [interval.Min, interval.Min, interval.Max, interval.Max]);
            }
        }

        var interior = exterior.Select(use => new BrepFaceUse(use.Face, !use.IsReversed)).ToArray();
        return new(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(),
            [new(new(0), exterior.ToArray()), new(new(1), interior)],
            [new(true, [new(0)]), new(false, [new(1)])], tolerance: Tolerance);

        (BrepVertexId?[] Vertices, BrepEdgeId?[] Edges) CopyStation(Brep source, bool carried)
        {
            // Mark first, then copy in ascending source ID order, as in assemble.
            var needVertex = new bool[_vertices.Length];
            var needEdge = new bool[_edges.Length];
            for (var i = 0; i < _faces.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (front[i] != carried)
                    continue;
                foreach (var use in source.GetLoop(source._faces[i].Loops[0]).Edges)
                {
                    var edge = source.GetEdge(use.Edge);
                    needEdge[use.Edge.Index] = true;
                    needVertex[edge.StartVertex!.Value.Index] = true;
                    needVertex[edge.EndVertex!.Value.Index] = true;
                    if (carried)
                        reverseWall[use.Edge.Index] = use.IsReversed != sides[i]!.Value;
                }
            }
            var vertexMap = new BrepVertexId?[_vertices.Length];
            for (var i = 0; i < needVertex.Length; i++)
            {
                if (!needVertex[i])
                    continue;
                vertexMap[i] = new BrepVertexId(vertices.Count);
                vertices.Add(source._vertices[i]);
            }
            var edgeMap = new BrepEdgeId?[_edges.Length];
            for (var i = 0; i < needEdge.Length; i++)
            {
                if (!needEdge[i])
                    continue;
                var edge = source._edges[i];
                edgeMap[i] = new BrepEdgeId(edges.Count);
                edges.Add(edge with
                {
                    StartVertex = vertexMap[edge.StartVertex!.Value.Index],
                    EndVertex = vertexMap[edge.EndVertex!.Value.Index],
                    HeldEdgeOrder = null,
                });
            }
            for (var i = 0; i < _faces.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (front[i] != carried)
                    continue;
                var face = source._faces[i];
                var uses = source.GetLoop(face.Loops[0]).Edges.ToArray();
                for (var j = 0; j < uses.Length; j++)
                    uses[j] = uses[j] with { Edge = edgeMap[uses[j].Edge.Index]!.Value };
                exterior.Add(new(new(faces.Count), sides[i]!.Value));
                faces.Add(face.WithLoops([new(loops.Count)]));
                loops.Add(new(uses));
            }
            return (vertexMap, edgeMap);
        }
    }
}
