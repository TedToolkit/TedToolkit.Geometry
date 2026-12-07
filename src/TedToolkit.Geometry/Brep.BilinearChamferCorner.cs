// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the four-crossing patch in blend/blend_corner/chamfer.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Chamfers the four edges at a convex planar vertex and closes their noncoplanar junction with one bilinear face.</summary>
    /// <param name="vertex">The common vertex in this snapshot.</param>
    /// <param name="chamfers">The four incident edges, each with its positive normal offset from both support planes.</param>
    /// <param name="chamfered">The new outward solid, or <see langword="null"/> when the junction cannot be built.</param>
    /// <param name="patch">The closing face in the new snapshot on success.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for the resulting boundary.</param>
    /// <param name="cancellationToken">Cancels support validation or solid reconstruction.</param>
    /// <returns>True when the four chamfers and the bilinear patch enclose one outward solid with all source supporting faces retained.</returns>
    /// <remarks>The source must be a convex polygonal solid with a complete four-edge fan at the vertex.
    /// The crossings must form a strictly convex projected ring and be noncoplanar beyond coordinate roundoff.
    /// The patch uses the parameter square [-1, 1] by [-1, 1].
    /// Source face mass attributes follow their retained faces. Edge and vertex mass attributes, curve labels,
    /// and face definitions are refused. Selection order does not change the offsets. The source snapshot is preserved.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The vertex, an edge ID, an offset, or the tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryInsertBilinearChamferCorner(BrepVertexId vertex, ReadOnlySpan<BrepEdgeChamfer> chamfers,
        [NotNullWhen(true)] out Brep? chamfered, out BrepFaceId patch, double tolerance = 1e-8,
        CancellationToken cancellationToken = default)
    {
        var maximumOffset = ValidateChamferCornerArguments(vertex, chamfers, tolerance);
        cancellationToken.ThrowIfCancellationRequested();
        chamfered = null;
        patch = default;
        if (chamfers.Length != 4 || !CanRebuildPlanarChamferCorner())
            return false;

        try
        {
            if (!TryReadPlanarChamferCorner(vertex, chamfers, maximumOffset, tolerance, cancellationToken, out var corner) ||
                !TryReadBilinearChamferProxy(corner, out var firstCap, out var secondCap, out var ring))
                return false;

            PlanarCellSupport[] planes = [.. corner.Planes, firstCap, secondCap];
            if (!KeepsUnselectedChamferVertices(vertex, corner.Fan, planes.AsSpan(_faces.Length), corner.Origin,
                    corner.Resolution, cancellationToken) ||
                !TryBuildPlanarChamferCell(corner, planes, tolerance, cancellationToken, out var proxy))
                return false;

            BrepFaceId first = new(corner.Planes.Length);
            BrepFaceId second = new(first.Index + 1);
            if (!TryReadBilinearProxyCorners(proxy, first, second, corner.Origin, ring, corner.Gate, out var points) ||
                !IsBilinearProxyRingValid(points, corner) ||
                !TryBuildBilinearChamferSheet(points, tolerance, out var fill))
                return false;

            // The temporary diagonal is used only by these two faces and is dropped with them.
            var retained = proxy.RemoveFaces([first, second], cancellationToken);
            var sewn = BrepStitcher.ClosePreparedOpenings([retained, fill], corner.Resolution, preserveSourceData: true);
            var result = sewn.Body;
            BrepFaceId patchId = new(retained.Faces.Length);
            if (!sewn.ProducesSolid || sewn.StitchedEdgeCount != 4 ||
                result.Faces.Length != proxy.Faces.Length - 1 || result.Edges.Length != proxy.Edges.Length - 1 ||
                result.Vertices.Length != proxy.Vertices.Length || result.GetMaterialCensus() != (1, 0) ||
                !IsBilinearChamferPatchSewn(result, patchId, _faces.Length) ||
                !TryReinstateBilinearPatchTrims(result, patchId) ||
                !CertifyPlanarChamferCorner(result, tolerance, cancellationToken))
                return false;

            chamfered = result;
            patch = patchId;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryReadBilinearChamferProxy(PlanarChamferCorner corner, out PlanarCellSupport first,
        out PlanarCellSupport second, out Vector3d[] ring)
    {
        first = second = default;
        ring = (Vector3d[])corner.Crossings.Clone();
        if (!IsNoncoplanarChamferRing(ring, corner.Gate, out var outward))
            return false;

        if (ring[1].Subtract(ring[0]).Cross(ring[3].Subtract(ring[0])).Dot(outward) < 0)
            Array.Reverse(ring);
        if (!IsNonfoldedBilinearChamferRing(ring, outward, corner.Gate))
            return false;

        // Both cap planes of the convex proxy face the old apex and keep the fourth vertex.
        // Rotate the ring once to test the other diagonal when this one fails.
        if (TryReadBilinearProxyTriangle(ring[0], ring[1], ring[2], ring[3], corner.Gate, out first) &&
            TryReadBilinearProxyTriangle(ring[0], ring[2], ring[3], ring[1], corner.Gate, out second))
            return true;
        ring = [ring[1], ring[2], ring[3], ring[0]];
        return TryReadBilinearProxyTriangle(ring[0], ring[1], ring[2], ring[3], corner.Gate, out first) &&
            TryReadBilinearProxyTriangle(ring[0], ring[2], ring[3], ring[1], corner.Gate, out second);
    }

    private static bool IsNoncoplanarChamferRing(ReadOnlySpan<Vector3d> ring, double gate, out Vector3d outward)
    {
        if (!TryReadChamferRingPlane(ring, gate, out outward, out var level))
            return false;
        foreach (var point in ring)
            if (Math.Abs(outward.Dot(point) - level) > gate)
                return true;
        return false;
    }

    private static bool IsNonfoldedBilinearChamferRing(ReadOnlySpan<Vector3d> ring, Vector3d outward, double gate)
    {
        // The signed projected Jacobian is affine in the two bilinear parameters.
        // Positive values at the four corners prove a regular graph over the projected quadrilateral.
        for (var i = 0; i < ring.Length; i++)
        {
            var next = ring[(i + 1) % ring.Length].Subtract(ring[i]);
            var previous = ring[(i + ring.Length - 1) % ring.Length].Subtract(ring[i]);
            if (!(next.Cross(previous).Dot(outward) > gate * Math.Max(next.Length, previous.Length)))
                return false;
        }
        return true;
    }

    private static bool TryReadBilinearProxyTriangle(Vector3d a, Vector3d b, Vector3d c, Vector3d other, double gate,
        out PlanarCellSupport cap)
    {
        cap = default;
        if (!b.Subtract(a).Cross(c.Subtract(a)).TryNormalizeDirection(out var normal))
            return false;
        var level = normal.Dot(a);
        if (!(level < -gate && level - normal.Dot(other) > gate))
            return false;
        cap = new(normal, level, true);
        return true;
    }

    private static bool TryReadBilinearProxyCorners(Brep proxy, BrepFaceId first, BrepFaceId second, Point3d origin,
        Vector3d[] expected, double gate, out Point3d[] points)
    {
        points = new Point3d[4];
        var mapped = new BrepVertexId?[4];
        if (!MapTriangle(first, 0b0111) || !MapTriangle(second, 0b1101))
            return false;
        for (var i = 0; i < points.Length; i++)
            points[i] = proxy.GetVertex(mapped[i]!.Value).Point;
        return true;

        bool MapTriangle(BrepFaceId id, int expectedMask)
        {
            var face = proxy.GetFace(id);
            if (face.Loops.Length != 1 || proxy.GetLoop(face.Loops[0]).TrimCount != 3)
                return false;
            var (vertices, edges) = proxy.GetFaceBoundary(face);
            if (vertices.Length != 3 || edges.Length != 3)
                return false;
            var found = 0;
            foreach (var vertex in vertices)
            {
                var point = proxy.GetVertex(vertex).Point.OffsetFrom(origin);
                var slot = Array.FindIndex(expected, site => site.Subtract(point).Length <= gate);
                if (slot < 0 || (found & (1 << slot)) != 0 || mapped[slot] is { } previous && previous != vertex)
                    return false;
                found |= 1 << slot;
                mapped[slot] = vertex;
            }
            return found == expectedMask;
        }
    }

    private static bool IsBilinearProxyRingValid(Point3d[] points, PlanarChamferCorner corner)
    {
        Span<Vector3d> ring = stackalloc Vector3d[4];
        for (var i = 0; i < ring.Length; i++)
            ring[i] = points[i].OffsetFrom(corner.Origin);
        if (!IsNoncoplanarChamferRing(ring, corner.Gate, out var outward) ||
            !IsNonfoldedBilinearChamferRing(ring, outward, corner.Gate))
            return false;

        // Every interior point is a strictly positive convex combination of the corners.
        // Check the rebuilt corners so the sheet cannot leave the retained halfspaces at cell resolution.
        foreach (var plane in corner.Planes)
        {
            var furthestInside = double.NegativeInfinity;
            foreach (var point in ring)
            {
                var retained = plane.Level - plane.Normal.Dot(point);
                if (!(retained >= -corner.Resolution))
                    return false;
                furthestInside = Math.Max(furthestInside, retained);
            }
            if (!(furthestInside > corner.Gate))
                return false;
        }
        return true;
    }

    private static bool TryBuildBilinearChamferSheet(Point3d[] points, double tolerance, [NotNullWhen(true)] out Brep? fill,
        bool unitChart = false)
    {
        fill = null;
        var surface = unitChart ? BSplineSurface.CreateBilinear(points[0], points[1], points[3], points[2]) :
            new BSplineSurface(1, 1, [points[0], points[3], points[1], points[2]], [-1, -1, 1, 1], [-1, -1, 1, 1]);
        var sheet = BrepPrimitives.CreateSurfaceSheet(surface, tolerance: tolerance);
        var loop = sheet._loops[0];
        if (sheet._edges.Length != 4 || loop.TrimCount != 4)
            return false;

        // Match the retained spatial and UV edge parameter [0, 1] while preserving the native surface chart.
        var trims = new BrepTrim[4];
        var unit = new ParameterInterval(0, 1);
        for (var i = 0; i < trims.Length; i++)
        {
            var trim = loop.GetTrim(i);
            if (trim.Edge is not { } id)
                return false;
            var edge = sheet.GetEdge(id);
            if (edge.StartVertex is not { } a || edge.EndVertex is not { } b)
                return false;
            var start = trim.ParameterCurve.Evaluate(edge.Interval.Min);
            var end = trim.ParameterCurve.Evaluate(edge.Interval.Max);
            sheet._edges[id.Index] = edge with
            {
                Curve = new LineSegment3d(sheet.GetVertex(a).Point, sheet.GetVertex(b).Point),
                Interval = unit,
            };
            trims[i] = trim with
            {
                ParameterCurve = new BSplineCurve2d(1, [new(start.X, start.Y), new(end.X, end.Y)], [0, 0, 1, 1]),
            };
        }
        sheet._loops[0] = new(trims);
        fill = sheet;
        return true;
    }

    private static bool TryReinstateBilinearPatchTrims(Brep result, BrepFaceId patch)
    {
        var loopId = result.GetFace(patch).Loops[0];
        var loop = result.GetLoop(loopId);
        var trims = new BrepTrim[loop.TrimCount];
        var changed = false;
        for (var i = 0; i < trims.Length; i++)
        {
            var trim = loop.GetTrim(i);
            if (trim.ParameterCurve is NormalizedCurveSpan span)
            {
                // The stitch reverses an affine trim with a parameter wrapper. Reversing the
                // two controls of the full unit span gives the same UV map in a form the volume proof reads.
                var (source, interval, reversed) = span.ReadSourceWindow();
                if (!reversed || interval != new ParameterInterval(0, 1) ||
                    source is not BSplineCurve2d { Degree: 1, ControlPoints.Length: 2 } line ||
                    !line.Knots.SequenceEqual([0d, 0d, 1d, 1d]))
                    return false;
                trims[i] = trim with
                {
                    ParameterCurve = new BSplineCurve2d(1, [line.ControlPoints[1], line.ControlPoints[0]], line.Knots),
                };
                changed = true;
            }
            else
                trims[i] = trim;
        }
        if (changed)
            result._loops[loopId.Index] = new(trims);
        return true;
    }

    private static bool IsBilinearChamferPatchSewn(Brep result, BrepFaceId patch, int bevelStart)
    {
        var face = result.GetFace(patch);
        if (face.Loops.Length != 1)
            return false;
        var loop = result.GetLoop(face.Loops[0]);
        if (loop.TrimCount != 4 || loop.Edges.Length != 4)
            return false;
        var bevels = 0;
        foreach (var use in loop.Edges)
        {
            var radial = result.GetRadialEdgeUses(use.Edge);
            if (radial.Length != 2 || radial[0].Face != patch && radial[1].Face != patch)
                return false;
            var other = radial[0].Face == patch ? radial[1].Face : radial[0].Face;
            var offset = other.Index - bevelStart;
            if ((uint)offset >= 4 || (bevels & (1 << offset)) != 0)
                return false;
            bevels |= 1 << offset;
        }
        return bevels == 0b1111;
    }
}
