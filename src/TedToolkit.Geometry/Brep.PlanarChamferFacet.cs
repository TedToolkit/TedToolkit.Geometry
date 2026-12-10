// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the convex planar facet in blend/blend_corner/chamfer.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Chamfers a complete fan of three to six edges at a convex planar vertex and closes their junction with one planar facet.</summary>
    /// <param name="vertex">The common vertex in this snapshot.</param>
    /// <param name="chamfers">All incident edges, each with its positive normal offset from both support planes.</param>
    /// <param name="chamfered">The new outward solid on success.</param>
    /// <param name="facet">The closing facet's face ID in the new snapshot on success.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for the resulting boundary.</param>
    /// <param name="cancellationToken">Cancels support validation or solid reconstruction.</param>
    /// <returns>True when the chamfers and the facet bound one solid and the original supporting faces survive.</returns>
    /// <remarks>The source must be a convex polygonal solid with all incident edges selected at the vertex.
    /// The crossings of neighboring chamfer rails must lie in one plane within coordinate roundoff.
    /// The cuts must leave the vertices outside the selected edge endpoints intact.
    /// Source face mass attributes follow their retained faces. Edge and vertex mass attributes, curve labels,
    /// and face definitions are refused. The rebuilt geometry is checked at the supplied tolerance and uses
    /// fresh entity tolerances. Selection order does not change the offsets, and the source snapshot is preserved.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The vertex, an edge ID, an offset, or the tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryInsertPlanarChamferFacet(BrepVertexId vertex, ReadOnlySpan<BrepEdgeChamfer> chamfers,
        [NotNullWhen(true)] out Brep? chamfered, out BrepFaceId facet, double tolerance = 1e-8,
        CancellationToken cancellationToken = default)
    {
        var maximumOffset = ValidateChamferCornerArguments(vertex, chamfers, tolerance);
        cancellationToken.ThrowIfCancellationRequested();
        chamfered = null;
        facet = default;
        if (chamfers.Length is < 3 or > 6 || !CanRebuildPlanarChamferCorner())
            return false;

        try
        {
            if (!TryReadPlanarChamferCorner(vertex, chamfers, maximumOffset, tolerance, cancellationToken, out var corner) ||
                !TryCreateChamferClosingPlane(corner, out var cap))
                return false;

            PlanarCellSupport[] planes = [.. corner.Planes, cap];
            if (!KeepsUnselectedChamferVertices(vertex, corner.Fan, planes.AsSpan(_faces.Length), corner.Origin,
                    corner.Resolution, cancellationToken) ||
                !TryBuildPlanarChamferCell(corner, planes, tolerance, cancellationToken, out var result))
                return false;

            BrepFaceId facetId = new(planes.Length - 1);
            var loops = result.GetFace(facetId).Loops;
            if (loops.Length != 1 || result.GetLoop(loops[0]).Edges.Length != corner.Fan.Length ||
                (chamfers.Length != 4 && !MatchesPlanarChamferFacet(result, facetId, loops[0], corner)) ||
                !CertifyPlanarChamferCorner(result, tolerance, cancellationToken))
                return false;

            chamfered = result;
            facet = facetId;
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    // On an orthogonal corner the native mitre's linear forms give strict triangle inequalities.
    internal bool TryReadOrthogonalChamferFit(BrepVertexId vertex, ReadOnlySpan<BrepEdgeChamfer> chamfers,
        ReadOnlySpan<(BrepEdgeId Edge, double Setback)> requested, double tolerance, CancellationToken cancellationToken,
        out int limiting, out Point3d midpoint, out double retrySetback)
    {
        limiting = -1;
        midpoint = default;
        retrySetback = 0;
        if (requested.Length != 3 || !CanRebuildPlanarChamferCorner())
            return false;

        var widest = 0;
        for (var i = 1; i < requested.Length; i++)
            if (requested[i].Setback > requested[widest].Setback)
                widest = i;

        var a = requested[(widest + 1) % 3].Setback;
        var b = requested[(widest + 2) % 3].Setback;
        var (sum, residual) = FloatingPointExpansion.AddWithResidual(a, b);
        var width = requested[widest].Setback;
        if (width < sum || (width == sum && residual > 0))
            return false;

        var limitingEdge = GetEdge(requested[widest].Edge);
        var zone = limitingEdge.Tolerance;
        // Native too_wide_refusal uses the raw limiting edge tolerance (1000 times) in setback units.
        var upper = ((RoundedInterval)sum).TightAdd(residual);
        var retry = upper.TightSubtract(((RoundedInterval)zone).TightMultiply(1000)).Low;
        if (!(zone > 0 && retry > 0 && retry < width && retry < upper.Low))
            return false;

        var origin = GetVertex(vertex).Point;
        var maximumOffset = ValidateChamferCornerArguments(vertex, chamfers, tolerance);
        var (_, resolution) = ReadPlanarCellFrame(maximumOffset, tolerance);
        var supports = ReadPlanarFaceSupports(new bool[_faces.Length], origin, resolution, cancellationToken);
        if (!IsConvexCell(supports, origin, resolution, cancellationToken) ||
            !HasValidShellOrientation(allowCurvedProof: false, cancellationToken) ||
            !TryReadChamferFacetFan(vertex, origin, chamfers, tolerance, cancellationToken, out _, out var faces))
            return false;

        var axes = 0;
        foreach (var face in faces)
        {
            var normal = supports[face.Index].Normal;
            var axis = GetChamferPrincipalAxis(normal);
            if (axis == 0 || (axes & axis) != 0 || supports[face.Index].Level != 0 ||
                GetFace(face).Plane is not { } plane || !ContainsCornerPlane(plane, axis, origin))
                return false;
            axes |= axis;
        }

        foreach (var (id, _) in requested)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(id);
            if (edge.Curve is not LineSegment3d &&
                edge.Curve is not BSplineCurve { Degree: 1, ControlPoints.Length: 2, Weights.Length: 0 })
                return false;
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                return false;
            var first = GetVertex(start).Point;
            var last = GetVertex(end).Point;
            if (edge.Curve.Evaluate(edge.Interval.Min) != first || edge.Curve.Evaluate(edge.Interval.Max) != last)
                return false;

            foreach (var use in GetRadialEdgeUses(id))
            {
                var face = GetFace(use.Face);
                var axis = GetChamferPrincipalAxis(supports[use.Face.Index].Normal);
                var trim = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                if (axis == 0 || face.Plane is not { } plane || !ContainsCornerPlane(plane, axis, first) ||
                    !ContainsCornerPlane(plane, axis, last) || trim.Edge != id || trim.ParameterCurve is not { } curve ||
                    curve.DomainStart != edge.Interval.Min || curve.DomainEnd != edge.Interval.Max)
                    return false;
            }

            if (!TryBoundEdgeTrimGap(id, Math.Max(Tolerance, edge.Tolerance), out _, cancellationToken))
                return false;
        }

        midpoint = limitingEdge.Curve.Evaluate(limitingEdge.Interval.Evaluate(.5));
        if (!midpoint.IsFinite)
            return false;
        limiting = widest;
        retrySetback = retry;
        return true;

        static int GetChamferPrincipalAxis(Vector3d normal) =>
            Math.Abs(normal.X) == 1 && normal.Y == 0 && normal.Z == 0 ? 1 :
            Math.Abs(normal.Y) == 1 && normal.X == 0 && normal.Z == 0 ? 2 :
            Math.Abs(normal.Z) == 1 && normal.X == 0 && normal.Y == 0 ? 4 : 0;

        static bool ContainsCornerPlane(PlanarSurface3d plane, int axis, Point3d point) => axis switch
        {
            1 => plane.Origin.X == point.X && plane.AxisU.X == 0 && plane.AxisV.X == 0,
            2 => plane.Origin.Y == point.Y && plane.AxisU.Y == 0 && plane.AxisV.Y == 0,
            _ => plane.Origin.Z == point.Z && plane.AxisU.Z == 0 && plane.AxisV.Z == 0,
        };
    }

    private static bool MatchesPlanarChamferFacet(Brep result, BrepFaceId facet, BrepLoopId loop, PlanarChamferCorner corner)
    {
        var count = corner.Crossings.Length;
        var bevelStart = facet.Index - count;
        var seen = 0;
        var allowance = corner.Gate + corner.Resolution;
        foreach (var use in result.GetLoop(loop).Edges)
        {
            var radial = result.GetRadialEdgeUses(use.Edge);
            if (radial.Length != 2)
                return false;

            var slot = radial[0].Face == facet ? radial[1].Face.Index - bevelStart : radial[0].Face.Index - bevelStart;
            if ((radial[0].Face != facet && radial[1].Face != facet) ||
                (uint)slot >= (uint)count || (seen & (1 << slot)) != 0)
                return false;

            var edge = result.GetEdge(use.Edge);
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                return false;
            var a = result.GetVertex(start).Point.OffsetFrom(corner.Origin);
            var b = result.GetVertex(end).Point.OffsetFrom(corner.Origin);
            var first = corner.Crossings[slot];
            var second = corner.Crossings[(slot + 1) % count];
            // Each end section closes the bevel between its two neighboring rail crossings.
            if (!(a.Subtract(first).Length <= allowance && b.Subtract(second).Length <= allowance) &&
                !(a.Subtract(second).Length <= allowance && b.Subtract(first).Length <= allowance))
                return false;
            seen |= 1 << slot;
        }
        return seen == (1 << count) - 1;
    }

    private double ValidateChamferCornerArguments(BrepVertexId vertex, ReadOnlySpan<BrepEdgeChamfer> chamfers, double tolerance)
    {
        if ((uint)vertex.Index >= (uint)_vertices.Length)
            throw new ArgumentOutOfRangeException(nameof(vertex));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var maximumOffset = 0d;
        foreach (var item in chamfers)
        {
            if ((uint)item.Edge.Index >= (uint)_edges.Length || !(item.Offset > 0 && double.IsFinite(item.Offset)))
                throw new ArgumentOutOfRangeException(nameof(chamfers));
            maximumOffset = Math.Max(maximumOffset, item.Offset);
        }
        return maximumOffset;
    }

    private bool CanRebuildPlanarChamferCorner() =>
        !HasUnsupportedChamferFacetMetadata() && IsManifoldSolid && GetMaterialCensus() == (1, 0);

    private bool TryReadPlanarChamferCorner(BrepVertexId vertex, ReadOnlySpan<BrepEdgeChamfer> chamfers, double maximumOffset,
        double tolerance, CancellationToken cancellationToken, [NotNullWhen(true)] out PlanarChamferCorner? corner,
        ReadOnlySpan<BrepChamferPreparation> named = default)
    {
        corner = null;
        var origin = GetVertex(vertex).Point;
        var (_, resolution) = ReadPlanarCellFrame(maximumOffset, tolerance);
        var source = ReadPlanarFaceSupports(new bool[_faces.Length], origin, resolution, cancellationToken);
        if (!IsConvexCell(source, origin, resolution, cancellationToken) ||
            !HasValidShellOrientation(allowCurvedProof: false, cancellationToken) ||
            !TryReadChamferFacetFan(vertex, origin, chamfers, tolerance, cancellationToken, out var fan, out var faces) ||
            !TryReadChamferCrossings(fan, faces, source, origin, resolution, tolerance, out var planes, out var crossings, out var gate,
                out var mitre, named))
            return false;

        corner = new(origin, resolution, gate, fan, faces, planes, crossings, mitre);
        return true;
    }

    private bool TryBuildPlanarChamferCell(PlanarChamferCorner corner, PlanarCellSupport[] planes, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? body)
    {
        body = null;
        var charts = new PlanarSurface3d?[planes.Length];
        for (var i = 0; i < _faces.Length; i++)
            charts[i] = ReadJoinPlane(_faces[i]);
        var emitted = new List<int>(planes.Length);
        // The cell builder emits each surviving support in input order and creates fresh entity tolerances.
        var result = BrepPrimitives.BuildPlanarCell(planes, corner.Origin, 0, tolerance, corner.Resolution, cancellationToken,
            emitted, charts);
        if (emitted.Count != planes.Length || result.GetMaterialCensus() != (1, 0))
            return false;

        for (var i = 0; i < _faces.Length; i++)
            result._faces[i] = result._faces[i].WithMassAttribute(_faces[i].MassAttribute);
        body = result;
        return true;
    }

    private static bool CertifyPlanarChamferCorner(Brep result, double tolerance, CancellationToken cancellationToken)
    {
        if (!result.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
            return false;
        foreach (var face in result._faces)
            if (!result.CertifyFaceTrimLifts(face, tolerance, cancellationToken, requireExact: true))
                return false;
        return true;
    }

    private bool HasUnsupportedChamferFacetMetadata() =>
        Array.Exists(_vertices, vertex => vertex.MassAttribute.HasValue) ||
        Array.Exists(_edges, edge => edge.MassAttribute.HasValue || edge.CurveLabel is not null) ||
        Array.Exists(_faces, face => face.SurfaceLabel is not null || face.ProceduralBlend is not null ||
            face.ProceduralSweep is not null || face.DraftedSurface is not null || face.ScrewSweepDefinition is not null);

    private bool TryReadChamferFacetFan(BrepVertexId vertex, Point3d origin, ReadOnlySpan<BrepEdgeChamfer> selection,
        double tolerance, CancellationToken cancellationToken, out ChamferFacetEdge[] fan, out BrepFaceId[] faces)
    {
        fan = new ChamferFacetEdge[selection.Length];
        faces = new BrepFaceId[selection.Length];
        var offsets = new Dictionary<BrepEdgeId, double>(selection.Length);
        foreach (var item in selection)
            if (!offsets.TryAdd(item.Edge, item.Offset) || item.Offset <= tolerance)
                return false;

        var count = 0;
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = _edges[i];
            var far = edge.StartVertex == vertex ? edge.EndVertex : edge.EndVertex == vertex ? edge.StartVertex : null;
            if (far is null)
                continue;
            BrepEdgeId id = new(i);
            var radial = GetRadialEdgeUses(id);
            var span = GetVertex(far.Value).Point.OffsetFrom(origin);
            if (!offsets.TryGetValue(id, out var offset) || radial.Length != 2 || radial[0].Face == radial[1].Face ||
                !(span.Length > tolerance && double.IsFinite(span.Length)) || !span.TryNormalizeDirection(out var direction))
                return false;
            fan[count++] = new(far.Value, direction, span.Length, offset, radial[0].Face, radial[1].Face, id);
        }
        if (count != fan.Length)
            return false;

        var firstFace = fan[0].First;
        var shared = firstFace;
        for (var i = 0; i < fan.Length; i++)
        {
            if (i > 0)
            {
                var target = shared;
                var next = Array.FindIndex(fan, i, edge => edge.First == target || edge.Second == target);
                if (next < 0)
                    return false;
                (fan[i], fan[next]) = (fan[next], fan[i]);
            }
            faces[i] = shared;
            shared = fan[i].First == shared ? fan[i].Second : fan[i].First;
        }
        return shared == firstFace && faces.Distinct().Count() == faces.Length;
    }

    private static bool TryReadChamferCrossings(ChamferFacetEdge[] fan, BrepFaceId[] faces, PlanarCellSupport[] source,
        Point3d origin, double resolution, double tolerance, out PlanarCellSupport[] planes, out Vector3d[] crossings,
        out double gate, out RoundedVector3d? mitre, ReadOnlySpan<BrepChamferPreparation> named)
    {
        var count = fan.Length;
        planes = new PlanarCellSupport[source.Length + count];
        crossings = new Vector3d[count];
        gate = 0;
        mitre = null;
        source.CopyTo(planes, 0);
        var bevels = planes.AsSpan(source.Length, count);
        var largestSetback = 0d;
        for (var i = 0; i < count; i++)
        {
            var previous = fan[(i + count - 1) % count];
            var next = fan[(i + 1) % count];
            double setback;
            if (named.IsEmpty)
            {
                if (!TryCreateChamferFacetBevel(fan[i], previous.Direction, next.Direction, tolerance, out bevels[i], out setback))
                    return false;
            }
            else if (!TryCreateNamedMitreBevel(fan[i], previous, next, faces[i], faces[(i + 1) % count], named,
                         tolerance, out bevels[i], out setback))
                return false;
            largestSetback = Math.Max(largestSetback, setback);
        }

        // Use the native roundoff scale, with the cell resolution as a floor and the modeling tolerance as a ceiling.
        gate = Math.Min(tolerance / 8, Math.Max(resolution, 1e-13 * (1 + origin.MaximumMagnitude + largestSetback)));
        for (var i = 0; i < count; i++)
        {
            var previous = (i + count - 1) % count;
            if (!TryReadChamferFacetCrossing(source[faces[i].Index], bevels[previous], bevels[i], largestSetback, gate,
                    out crossings[i]) ||
                !IsChamferCrossingRetained(crossings[i], previous, i, source, bevels, gate))
                return false;
        }
        if (count == 3)
        {
            // Native trihedral facets require a valid mitre before replacing it with the cap.
            if (!TryEncloseChamferMitre(bevels, largestSetback, gate, out var intersection))
                return false;
            foreach (var face in faces)
                if (!(ChamferPlaneValue(source[face.Index], intersection).High < -gate))
                    return false;
            mitre = intersection;
        }
        return true;
    }

    private static bool TryCreateChamferFacetBevel(ChamferFacetEdge edge, Vector3d previous, Vector3d next, double tolerance,
        out PlanarCellSupport bevel, out double setback)
    {
        bevel = default;
        setback = 0;
        var direction = edge.Direction;
        var firstFoot = previous.Subtract(direction.Scale(previous.Dot(direction)));
        var secondFoot = next.Subtract(direction.Scale(next.Dot(direction)));
        if (!firstFoot.TryNormalizeDirection(out var qa) || !secondFoot.TryNormalizeDirection(out var qb))
            return false;
        var sine = qa.Cross(qb).Length;
        if (!(sine > 1e-6) || !qb.Subtract(qa).Cross(direction).TryNormalizeDirection(out var outward))
            return false;

        setback = edge.Offset * (1 + qa.Dot(qb)) / sine;
        if (!(setback > tolerance && setback < edge.Length - tolerance))
            return false;
        var level = outward.Dot(qa.Scale(setback));
        if (!(Math.Abs(level) > tolerance))
            return false;
        // The retained half-space is on the opposite side from the old vertex.
        bevel = level < 0 ? new(outward, level, true) : new(outward.Scale(-1), -level, true);
        return true;
    }

    private static bool TryReadChamferFacetCrossing(PlanarCellSupport wall, PlanarCellSupport previous, PlanarCellSupport next,
        double setback, double gate, out Vector3d crossing)
    {
        crossing = default;
        if (Math.Abs(wall.Level) > gate)
            return false;
        return TrySolveChamferPlanes(wall, previous, next, setback, gate, out crossing);
    }

    private static bool TrySolveChamferPlanes(PlanarCellSupport first, PlanarCellSupport second, PlanarCellSupport third,
        double setback, double gate, out Vector3d intersection)
    {
        intersection = default;
        if (!OnPlane(first).TryIntersect(OnPlane(second), OnPlane(third), out var point))
            return false;

        var cofactor = second.Normal.Cross(third.Normal);
        var determinant = Math.Abs(first.Normal.Dot(cofactor));
        var norm = cofactor.Length + third.Normal.Cross(first.Normal).Length + first.Normal.Cross(second.Normal).Length;
        intersection = point.OffsetFrom(default);
        var error = CertifiedGeometry.Gamma(16) * (setback + intersection.Length) * norm / determinant;
        return error <= gate && Math.Abs(first.Normal.Dot(intersection) - first.Level) <= gate &&
            Math.Abs(second.Normal.Dot(intersection) - second.Level) <= gate &&
            Math.Abs(third.Normal.Dot(intersection) - third.Level) <= gate;

        static Plane3d OnPlane(PlanarCellSupport support) => new(support.Normal.Scale(support.Level).AsPoint(), support.Normal);
    }

    private static bool TryEncloseChamferMitre(ReadOnlySpan<PlanarCellSupport> bevels, double setback, double gate,
        out RoundedVector3d mitre)
    {
        mitre = default;
        var first = bevels[0];
        var second = bevels[1];
        var third = bevels[2];
        if (!TrySolveChamferPlanes(first, second, third, setback, gate, out var point))
            return false;

        var a = new RoundedVector3d(first.Normal);
        var b = new RoundedVector3d(second.Normal);
        var c = new RoundedVector3d(third.Normal);
        var ab = a.Cross(b);
        var bc = b.Cross(c);
        var ca = c.Cross(a);
        var determinant = a.Dot(bc);
        if (!determinant.IsFinite || (determinant.Low <= 0 && determinant.High >= 0))
            return false;

        // Enclose the exact correction A^-1(b - A x) to the shared numerical plane intersection.
        var p = new RoundedVector3d(point);
        var correction = (bc * (0 - ChamferPlaneValue(first, p)) + ca * (0 - ChamferPlaneValue(second, p)) +
            ab * (0 - ChamferPlaneValue(third, p))) / determinant;
        mitre = p + correction;
        if (!mitre.IsFinite)
            return false;

        var cofactorScale = bc.ScaledLength() + ca.ScaledLength() + ab.ScaledLength();
        var leastDeterminant = Math.Min(Math.Abs(determinant.Low), Math.Abs(determinant.High));
        var solveError = (Math.BitIncrement(CertifiedGeometry.Gamma(16)) *
            ((RoundedInterval)setback + mitre.ScaledLength()) * cofactorScale) /
            leastDeterminant;
        return solveError.IsFinite && solveError.High <= gate;
    }

    private static RoundedInterval ChamferPlaneValue(PlanarCellSupport plane, RoundedVector3d point) =>
        new RoundedVector3d(plane.Normal).Dot(point) - plane.Level;

    private static bool TryCreateChamferClosingPlane(PlanarChamferCorner corner, out PlanarCellSupport facet)
    {
        facet = default;
        var crossings = corner.Crossings;
        if (!TryReadChamferRingPlane(crossings, corner.Gate, out var outward, out var level))
            return false;

        var bevelStart = corner.Planes.Length - crossings.Length;
        for (var i = 0; i < crossings.Length; i++)
        {
            if (Math.Abs(outward.Dot(crossings[i]) - level) > corner.Gate)
                return false;
            var previous = (i + crossings.Length - 1) % crossings.Length;
            var direction = corner.Planes[bevelStart + previous].Normal.Cross(corner.Planes[bevelStart + i].Normal);
            var entering = direction.Dot(corner.Planes[corner.Faces[i].Index].Normal);
            if (entering > 0)
                direction = direction.Scale(-1);
            if (!(Math.Abs(entering) > 1e-12 && direction.Dot(outward) > 1e-12))
                return false;
        }
        facet = new(outward, level, true);
        return corner.Mitre is not { } mitre || ChamferPlaneValue(facet, mitre).Low > corner.Gate;
    }

    private static bool TryReadChamferRingPlane(ReadOnlySpan<Vector3d> crossings, double gate, out Vector3d outward,
        out double level)
    {
        level = 0;
        var center = default(Vector3d);
        foreach (var point in crossings)
            center = center.Add(point.Divide(crossings.Length));
        var area = default(Vector3d);
        for (var i = 0; i < crossings.Length; i++)
            area = area.Add(crossings[i].Subtract(center).Cross(crossings[(i + 1) % crossings.Length].Subtract(center)));
        if (!area.TryNormalizeDirection(out outward))
            return false;
        if (outward.Dot(center) > 0)
            outward = outward.Scale(-1);
        level = outward.Dot(center);
        return level < -gate;
    }

    private static bool IsChamferCrossingRetained(Vector3d crossing, int previous, int next, ReadOnlySpan<PlanarCellSupport> source,
        ReadOnlySpan<PlanarCellSupport> bevels, double gate)
    {
        foreach (var plane in source)
            if (plane.Normal.Dot(crossing) - plane.Level > gate)
                return false;
        for (var i = 0; i < bevels.Length; i++)
            if (i != previous && i != next && bevels[i].Level - bevels[i].Normal.Dot(crossing) <= gate)
                return false;
        return true;
    }

    private bool KeepsUnselectedChamferVertices(BrepVertexId vertex, ChamferFacetEdge[] fan, ReadOnlySpan<PlanarCellSupport> cuts,
        Point3d origin, double resolution, CancellationToken cancellationToken)
    {
        for (var i = 0; i < _vertices.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            BrepVertexId id = new(i);
            if (id == vertex || Array.Exists(fan, edge => edge.Far == id))
                continue;
            var local = _vertices[i].Point.OffsetFrom(origin);
            foreach (var cut in cuts)
                if (cut.Normal.Dot(local) - cut.Level > resolution)
                    return false;
        }
        return true;
    }

    private sealed record PlanarChamferCorner(Point3d Origin, double Resolution, double Gate, ChamferFacetEdge[] Fan,
        BrepFaceId[] Faces, PlanarCellSupport[] Planes, Vector3d[] Crossings, RoundedVector3d? Mitre);

    private readonly record struct ChamferFacetEdge(BrepVertexId Far, Vector3d Direction, double Length, double Offset,
        BrepFaceId First, BrepFaceId Second, BrepEdgeId Id);
}
