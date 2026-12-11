// Adapts the rectangular-box cases of SolidCore's FilletSession and cylinder_fillet_geom_parts_of. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Specifies the constant radius for one edge of a B-rep snapshot.</summary>
/// <param name="Edge">The edge ID in the input snapshot.</param>
/// <param name="Radius">The finite model-space radius, greater than 1e-12.</param>
public readonly record struct BrepEdgeRound(BrepEdgeId Edge, double Radius);

/// <summary>Represents a constant circular round proved too small to change the part or to build.</summary>
/// <param name="Edge">The edge ID in the input snapshot.</param>
/// <param name="TurnRadians">The least turn of the two material faces' normals in radians.</param>
/// <param name="Tolerance">The greater of the edge and body tolerances in model units.</param>
/// <param name="SmallestRadius">The minimum radius in model units that satisfies both resolution limits.</param>
public readonly record struct BrepRoundTooSmallRefusal(BrepEdgeId Edge, double TurnRadians, double Tolerance, double SmallestRadius);

public static partial class ExactRoundBuilder
{
    /// <summary>Applies a constant-radius round to selected edges of a closed rectangular B-rep.</summary>
    /// <param name="body">The unrounded rectangular solid.</param>
    /// <param name="edges">The edge IDs from this snapshot to round with the common radius.</param>
    /// <param name="radius">The finite model-space radius, greater than 1e-12.</param>
    /// <param name="rounded">The new solid on success. Its topology IDs belong to the new snapshot.</param>
    /// <param name="tolerance">The finite positive distance used to recognize the rectangular supports and join their boundaries.</param>
    /// <returns>False for an empty selection, a nonrectangular body, or a radius that leaves unusable trims.</returns>
    /// <remarks>Mass attributes on surviving faces, straight edges, and vertices are carried to the new solid.</remarks>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An edge ID, the tolerance, or the radius is outside its valid range.</exception>
    public static bool TryRoundEdges(Brep body, ReadOnlySpan<BrepEdgeId> edges, double radius,
        [NotNullWhen(true)] out Brep? rounded, double tolerance = 1e-8)
    {
        ArgumentNullException.ThrowIfNull(body);
        if (!(radius > 1e-12 && double.IsFinite(radius)))
            throw new ArgumentOutOfRangeException(nameof(radius));
        Span<BrepEdgeRound> rounds = edges.Length <= 24 ? stackalloc BrepEdgeRound[edges.Length] : new BrepEdgeRound[edges.Length];
        for (var i = 0; i < edges.Length; i++)
        {
            if ((uint)edges[i].Index >= (uint)body.Edges.Length)
                throw new ArgumentOutOfRangeException(nameof(edges));
            rounds[i] = new(edges[i], radius);
        }
        return TryRoundEdges(body, rounds, out rounded, tolerance);
    }

    /// <summary>Rounds selected edges of a rectangular B-rep with a constant radius specified for each edge.</summary>
    /// <param name="body">The unrounded rectangular solid.</param>
    /// <param name="rounds">The edge IDs and radii. Edges that meet at a corner require identical radii.</param>
    /// <param name="rounded">The new solid on success. Its topology IDs belong to the new snapshot.</param>
    /// <param name="tolerance">The finite positive distance used to recognize the rectangular supports and join their boundaries.</param>
    /// <returns>False when the selection is empty, the body is nonrectangular, the trims have insufficient clearance, or incident edges have different radii.</returns>
    /// <remarks>Mass attributes on surviving faces, straight edges, and vertices are carried to the new solid.</remarks>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentException">One edge is specified with conflicting radii.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An edge ID, the tolerance, or a radius is outside its valid range.</exception>
    public static bool TryRoundEdges(Brep body, ReadOnlySpan<BrepEdgeRound> rounds,
        [NotNullWhen(true)] out Brep? rounded, double tolerance = 1e-8) =>
        TryRoundEdgesCore(body, rounds, out rounded, tolerance, false, out _, default);

    internal static bool TryRoundSelectedBoxEdges(Brep body, ReadOnlySpan<BrepEdgeRound> rounds,
        [NotNullWhen(true)] out Brep? rounded, out BrepRoundTooSmallRefusal? refusal, double tolerance, CancellationToken cancellationToken) =>
        TryRoundEdgesCore(body, rounds, out rounded, tolerance, true, out refusal, cancellationToken);

    private static bool TryRoundEdgesCore(Brep body, ReadOnlySpan<BrepEdgeRound> rounds, [NotNullWhen(true)] out Brep? rounded,
        double tolerance, bool checkResolution, out BrepRoundTooSmallRefusal? refusal, CancellationToken cancellationToken)
    {
        ArgumentNullException.ThrowIfNull(body);
        refusal = null;
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        rounded = null;
        if (rounds.IsEmpty)
            return false;

        var selection = new Dictionary<BrepEdgeId, double>();
        var resolvable = true;
        foreach (var (edge, radius) in rounds)
        {
            if ((uint)edge.Index >= (uint)body.Edges.Length || !(radius > 1e-12 && double.IsFinite(radius)))
                throw new ArgumentOutOfRangeException(nameof(rounds));
            if (!selection.TryAdd(edge, radius) && selection[edge] != radius)
                throw new ArgumentException("Each edge must have one radius.", nameof(rounds));
            resolvable &= radius > tolerance;
        }
        if (!resolvable)
            return false;
        Span<int> vertexMasks = stackalloc int[8];
        Span<BrepFaceId> sideFaces = stackalloc BrepFaceId[6];
        try
        {
            var whole = selection.Count == 12;
            var reference = checkResolution && whole ? new BrepEdgeId(0) : rounds[0].Edge;
            // A mitre uses the same original frame in either selection order.
            if (selection.Count == 11 || selection.Count == 2 && SharesRoundBoxCorner(body, selection.Keys.First(), selection.Keys.Last()))
                reference = selection.Keys.MinBy(edge => edge.Index);
            if (!TryReadRoundBox(body, reference, tolerance, vertexMasks, sideFaces, out var frame, out var size))
                return false;

            var atCorner = new int[8];
            var cornerRadii = new double[8];
            var parallel = true;
            foreach (var (id, radius) in selection)
            {
                var edge = body.GetEdge(id);
                var a = vertexMasks[edge.StartVertex!.Value.Index];
                var b = vertexMasks[edge.EndVertex!.Value.Index];
                if ((cornerRadii[a] != 0 && cornerRadii[a] != radius) || (cornerRadii[b] != 0 && cornerRadii[b] != radius))
                    return false;
                var axis = a ^ b;
                atCorner[a] |= axis;
                atCorner[b] |= axis;
                cornerRadii[a] = cornerRadii[b] = radius;
                parallel &= axis == 4;
            }
            var radiusAtFirstCorner = cornerRadii[0];
            var rod = parallel && selection.Count == 4 && cornerRadii[1] == radiusAtFirstCorner &&
                cornerRadii[2] == radiusAtFirstCorner && cornerRadii[3] == radiusAtFirstCorner &&
                IsSignedCoordinateAxis(frame.XAxis) && IsSignedCoordinateAxis(frame.YAxis) &&
                IsExactFullRoundBoxSpan(body, frame.XAxis, 1, size.X, radiusAtFirstCorner, vertexMasks) &&
                IsExactFullRoundBoxSpan(body, frame.YAxis, 2, size.Y, radiusAtFirstCorner, vertexMasks);
            if (whole && !(Math.Min(size.X, Math.Min(size.Y, size.Z)) - 2 * radiusAtFirstCorner > tolerance) ||
                !whole && parallel && !rod &&
                !(FitsSide(0, 1, size.X) && FitsSide(2, 3, size.X) && FitsSide(0, 2, size.Y) && FitsSide(1, 3, size.Y)))
                return false;

            if (rod && (!(body.Tolerance > 0 && double.IsFinite(body.Tolerance)) ||
                !HasFullRoundSource(body, frame, size, vertexMasks, Math.Min(tolerance, body.Tolerance / 16), cancellationToken,
                    allowRayTraversal: true)))
                return false;

            refusal = checkResolution && (whole || parallel || selection.Count is 2 or 11) ? ReadRoundTooSmallRefusal(body, rounds, cancellationToken) : null;
            if (refusal.HasValue)
                return false;

            Brep result;
            var expectedFaces = rod ? 6 : 6 + selection.Count;
            if (whole)
            {
                result = BrepPrimitives.CreateRoundedBox(frame, size.X, size.Y, size.Z, radiusAtFirstCorner);
                expectedFaces += 8;
            }
            else if (parallel)
            {
                result = BrepPrimitives.CreateParallelBoxRounds(frame, size, cornerRadii.AsSpan(0, 4), tolerance,
                    holdExactContacts: rod);
                if (rod)
                {
                    result = result.WithTolerance(body.Tolerance);
                    if (result.Edges.Length != 12 || result.Vertices.Length != 8 ||
                        !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                        !result.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                        return false;
                }
            }
            else
            {
                expectedFaces += atCorner.Count(axes => axes == 7);
                result = BrepPrimitives.CreateMixedBoxRounds(frame, size, atCorner, cornerRadii, tolerance);
            }
            if (!result.IsManifoldSolid || result.Faces.Length != expectedFaces)
                return false;
            rounded = CopyRoundBoxMassAttributes(body, result, frame, size, sideFaces, tolerance);
            if (checkResolution && parallel && rounds.Length == 1)
                rounded = rounded.RetainSingletonBoxRoundDefinition(body, rounds[0].Edge, tolerance);
            return true;

            bool FitsSide(int a, int b, double length) => length - cornerRadii[a] - cornerRadii[b] > tolerance;
        }
        catch (ArithmeticException)
        {
            return false;
        }
        catch (ArgumentException)
        {
            return false;
        }
    }

    private static bool SharesRoundBoxCorner(Brep body, BrepEdgeId first, BrepEdgeId second)
    {
        var a = body.GetEdge(first);
        var b = body.GetEdge(second);
        return a.StartVertex is { } start && (b.StartVertex == start || b.EndVertex == start) ||
            a.EndVertex is { } end && (b.StartVertex == end || b.EndVertex == end);
    }

    // SolidCore's round_too_small applies before construction. Planar material supports have the
    // same normal turn at all five native stations, with blend eligibility evaluated at .34.
    private static BrepRoundTooSmallRefusal? ReadRoundTooSmallRefusal(Brep source, ReadOnlySpan<BrepEdgeRound> rounds,
        CancellationToken cancellationToken)
    {
        if (!source.IsManifoldSolid || source.GetMaterialCensus() != (1, 0))
            return null;

        foreach (var round in rounds)
            if (TryReadPlanarRoundResolution(source, round, requireTrimProof: false, cancellationToken, out var refusal) &&
                refusal.HasValue)
                return refusal;

        return null;
    }

    private static bool TryReadPlanarRoundResolution(Brep source, BrepEdgeRound round, bool requireTrimProof,
        CancellationToken cancellationToken, out BrepRoundTooSmallRefusal? refusal, bool supportsProvedAffine = false)
    {
        refusal = null;
        cancellationToken.ThrowIfCancellationRequested();
        var (id, radius) = round;
        var creaseDot = Math.Cos(89.5 * (Math.PI / 180));
        var edge = source.GetEdge(id);
        if (edge.Curve is not LineSegment3d || edge.CurveLabel is not null ||
            edge.StartVertex is null || edge.EndVertex is null || edge.StartVertex == edge.EndVertex)
            return false;

        var uses = source.GetRadialEdgeUses(id);
        if (uses.Length != 2 || uses[0].Face == uses[1].Face ||
            !CanReadSupport(uses[0].Face) || !CanReadSupport(uses[1].Face) ||
            !source.TryReadRadialFaceSides(uses[0].Face, uses[1].Face, out var firstSide, out var secondSide, requireMaterial: true) ||
            (uses[0].IsUpper ^ firstSide.IsReversed) == (uses[1].IsUpper ^ secondSide.IsReversed))
            return false;

        BrepEdgeUseBinormal first, second;
        try
        {
            var parameter = edge.Interval.Evaluate(.34);
            if (!source.TryGetEdgeUseBinormal(uses[0], parameter, firstSide, out first) ||
                !source.TryGetEdgeUseBinormal(uses[1], parameter, secondSide, out second))
                return false;
        }
        catch (ArithmeticException)
        {
            return false;
        }

        if (first.Binormal.Dot(second.Binormal) <= 0 &&
            (Math.Abs(first.Binormal.Dot(second.FaceNormal)) < creaseDot ||
             Math.Abs(second.Binormal.Dot(first.FaceNormal)) < creaseDot))
            return false;

        var turn = Math.Atan2(first.FaceNormal.Cross(second.FaceNormal).Length, first.FaceNormal.Dot(second.FaceNormal));
        var halfTurn = turn * .5;
        var reach = 1 / Math.Cos(halfTurn) - 1;
        if (!(turn > Math.PI / 360 && reach > 0 && double.IsFinite(reach)))
            return false;

        var chord = 2 * Math.Sin(halfTurn);
        var narrowest = 8 * source.Tolerance / chord * (1 + 1e-6);
        var zone = Math.Max(edge.Tolerance, source.Tolerance);
        var tooSmall = radius * reach < zone || radius < narrowest;
        if ((tooSmall || requireTrimProof) &&
            (!HasHeldRoundTrim(source, uses[0], id, edge.Interval) || !HasHeldRoundTrim(source, uses[1], id, edge.Interval) ||
             !source.TryBoundEdgeTrimGap(id, zone, out _, cancellationToken)))
            return false;

        if (tooSmall)
            refusal = new(id, turn, zone, Math.Max(zone / reach, narrowest));
        return true;

        bool CanReadSupport(BrepFaceId faceId) => source.GetFace(faceId) is { ProceduralBlend: null } face &&
            (face.Plane is not null || supportsProvedAffine);
    }

    private static bool HasHeldRoundTrim(Brep body, BrepEdgeUseReference use, BrepEdgeId edge, ParameterInterval clock)
    {
        var face = body.GetFace(use.Face);
        var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
        return trim.Edge == edge && trim.ParameterCurve is { } curve &&
            curve.DomainStart == clock.Min && curve.DomainEnd == clock.Max;
    }

    private static bool TryReadRoundBox(Brep body, BrepEdgeId reference, double tolerance, Span<int> masks,
        Span<BrepFaceId> sideFaces, out Frame3d frame, out Vector3d size)
    {
        frame = default;
        size = default;
        if (body.Vertices.Length != 8 || body.Edges.Length != 12 || body.Faces.Length != 6 ||
            body.GetMaterialCensus() != (1, 0) || !body.IsManifoldSolid)
            return false;

        var axis = body.GetEdge(reference);
        if (axis.StartVertex is not { } start || axis.EndVertex is not { } end)
            return false;
        var origin = body.GetVertex(start).Point;
        var z = body.GetVertex(end).Point.OffsetFrom(origin);
        Span<Vector3d> incident = stackalloc Vector3d[2];
        var count = 0;
        for (var i = 0; i < body.Edges.Length; i++)
        {
            if (i == reference.Index)
                continue;
            var edge = body.Edges[i];
            var opposite = edge.StartVertex == start ? edge.EndVertex : edge.EndVertex == start ? edge.StartVertex : null;
            if (opposite is not { } vertex)
                continue;
            if (count == 2)
                return false;
            incident[count++] = body.GetVertex(vertex).Point.OffsetFrom(origin);
        }
        if (count != 2 || !incident[0].TryNormalizeDirection(out var x) || !incident[1].TryNormalizeDirection(out var y) ||
            !z.TryNormalizeDirection(out var direction))
            return false;
        const double angularTolerance = 1e-10;
        if (Math.Abs(x.Dot(y)) > angularTolerance || Math.Abs(x.Dot(direction)) > angularTolerance ||
            Math.Abs(y.Dot(direction)) > angularTolerance)
            return false;
        var length = incident[0].Length;
        var width = incident[1].Length;
        if (x.Cross(y).Dot(direction) < 0)
        {
            (x, y) = (y, x);
            (length, width) = (width, length);
        }
        size = new(length, width, z.Length);
        if (!size.IsFinite || !(Math.Min(size.X, Math.Min(size.Y, size.Z)) > 2 * tolerance) ||
            !Frame3d.TryCreate(origin, x, y, out frame))
            return false;

        var occupied = 0;
        for (var i = 0; i < body.Vertices.Length; i++)
        {
            var local = frame.ToLocal(body.Vertices[i].Point).OffsetFrom(default);
            var mask = 0;
            for (var j = 0; j < 3; j++)
            {
                var coordinate = BoxComponent(local, j);
                if (Math.Abs(coordinate) <= tolerance)
                    continue;
                if (!(Math.Abs(coordinate - BoxComponent(size, j)) <= tolerance))
                    return false;
                mask |= 1 << j;
            }
            if ((occupied & (1 << mask)) != 0)
                return false;
            occupied |= 1 << mask;
            masks[i] = mask;
        }

        Span<int> neighbors = stackalloc int[8];
        neighbors.Clear();
        foreach (var edge in body.Edges)
        {
            if (edge.StartVertex is not { } a || edge.EndVertex is not { } b ||
                !FollowsBoxSegment(edge, body.GetVertex(a).Point, body.GetVertex(b).Point, tolerance))
                return false;
            var lo = Math.Min(masks[a.Index], masks[b.Index]);
            var hi = Math.Max(masks[a.Index], masks[b.Index]);
            if ((lo ^ hi) is not (1 or 2 or 4) || (neighbors[lo] & (1 << hi)) != 0)
                return false;
            neighbors[lo] |= 1 << hi;
        }

        occupied = 0;
        for (var i = 0; i < body.Faces.Length; i++)
        {
            var face = body.Faces[i];
            if (face.Loops.Length != 1)
                return false;
            var loop = body.Loops[face.Loops[0].Index];
            if (loop.TrimCount != 4 || loop.Edges.Length != 4)
                return false;
            var all = 0;
            var common = 7;
            BrepVertexId first = default;
            BrepVertexId last = default;
            var edges = 0;
            foreach (var use in loop.Edges)
            {
                var edge = body.GetEdge(use.Edge);
                var from = edge.StartVertex!.Value;
                var to = edge.EndVertex!.Value;
                if (use.IsReversed)
                    (from, to) = (to, from);
                if (edges == 0)
                    first = from;
                else if (last != from)
                    return false;
                var bit = 1 << use.Edge.Index;
                if ((edges & bit) != 0)
                    return false;
                edges |= bit;
                last = to;
                var a = masks[from.Index];
                var b = masks[to.Index];
                all |= a | b;
                common &= a & b;
            }
            var coordinate = (all ^ common) switch { 6 => 0, 5 => 1, 3 => 2, _ => -1 };
            if (coordinate < 0 || last != first)
                return false;
            var upper = (common >> coordinate) & 1;
            var side = 2 * coordinate + upper;
            if ((occupied & (1 << side)) != 0 ||
                !LiesOnBoxSide(face.Surface, frame, coordinate, upper == 0 ? 0 : BoxComponent(size, coordinate), tolerance))
                return false;
            occupied |= 1 << side;
            sideFaces[side] = new(i);
        }
        return true;
    }

    private static bool FollowsBoxSegment(BrepEdge edge, Point3d start, Point3d end, double tolerance)
    {
        if (edge.Curve is not (Line3d or LineSegment3d or BSplineCurve) || !(edge.Interval.Length > 0) ||
            !(edge.Curve.Evaluate(edge.Interval.Min).OffsetFrom(start).Length <= tolerance &&
              edge.Curve.Evaluate(edge.Interval.Max).OffsetFrom(end).Length <= tolerance))
            return false;
        if (edge.Curve is not BSplineCurve curve)
            return true;
        var chord = end.OffsetFrom(start);
        if (!chord.TryNormalizeDirection(out var direction))
            return false;
        var length = chord.Length;
        var bounded = curve.Extract(edge.Interval);
        var previous = -tolerance;
        foreach (var point in bounded.ControlPoints)
        {
            var delta = point.OffsetFrom(start);
            var along = delta.Dot(direction);
            if (!(along >= previous - tolerance && along <= length + tolerance &&
                delta.Subtract(direction.Scale(along)).Length <= tolerance))
                return false;
            previous = along;
        }
        return true;
    }

    private static bool LiesOnBoxSide(BSplineSurface surface, Frame3d frame, int axis, double coordinate, double tolerance)
    {
        foreach (var point in surface.ControlPoints)
        {
            var value = BoxComponent(frame.ToLocal(point).OffsetFrom(default), axis);
            if (!(Math.Abs(value - coordinate) <= tolerance))
                return false;
        }
        return true;
    }

    private static double BoxComponent(Vector3d value, int axis) => axis == 0 ? value.X : axis == 1 ? value.Y : value.Z;

    private static Brep CopyRoundBoxMassAttributes(Brep source, Brep result, Frame3d frame, Vector3d size,
        ReadOnlySpan<BrepFaceId> sideFaces, double tolerance)
    {
        for (var side = 0; side < sideFaces.Length; side++)
        {
            if (source.GetFace(sideFaces[side]).MassAttribute is not { } attribute)
                continue;
            var axis = side / 2;
            var coordinate = side % 2 == 0 ? 0 : BoxComponent(size, axis);
            for (var i = 0; i < result.Faces.Length; i++)
                if (result.Faces[i].SurfaceLabel is null && LiesOnBoxSide(result.Faces[i].Surface, frame, axis, coordinate, tolerance))
                    result = result.WithFaceMassAttribute(new(i), attribute);
        }
        return CopyRoundEdgeAndVertexMassAttributes(source, result, tolerance);
    }

    private static Brep CopyRoundEdgeAndVertexMassAttributes(Brep source, Brep result, double tolerance)
    {
        foreach (var vertex in source.Vertices)
        {
            if (vertex.MassAttribute is not { } attribute)
                continue;
            for (var i = 0; i < result.Vertices.Length; i++)
                if (result.Vertices[i].Point.OffsetFrom(vertex.Point).Length <= tolerance)
                    result = result.WithVertexMassAttribute(new(i), attribute);
        }
        foreach (var edge in source.Edges)
        {
            if (edge.MassAttribute is not { } attribute)
                continue;
            var start = source.GetVertex(edge.StartVertex!.Value).Point;
            var chord = source.GetVertex(edge.EndVertex!.Value).Point.OffsetFrom(start);
            var length = chord.Length;
            var direction = chord.Divide(length);
            for (var i = 0; i < result.Edges.Length; i++)
            {
                var target = result.Edges[i];
                if (target.Curve is BSplineCurve { Degree: > 1 })
                    continue;
                if (OnSegment(result.GetVertex(target.StartVertex!.Value).Point) && OnSegment(result.GetVertex(target.EndVertex!.Value).Point))
                    result = result.WithEdgeMassAttribute(new(i), attribute);
            }

            bool OnSegment(Point3d point)
            {
                var delta = point.OffsetFrom(start);
                var along = delta.Dot(direction);
                return along >= -tolerance && along <= length + tolerance && delta.Subtract(direction.Scale(along)).Length <= tolerance;
            }
        }
        return result;
    }
}
