// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SmPrimitiveCreation::CreateTaperExtrude and sm_CreateRuledSurfaceFromOffsetCurve, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Chooses the end faces of an open-path B-rep sweep.</summary>
[Flags]
public enum SweepEndCaps
{
    /// <summary>Leave both ends open.</summary>
    None = 0,
    /// <summary>Cap the original profile when it is closed and planar.</summary>
    Start = 1,
    /// <summary>Cap the final profile when it is closed and planar.</summary>
    End = 2,
    /// <summary>Cap both ends when their profiles are closed and planar.</summary>
    Both = Start | End,
}

public static partial class BrepPrimitives
{
    /// <summary>Sweeps a connected spline profile to an offset at a signed height.</summary>
    /// <param name="curves">A connected chain of bounded spline curves, supplied in any order.</param>
    /// <param name="height">The finite, nonzero sweep distance along the reference normal.</param>
    /// <param name="draftDegrees">The draft angle in degrees, strictly between −90 and 90. A positive angle offsets
    /// left of the oriented profile and a negative angle offsets right.</param>
    /// <param name="corner">Use linear extensions, circular fillets, or straight chamfers at outer joints.</param>
    /// <param name="caps">Which closed planar ends to cap.</param>
    /// <param name="normal">A finite nonzero reference normal. Null infers it from the oriented chain, using the
    /// signed Z axis when its inferred Z component has magnitude above 0.98.</param>
    /// <param name="tolerance">The positive model-space tolerance for connections and trimming.</param>
    /// <returns>A B-rep with ruled walls and any caps supported by the profiles.</returns>
    /// <remarks>The profile stays unchanged. The offset distance is the absolute height times the tangent of the
    /// absolute draft angle. Each retained offset segment produces a wall against its source, and a corner
    /// extension or fillet produces a wall to the shared source vertex. A shrinking circle that passes its apex
    /// retains the ruled wall past the apex without an end cap. At the apex itself the end trim is singular.</remarks>
    /// <exception cref="ArgumentException">The profile does not form one chain or the reference normal is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The height, angle, corner, caps, or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The offset changes the side-wall correspondence or the geometry cannot be represented.</exception>
    public static Brep CreateDraftSweep(ReadOnlySpan<BSplineCurve> curves, double height, double draftDegrees,
        CurveOffsetCorner corner = CurveOffsetCorner.LinearExtension, SweepEndCaps caps = SweepEndCaps.Both,
        Vector3d? normal = null, double tolerance = 1e-5) =>
        CreateDraftSweepCore(curves, height, draftDegrees, corner, caps, normal, tolerance, requireProvedMiter: false);

    private static Brep CreateDraftSweepCore(ReadOnlySpan<BSplineCurve> curves, double height, double draftDegrees,
        CurveOffsetCorner corner, SweepEndCaps caps, Vector3d? normal, double tolerance, bool requireProvedMiter)
    {
        if (!double.IsFinite(height) || height == 0)
            throw new ArgumentOutOfRangeException(nameof(height));
        if (!(Math.Abs(draftDegrees) < 90))
            throw new ArgumentOutOfRangeException(nameof(draftDegrees));
        if (corner is not (CurveOffsetCorner.LinearExtension or CurveOffsetCorner.Fillet or CurveOffsetCorner.Chamfer))
            throw new ArgumentOutOfRangeException(nameof(corner));
        if ((caps & ~SweepEndCaps.Both) != 0)
            throw new ArgumentOutOfRangeException(nameof(caps));

        var pieces = SplitSweepCurves(curves, tolerance);
        var chains = CompositeCurve3d.BuildFromCurves(CurveDeduplication.RemoveDuplicates<BSplineCurve>(pieces, tolerance), tolerance);
        if (chains.Length != 1)
            throw new ArgumentException("A draft sweep requires one connected profile chain.", nameof(curves));
        var chain = chains[0];
        var originals = Array.ConvertAll(chain.Segments.ToArray(), segment =>
            segment.Reversed ? ((BSplineCurve)segment.Curve).Reverse() : (BSplineCurve)segment.Curve);
        var polygon = chain.IsClosed && corner is (CurveOffsetCorner.LinearExtension or CurveOffsetCorner.Fillet)
            ? ReadConcaveOrthogonalDraftLoop(originals)
            : null;
        var axis = default(Vector3d);
        if (normal is { } supplied && !supplied.TryNormalizeDirection(out axis))
            throw new ArgumentException("A finite nonzero reference normal is required.", nameof(normal));
        if (normal.HasValue && polygon is not null && axis != polygon.Normal && axis != polygon.Normal.Scale(-1))
            polygon = null;
        var inferred = polygon?.Normal ?? InferProfileTurnNormal(originals, chain.IsClosed);
        if (normal.HasValue)
        {
            if (inferred.Dot(axis) < 0)
            {
                Array.Reverse(originals);
                for (var i = 0; i < originals.Length; i++)
                    originals[i] = originals[i].Reverse();
                if (polygon is not null)
                    polygon = ReadConcaveOrthogonalDraftLoop(originals);
            }
        }
        else if (!inferred.TryNormalizeDirection(out axis))
            throw new ArgumentException("Supply a reference normal for a profile without a defined plane orientation.", nameof(normal));
        else if (Math.Abs(axis.Z) > .98)
            axis = new(0, 0, Math.Sign(axis.Z));

        var movement = axis.Scale(height);
        var distance = Math.Abs(height) * Math.Tan(Math.Abs(draftDegrees) * (Math.PI / 180));
        if (!double.IsFinite(distance))
            throw new ArithmeticException("The draft offset exceeds the finite coordinate range.");
        var side = draftDegrees < 0 ? CurveOffsetSide.Right : CurveOffsetSide.Left;
        var circularEnd = chain.IsClosed && originals.Length == 1
            ? CreateCircularDraftEnd(originals[0], axis, side, distance, tolerance / 1000)
            : null;
        var continued = corner == CurveOffsetCorner.LinearExtension && polygon is not null && axis == polygon.Normal &&
            (distance > 0 || requireProvedMiter)
                ? ReadOrthogonalDraftMiter(polygon, height, draftDegrees < 0 ? -distance : distance, tolerance)
                : null;
        if (requireProvedMiter && continued is null)
            throw new NotSupportedException("The continued draft walls cannot be proved to retain one outline throughout the height.");
        CompositeOffsetPiece[] offsets;
        if (continued is not null)
            offsets = continued.Select(SectionOffset).ToArray();
        else if (distance == 0)
            offsets = originals.Select(SectionOffset).ToArray();
        else if (circularEnd is { } circular)
            offsets = [SectionOffset(circular.Curve, 0)];
        else
        {
            var composite = new CompositeCurve3d(Array.ConvertAll(originals, static curve => new CompositeCurveSegment(curve)), chain.IsClosed);
            offsets = CompositeCurve3d.CreateTrimmedOffsets([new(composite, side)], axis, distance, corner, tolerance);
        }
        var segmentUses = new int[originals.Length];
        foreach (var offset in offsets)
            if (offset.Provenance.Kind == CurveOffsetPieceKind.Segment)
                segmentUses[offset.Provenance.Source.SegmentIndex]++;
        if (segmentUses.Any(count => count != 1))
        {
            if (chain.IsClosed && caps == SweepEndCaps.Both && corner == CurveOffsetCorner.LinearExtension &&
                side == CurveOffsetSide.Left && TryFindDraftWallMeeting(originals, axis, height, distance, tolerance, out var contact))
                throw new ExtrusionCornerException(ExtrusionCornerRefusal.WallCloses, contact, closesAcrossProfile: true);
            throw new ArithmeticException("The draft offset requires side-wall intersection and merging.");
        }

        var boundary = new SolidBoundary();
        var baseVertices = new List<(Point3d Point, BrepVertexId Id)>();
        var endVertices = new List<(Point3d Point, BrepVertexId Id)>();
        var start = Array.ConvertAll(originals, curve => AddSection(curve, baseVertices));
        var far = new DraftSection[offsets.Length];
        var rails = new Dictionary<(BrepVertexId Start, BrepVertexId End), int>();
        for (var i = 0; i < offsets.Length; i++)
        {
            var offset = offsets[i];
            var source = start[offset.Provenance.Source.SegmentIndex];
            var cornerPiece = offset.Provenance.Kind != CurveOffsetPieceKind.Segment;
            var fitted = FitDraftOffset(offset, source.Curve, cornerPiece, tolerance);
            far[i] = AddSection(MapProfile(fitted, point => point.Along(movement, 1)), endVertices);
            if (cornerPiece)
            {
                var pivot = baseVertices.First(vertex => vertex.Id == source.End).Point;
                source = new(new BSplineCurve(1, [pivot, pivot], [0, 0, 1, 1]), source.End, source.End, null);
            }
            CountRail(source.Start, far[i].Start);
            CountRail(source.End, far[i].End);
            AddDraftWall(boundary, source, far[i], reverse: height > 0);
        }
        if (rails.Values.Count(count => count == 1) != (chain.IsClosed ? 0 : 2) || rails.Values.Any(count => count > 2))
            throw new ArithmeticException("The draft side-wall intersections could not be resolved.");

        if (chain.IsClosed && caps.HasFlag(SweepEndCaps.Start))
            AddDraftCap(boundary, start, movement.Scale(-1), tolerance);
        if (chain.IsClosed && caps.HasFlag(SweepEndCaps.End) && circularEnd is not { Radius: <= 0 })
            AddDraftCap(boundary, far, movement, tolerance);
        var result = boundary.BuildSweep();
        if (continued is not null && ((caps == SweepEndCaps.Both && !result.IsManifoldSolid) || result.CheckTopology().Length != 0))
            throw new ArithmeticException("The continued draft walls did not sew with the proved outline.");
        return result;

        CompositeOffsetPiece SectionOffset(BSplineCurve curve, int index) =>
            new(curve, new(0, side, CurveOffsetPieceKind.Segment, new(index, new(0, 1), false)));

        void CountRail(BrepVertexId first, BrepVertexId last) => rails[(first, last)] = rails.GetValueOrDefault((first, last)) + 1;

        DraftSection AddSection(BSplineCurve curve, List<(Point3d Point, BrepVertexId Id)> vertices)
        {
            curve = curve.Reparameterize(new(0, 1));
            var points = curve.ControlPoints.ToArray();
            var first = Weld(points[0], vertices);
            var last = Weld(points[^1], vertices);
            points[0] = first.Point;
            points[^1] = last.Point;
            var spline = new BSplineCurve(curve.Degree, points, curve.Knots, curve.Weights);
            var edge = spline.ControlPoints.IndexOfAnyExcept(first.Point) < 0
                ? (BrepEdgeId?)null : boundary.AddSplineEdge(spline, first.Id, last.Id);
            return new(spline, first.Id, last.Id, edge);
        }

        (Point3d Point, BrepVertexId Id) Weld(Point3d point, List<(Point3d Point, BrepVertexId Id)> vertices)
        {
            foreach (var vertex in vertices)
                if (point.OffsetFrom(vertex.Point).Length <= tolerance)
                    return vertex;
            var added = (point, boundary.AddVertex(point));
            vertices.Add(added);
            return added;
        }
    }

    private static Vector3d InferProfileTurnNormal(BSplineCurve[] curves, bool closed)
    {
        var chords = new List<Vector3d>();
        var scale = 0d;
        foreach (var curve in curves)
        {
            var start = curve.ControlPoints[0];
            var intervals = curve.ControlPoints.Length == 2 ? 1 : 5;
            for (var i = 1; i <= intervals; i++)
            {
                var end = curve.Evaluate((double)i / intervals);
                var chord = end.OffsetFrom(start);
                scale = Math.Max(scale, chord.MaximumMagnitude);
                chords.Add(chord);
                start = end;
            }
        }
        if (!(scale > 0 && double.IsFinite(scale)))
            return default;

        var sum = default(Vector3d);
        var previous = (closed ? chords[^1] : chords[0]).Divide(scale);
        for (var i = closed ? 0 : 1; i < chords.Count; i++)
        {
            var current = chords[i].Divide(scale);
            sum = sum.Add(previous.Cross(current));
            previous = current;
        }
        return sum.TryNormalizeDirection(out var normal) ? normal : default;
    }

    private static (BSplineCurve Curve, double Radius)? CreateCircularDraftEnd(BSplineCurve source, Vector3d axis,
        CurveOffsetSide side, double distance, double tolerance)
    {
        if (!source.TryReadOffsetCircle(tolerance, out var circle, out var sweep) || sweep != Math.Tau ||
            circle.Frame.ZAxis.Cross(axis).Length > SolidEffectiveZero)
            return null;

        var signedDistance = side == CurveOffsetSide.Right ? distance : -distance;
        var radius = circle.Radius + Math.CopySign(1, circle.Frame.ZAxis.Dot(axis)) * signedDistance;
        if (Math.Abs(radius) <= tolerance)
            radius = 0;
        return (MapProfile(source, point => circle.Center.Along(point.OffsetFrom(circle.Center), radius / circle.Radius)), radius);
    }

    private static BSplineCurve FitDraftOffset(CompositeOffsetPiece offset, BSplineCurve source, bool corner, double tolerance)
    {
        if (offset.Curve is BSplineCurve exact)
            return exact;
        if (!corner && source.TryReadOffsetLine(tolerance, out _))
            return ProfileLine(offset.Curve.Evaluate(offset.Curve.DomainStart), offset.Curve.Evaluate(offset.Curve.DomainEnd));

        var fitTolerance = tolerance / 1000;
        var fit = offset.ApproximateAsSpline(fitTolerance);
        if (fit.MaximumSampledDeviation > fitTolerance)
            throw new ArithmeticException("The draft offset could not be fitted within the requested tolerance.");
        var spline = fit.Curve;
        foreach (var knot in fit.Curve.Knots[(fit.Curve.Degree + 1)..fit.Curve.ControlPoints.Length])
        {
            if (knot <= spline.DomainStart || knot >= spline.DomainEnd)
                continue;
            var first = spline.Knots.IndexOf(knot);
            if (spline.Knots[first + spline.Degree] != knot)
                continue;
            var (joined, removed) = spline.RemoveKnot(knot, fitTolerance);
            if (removed == 0)
                throw new ArithmeticException("The fitted draft offset has a positional break.");
            spline = joined;
        }
        return spline;
    }

    private static void AddDraftWall(SolidBoundary boundary, DraftSection start, DraftSection end, bool reverse)
    {
        var compatible = BSplineCurve.MakeCompatible([start.Curve, end.Curve], knotTolerance: 0);
        var first = compatible[0];
        var last = compatible[1];
        var surface = CreateRuledSectionBand(first, last);
        Point3d a = new(0, 0, 0), b = new(1, 0, 0), c = new(1, 1, 0), d = new(0, 1, 0);
        if (reverse)
        {
            (a, b, c, d) = (SwapCoordinates(a), SwapCoordinates(b), SwapCoordinates(c), SwapCoordinates(d));
            surface = surface.SwapUV();
        }
        BrepTrim[] trims =
        [
            Rail(start.Start, end.Start, a, b, 0, reverse),
            new(end.Edge, end.Edge is null ? end.Start : null, reverse, new LineSegment3d(b, c)),
            Rail(start.End, end.End, d, c, first.ControlPoints.Length - 1, !reverse),
            new(start.Edge, start.Edge is null ? start.Start : null, !reverse, new LineSegment3d(a, d)),
        ];
        if (reverse)
            Array.Reverse(trims);
        boundary.AddTrimmedFace(surface, trims);

        BrepTrim Rail(BrepVertexId from, BrepVertexId to, Point3d uvFrom, Point3d uvTo, int index, bool reversed)
        {
            var edge = boundary.LineUse(from, to, uvFrom, uvTo);
            // Invert the degree-one rational wall parameter so the trim follows the affine spatial edge.
            ICurve3d trim = first.Weights.IsEmpty || first.Weights[index] == last.Weights[index]
                ? edge.ParameterCurve
                : new BSplineCurve(1, [uvFrom, uvTo], [0, 0, 1, 1], [last.Weights[index], first.Weights[index]]);
            return new(edge.Edge, null, reversed, trim);
        }
    }

    private static void AddDraftCap(SolidBoundary boundary, DraftSection[] sections, Vector3d outward, double tolerance)
    {
        var spline = Array.ConvertAll(sections, static section => section.Curve);
        if (!CurveLoops.TryOrder(spline, out var ordering, tolerance) || ordering.CurveCounts.Length != 1)
            return;
        var plane = ordering.Plane;
        var reverse = plane.Normal.Dot(outward) < 0;
        var normal = reverse ? plane.Normal.Scale(-1) : plane.Normal;
        var chart = Frame3d.FromPlane(normal, 0).Translate(plane.Origin.OffsetFrom(default));
        var bounds = Bounds2d.Empty;
        var loop = new BrepEdgeUse[sections.Length];
        for (var i = 0; i < loop.Length; i++)
        {
            var use = ordering.Curves[i];
            var section = sections[use.CurveIndex];
            var trim = ProjectCurve(section.Curve, chart);
            foreach (var point in trim.ControlPoints)
                bounds = bounds.Include(new Point2d(point.X, point.Y));
            loop[i] = new(section.Edge!.Value, use.Reversed, trim);
        }
        for (var i = 0; i < loop.Length; i++)
        {
            var current = loop[i];
            var following = loop[(i + 1) % loop.Length];
            var end = current.IsReversed ? boundary.Start(current.Edge) : boundary.End(current.Edge);
            var start = following.IsReversed ? boundary.End(following.Edge) : boundary.Start(following.Edge);
            if (end != start)
                return;
        }
        if (reverse)
            ReverseLoop(loop);
        boundary.AddFace(CreatePlane(chart, bounds), loop);
    }

    private readonly record struct DraftSection(BSplineCurve Curve, BrepVertexId Start, BrepVertexId End, BrepEdgeId? Edge);
}
