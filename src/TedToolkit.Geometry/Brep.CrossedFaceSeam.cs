// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts seam contact subdivision and insertion in topology/face/p4.rs and p1.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Splits a face into two faces along a periodic seam crossing its boundary loops.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="axis">The periodic UV coordinate that wraps at the seam.</param>
    /// <param name="body">The split body on success, or this snapshot.</param>
    /// <param name="newFace">The second face on success, or null.</param>
    /// <param name="cancellationToken">Cancels contact detection and topology editing.</param>
    /// <returns>Whether a shared seam was inserted and the face split in two.</returns>
    /// <remarks>Contacts can occur inside edges or at vertices with opposite UV representatives. UV trims may jump across the seam or use
    /// continuous lifted coordinates, in which case the spatial edges identify the seam contacts.
    /// Boundary subdivision updates all incident faces. Seam edges span retained material between boundary crossings.
    /// A crossed hole contributes to the outer boundaries of the two new patches. Each uncut inner loop remains on its own side.
    /// The source body is returned when the contacts cannot be joined into two valid face boundaries.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face or axis is invalid.</exception>
    /// <exception cref="ArithmeticException">The trims or support cannot be resolved in double precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TrySplitFaceAtPeriodicSeam(BrepFaceId face, SurfaceParameterAxis axis, out Brep body, out BrepFaceId? newFace,
        CancellationToken cancellationToken = default)
    {
        if (TryPartitionFaceAtPeriodicSeam(face, axis, out var result, out var added, cancellationToken) && added.Length == 1)
        {
            body = result;
            newFace = added[0];
            return true;
        }
        body = this;
        newFace = null;
        return false;
    }

    /// <summary>Partitions a face into all connected patches cut by the selected periodic seam.</summary>
    /// <param name="face">The face ID in this snapshot. One patch retains this ID.</param>
    /// <param name="axis">The periodic coordinate held constant on the seam.</param>
    /// <param name="body">The partitioned body on success, or this snapshot.</param>
    /// <param name="newFaces">The additional face IDs in the result on success, or an empty array.</param>
    /// <param name="cancellationToken">Cancels contact detection and topology editing.</param>
    /// <returns>Whether the cut formed at least two patches.</returns>
    /// <remarks>The result inserts shared edges over retained seam intervals and reuses existing boundary vertices and certified seam edges.
    /// Crossed inner loops contribute to the patch boundaries. Uncut inner loops follow their containing patch.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face or axis is invalid.</exception>
    /// <exception cref="ArithmeticException">The trims or support cannot be resolved in double precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryPartitionFaceAtPeriodicSeam(BrepFaceId face, SurfaceParameterAxis axis, out Brep body, out BrepFaceId[] newFaces,
        CancellationToken cancellationToken = default) =>
        TryPartitionFaceAtPeriodicSeam(face, axis, deferTransverseSeam: false, out body, out newFaces, cancellationToken);

    private bool TryPartitionFaceAtPeriodicSeam(BrepFaceId face, SurfaceParameterAxis axis, bool deferTransverseSeam,
        out Brep body, out BrepFaceId[] newFaces, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var source = RequireFaceForQuery(face);
        if (axis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V))
            throw new ArgumentOutOfRangeException(nameof(axis));
        body = this;
        newFaces = [];
        var surface = source.Surface;
        if (source.Loops.IsEmpty || !surface.IsPeriodic(axis) || !surface.IsClosed(axis, distanceTolerance: Tolerance))
            return false;

        if (!TryCutPeriodicSeam(face, axis, deferTransverseSeam, coincident: null, out var result, out var added, cancellationToken))
        {
            if (!TryPlaceCoincidentSeamEdges(face, source, axis, deferTransverseSeam, out var placed,
                    out var coincident, cancellationToken) ||
                !placed.TryCutPeriodicSeam(face, axis, deferTransverseSeam, coincident, out result, out added, cancellationToken))
                return false;
        }
        body = result;
        newFaces = added;
        return true;
    }

    private bool TryCutPeriodicSeam(BrepFaceId face, SurfaceParameterAxis axis, bool deferTransverseSeam,
        Dictionary<BrepEdgeId, ParameterInterval>? coincident, out Brep body, out BrepFaceId[] newFaces,
        CancellationToken cancellationToken)
    {
        body = this;
        newFaces = [];
        var source = GetFace(face);
        var surface = source.Surface;
        var domain = surface.ActiveSurfaceBounds;
        var crossings = new List<FaceSeamCrossing>();
        if (!TryReadAuthoredSeamCrossings(source, axis, domain, crossings, deferTransverseSeam, coincident,
                out var hasLiftedTrim, cancellationToken))
            return false;
        var wrapLiftedTrims = hasLiftedTrim && (crossings.Count == 0 || coincident is not null);
        if (wrapLiftedTrims && !TryReadLiftedSeamCrossings(face, axis, source, domain, crossings, deferTransverseSeam,
                coincident, cancellationToken))
            return false;
        if (crossings.Count < 2 || crossings.GroupBy(crossing => crossing.LoopIndex).Any(group => group.Count() % 2 != 0))
            return false;

        crossings.Sort(static (a, b) => a.Along.CompareTo(b.Along));
        if (crossings[0].LoopIndex != 0 || crossings[^1].LoopIndex != 0)
            return false;
        var resolution = FaceUvRegion.ReadResolution(domain);
        var vertices = new List<BrepVertex>(_vertices);
        var seamVertices = new BrepVertexId[crossings.Count];
        var assigned = new HashSet<BrepVertexId>();
        var cuts = new Dictionary<BrepEdgeId, List<(double Parameter, BrepVertexId Vertex)>>();
        for (var i = 0; i < crossings.Count; i++)
        {
            var crossing = crossings[i];
            if (i > 0 && crossing.Along - crossings[i - 1].Along <= resolution * 8)
                return false;
            if (crossing.Vertex is { } existing)
            {
                if (!assigned.Add(existing))
                    return false;
                seamVertices[i] = existing;
                continue;
            }
            var vertex = new BrepVertexId(vertices.Count);
            vertices.Add(new(crossing.Point));
            seamVertices[i] = vertex;
            if (!cuts.TryGetValue(crossing.Edge, out var sites))
                cuts.Add(crossing.Edge, sites = []);
            sites.Add((crossing.Parameter, vertex));
        }
        foreach (var sites in cuts.Values)
        {
            sites.Sort(static (a, b) => a.Parameter.CompareTo(b.Parameter));
            for (var i = 1; i < sites.Count; i++)
                if (sites[i - 1].Parameter == sites[i].Parameter)
                    return false;
        }

        if (!TryAlignLiftedTrimCuts(source, crossings, resolution, out var aligned, cancellationToken))
            return false;
        var (split, pieces) = aligned.ApplyBoundarySplits(vertices.ToArray(), cuts, cancellationToken, preserveMatchedTrimParameters: true);
        if (!split.TryAssembleSeamSplit(face, axis, domain, crossings, seamVertices, wrapLiftedTrims, deferTransverseSeam, coincident,
                out var result, out var added, cancellationToken))
            return false;
        if (pieces.Count != 0)
        {
            var affectedEdges = pieces.Values.SelectMany(ids => ids).Concat(
                Enumerable.Range(split.Edges.Length, result.Edges.Length - split.Edges.Length).Select(i => new BrepEdgeId(i)));
            if (!result.TryMeasureBoundarySplitJunctions(_vertices.Length, affectedEdges, out var measured, cancellationToken))
                return false;
            result = measured;
        }
        body = result;
        newFaces = added;
        return true;
    }

    private bool TryMeasureBoundarySplitJunctions(int firstNewVertex, IEnumerable<BrepEdgeId> affectedEdges, out Brep body,
        CancellationToken cancellationToken)
    {
        body = this;
        var vertices = (BrepVertex[])_vertices.Clone();
        foreach (var id in affectedEdges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(id);
            var startIsNew = edge.StartVertex is { } start && start.Index >= firstNewVertex;
            var endIsNew = edge.EndVertex is { } end && end.Index >= firstNewVertex;
            foreach (var use in GetRadialEdgeUses(id))
            {
                if (startIsNew && !Measure(use, atEnd: use.IsUpper) ||
                    endIsNew && !Measure(use, atEnd: !use.IsUpper))
                    return false;
            }

            bool Measure(BrepEdgeUseReference use, bool atEnd)
            {
                if (GetEdgeUseVertexGap(use, atEnd) is not { } sample)
                    return false;
                var gap = Math.Max(sample.EdgeDistance, sample.FaceFoot?.Distance ?? 0);
                var limit = Math.Max(Tolerance, edge.Tolerance);
                if (!double.IsFinite(gap) || gap > limit)
                    return false;
                if (gap > vertices[sample.Vertex.Index].Tolerance / 2)
                {
                    // Re-evaluating an incident support after a chart change can round
                    // differently. Allow coordinate roundoff within the split tolerance.
                    var roundoff = 8 * (double.BitIncrement(1d) - 1) * sample.VertexPoint.MaximumMagnitude;
                    var zone = double.BitIncrement(2 * Math.Min(limit, gap + roundoff));
                    if (!double.IsFinite(zone))
                        return false;
                    vertices[sample.Vertex.Index] = vertices[sample.Vertex.Index] with { Tolerance = zone };
                }
                return true;
            }
        }
        body = new(vertices, _edges, _loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
        return true;
    }

    private bool TryReadAuthoredSeamCrossings(BrepFace source, SurfaceParameterAxis axis, Bounds2d domain,
        List<FaceSeamCrossing> crossings, bool deferTransverseSeam, Dictionary<BrepEdgeId, ParameterInterval>? coincident,
        out bool hasLiftedTrim, CancellationToken cancellationToken)
    {
        var alongU = axis == SurfaceParameterAxis.U;
        var wrap = alongU ? domain.U : domain.V;
        var vary = alongU ? domain.V : domain.U;
        var surface = source.Surface;
        var resolution = FaceUvRegion.ReadResolution(domain);
        hasLiftedTrim = false;
        for (var loopIndex = 0; loopIndex < source.Loops.Length; loopIndex++)
        {
            var loop = GetLoop(source.Loops[loopIndex]);
            for (var i = 0; i < loop.TrimCount; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var trim = loop.GetTrim(i);
                var uv = trim.ParameterCurve;
                var spline = BrepCurveGeometry.ToBoundedSpline(uv, new(uv.DomainStart, uv.DomainEnd), resolution);
                foreach (var control in spline.ControlPoints)
                    hasLiftedTrim |= !wrap.Contains(alongU ? control.X : control.Y, resolution * 8);
                var previous = spline.DomainStart;
                foreach (var knot in spline.Knots)
                {
                    if (knot <= previous || knot >= spline.DomainEnd)
                        continue;
                    previous = knot;
                    if (!spline.HasPointQueryBreak(knot))
                        continue;
                    var left = spline.Evaluate(knot, SplineKnotSide.Left);
                    var right = spline.Evaluate(knot, SplineKnotSide.Right);
                    var leftAxis = alongU ? left.X : left.Y;
                    var rightAxis = alongU ? right.X : right.Y;
                    var leftAlong = alongU ? left.Y : left.X;
                    var rightAlong = alongU ? right.Y : right.X;
                    var along = deferTransverseSeam ? leftAlong : vary.Clamp(leftAlong);
                    if (trim.Edge is not { } edgeId ||
                        !(SameParameter(leftAxis, wrap.Min) && SameParameter(rightAxis, wrap.Max) ||
                          SameParameter(leftAxis, wrap.Max) && SameParameter(rightAxis, wrap.Min)) ||
                        !SameParameter(leftAlong, along) || !SameParameter(rightAlong, along))
                        return false;

                    var edge = GetEdge(edgeId);
                    var parameter = edge.Interval.HasSameBounds(spline.DomainStart, spline.DomainEnd) ? knot :
                        edge.Interval.Evaluate((knot - spline.DomainStart) / (spline.DomainEnd - spline.DomainStart));
                    if (!(edge.Interval.Min < parameter && parameter < edge.Interval.Max))
                        return false;
                    var modeled = deferTransverseSeam ? PeriodicParameterMath.WrapInto(along, vary) : along;
                    var point = alongU ? surface.Evaluate(wrap.Min, modeled) : surface.Evaluate(modeled, wrap.Min);
                    var tolerance = Math.Max(Tolerance, edge.Tolerance);
                    if (edge.Curve.Evaluate(parameter).OffsetFrom(point).Length > tolerance ||
                        edge.Curve.Evaluate(parameter, SplineKnotSide.Left).OffsetFrom(point).Length > tolerance)
                        return false;
                    crossings.Add(new(edgeId, parameter, along, point, loopIndex));
                }
            }
        }
        return TryReadSeamVertices(source, axis, domain, crossings, lifted: false, deferTransverseSeam, cancellationToken,
            hasLiftedTrim ? coincident : null);

        bool SameParameter(double a, double b) => Math.Abs(a - b) <= resolution * 8;
    }

    private bool IsInnerLoopStrictlyInRegion(BrepLoop loop, BSplineSurface surface, FaceUvRegion region, CancellationToken cancellationToken,
        SurfaceParameterAxis? liftedAxis = null)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (loop.Vertex is { } id)
        {
            var vertex = GetVertex(id);
            if (!surface.TryDropPoint(vertex.Point, out var point, mode: SurfacePointDropMode.OnSurface,
                    distanceTolerance: Math.Max(Tolerance, vertex.Tolerance)) || point.HasMultipleSolutions)
                return false;
            var uv = point.Parameters;
            if (liftedAxis is { } axis)
            {
                var alongU = axis == SurfaceParameterAxis.U;
                var active = surface.ActiveSurfaceBounds;
                var period = alongU ? active.U.Length : active.V.Length;
                var coordinate = alongU ? uv.X : uv.Y;
                var center = alongU ? region.Domain.U.Midpoint : region.Domain.V.Midpoint;
                var lifted = Math.FusedMultiplyAdd(Math.Round((center - coordinate) / period), period, coordinate);
                uv = alongU ? new(lifted, uv.Y) : new(uv.X, lifted);
            }
            return region.IsInterior(uv);
        }
        if (ReadLoopOrientation(loop, region.Resolution, cancellationToken, requireConnected: true, out var bounds) !=
                BrepLoopOrientation.Clockwise ||
            !region.Domain.Contains(bounds.Min, region.Resolution) || !region.Domain.Contains(bounds.Max, region.Resolution))
            return false;
        for (var i = 0; i < loop.TrimCount; i++)
        {
            var curve = loop.GetTrim(i).ParameterCurve;
            var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            var spline = BrepCurveGeometry.ToBoundedSpline(curve, range, region.Resolution);
            if (region.FindCurveCuts(spline, out _, cancellationToken).Length != 2 ||
                !IsInterior(spline.Evaluate(spline.DomainStart)) ||
                !IsInterior(spline.Evaluate(double.Lerp(spline.DomainStart, spline.DomainEnd, .5))) ||
                !IsInterior(spline.Evaluate(spline.DomainEnd, SplineKnotSide.Left)))
                return false;
        }
        return true;

        bool IsInterior(Point3d point) => region.IsInterior(new(point.X, point.Y));
    }

    private int FindUniqueTrimStartingAt(BrepLoop loop, BrepVertexId vertex)
    {
        var index = -1;
        for (var i = 0; i < loop.TrimCount; i++)
        {
            var trim = loop.GetTrim(i);
            var from = trim.SingularVertex;
            if (trim.Edge is { } edgeId)
            {
                var edge = GetEdge(edgeId);
                from = trim.IsReversed ? edge.EndVertex : edge.StartVertex;
            }
            if (from != vertex)
                continue;
            if (index >= 0)
                return -1;
            index = i;
        }
        return index;
    }
}
