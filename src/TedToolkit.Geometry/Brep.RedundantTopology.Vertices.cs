// Adapts the two-edge check and the joined line coverage in SolidCore's topology/vertex.rs and topology/brep/p5.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private RedundantTopologyEdit? TryRemoveVertexLoop(BrepVertexId vertex)
    {
        BrepFace[]? faces = null;
        var changed = new HashSet<BrepFaceId>();
        for (var i = 0; i < _faces.Length; i++)
        {
            var face = _faces[i];
            if (!face.Loops.ToArray().Any(loop => GetLoop(loop).Vertex == vertex))
                continue;
            var remaining = face.Loops.ToArray().Where(loop => GetLoop(loop).Vertex != vertex).ToArray();
            if (remaining.Length == 0)
                return null;
            faces ??= (BrepFace[])_faces.Clone();
            faces[i] = face.WithLoops(remaining);
            changed.Add(new(i));
        }
        return faces is null ? null : CompactRedundantEdit(_edges, _loops, faces, null, changed, []);
    }

    private RedundantTopologyEdit? TryJoinAtVertex(BrepVertexId vertex, HashSet<BrepEdgeId> retainedEdges,
        bool joinPlanarSplineEdges, CancellationToken cancellationToken, bool reuseSplitTrims = false,
        bool joinSharedCylinderRim = false, BrepFaceId? joinSharedSplineRim = null, BrepFaceId? joinSharedConicalRim = null)
    {
        if (_vertices[vertex.Index].MassAttribute.HasValue)
            return null;
        Span<BrepEdgeId> incident = stackalloc BrepEdgeId[2];
        var count = 0;
        for (var i = 0; i < _edges.Length; i++)
        {
            var entity = _edges[i];
            if (entity.StartVertex != vertex && entity.EndVertex != vertex)
                continue;
            var id = new BrepEdgeId(i);
            if (count == incident.Length || retainedEdges.Contains(id) || entity.StartVertex == entity.EndVertex)
                return null;
            incident[count++] = id;
        }
        if (count != 2)
            return null;
        var (first, second) = (incident[0], incident[1]);
        var radialFirst = GetRadialEdgeUses(first);
        var radialSecond = GetRadialEdgeUses(second);
        if (radialFirst.IsEmpty || radialFirst.Length != radialSecond.Length)
            return null;
        foreach (var shell in _shells)
            if (shell.Vertex == vertex || shell.WireEdges.Contains(first) || shell.WireEdges.Contains(second))
                return null;

        try
        {
            var a = GetEdge(first);
            var b = GetEdge(second);
            // The shorter edge is squeezed into its far vertex after its curve is joined to the survivor.
            var firstLength = a.Curve.ApproximateLength(5, a.Interval);
            var secondLength = b.Curve.ApproximateLength(5, b.Interval);
            if (secondLength - firstLength > 1e-12 * Math.Max(firstLength, secondLength))
            {
                (first, second) = (second, first);
                (a, b) = (b, a);
            }
            var ordinary = joinSharedSplineRim is null && joinSharedConicalRim is null
                ? ReadJoinedEdge(vertex, a, b, joinPlanarSplineEdges, reuseSplitTrims) : null;
            if ((ordinary ?? ReadJoinedIsoEdge(vertex, first, second, joinSharedCylinderRim, joinSharedSplineRim,
                    joinSharedConicalRim)) is not { } edge)
                return null;
            var loops = _loops.ToList();
            var faces = (BrepFace[])_faces.Clone();
            var edited = new HashSet<BrepFaceId>();
            var joined = 0;
            for (var faceIndex = 0; faceIndex < faces.Length; faceIndex++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var face = _faces[faceIndex];
                BrepLoopId[]? loopIds = null;
                for (var loopIndex = 0; loopIndex < face.Loops.Length; loopIndex++)
                {
                    var loop = GetLoop(face.Loops[loopIndex]);
                    if (loop.Vertex == vertex)
                        return null;
                    if (!loop.Edges.ToArray().Any(use => use.Edge == first || use.Edge == second))
                        continue;
                    if (JoinLoopTrims(loop, face, vertex, first, second, edge, reuseSplitTrims: reuseSplitTrims,
                            allowSplineRim: joinSharedSplineRim?.Index == faceIndex,
                            allowConicalRim: joinSharedConicalRim?.Index == faceIndex) is not { } replacement)
                        return null;
                    joined += loop.TrimCount - replacement.TrimCount;
                    loopIds ??= face.Loops.ToArray();
                    loopIds[loopIndex] = new(loops.Count);
                    loops.Add(replacement);
                }
                if (loopIds is not null)
                {
                    faces[faceIndex] = face.WithLoops(loopIds);
                    edited.Add(new(faceIndex));
                }
            }
            if (joined != radialFirst.Length)
                return null;
            var edges = (BrepEdge[])_edges.Clone();
            edges[first.Index] = edge;
            var far = b.StartVertex == vertex ? b.EndVertex!.Value : b.StartVertex!.Value;
            return CompactRedundantEdit(edges, loops, faces, null, edited, [first, second]) with
            {
                MergeEdges = (second, first),
                MergeVertices = (vertex, far),
            };
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private BrepEdge? ReadJoinedEdge(BrepVertexId joint, BrepEdge a, BrepEdge b, bool joinPlanarSplineEdges, bool reuseSplitTrims)
    {
        if (a.MassAttribute != b.MassAttribute || a.StartVertex is not { } a0 || a.EndVertex is not { } a1 ||
            b.StartVertex is not { } b0 || b.EndVertex is not { } b1)
            return null;
        var otherB = b0 == joint ? b1 : b0;
        var (start, end) = a0 == joint ? (otherB, a1) : (a0, otherB);
        if (start == end)
            return null;
        var edgeTolerance = Math.Max(a.Tolerance, b.Tolerance);
        var affineA = IsAffineBooleanEdge(a.Curve);
        var affineB = IsAffineBooleanEdge(b.Curve);
        if (!affineA || !affineB)
        {
            if ((Equals(a.Curve, b.Curve) || reuseSplitTrims && SameSplitSpline(a.Curve, b.Curve)) && Equals(a.CurveLabel, b.CurveLabel))
            {
                if (a1 == joint && b0 == joint && a.Interval.Max == b.Interval.Min && TangentsContinue(a, b))
                    return a with { EndVertex = end, Interval = new(a.Interval.Min, b.Interval.Max), Tolerance = edgeTolerance };
                if (a0 == joint && b1 == joint && b.Interval.Max == a.Interval.Min && TangentsContinue(b, a))
                    return a with { StartVertex = start, Interval = new(b.Interval.Min, a.Interval.Max), Tolerance = edgeTolerance };
            }
            return joinPlanarSplineEdges && !affineA && !affineB
                ? JoinPlanarSplineEdges(joint, a0 == joint ? b : a, a0 == joint ? a : b, start, end, Math.Max(Tolerance, edgeTolerance))
                : null;
        }

        var p = GetVertex(start).Point;
        var q = GetVertex(end).Point;
        var middle = GetVertex(joint).Point;
        var chord = q.OffsetFrom(p);
        if (!chord.TryGetLengthAndDirection(out var length, out var axis) || !double.IsFinite(length) ||
            !middle.OffsetFrom(p).TryNormalizeDirection(out var incoming) || !q.OffsetFrom(middle).TryNormalizeDirection(out var outgoing) ||
            incoming.Dot(outgoing) < Math.Cos(Math.PI / 180))
            return null;
        var tolerance = Math.Max(Tolerance, edgeTolerance);
        var gapA = Math.Max(Gap(a.Curve.Evaluate(a.Interval.Min)), Gap(a.Curve.Evaluate(a.Interval.Max)));
        var gapB = Math.Max(Gap(b.Curve.Evaluate(b.Interval.Min)), Gap(b.Curve.Evaluate(b.Interval.Max)));
        if (Math.Max(Gap(middle), Math.Max(gapA, gapB)) > tolerance)
            return null;
        var cover = Math.Max(tolerance, Math.Max(a.Tolerance + gapA, b.Tolerance + gapB));
        return new BrepEdge(new LineSegment3d(p, q), new(0, 1), start, end) { MassAttribute = a.MassAttribute, Tolerance = cover };

        double Gap(Point3d point) => point.OffsetFrom(p.Along(axis, Math.Clamp(point.OffsetFrom(p).Dot(axis), 0, length))).Length;

        static bool TangentsContinue(BrepEdge lower, BrepEdge upper) =>
            lower.Curve.EvaluateJet(lower.Interval.Max, SplineKnotSide.Left).FirstDerivative.TryNormalizeDirection(out var left) &&
            upper.Curve.EvaluateJet(upper.Interval.Min, SplineKnotSide.Right).FirstDerivative.TryNormalizeDirection(out var right) &&
            left.Dot(right) >= Math.Cos(Math.PI / 180);
    }

    private static BrepEdge? JoinPlanarSplineEdges(BrepVertexId joint, BrepEdge first, BrepEdge last,
        BrepVertexId start, BrepVertexId end, double allowance)
    {
        var reverseFirst = first.StartVertex == joint;
        var reverseLast = last.EndVertex == joint;
        var a = JoinJet(first, maximum: !reverseFirst);
        var b = JoinJet(last, maximum: reverseLast);
        var gap = a.Position.OffsetFrom(b.Position).Length;
        if (!(gap <= allowance) || !a.FirstDerivative.TryNormalizeDirection(out var incoming) ||
            !b.FirstDerivative.TryNormalizeDirection(out var outgoing) ||
            incoming.Dot(outgoing) * (reverseFirst == reverseLast ? 1 : -1) < Math.Cos(Math.PI / 180) ||
            ExactCurveSplineForm.Read(first.Curve, first.Interval) is not { } before ||
            ExactCurveSplineForm.Read(last.Curve, last.Interval) is not { } after ||
            BSplineCurve.Join([new(before.Spline.Extract(before.Domain), reverseFirst),
                new(after.Spline.Extract(after.Domain), reverseLast)]) is not { } joined)
            return null;
        return new BrepEdge(joined, new(joined.DomainStart, joined.DomainEnd), start, end)
        {
            MassAttribute = first.MassAttribute,
            Tolerance = Math.Max(first.Tolerance, last.Tolerance + gap),
        };

        static CurveDerivatives3d JoinJet(BrepEdge edge, bool maximum) => maximum
            ? edge.Curve.EvaluateJet(edge.Interval.Max, SplineKnotSide.Left) : edge.Curve.EvaluateJet(edge.Interval.Min, SplineKnotSide.Right);
    }

    private BrepLoop? JoinLoopTrims(BrepLoop loop, BrepFace face, BrepVertexId vertex, BrepEdgeId first, BrepEdgeId second,
        BrepEdge edge, BSplineCurve? replacementTrace = null, bool reuseSplitTrims = false, bool allowSplineRim = false,
        bool allowConicalRim = false)
    {
        var removed = new bool[loop.TrimCount];
        var replacement = new BrepTrim?[loop.TrimCount];
        var count = 0;
        for (var i = 0; i < loop.TrimCount; i++)
        {
            var j = (i + 1) % loop.TrimCount;
            var a = loop.GetTrim(i);
            var b = loop.GetTrim(j);
            if (a.SingularVertex == vertex)
                return null;
            if (a.Edge is not { } from || b.Edge is not { } to ||
                (from, to) != (first, second) && (from, to) != (second, first))
                continue;
            var start = GetEdge(from);
            var end = GetEdge(to);
            if ((a.IsReversed ? start.StartVertex : start.EndVertex) != vertex ||
                (b.IsReversed ? end.EndVertex : end.StartVertex) != vertex)
                continue;
            var backwards = edge.StartVertex == edge.EndVertex
                ? (from == first ? a.IsReversed : b.IsReversed)
                : (a.IsReversed ? start.EndVertex : start.StartVertex) != edge.StartVertex;
            var splitTrace = reuseSplitTrims ? JoinSplitEdgeTrims(face, edge, a, start, b, end) : null;
            if ((replacementTrace ?? splitTrace ?? ReadTrimForJoinedEdge(face, a, b, edge, vertex, backwards, first,
                    allowSplineRim, allowConicalRim)) is not { } uv)
                return null;
            replacement[i] = new(first, null, backwards, uv);
            removed[j] = true;
            count++;
        }
        var trims = new List<BrepTrim>(loop.TrimCount - count);
        for (var i = 0; i < loop.TrimCount; i++)
        {
            if (replacement[i] is { } merged)
                trims.Add(merged);
            else if (!removed[i])
            {
                var trim = loop.GetTrim(i);
                if (trim.Edge == first || trim.Edge == second)
                    return null;
                trims.Add(trim);
            }
        }
        return count == 0 ? null : new(trims.ToArray());
    }

    private BSplineCurve? ReadTrimForJoinedEdge(BrepFace face, BrepTrim a, BrepTrim b, BrepEdge edge, BrepVertexId joint,
        bool backwards, BrepEdgeId id, bool allowSplineRim, bool allowConicalRim)
    {
        if (ReadPlane(face) is { } plane)
            return ProjectControlBoundary(edge, plane, face.Surface.ActiveSurfaceBounds, id);
        var first = a.ParameterCurve;
        var second = b.ParameterCurve;
        var from = first.Evaluate(a.IsReversed ? first.DomainEnd : first.DomainStart);
        var middle = first.Evaluate(a.IsReversed ? first.DomainStart : first.DomainEnd);
        var after = second.Evaluate(b.IsReversed ? second.DomainEnd : second.DomainStart);
        var to = second.Evaluate(b.IsReversed ? second.DomainStart : second.DomainEnd);
        var uv = new Point2d(middle.X, middle.Y);
        if (face.ProceduralBlend is not null || face.ProceduralSweep is not null)
            return null;
        var limit = FaceUvRegion.ReadResolution(face.Surface.ActiveSurfaceBounds);
        if (edge.Curve is BSplineCurve spline)
        {
            if (allowConicalRim && (!TryReadSeamBandChart(face, out var chart, out var swapped) ||
                !NormalizeConicalRimEndpoint(chart.ActiveSurfaceBounds, swapped, ConicalRimStation(middle, swapped), ref from) ||
                !NormalizeConicalRimEndpoint(chart.ActiveSurfaceBounds, swapped, ConicalRimStation(middle, swapped), ref to)))
                return null;
            if (allowSplineRim)
            {
                var domain = face.NurbsForm.ActiveSurfaceBounds;
                from = SnapSplineRimTrimEndpoint(from, domain);
                to = SnapSplineRimTrimEndpoint(to, domain);
            }
            var useRimCarrier = allowSplineRim || allowConicalRim;
            if (useRimCarrier && !edge.Interval.HasSameBounds(spline.DomainStart, spline.DomainEnd))
                spline = spline.Extract(edge.Interval);
            if ((!useRimCarrier && ReadSeamCylinder(face) is null && (!IsAffineJoinTrim(first) || !IsAffineJoinTrim(second))) ||
                middle.OffsetFrom(after).Length > limit ||
                ReadCircularIso(face, backwards ? to : from, backwards ? from : to, out _, useRimCarrier) is not { } iso ||
                !SameIsoSpline(spline, iso))
                return null;
            return new LineSegment3d(backwards ? to : from, backwards ? from : to).ToBSplineCurve().Reparameterize(edge.Interval);
        }
        if (edge.Curve is not LineSegment3d line || !IsAffineJoinTrim(first) || !IsAffineJoinTrim(second))
            return null;
        var seams = face.Surface.FindSeam(uv).Directions;
        if (seams != SurfaceSeamDirections.None && (!HasTwoUsesOnFace(a) || !HasTwoUsesOnFace(b) ||
            (seams & SurfaceSeamDirections.U) != 0 && !OnSameSide(from.X, middle.X, to.X, limit) ||
            (seams & SurfaceSeamDirections.V) != 0 && !OnSameSide(from.Y, middle.Y, to.Y, limit)))
            return null;
        var fraction = GetVertex(joint).Point.OffsetFrom(line.Start).Length / line.End.OffsetFrom(line.Start).Length;
        var expected = from.Along(to.OffsetFrom(from), backwards ? 1 - fraction : fraction);
        if (middle.OffsetFrom(after).Length > limit || middle.OffsetFrom(expected).Length > limit)
            return null;
        var trim = backwards ? new LineSegment3d(to, from) : new LineSegment3d(from, to);
        return trim.ToBSplineCurve().Reparameterize(edge.Interval);

        bool HasTwoUsesOnFace(BrepTrim trim)
        {
            var uses = GetRadialEdgeUses(trim.Edge!.Value);
            return uses.Length == 2 && uses[0].Face == uses[1].Face && ReferenceEquals(GetFace(uses[0].Face), face);
        }

        static bool OnSameSide(double start, double seam, double end, double tolerance) =>
            Math.Abs(start - seam) <= tolerance && Math.Abs(end - seam) <= tolerance;
    }

    private static bool IsAffineJoinTrim(ICurve3d trim) => IsAffineBooleanEdge(trim) ||
        IsAffineBooleanEdge(BrepCurveGeometry.ToBoundedSpline(trim, new(trim.DomainStart, trim.DomainEnd), 0));

    private BrepEdge? ReadJoinedIsoEdge(BrepVertexId joint, BrepEdgeId first, BrepEdgeId second, bool joinSharedCylinderRim,
        BrepFaceId? joinSharedSplineRim, BrepFaceId? joinSharedConicalRim)
    {
        var a = GetEdge(first);
        var b = GetEdge(second);
        var usesA = GetRadialEdgeUses(first);
        var usesB = GetRadialEdgeUses(second);
        if (usesA.Length != usesB.Length || usesA.Length is < 1 or > 2 ||
            a.StartVertex is not { } a0 || a.EndVertex is not { } a1 || b.StartVertex is not { } b0 || b.EndVertex is not { } b1 ||
            a.MassAttribute != b.MassAttribute)
            return null;

        var left = usesA[0];
        var right = usesB[0];
        var sharedRim = usesA.Length == 2;
        var label = a.CurveLabel;
        var mixedLabels = !Equals(label, b.CurveLabel);
        var splineRim = joinSharedSplineRim is not null;
        var conicalRim = joinSharedConicalRim is not null;
        var focusedRim = joinSharedSplineRim ?? joinSharedConicalRim;
        BrepEdgeUseReference capA = default, capB = default;
        if (splineRim && (!sharedRim || label is not null || b.CurveLabel is not null ||
            a.RayTraversalIsReversed || b.RayTraversalIsReversed || a.IsNativeBareLine is not null || b.IsNativeBareLine is not null))
            return null;
        if (conicalRim && (!sharedRim || a.RayTraversalIsReversed || b.RayTraversalIsReversed ||
            a.IsNativeBareLine == true || b.IsNativeBareLine == true ||
            label is not (null or Circle3d) || b.CurveLabel is not (null or Circle3d)))
            return null;
        if (mixedLabels && (!sharedRim || !joinSharedCylinderRim && !conicalRim ||
            label is not (null or Circle3d) || b.CurveLabel is not (null or Circle3d)))
            return null;
        if (sharedRim)
        {
            if ((!joinSharedCylinderRim && focusedRim is null) || usesA[0].Face == usesA[1].Face || usesB[0].Face == usesB[1].Face)
                return null;
            var firstIsBand = focusedRim is { } expected ? left.Face == expected : ReadSeamCylinder(GetFace(left.Face)) is not null;
            var index = firstIsBand ? 0 : 1;
            left = usesA[index];
            capA = usesA[1 - index];
            var opposite = left.Face == usesB[0].Face ? 0 : 1;
            right = usesB[opposite];
            capB = usesB[1 - opposite];
            if ((focusedRim is { } focus ? left.Face != focus : ReadSeamCylinder(GetFace(left.Face)) is null) ||
                ReadJoinPlane(GetFace(capA.Face)) is null || capB.Face != capA.Face || capB.LoopIndex != capA.LoopIndex)
                return null;
        }
        if (left.Face != right.Face || left.LoopIndex != right.LoopIndex)
            return null;
        var face = GetFace(left.Face);
        var loop = GetLoop(face.Loops[left.LoopIndex]);
        var trimA = loop.GetTrim(left.TrimIndex).ParameterCurve;
        var trimB = loop.GetTrim(right.TrimIndex).ParameterCurve;
        if (!sharedRim && (!IsAffineJoinTrim(trimA) || !IsAffineJoinTrim(trimB)))
            return null;
        var uvA0 = trimA.Evaluate(trimA.DomainStart);
        var uvA1 = trimA.Evaluate(trimA.DomainEnd);
        var uvB0 = trimB.Evaluate(trimB.DomainStart);
        var uvB1 = trimB.Evaluate(trimB.DomainEnd);
        if (conicalRim && !CertifyConicalRimJoin(face, capA, capB, a, b, trimA, trimB, a0 == joint,
                ref uvA0, ref uvA1, ref uvB0, ref uvB1))
            return null;
        if (splineRim)
        {
            var domain = face.NurbsForm.ActiveSurfaceBounds;
            uvA0 = SnapSplineRimTrimEndpoint(uvA0, domain);
            uvA1 = SnapSplineRimTrimEndpoint(uvA1, domain);
            uvB0 = SnapSplineRimTrimEndpoint(uvB0, domain);
            uvB1 = SnapSplineRimTrimEndpoint(uvB1, domain);
        }
        var (from, to) = a0 == joint ? (b0 == joint ? uvB1 : uvB0, uvA1) : (uvA0, b0 == joint ? uvB1 : uvB0);
        var (start, end) = a0 == joint ? (b0 == joint ? b1 : b0, a1) : (a0, b0 == joint ? b1 : b0);
        if (sharedRim)
        {
            // A Boolean imprint may store the original UV line at an elevated degree.
            // Prove the corresponding spatial spans on the isocurve before replacing it.
            var atA = a0 == joint ? uvA0 : uvA1;
            var atB = b0 == joint ? uvB0 : uvB1;
            if (atA.OffsetFrom(atB).Length > FaceUvRegion.ReadResolution(face.Surface.ActiveSurfaceBounds) ||
                atA.OffsetFrom(from).Dot(to.OffsetFrom(atA)) <= 0)
                return null;
        }
        var useRimCarrier = focusedRim.HasValue;
        if (start == end && (!sharedRim || !IsFullRim(face, from, to)) ||
            ReadCircularIso(face, uvA0, uvA1, out _, useRimCarrier) is not { } isoA ||
            ReadCircularIso(face, uvB0, uvB1, out _, useRimCarrier) is not { } isoB ||
            !Fits(a, isoA) || !Fits(b, isoB) ||
            ReadCircularIso(face, from, to, out var carrier, useRimCarrier) is not { } iso ||
            ReadRebuiltEdgeTolerance(iso, GetVertex(start), GetVertex(end), Math.Max(a.Tolerance, b.Tolerance)) is not { } tolerance)
            return null;
        // A rim can have a missing label after imprinting or opposed label frames at a removed seam.
        if (mixedLabels)
        {
            if (ConicSectionForm.FromSpline((label ?? b.CurveLabel)!, iso)?.ReadLabel(iso) is not { } certified ||
                label is not null && b.CurveLabel is { } otherLabel && ConicSectionForm.FromSpline(otherLabel, iso) is null)
                return null;
            label = certified;
        }
        if (conicalRim && label is Circle3d circle)
        {
            // Record conversion also validates the complete published carrier against its label.
            if (!HomogeneousBSplineCurve.MatchesConic(iso, circle.Frame, circle.Radius, circle.Radius))
                return null;
            if (carrier is not null && !HomogeneousBSplineCurve.MatchesConic(carrier, circle.Frame, circle.Radius, circle.Radius))
                carrier = null;
        }
        // The active span and its endpoints were proved on the extracted view.
        // Keep the increasing spline rim's raw carrier so a short cut close to a
        // knot cannot lose the one-sided derivatives of the held support.
        return a with
        {
            Curve = carrier ?? iso, CurveLabel = label, Interval = new(iso.DomainStart, iso.DomainEnd),
            StartVertex = start, EndVertex = end, Tolerance = tolerance,
        };

        bool Fits(BrepEdge edge, BSplineCurve iso)
        {
            var spline = BrepCurveGeometry.ToBoundedSpline(edge.Curve, edge.Interval, 0);
            return SameIsoSpline(spline, iso) || sharedRim && spline.FitsAlignedCurve(iso, Math.Max(Tolerance, edge.Tolerance) / 4);
        }

        static bool IsFullRim(BrepFace entity, Point3d from, Point3d to)
        {
            var domain = entity.NurbsForm.ActiveSurfaceBounds;
            var resolution = FaceUvRegion.ReadResolution(domain);
            var u = Math.Abs(to.X - from.X);
            var v = Math.Abs(to.Y - from.Y);
            return u <= resolution && Math.Abs(v - domain.Height) <= resolution ||
                v <= resolution && Math.Abs(u - domain.Width) <= resolution;
        }
    }

    // An independently solved split clock can land one representable value outside the turned carrier.
    // The aligned spatial proof still has to pass on the normalized interval.
    private static Point3d SnapSplineRimTrimEndpoint(Point3d uv, Bounds2d domain)
    {
        return new(Snap(uv.X, domain.U), Snap(uv.Y, domain.V), uv.Z);

        static double Snap(double value, ParameterInterval range) =>
            value == Math.BitDecrement(range.Min) ? range.Min :
            value == Math.BitIncrement(range.Max) ? range.Max : value;
    }

    private double? ReadRebuiltEdgeTolerance(BSplineCurve curve, BrepVertex start, BrepVertex end, double existing)
    {
        var a = curve.Evaluate(curve.DomainStart, SplineKnotSide.Right).OffsetFrom(start.Point).Length;
        var b = curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left).OffsetFrom(end.Point).Length;
        var extra = Math.Max(a - start.Tolerance, b - end.Tolerance);
        if (extra <= existing)
            return existing;
        if (!(extra <= Tolerance))
            return null;

        // Once an exact edge needs a tolerance, it must also cover independent evaluation of its UV trim.
        var scale = Math.Max(1, Math.Max(start.Point.MaximumMagnitude, end.Point.MaximumMagnitude));
        var roundoff = 32 * (Math.BitIncrement(scale) - scale);
        return Math.Max(extra, Math.Min(roundoff, Tolerance));
    }

    private static BSplineCurve? ReadCircularIso(BrepFace face, Point3d from, Point3d to, out BSplineCurve? carrier,
        bool allowSplineRim)
    {
        carrier = null;
        if (face.ProceduralBlend is not null || face.ProceduralSweep is not null)
            return null;
        var support = face.NurbsForm;
        var bounds = support.ActiveSurfaceBounds;
        var tolerance = FaceUvRegion.ReadResolution(bounds);
        if (!allowSplineRim && bounds == face.Surface.ActiveSurfaceBounds && ReadSeamCylinder(face) is null)
            return null;
        if (Math.Abs(from.Y - to.Y) <= tolerance && Math.Abs(from.X - to.X) > tolerance && support.IsPeriodic(SurfaceParameterAxis.U))
            return Extract(support.CreateIsoCurveAtV(from.Y), from.X, to.X, allowSplineRim, out carrier);
        if (Math.Abs(from.X - to.X) <= tolerance && Math.Abs(from.Y - to.Y) > tolerance && support.IsPeriodic(SurfaceParameterAxis.V))
            return Extract(support.CreateIsoCurveAtU(from.X), from.Y, to.Y, allowSplineRim, out carrier);
        return null;

        static BSplineCurve Extract(BSplineCurve curve, double start, double end, bool keepCarrier, out BSplineCurve? carrier)
        {
            var segment = curve.Extract(new(Math.Min(start, end), Math.Max(start, end)));
            carrier = keepCarrier && start < end ? curve : null;
            return start < end ? segment : segment.Reverse();
        }
    }

    private static bool SameIsoSpline(BSplineCurve a, BSplineCurve b)
    {
        if (a.Degree != b.Degree || a.ControlPoints.Length != b.ControlPoints.Length || a.Weights.Length != b.Weights.Length)
            return false;
        a = a.Reparameterize(new(0, 1));
        b = b.Reparameterize(new(0, 1));
        const double roundoff = 4e-14;
        for (var i = 0; i < a.Knots.Length; i++)
            if (Math.Abs(a.Knots[i] - b.Knots[i]) > roundoff)
                return false;
        for (var i = 0; i < a.ControlPoints.Length; i++)
            if (a.ControlPoints[i].OffsetFrom(b.ControlPoints[i]).Length > roundoff * Math.Max(1, a.ControlPoints[i].MaximumMagnitude))
                return false;
        for (var i = 0; i < a.Weights.Length; i++)
            if (Math.Abs(a.Weights[i] - b.Weights[i]) > roundoff * Math.Max(a.Weights[i], b.Weights[i]))
                return false;
        return true;
    }
}
