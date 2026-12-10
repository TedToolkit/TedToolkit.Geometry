// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the boundary recut in topology/brep/seam_turn.rs for trimmed periodic bands.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct CylinderSeamTrim(BrepTrim Trim, BrepVertexId Start, BrepVertexId End,
        Point2d StartUv, Point2d EndUv);

    private Brep? MoveBandSeamAcrossRimCutouts(BrepFaceId wall, Frame3d? frame, BSplineSurface chart,
        BSplineSurface turned, bool swapped, double parameter, CancellationToken cancellationToken)
    {
        var face = GetFace(wall);
        var splineBand = frame is null;
        var bounds = chart.ActiveSurfaceBounds;
        var angularSlack = FaceUvRegion.ReadResolution(bounds);
        var oldSeams = new HashSet<BrepEdgeId>();
        var oldBreaks = new HashSet<BrepVertexId>();
        var cuts = new Dictionary<BrepEdgeId, List<(double Parameter, BrepVertexId Vertex)>>();
        var vertices = _vertices.ToList();
        var plane = new Plane3d(swapped ? new(0, parameter, 0) : new(parameter, 0, 0), swapped ? new(0, 1, 0) : new(1, 0, 0));
        foreach (var loop in face.Loops)
        {
            var sourceLoop = GetLoop(loop);
            if (!ReadBandHoleTrims(sourceLoop, swapped, out var trims, out var angular) ||
                !bounds.U.Contains(angular.Min, angularSlack) || !bounds.U.Contains(angular.Max, angularSlack))
                return null;
            for (var i = 0; i < trims.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var trim = trims[i];
                var id = trim.Edge!.Value;
                var edge = GetEdge(id);
                var radial = GetRadialEdgeUses(id);
                if (edge.StartVertex is not { } first || edge.EndVertex is not { } last || radial.Length != 2)
                    return null;
                if (radial[0].Face == wall && radial[1].Face == wall)
                {
                    if (edge.MassAttribute.HasValue || edge.CurveLabel is not null ||
                        splineBand && (edge.RayTraversalIsReversed || edge.IsNativeBareLine == true ||
                            !oldSeams.Contains(id) && !IsRegisteredBandSeam(id, edge, radial[0], radial[1])))
                        return null;
                    oldSeams.Add(id);
                    oldBreaks.Add(first);
                    oldBreaks.Add(last);
                    continue;
                }
                var curve = (BSplineCurve)trim.ParameterCurve;
                var span = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
                if (splineBand && (edge.Interval != span || !HasTrimClock(sourceLoop.GetTrim(i).ParameterCurve, span)))
                    return null;
                foreach (var hit in curve.IntersectPlane(plane, coplanarTolerance: angularSlack))
                {
                    var fraction = (hit.Parameters.Min - span.Min) / span.Length;
                    if (hit.IsRange)
                    {
                        if (fraction > 1e-11 || span.Max - hit.Parameters.Max > span.Length * 1e-11)
                            return null;
                        continue;
                    }
                    if (fraction <= 1e-11 || fraction >= 1 - 1e-11)
                        continue;
                    var at = splineBand ? hit.Parameters.Min : edge.Interval.Evaluate(fraction);
                    var expected = chart.Evaluate(parameter, ReadUv(hit.Point).Y);
                    var edgeZone = Math.Max(Tolerance, edge.Tolerance);
                    if (edge.Curve is BSplineCurve spatial)
                        at = SnapCylinderSeamParameter(spatial, edge.Interval, at, expected, edgeZone);
                    var point = edge.Curve.Evaluate(at);
                    var gap = point.OffsetFrom(expected).Length;
                    if (gap > edgeZone)
                        return null;
                    if (!cuts.TryGetValue(id, out var sites))
                        cuts.Add(id, sites = []);
                    if (sites.Any(site => Math.Abs(site.Parameter - at) <= 1e-11 * edge.Interval.Length))
                        continue;
                    sites.Add((at, new(vertices.Count)));
                    vertices.Add(new(point) { Tolerance = Math.Max(edge.Tolerance, gap) });
                }
            }
        }
        if (splineBand && oldSeams.Count == 0)
            return null;
        foreach (var sites in cuts.Values)
            sites.Sort(static (first, second) => first.Parameter.CompareTo(second.Parameter));
        var (split, pieces) = ApplyBoundarySplits([.. vertices], cuts, cancellationToken, preserveMatchedTrimParameters: true);
        if (pieces.Count != 0)
            split = split.MatchSewnTrimIntervals(pieces.Values.SelectMany(children => children).ToHashSet(),
                cancellationToken, makePortable: true);

        var target = turned.ActiveSurfaceBounds;
        var oriented = new List<CylinderSeamTrim>();
        var contacts = new Dictionary<BrepVertexId, double>();
        foreach (var loop in face.Loops)
        {
            if (!ReadBandHoleTrims(split.GetLoop(loop), swapped, out var trims, out _))
                return null;
            foreach (var trim in trims)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (oldSeams.Contains(trim.Edge!.Value))
                    continue;
                var curve = (BSplineCurve)trim.ParameterCurve;
                var first = ReadUv(curve.Evaluate(curve.DomainStart));
                var last = ReadUv(curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left));
                var middle = ReadUv(curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, .5)));
                if (split.StartOfBandTrim(trim) is not { } start || split.EndOfBandTrim(trim) is not { } end ||
                    !RecordContact(start, trim.IsReversed ? last : first) || !RecordContact(end, trim.IsReversed ? first : last))
                    return null;

                var lower = middle.X < parameter;
                if (Math.Abs(middle.X - parameter) <= angularSlack &&
                    curve.ControlPoints.ToArray().All(point => Math.Abs(ReadUv(point).X - parameter) <= angularSlack))
                    lower = (last.Y > first.Y) != (trim.IsReversed ^ swapped);
                var shift = lower ? bounds.Width : 0;
                if (curve.ControlPoints.ToArray().Any(point => !target.U.Contains(ReadUv(point).X + shift, angularSlack)))
                    return null;
                first = first with { X = first.X + shift };
                last = last with { X = last.X + shift };
                oriented.Add(new(ShiftHoleTrim(trim, swapped, shift), start, end,
                    trim.IsReversed ? last : first, trim.IsReversed ? first : last));
            }
        }

        var edges = split._edges.ToList();
        var stations = contacts.OrderBy(contact => contact.Value).ToArray();
        var outerSeed = -1;
        var lowerSeed = -1;
        var trimmedConeSeed = -1;
        var trimmedTorusSeed = -1;
        var singleTrimmedConeSeam = frame.HasValue && stations.Length == 2 &&
            face is { Loops.Length: 1, SurfaceLabel: ConeFaceLabel { HalfAngleRadians: not 0 }, Plane: null,
                ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null, ScrewSweepDefinition: null,
                NativeScrewProvenance: null, Tolerance: 0 };
        var singleTrimmedTorusSeam = frame.HasValue && stations.Length == 2 && oldSeams.Count == 1 &&
            face is { Loops.Length: 1, SurfaceLabel: TorusFaceLabel torus, Plane: null,
                ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null, ScrewSweepDefinition: null,
                NativeScrewProvenance: null, Tolerance: 0 } && torus.MajorRadius > torus.MinorRadius && torus.MinorRadius > 0;
        for (var i = 1; i < stations.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (low, a) = stations[i - 1];
            var (high, b) = stations[i];
            if (!(b - a > angularSlack))
                return null;
            var midpoint = WriteUv(parameter, double.Lerp(a, b, .5));
            if (ClassifyFaceUv(wall, new(midpoint.X, midpoint.Y), Tolerance).Location != BrepFacePointLocation.Interior)
                continue;
            var range = new ParameterInterval(a, b);
            var curve = turned.CreateIsoCurveAtU(target.U.Min, range);
            var gap = Math.Max(curve.Evaluate(a).OffsetFrom(vertices[low.Index].Point).Length,
                curve.Evaluate(b, SplineKnotSide.Left).OffsetFrom(vertices[high.Index].Point).Length);
            if (gap > Tolerance)
                return null;
            var id = new BrepEdgeId(edges.Count);
            edges.Add(new(curve, range, low, high) { Tolerance = gap });
            if (Math.Abs(b - target.V.Max) <= angularSlack)
                outerSeed = oriented.Count;
            if (splineBand && Math.Abs(a - target.V.Min) <= angularSlack)
                lowerSeed = oriented.Count;
            if (singleTrimmedConeSeam)
                trimmedConeSeed = oriented.Count;
            if (singleTrimmedTorusSeam && a - target.V.Min > angularSlack && target.V.Max - b > angularSlack)
                trimmedTorusSeed = oriented.Count;
            AddSeam(target.U.Max, reverse: swapped);
            AddSeam(target.U.Min, reverse: !swapped);

            void AddSeam(double u, bool reverse)
            {
                var uv = new LineSegment3d(WriteUv(u, a), WriteUv(u, b)).ToBSplineCurve().Reparameterize(range);
                oriented.Add(new(new(id, null, reverse, uv), reverse ? high : low, reverse ? low : high,
                    new(u, reverse ? b : a), new(u, reverse ? a : b)));
            }
        }
        // A seam through a top notch can end on its floor. The lower rim still identifies the outer loop.
        if (outerSeed < 0)
            outerSeed = lowerSeed;
        // The sole outer loop of a clipped cone can meet the new ruling inside its carrier at both ends.
        // With only two contacts on that loop, the kept interval also identifies the rebuilt outer loop.
        var usesTrimmedConeSeed = outerSeed < 0 && trimmedConeSeed >= 0;
        if (usesTrimmedConeSeed)
            outerSeed = trimmedConeSeed;
        // An equatorial half torus can retain the full tube chart. When the notch interrupts
        // that chart, its sole retained ruling can connect two true trim boundaries inside V.
        var usesTrimmedTorusSeed = outerSeed < 0 && trimmedTorusSeed >= 0 && face.SurfaceLabel is TorusFaceLabel retainedTorus &&
            face.NurbsForm.LiesOnAnalyticSupport(new TorusSurface3d(retainedTorus.Frame, retainedTorus.MajorRadius,
                retainedTorus.MinorRadius, retainedTorus.TubeStartRadians));
        if (usesTrimmedTorusSeed)
            outerSeed = trimmedTorusSeed;
        var usesTrimmedSeed = usesTrimmedConeSeed || usesTrimmedTorusSeed;
        if (outerSeed < 0 || ReadCylinderSeamLoops(oriented, outerSeed, angularSlack, cancellationToken) is not { } rebuilt)
            return null;
        if (usesTrimmedSeed && rebuilt.Count != 1)
            return null;
        var loops = split._loops.ToList();
        var loopIds = new BrepLoopId[rebuilt.Count];
        for (var i = 0; i < rebuilt.Count; i++)
        {
            loopIds[i] = new(loops.Count);
            loops.Add(rebuilt[i]);
        }
        var faces = split._faces.ToArray();
        var placed = frame is { } analyticFrame
            ? PlaceTurnedBandFace(face, analyticFrame, chart, turned, swapped, parameter, loopIds)
            : new BrepFace(swapped ? turned.SwapUV() : turned, loopIds, face.FirstSideIsReversed, face.MassAttribute,
                face.ModeledDomain.HasValue ? swapped ? target.Transpose() : target : null).WithTolerance(face.Tolerance);
        if (placed is null)
            return null;
        faces[wall.Index] = placed;
        var radialOrder = new BrepEdgeUseReference[]?[edges.Count];
        for (var i = 0; i < split._edges.Length; i++)
            if (split.GetAuthoredRadialUses(i) is { } uses && !uses.Any(use => use.Face == wall))
                radialOrder[i] = uses;
        var staged = new Brep(split._vertices, [.. edges], [.. loops], faces, split._shells, split._regions,
            radialOrder, tolerance: Tolerance);
        var compact = BrepStitcher.KeepFaces(staged, Enumerable.Repeat(true, faces.Length).ToArray(),
            out _, out var map, keepRadialOrder: true);
        BrepVertexId[] breaks = [.. oldBreaks];
        if (usesTrimmedConeSeed && oldSeams.Count == 1 && CanJoinOldConicalSeam(oldSeams.Single()))
        {
            try
            {
                var joined = CleanBandSeamBreaks(compact, breaks, map, cancellationToken, conicalRim: wall);
                if (!ReferenceEquals(joined, compact) && Publish(joined) is { } conical)
                    return conical;
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                // The already reconstructed seam remains usable if rim coalescence cannot be published.
            }
        }
        return Publish(CleanBandSeamBreaks(compact, breaks, map, cancellationToken,
            joinSharedRim: !splineBand, splineRim: splineBand ? wall : null));

        Brep? Publish(Brep result)
        {
            if (!result.IsManifoldSolid || result.CheckTopology(cancellationToken).Length != 0)
                return null;
            if (!splineBand)
            {
                var rimEdges = result.GetFaceEdgeIds(wall).ToHashSet();
                result = result.RunToleranceGapPass(update: true, BrepToleranceScope.Body, cancellationToken,
                    edgesToMeasure: rimEdges).Body;
                // The retained torus rim can still use a normalized UV clock.
                // Match the spatial edge intervals before checking the new trimmed band.
                if (usesTrimmedTorusSeed)
                    result = result.MatchSewnTrimIntervals(rimEdges, cancellationToken, makePortable: false);
            }
            return !splineBand && !usesTrimmedSeed ||
                result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid &&
                result.HasValidShellOrientation(allowCurvedProof: true, cancellationToken) ? result : null;
        }

        Point2d ReadUv(Point3d uv) => swapped ? new(uv.Y, uv.X) : new(uv.X, uv.Y);
        Point3d WriteUv(double u, double v) => swapped ? new(v, u, 0) : new(u, v, 0);

        bool CanJoinOldConicalSeam(BrepEdgeId id)
        {
            var edge = GetEdge(id);
            var uses = GetRadialEdgeUses(id);
            try
            {
                return !edge.RayTraversalIsReversed && IsRegisteredBandSeam(id, edge, uses[0], uses[1]);
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                return false;
            }
        }

        bool IsRegisteredBandSeam(BrepEdgeId id, BrepEdge edge, BrepEdgeUseReference firstUse, BrepEdgeUseReference secondUse)
        {
            var first = GetLoop(face.Loops[firstUse.LoopIndex]).GetTrim(firstUse.TrimIndex);
            var second = GetLoop(face.Loops[secondUse.LoopIndex]).GetTrim(secondUse.TrimIndex);
            var span = edge.Interval;
            if (first.Edge != id || second.Edge != id || firstUse.IsUpper == secondUse.IsUpper ||
                first.IsReversed == second.IsReversed || span.Length <= 0 ||
                !HasTrimClock(first.ParameterCurve, span) || !HasTrimClock(second.ParameterCurve, span) ||
                BrepCurveGeometry.ReadExactAffineSpline(first.ParameterCurve, span) is not { } firstUv ||
                BrepCurveGeometry.ReadExactAffineSpline(second.ParameterCurve, span) is not { } secondUv ||
                !HasTrimClock(firstUv, span) || !HasTrimClock(secondUv, span))
                return false;

            var firstStart = ReadUv(firstUv.Evaluate(span.Min));
            var secondStart = ReadUv(secondUv.Evaluate(span.Min));
            var firstEnd = ReadUv(firstUv.Evaluate(span.Max, SplineKnotSide.Left));
            if (bounds.Width <= 2 * angularSlack ||
                !bounds.V.Contains(firstStart.Y, angularSlack) || !bounds.V.Contains(firstEnd.Y, angularSlack))
                return false;
            var firstBound = Math.Abs(firstStart.X - bounds.U.Min) <= angularSlack ? bounds.U.Min : bounds.U.Max;
            var secondBound = firstBound == bounds.U.Min ? bounds.U.Max : bounds.U.Min;
            if (Math.Abs(firstStart.X - firstBound) > angularSlack || Math.Abs(secondStart.X - secondBound) > angularSlack)
                return false;

            var from = bounds.V.Clamp(firstStart.Y);
            var to = bounds.V.Clamp(firstEnd.Y);
            var height = new ParameterInterval(from, to);
            if (height.Length <= angularSlack || !FitsTrim(firstUv, firstBound) || !FitsTrim(secondUv, secondBound) ||
                BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, span) is not { } spatial)
                return false;

            // Each use must trace the same intrinsic V schedule on opposite banks of the periodic chart.
            // Compare the spatial carrier to both corresponding rulings before removing the old edge.
            var zone = Math.Min(edge.Tolerance > 0 ? edge.Tolerance : Tolerance, GetFaceGapTolerance(face));
            return FitsRuling(firstBound) && FitsRuling(secondBound);

            bool FitsTrim(BSplineCurve trim, double bound) => trim.FitsAlignedCurve(
                new LineSegment3d(WriteUv(bound, from), WriteUv(bound, to)).ToBSplineCurve().Reparameterize(span), angularSlack);

            bool FitsRuling(double bound)
            {
                var ruling = chart.CreateIsoCurveAtU(bound, height);
                return spatial.FitsAlignedCurve(from < to ? ruling : ruling.Reverse(), zone);
            }
        }

        static bool HasTrimClock(ICurve3d trim, ParameterInterval span) =>
            trim.DomainStart == span.Min && trim.DomainEnd == span.Max;

        bool RecordContact(BrepVertexId vertex, Point2d uv)
        {
            if (Math.Abs(uv.X - parameter) > angularSlack)
                return true;
            if (!bounds.V.Contains(uv.Y, angularSlack))
                return false;
            var station = bounds.V.Clamp(uv.Y);
            return contacts.TryAdd(vertex, station) || Math.Abs(contacts[vertex] - station) <= angularSlack;
        }
    }

    private static List<BrepLoop>? ReadCylinderSeamLoops(List<CylinderSeamTrim> trims, int outerSeed, double resolution,
        CancellationToken cancellationToken)
    {
        var starts = new Dictionary<BrepVertexId, List<int>>();
        for (var i = 0; i < trims.Count; i++)
        {
            if (!starts.TryGetValue(trims[i].Start, out var entries))
                starts.Add(trims[i].Start, entries = []);
            entries.Add(i);
        }
        var used = new bool[trims.Count];
        var loops = new List<BrepLoop>();
        if (!Trace(outerSeed))
            return null;
        for (var i = 0; i < trims.Count; i++)
            if (!used[i] && !Trace(i))
                return null;
        return loops;

        bool Trace(int seed)
        {
            var path = new List<BrepTrim>();
            var current = seed;
            do
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (used[current])
                    return false;
                used[current] = true;
                var last = trims[current];
                path.Add(last.Trim);
                if (!starts.TryGetValue(last.End, out var candidates))
                    return false;
                current = -1;
                foreach (var next in candidates)
                {
                    var first = trims[next].StartUv;
                    if (double.Hypot(first.X - last.EndUv.X, first.Y - last.EndUv.Y) > resolution)
                        continue;
                    if (current >= 0)
                        return false;
                    current = next;
                }
                if (current < 0)
                    return false;
            } while (current != seed);
            loops.Add(new(path.ToArray()));
            return true;
        }
    }
}
