// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Applies the shared turn sections and paired periodic rounds of SolidCore's notched half torus.

using System.Diagnostics.CodeAnalysis;
using Prepared = TedToolkit.Geometry.ExactRoundBuilder.PreparedToroidalNotchTurns;
using Rail = TedToolkit.Geometry.ExactRoundBuilder.ToroidalNotchRail;
using Turn = TedToolkit.Geometry.ExactRoundBuilder.ToroidalNotchTurn;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct ToroidalRoundEnd(BrepVertexId X, BrepVertexId P, BrepVertexId S,
        BrepEdgeId Upper, BrepEdgeId Lower);

    internal bool TryAssembleToroidalNotchRound(BrepFaceId cap, BrepFaceId torus, BrepFaceId notch, double radius,
        double tolerance, [NotNullWhen(true)] out Brep? result, CancellationToken token = default)
    {
        result = null;
        token.ThrowIfCancellationRequested();
        if (_shells.Length != 2 || !_regions.All(region => region.Shells.Length == 1) ||
            _shells.Any(shell => shell.Faces.Length != _faces.Length || shell.AuthoredFaces.Length != _faces.Length ||
                !shell.WireEdges.IsEmpty || shell.Vertex.HasValue))
            return false;
        try
        {
            if (!ExactRoundBuilder.TryPrepareToroidalNotchTurns(this, cap, torus, notch, radius, tolerance, out var turn, token) ||
                !TryStageToroidalNotchRound(cap, torus, notch, turn, tolerance, token, out var staged) ||
                staged.GetMaterialCensus() != (1, 0) || !staged.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !staged.CheckOutwardSolid(cancellationToken: token).IsOutward)
                return false;
            result = staged;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private bool TryStageToroidalNotchRound(BrepFaceId cap, BrepFaceId torus, BrepFaceId notch, Prepared turn,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        var zone = Math.Min(tolerance, Tolerance);
        var vertices = _vertices.ToList();
        var edges = _edges.ToList();
        var faces = _faces.ToList();
        var loops = _loops.ToList();
        var rims = turn.Rims;
        var rails = turn.Rails;
        var removedOuter = rims.Outer.ToHashSet();
        var removedInner = rims.Inner.ToHashSet();
        var removedNotch = rims.Notch.ToHashSet();
        var removed = removedOuter.Concat(removedInner).Concat(removedNotch).ToHashSet();
        if (removed.Any(id => GetEdge(id).MassAttribute.HasValue))
            return false;
        var capMouths = EndsOf(rims.Outer).Intersect(EndsOf(rims.Notch)).ToHashSet();
        var capInner = EndsOf(rims.Inner);
        var replacements = new Dictionary<BrepEdgeUseReference, BrepTrim>();
        if (!AddTurn(turn.First, atFirst: true, out var first) || !AddTurn(turn.Second, atFirst: false, out var second))
            return false;

        var innerCapPoint = rails.InnerCap.Curve.Evaluate(rails.InnerCap.Clock.Min);
        // On the proved stock meridian the intrinsic clock is V. Read the cut directly
        // from the retained wall rail's authored trim so both uses share the exact station.
        var seamParameter = rails.InnerWall.RetainedTrim.Evaluate(rails.InnerWall.Clock.Min).Y;
        var stockSeam = GetEdge(rims.Meridian);
        if (!(stockSeam.Interval.Min < seamParameter && seamParameter < stockSeam.Interval.Max))
            return false;
        var innerWallPoint = stockSeam.Curve.Evaluate(seamParameter);
        if (!Closes(rails.InnerWall.Curve, rails.InnerWall.Clock.Min, innerWallPoint) ||
            !Closes(rails.InnerWall.Curve, rails.InnerWall.Clock.Max, innerWallPoint) ||
            !Closes(rails.InnerMeridian.Curve, rails.InnerMeridian.Clock.Max, innerWallPoint))
            return false;
        var innerAtCap = AddVertex(innerCapPoint, zone);
        var innerAtWall = AddVertex(innerWallPoint, zone);
        if (!TrimCut(rims.Meridian, seamParameter, innerWallPoint, innerAtWall, capInner,
                (_, uv) => rails.InnerWall.RetainedTrim.Evaluate(
                    Math.Abs(uv.X - rails.InnerWall.Clock.Min) <= Math.Abs(uv.X - rails.InnerWall.Clock.Max)
                        ? rails.InnerWall.Clock.Min : rails.InnerWall.Clock.Max)))
            return false;

        var outerCap = AddRail(rails.OuterCap, first.X, second.X);
        var notchCap = AddRail(rails.NotchCap, first.X, second.X);
        var outerWall = AddRail(rails.OuterWall, first.S, second.S);
        var notchWall = AddRail(rails.NotchWall, first.P, second.P);
        var innerCap = AddRail(rails.InnerCap, innerAtCap, innerAtCap);
        var innerWall = AddRail(rails.InnerWall, innerAtWall, innerAtWall);
        var meridian = AddEdge(rails.InnerMeridian.Curve, rails.InnerMeridian.Clock, innerAtCap, innerAtWall);

        BrepTrim[] capOuter = [outerCap, Direct(notchCap, End(outerCap))];
        BrepTrim[] capHole = [innerCap];
        if (!MatchCapWinding(rims.OuterLoop, capOuter) || !MatchCapWinding(rims.InnerLoop, capHole) ||
            GetFace(torus).Loops is not [var torusLoop] || GetFace(notch).Loops is not [var notchLoop] ||
            !RewriteWall(torus, torusLoop, [(removedOuter, [outerWall]), (removedInner, [innerWall])]) ||
            !RewriteWall(notch, notchLoop, [(removedNotch,
                [new(first.Lower, null, false, turn.First.BetweenRoundAndWall.SecondTrim), notchWall,
                 new(second.Lower, null, false, turn.Second.BetweenRoundAndWall.SecondTrim)])]))
            return false;
        loops[rims.OuterLoop.Index] = new(capOuter);
        loops[rims.InnerLoop.Index] = new(capHole);

        var outerFixed = new[]
        {
            Opposite(cap, rims.OuterLoop, outerCap.Edge!.Value, rails.OuterCap.RoundTrim),
            Opposite(torus, torusLoop, outerWall.Edge!.Value, rails.OuterWall.RoundTrim),
            Opposite(notch, notchLoop, first.Lower, turn.First.BetweenRoundAndWall.FirstTrim),
            Opposite(notch, notchLoop, second.Lower, turn.Second.BetweenRoundAndWall.FirstTrim),
        };
        BrepTrim[] upper =
        [
            new(first.Upper, null, false, turn.First.BetweenRounds.FirstTrim),
            new(second.Upper, null, false, turn.Second.BetweenRounds.FirstTrim),
        ];
        if (!OrderNewCycle(outerFixed, upper, out var outerCycle))
            return false;
        BrepTrim[] notchFixed =
        [
            Opposite(cap, rims.OuterLoop, notchCap.Edge!.Value, rails.NotchCap.RoundTrim),
            Opposite(notch, notchLoop, notchWall.Edge!.Value, rails.NotchWall.RoundTrim),
            Reverse(outerCycle.Single(trim => trim.Edge == first.Upper)) with { ParameterCurve = turn.First.BetweenRounds.SecondTrim },
            Reverse(outerCycle.Single(trim => trim.Edge == second.Upper)) with { ParameterCurve = turn.Second.BetweenRounds.SecondTrim },
        ];
        if (!OrderNewCycle(notchFixed, [], out var notchCycle))
            return false;

        var low = new BrepTrim(meridian, null, false, rails.InnerMeridian.LowTrim);
        var high = new BrepTrim(meridian, null, false, rails.InnerMeridian.HighTrim);
        var aroundCap = Opposite(cap, rims.InnerLoop, innerCap.Edge!.Value, rails.InnerCap.RoundTrim);
        var aroundWall = Opposite(torus, torusLoop, innerWall.Edge!.Value, rails.InnerWall.RoundTrim);
        if (aroundCap.IsReversed == aroundWall.IsReversed)
            return false;
        BrepTrim[] innerCycle = aroundCap.IsReversed
            ? [aroundCap, low, aroundWall, Reverse(high)] : [aroundCap, high, aroundWall, Reverse(low)];
        if (!AddRound(outerCycle, turn.OuterRound, out var outerFace) ||
            !AddRound(notchCycle, turn.NotchRound, out var notchFace) ||
            !AddRound(innerCycle, turn.InnerRound, out var innerFace))
            return false;

        BrepFaceId[] added = [outerFace, notchFace, innerFace];
        var shells = _shells.Select(shell =>
        {
            var material = !_regions[shell.Region.Index].IsVoid;
            return new BrepShell(shell.Region, [.. shell.Faces,
                .. added.Select(id => new BrepFaceUse(id, faces[id.Index].FirstSideIsReversed ^ material))]);
        }).ToArray();
        var radial = new BrepEdgeUseReference[]?[edges.Count];
        for (var i = 0; i < _edges.Length; i++)
        {
            if (removed.Contains(new(i)) || GetAuthoredRadialUses(i) is not { } oldUses)
                continue;
            var newUses = new BrepEdgeUseReference[oldUses.Length];
            for (var j = 0; j < oldUses.Length; j++)
            {
                var use = oldUses[j];
                var loop = loops[GetFace(use.Face).Loops[use.LoopIndex].Index];
                var slots = Enumerable.Range(0, loop.TrimCount).Where(k =>
                {
                    var trim = loop.GetTrim(k);
                    return trim.Edge == new BrepEdgeId(i) && trim.IsReversed == use.IsUpper;
                }).ToArray();
                if (slots is not [var slot])
                    return false;
                newUses[j] = use with { TrimIndex = slot };
            }
            radial[i] = newUses;
        }

        var builder = new Brep(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(), shells, _regions,
            radial, tolerance: Tolerance);
        var closed = BrepStitcher.KeepFaces(builder, Enumerable.Repeat(true, faces.Count).ToArray(),
            out var edgeMap, out var vertexMap, keepRadialOrder: true).ReanchorAuthoredRadialUses(token);
        if (removed.Any(edgeMap.ContainsKey) || Enumerable.Range(0, _vertices.Length).Any(i =>
                _vertices[i].MassAttribute.HasValue && !vertexMap.ContainsKey(new(i))))
            return false;
        result = closed;
        return true;

        bool AddTurn(Turn draft, bool atFirst, out ToroidalRoundEnd item)
        {
            item = default;
            var upperCurve = draft.BetweenRounds.Curve;
            var lowerCurve = draft.BetweenRoundAndWall.Curve;
            var x = AddVertex(upperCurve.Evaluate(0), zone);
            var p = AddVertex(upperCurve.Evaluate(1, SplineKnotSide.Left), zone);
            var socket = draft.HeldSide;
            var parent = GetEdge(socket.Edge);
            var limit = Math.Min(Tolerance, parent.Tolerance > 0 ? parent.Tolerance : Tolerance);
            var s = AddVertex(socket.Point, limit);
            var wallU = rails.OuterWall.StartsAtFirst == atFirst ? rails.OuterWall.Clock.Min : rails.OuterWall.Clock.Max;
            var onTorus = rails.OuterWall.RetainedTrim.Evaluate(wallU);
            var notchUv = draft.BetweenRoundAndWall.SecondTrim.Evaluate(1, SplineKnotSide.Left);
            var onNotch = new Point3d(notchUv.X, notchUv.Y, 0);
            if (!TrimCut(socket.Edge, socket.Parameter, socket.Point, s, capMouths,
                    (use, _) => use.Face == torus ? onTorus : onNotch))
                return false;
            item = new(x, p, s, AddEdge(upperCurve, new(0, 1), x, p), AddEdge(lowerCurve, new(0, 1), p, s));
            return true;
        }

        bool TrimCut(BrepEdgeId id, double cutAt, Point3d point, BrepVertexId newVertex, HashSet<BrepVertexId> releasedEnds,
            Func<BrepEdgeUseReference, Point3d, Point3d> anchor)
        {
            if (GetEdge(id) is not { StartVertex: { } start, EndVertex: { } end, MassAttribute: null } source ||
                start == end || !(source.Interval.Min < cutAt && cutAt < source.Interval.Max) ||
                releasedEnds.Contains(start) == releasedEnds.Contains(end) ||
                GetVertex(releasedEnds.Contains(start) ? start : end).MassAttribute.HasValue)
                return false;
            var atStart = releasedEnds.Contains(start);
            var range = atStart ? new ParameterInterval(cutAt, source.Interval.Max) : new(source.Interval.Min, cutAt);
            var limit = Math.Min(Tolerance, source.Tolerance > 0 ? source.Tolerance : Tolerance);
            var stockMeridian = id == rims.Meridian;
            var socketLimit = stockMeridian ? vertices[newVertex.Index].Tolerance / 2 :
                Math.Min(limit, vertices[newVertex.Index].Tolerance) / 2;
            var uses = GetRadialEdgeUses(id);
            if (uses.Length != 2 || !source.Curve.TryBoundDistanceToPoint(new(cutAt), point, out var spatial) ||
                spatial > socketLimit)
                return false;
            foreach (var use in uses)
            {
                token.ThrowIfCancellationRequested();
                var face = GetFace(use.Face);
                var trim = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                var uv = trim.ParameterCurve;
                if (trim.Edge != id || !source.Interval.HasSameBounds(uv.DomainStart, uv.DomainEnd))
                    return false;
                while (uv is BoundedUvCurve bounded)
                    uv = bounded.Source;
                var form = face.NurbsForm;
                var domain = face.ModeledDomain ?? form.ActiveSurfaceBounds;
                var cutSide = atStart ? SplineKnotSide.Right : SplineKnotSide.Left;
                var cutUv = uv.Evaluate(cutAt, cutSide);
                var targetUv = anchor(use, cutUv);
                if (targetUv.Z != 0 || !domain.Contains(new(targetUv.X, targetUv.Y)))
                    return false;
                ICurve3d replacement;
                if (stockMeridian)
                {
                    // The original seam is an exact constant-U use whose V coordinate is its edge clock.
                    // Prove that authored identity on the parent before restricting both opposed occurrences.
                    if (use.Face != torus || targetUv.Y != cutAt ||
                        !ProveStockMeridian(source, uv, form, domain, targetUv.X, limit))
                        return false;
                    var pcurve = new BSplineCurve(1, [new(targetUv.X, range.Min, 0), new(targetUv.X, range.Max, 0)],
                        [range.Min, range.Min, range.Max, range.Max]);
                    replacements.Add(use, trim with { ParameterCurve = pcurve });
                    continue;
                }
                if (cutUv == targetUv)
                    replacement = new BoundedUvCurve(uv, range);
                else
                {
                    // Only the newly clamped end control is changed. The old spatial edge retains its
                    // parent clock and the new UV fit is certified against that complete retained interval.
                    if (BrepCurveGeometry.ReadExactAffineSpline(uv, range) is not { IsClamped: true } active ||
                        !range.HasSameBounds(active.DomainStart, active.DomainEnd))
                        return false;
                    var controls = active.ControlPoints.ToArray();
                    controls[atStart ? 0 : controls.Length - 1] = targetUv;
                    var fitted = BSplineCurve.FromControlNet(active.Degree, controls, active.Knots, active.Weights);
                    var other = atStart ? range.Max : range.Min;
                    var otherSide = atStart ? SplineKnotSide.Left : SplineKnotSide.Right;
                    var resolution = FaceUvRegion.ReadResolution(domain);
                    if (fitted.Evaluate(cutAt, cutSide).OffsetFrom(targetUv).Length > resolution ||
                        fitted.Evaluate(other, otherSide).OffsetFrom(uv.Evaluate(other, otherSide)).Length > resolution)
                        return false;
                    replacement = fitted;
                }

                var proof = replacement is BoundedUvCurve window ? window.Source : replacement;
                if (!Fits(proof))
                {
                    // The seam split can leave the remote torus control one rounding step beyond
                    // its exact U boundary. Canonicalize only that endpoint, then prove both the
                    // UV change and the whole lifted retained interval on the original edge clock.
                    if (use.Face != torus || replacement is not BSplineCurve { IsClamped: true } held)
                        return false;
                    var controls = held.ControlPoints.ToArray();
                    var remote = atStart ? controls.Length - 1 : 0;
                    var oldControl = controls[remote];
                    var u = domain.U.Clamp(oldControl.X);
                    var uvRoom = CertifiedGeometry.Gamma(16) * Math.Max(1, domain.MaximumMagnitude);
                    if (u == oldControl.X || Math.Abs(u - oldControl.X) > uvRoom ||
                        !domain.V.Contains(oldControl.Y) || oldControl.Z != 0)
                        return false;
                    for (var i = 0; i < controls.Length; i++)
                        if (i != remote && !domain.Contains(new(controls[i].X, controls[i].Y)))
                            return false;
                    controls[remote] = new(u, oldControl.Y, 0);
                    var canonical = BSplineCurve.FromControlNet(held.Degree, controls, held.Knots, held.Weights);
                    if (!CurveGapQueries.TryProveSplineCorrespondence(held, canonical, range, uvRoom, token, out var uvGap) ||
                        uvGap > uvRoom || !Fits(canonical))
                        return false;
                    replacement = canonical;
                }
                replacements.Add(use, trim with { ParameterCurve = replacement });

                bool Fits(ICurve3d parameterCurve) =>
                    CurveGapQueries.TryBoundLiftGapInDomain(source.Curve, parameterCurve, form, domain, range, limit, token,
                        out var gap, allowPolynomialTaylor: true, usePolynomialPieces: true) && gap <= limit;
            }
            edges[id.Index] = (source with { Interval = range, StartVertex = atStart ? newVertex : start,
                EndVertex = atStart ? end : newVertex }).WithNativeCarrier(source.IsNativeBareLine, source.NativeLineBasis);
            return true;
        }

        bool ProveStockMeridian(BrepEdge source, ICurve3d uv, BSplineSurface form, Bounds2d domain, double fixedU,
            double limit)
        {
            var clock = source.Interval;
            var boundaryRoundoff = CertifiedGeometry.Gamma(16) * Math.Max(1, domain.U.MaximumMagnitude);
            if (source.Curve is not BSplineCurve spatial || !clock.IsContainedBy(domain.V) ||
                fixedU != domain.U.Min && fixedU != domain.U.Max ||
                BrepCurveGeometry.ReadExactAffineSpline(uv, clock) is not
                    { Degree: 1, ControlPoints: [var low, var high] } line ||
                !line.Weights.IsEmpty && line.Weights[0] != line.Weights[1] ||
                low.X != high.X || Math.Abs(low.X - fixedU) > boundaryRoundoff ||
                low.Y != clock.Min || high.Y != clock.Max || low.Z != 0 || high.Z != 0)
                return false;
            var station = form.CreateIsoCurveAtU(fixedU, clock);
            return CurveGapQueries.TryBoundAlignedSplineControls(spatial, station, out var controlGap) && controlGap <= limit ||
                CurveGapQueries.TryProveSplineCorrespondence(spatial, station, clock, limit, token, out var bound) &&
                bound <= limit;
        }

        bool RewriteWall(BrepFaceId face, BrepLoopId id, (HashSet<BrepEdgeId> Old, BrepTrim[] New)[] changes)
        {
            var original = GetLoop(id);
            if (original.Vertex.HasValue || original.Edges.Length != original.TrimCount)
                return false;
            var trims = new BrepTrim[original.TrimCount];
            var tags = new int[trims.Length];
            for (var i = 0; i < trims.Length; i++)
            {
                var use = original.GetTrim(i);
                if (use.Edge is not { } edge)
                    return false;
                var occurrence = new BrepEdgeUseReference(face, 0, i, use.IsReversed);
                trims[i] = replacements.TryGetValue(occurrence, out var held) ? held : use;
                tags[i] = Array.FindIndex(changes, change => change.Old.Contains(edge));
            }
            var pivot = Array.IndexOf(tags, -1);
            if (pivot < 0)
                return false;
            var cycles = new List<BrepTrim>();
            var seen = new HashSet<int>();
            for (var i = 0; i < trims.Length; i++)
            {
                var slot = (pivot + i) % trims.Length;
                var change = tags[slot];
                if (change < 0)
                {
                    cycles.Add(trims[slot]);
                    continue;
                }
                if (!seen.Add(change))
                    return false;
                var count = 1;
                while (i + count < trims.Length && tags[(slot + count) % trims.Length] == change)
                    count++;
                if (count != changes[change].Old.Count)
                    return false;
                var enter = End(trims[(slot + trims.Length - 1) % trims.Length]);
                var exit = Start(trims[(slot + count) % trims.Length]);
                var path = changes[change].New;
                if (enter == exit && path is [var closed] && Start(closed) == enter && End(closed) == exit)
                {
                    var old = trims[slot];
                    var uv = old.ParameterCurve;
                    var increasing = uv.Evaluate(uv.DomainStart).X < uv.Evaluate(uv.DomainEnd, SplineKnotSide.Left).X;
                    cycles.Add(old.IsReversed == increasing ? Reverse(closed) : closed);
                }
                else if (!OrderReplacement(path, enter, exit, cycles))
                    return false;
                i += count - 1;
            }
            if (seen.Count != changes.Length || !Connected(cycles))
                return false;
            loops[id.Index] = new(cycles.ToArray());
            return true;
        }

        bool OrderReplacement(BrepTrim[] choices, BrepVertexId? from, BrepVertexId? to, List<BrepTrim> output)
        {
            var remaining = choices.ToList();
            while (remaining.Count > 0)
            {
                var matches = remaining.Where(trim => Start(trim) == from || End(trim) == from).ToArray();
                if (matches is not [var match])
                    return false;
                remaining.Remove(match);
                var take = Direct(match, from);
                output.Add(take);
                from = End(take);
            }
            return from == to;
        }

        bool OrderNewCycle(BrepTrim[] fixedTrims, BrepTrim[] free, out BrepTrim[] cycle)
        {
            cycle = [];
            var ordered = new List<BrepTrim> { fixedTrims[0] };
            var remaining = fixedTrims.Skip(1).Concat(free).ToList();
            while (remaining.Count > 0)
            {
                var at = End(ordered[^1]);
                var matches = remaining.Where(trim => Start(trim) == at ||
                    free.Any(item => item.Edge == trim.Edge) && End(trim) == at).ToArray();
                if (matches is not [var match])
                    return false;
                remaining.Remove(match);
                ordered.Add(Direct(match, at));
            }
            if (!Connected(ordered))
                return false;
            cycle = ordered.ToArray();
            return true;
        }

        bool MatchCapWinding(BrepLoopId id, BrepTrim[] cycle)
        {
            if (!Connected(cycle))
                return false;
            var old = GetFaceLoopUvOrientation(cap, id, token);
            var winding = ReadLoopOrientation(new BrepLoop(cycle), FaceUvRegion.ReadResolution(GetFace(cap).Surface.ActiveSurfaceBounds),
                token, requireConnected: true, out _);
            if (winding == BrepLoopOrientation.Undetermined || old == BrepLoopOrientation.Undetermined)
                return false;
            if (winding != old)
                SwapWinding(cycle);
            return true;
        }

        bool AddRound(BrepTrim[] cycle, BSplineSurface form, out BrepFaceId id)
        {
            id = default;
            if (!Connected(cycle))
                return false;
            var winding = ReadLoopOrientation(new BrepLoop(cycle), FaceUvRegion.ReadResolution(form.ActiveSurfaceBounds),
                token, requireConnected: true, out _);
            if (winding == BrepLoopOrientation.Undetermined)
                return false;
            var reversed = winding == BrepLoopOrientation.Clockwise;
            if (reversed)
                SwapWinding(cycle);
            id = new(faces.Count);
            faces.Add(new(form, [new(loops.Count)], reversed));
            loops.Add(new(cycle));
            return true;
        }

        BrepTrim Opposite(BrepFaceId face, BrepLoopId id, BrepEdgeId edge, ICurve3d parameters)
        {
            var loop = loops[id.Index];
            var kept = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).Single(trim => trim.Edge == edge);
            return new(edge, null, kept.IsReversed == ReadOutwardFaceUse(face).IsReversed, parameters);
        }

        bool Closes(BSplineCurve curve, double parameter, Point3d point) =>
            curve.TryBoundDistanceToPoint(new(parameter), point, out var gap) && gap <= zone / 2;

        BrepVertexId AddVertex(Point3d point, double limit)
        {
            var id = new BrepVertexId(vertices.Count);
            vertices.Add(new(point) { Tolerance = limit });
            return id;
        }

        BrepEdgeId AddEdge(ICurve3d curve, ParameterInterval clock, BrepVertexId from, BrepVertexId to)
        {
            var id = new BrepEdgeId(edges.Count);
            edges.Add(new(curve, clock, from, to) { Tolerance = zone });
            return id;
        }

        BrepTrim AddRail(Rail rail, BrepVertexId from, BrepVertexId to) =>
            new(AddEdge(rail.Curve, rail.Clock, rail.StartsAtFirst ? from : to, rail.StartsAtFirst ? to : from),
                null, false, rail.RetainedTrim);

        HashSet<BrepVertexId> EndsOf(BrepEdgeId[] ids)
        {
            var resultIds = new HashSet<BrepVertexId>();
            foreach (var id in ids)
                if (GetEdge(id) is { StartVertex: { } from, EndVertex: { } to })
                {
                    resultIds.Add(from);
                    resultIds.Add(to);
                }
            return resultIds;
        }

        bool Connected(IReadOnlyList<BrepTrim> trims) => trims.Count > 0 &&
            Enumerable.Range(0, trims.Count).All(i => End(trims[i]) == Start(trims[(i + 1) % trims.Count]));

        BrepVertexId? Start(BrepTrim trim) => trim.IsReversed ?
            edges[trim.Edge!.Value.Index].EndVertex : edges[trim.Edge!.Value.Index].StartVertex;

        BrepVertexId? End(BrepTrim trim) => trim.IsReversed ?
            edges[trim.Edge!.Value.Index].StartVertex : edges[trim.Edge!.Value.Index].EndVertex;

        BrepTrim Direct(BrepTrim trim, BrepVertexId? from) => Start(trim) == from ? trim : Reverse(trim);

        static BrepTrim Reverse(BrepTrim trim) => trim with { IsReversed = !trim.IsReversed };

        static void SwapWinding(BrepTrim[] cycle)
        {
            Array.Reverse(cycle);
            for (var i = 0; i < cycle.Length; i++)
                cycle[i] = Reverse(cycle[i]);
        }
    }
}