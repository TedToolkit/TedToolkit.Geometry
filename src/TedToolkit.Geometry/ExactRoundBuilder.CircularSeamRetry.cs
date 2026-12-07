// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the seam run-ons and the temporary cylinder chart in blend/blend_corner/rollover.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryRetryOpenRoundsAcrossSeams(Brep body, ReadOnlySpan<BrepEdgeId> selected, double radius, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? result, out IReadOnlyList<BrepFaceId> roundFaces)
    {
        result = null;
        roundFaces = [];
        var inputs = selected.ToArray();
        if (inputs.Distinct().Count() != inputs.Length)
            return false;
        try
        {
            var requests = Array.ConvertAll(inputs, id => new BrepEdgeRound(id, radius));
            var turns = body.PlanRoundChainSeamRetry(requests, cancellationToken);
            if (turns.Length == 0)
                return false;
            var locations = inputs.Concat(turns.SelectMany(turn => turn.Guides)).Distinct().ToDictionary(id => id);
            var restores = new List<OpenRoundSeamRestore>();
            var working = body;
            foreach (var turn in turns)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!working.TryReadCylindricalBandSeamDirection(turn.Face, out var original) ||
                    !working.TryMoveCylindricalBandSeam(turn.Face, turn.Surface.Frame.XAxis, out var shifted, cancellationToken))
                    return false;
                foreach (var input in locations.Keys.ToArray())
                {
                    if (!TryRemapRoundAcrossSeam(working, shifted, locations[input], tolerance, out var current))
                        return false;
                    locations[input] = current;
                }
                restores.Add(new(turn, original));
                working = shifted;
            }
            var guides = inputs.Select(id => locations[id]).Distinct().ToArray();
            var chosen = guides.ToHashSet();
            if (turns.SelectMany(turn => turn.Guides).Any(id => !chosen.Contains(locations[id])))
                return false;
            var authoredSupports = restores.Select(restore => working.GetFace(restore.Turn.Face).NurbsForm).ToArray();
            if (!TryInsertPreparedOpenBlends(working, guides, radius, chamfer: false, tolerance, cancellationToken,
                    out var rounded, out var inserted, restoreWholeSections: restores.All(restore => restore.Turn.HasWholeJointSection)))
                return false;

            var byGuide = guides.Select((id, i) => (id, face: inserted[i])).ToDictionary(item => item.id, item => item.face);
            var reports = inputs.Select(id => byGuide[locations[id]]).ToArray();
            var walls = new BrepFaceId[restores.Count];
            for (var i = 0; i < restores.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var restore = restores[i];
                var wall = restore.Turn.Face;
                if (wall.Index >= rounded.Faces.Length || !ReferenceEquals(rounded.GetFace(wall).NurbsForm, authoredSupports[i]))
                {
                    var matches = Enumerable.Range(0, rounded.Faces.Length).Select(index => new BrepFaceId(index))
                        .Where(id => ReferenceEquals(rounded.GetFace(id).NurbsForm, authoredSupports[i])).ToArray();
                    if (matches.Length != 1)
                        return false;
                    wall = matches[0];
                }
                walls[i] = wall;
                if (restore.Turn.HasWholeJointSection &&
                    !TryKeepRoundJointsAtSeam(body, restore, locations, byGuide, inputs, reports, ref rounded, tolerance, cancellationToken))
                    return false;
                if (!rounded.TryMoveCylindricalBandSeam(wall, restore.Direction, out var restored, cancellationToken))
                    return false;
                rounded = restored;
            }
            var restoredEdges = new HashSet<BrepEdgeId>();
            foreach (var wall in walls)
                restoredEdges.UnionWith(rounded.GetFaceEdgeIds(wall));
            result = rounded.MatchSewnTrimIntervals(restoredEdges, cancellationToken, makePortable: true);
            roundFaces = Array.AsReadOnly(reports);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryRemapRoundAcrossSeam(Brep before, Brep after, BrepEdgeId picked, double tolerance, out BrepEdgeId result)
    {
        result = default;
        var support = before.GetRadialEdgeUses(picked);
        if (support.Length != 2 || support[0].Face == support[1].Face)
            return false;
        var first = support[0].Face;
        var second = support[1].Face;
        var guide = before.GetEdge(picked);
        BrepEdgeId? mapped = null;
        foreach (var id in after.GetFaceEdgeIds(first))
        {
            var uses = after.GetRadialEdgeUses(id);
            if (uses.Length != 2 || uses[0].Face == uses[1].Face || uses[0].Face != second && uses[1].Face != second ||
                !CoversRoundGuide(after.GetEdge(id), guide, tolerance))
                continue;
            if (mapped.HasValue)
                return false;
            mapped = id;
        }
        if (mapped is not { } edge)
            return false;
        result = edge;
        return true;
    }

    private static bool CoversRoundGuide(BrepEdge candidate, BrepEdge guide, double tolerance)
    {
        if (ReferenceEquals(candidate.Curve, guide.Curve) &&
            candidate.Interval.Contains(guide.Interval.Min) && candidate.Interval.Contains(guide.Interval.Max))
            return true;
        if (!TryReadOpenCircle(candidate, tolerance / 8, out var target, out var sweep) ||
            !TryReadOpenCircle(guide, tolerance / 8, out var source, out var occupied) ||
            target.Center.OffsetFrom(source.Center).Length > tolerance / 4 ||
            Math.Abs(target.Radius - source.Radius) > tolerance / 4 ||
            target.Frame.ZAxis.Cross(source.Frame.ZAxis).Length * target.Radius > tolerance / 4)
            return false;

        var start = candidate.Curve.EvaluateJet(candidate.Interval.Min, SplineKnotSide.Right);
        var first = guide.Curve.EvaluateJet(guide.Interval.Min, SplineKnotSide.Right);
        var last = guide.Curve.Evaluate(guide.Interval.Max, SplineKnotSide.Left);
        var radial = start.Position.OffsetFrom(target.Center);
        var withSource = first.Position.OffsetFrom(source.Center).Cross(first.FirstDerivative);
        if (!radial.Cross(start.FirstDerivative).TryNormalizeDirection(out var axis))
            return false;
        var origin = withSource.Dot(axis) > 0 ? first.Position : last;
        var following = origin.OffsetFrom(target.Center);
        var angle = Math.Atan2(axis.Dot(radial.Cross(following)), radial.Dot(following));
        var slack = tolerance / target.Radius;
        if (angle < -slack)
            angle += Math.Tau;
        return angle >= -slack && angle + occupied <= sweep + slack;
    }

    private static bool TryKeepRoundJointsAtSeam(Brep original, OpenRoundSeamRestore restore,
        IReadOnlyDictionary<BrepEdgeId, BrepEdgeId> locations, IReadOnlyDictionary<BrepEdgeId, BrepFaceId> byGuide,
        BrepEdgeId[] inputs, BrepFaceId[] reports, ref Brep body, double tolerance, CancellationToken cancellationToken)
    {
        // SolidCore keeps the shared round section when the two original solvers can meet there.
        // Divide the round on the same ruling before restoring the wall's seam.
        foreach (var group in restore.Turn.Guides.GroupBy(id => locations[id]))
        {
            if (group.Count() < 2)
                continue;
            var face = byGuide[group.Key];
            var before = body.GetFace(face);
            var spline = before.Surface;
            var domain = spline.ActiveSurfaceBounds;
            if (before.SurfaceLabel is not TorusFaceLabel torus ||
                RoundRulingParameter(spline, torus.Frame, restore.Direction, tolerance) is not { } station)
                return false;
            var rib = ReadRuling(station);
            if (body.SplitFaceByCurves(face, [rib], Math.Max(tolerance, 1e-9), cancellationToken) is not { } cut ||
                cut.Regions.Length != 2)
                return false;
            var divided = cut.Body.MatchSewnTrimIntervals(face.Index, cancellationToken, makePortable: true);
            var capJoint = spline.Evaluate(station, domain.V.Max);
            if (HasUnresolvedCliffImprint(divided, cut.Regions.Select(region => region.Face), torus.Frame, capJoint,
                    ReadRolloverImprintTolerance(original, group, cancellationToken), tolerance, cancellationToken))
                return false;
            for (var i = 0; i < reports.Length; i++)
            {
                if (locations[inputs[i]] != group.Key)
                    continue;
                var picked = original.GetEdge(inputs[i]);
                var point = picked.Curve.Evaluate(picked.Interval.Midpoint);
                var vector = point.OffsetFrom(torus.Frame.Origin);
                var axis = torus.Frame.ZAxis;
                if (!vector.Subtract(axis.Scale(vector.Dot(axis))).TryNormalizeDirection(out var radial) ||
                    RoundRulingParameter(spline, torus.Frame, radial, tolerance) is not { } parameter)
                    return false;
                var test = ReadRuling(parameter);
                BrepFaceId? owner = null;
                foreach (var region in cut.Regions)
                {
                    if (!ContainsRuling(region.Face, test))
                        continue;
                    if (owner.HasValue)
                        return false;
                    owner = region.Face;
                }
                if (owner is not { } selected)
                    return false;
                reports[i] = selected;
            }
            body = divided;

            CurveOnSurface ReadRuling(double u) => new(spline,
                new LineSegment3d(new(u, domain.V.Min, 0), new(u, domain.V.Max, 0)).ToBSplineCurve().Reparameterize(domain.V));

            bool ContainsRuling(BrepFaceId fragment, CurveOnSurface test)
            {
                foreach (var part in divided.ClassifyFaceCurve(fragment, test, tolerance, cancellationToken).Intervals)
                    if (part.Midpoint.Classification.Location == BrepFacePointLocation.Interior)
                        return true;
                return false;
            }
        }
        return true;
    }

    private static double ReadRolloverImprintTolerance(Brep source, IEnumerable<BrepEdgeId> guides,
        CancellationToken cancellationToken)
    {
        // SetFilletParameters uses four times the measured guide accuracy. The trim executive
        // takes the largest sheet/solver tolerance and tests support coincidence at ten times it.
        var approximation = source.Tolerance;
        foreach (var guide in guides)
        {
            var stored = source.GetEdge(guide).Tolerance;
            var accuracy = stored > 0 ? stored : source.Tolerance;
            if (accuracy > source.Tolerance)
            {
                var gap = source.Tolerance;
                foreach (var occurrence in source.GetRadialEdgeUses(guide))
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (source.TryGetMaximumEdgeFaceGap(occurrence, out var measured, cancellationToken))
                        gap = Math.Max(gap, measured.Target.Distance);
                }
                accuracy = Math.Min(accuracy, gap);
            }
            approximation = Math.Max(approximation, 4 * accuracy);
        }
        return 10 * approximation;
    }

    private static bool HasUnresolvedCliffImprint(Brep body, IEnumerable<BrepFaceId> fragments, Frame3d round,
        Point3d joint, double imprintTolerance, double fitTolerance, CancellationToken cancellationToken)
    {
        foreach (var face in fragments)
        {
            var edges = body.GetFaceEdgeIds(face).ToArray();
            foreach (var railId in edges)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var rail = body.GetEdge(railId);
                if (rail.StartVertex is not { } start || rail.EndVertex is not { } finish || start == finish)
                    continue;
                var p = body.GetVertex(start).Point;
                var q = body.GetVertex(finish).Point;
                var far = p.OffsetFrom(joint).Length <= fitTolerance ? finish :
                    q.OffsetFrom(joint).Length <= fitTolerance ? start : (BrepVertexId?)null;
                if (far is null || Math.Abs(body.GetVertex(far.Value).Point.OffsetFrom(joint).Dot(round.ZAxis)) > fitTolerance)
                    continue;
                foreach (var cliffId in edges)
                {
                    var cliff = body.GetEdge(cliffId);
                    if (cliffId == railId || cliff.StartVertex != far && cliff.EndVertex != far)
                        continue;
                    foreach (var use in body.GetRadialEdgeUses(cliffId))
                    {
                        if (use.Face != face && body.GetFace(use.Face).SurfaceLabel is CylinderFaceLabel root &&
                            root.Frame.ZAxis.Cross(round.ZAxis).Length <= AngularRoundoff &&
                            IsLooseContact(rail, root))
                            return true;
                    }
                }
            }
        }
        return false;

        bool IsLooseContact(BrepEdge rail, CylinderFaceLabel root)
        {
            // A rail reaching the cliff only within the imprint tolerance would be inserted
            // on the root as well as the cap. Refuse before constructing that extra edge use.
            var gap = 0d;
            for (var i = 0; i <= 4; i++)
            {
                var point = rail.Curve.Evaluate(rail.Interval.Evaluate(i / 4d));
                var local = root.Frame.ToLocal(point);
                gap = Math.Max(gap, Math.Abs(double.Hypot(local.X, local.Y) - root.Radius));
            }
            return gap > fitTolerance && gap <= imprintTolerance;
        }
    }

    private static double? RoundRulingParameter(BSplineSurface spline, Frame3d frame, Vector3d radial, double tolerance)
    {
        var bounds = spline.ActiveSurfaceBounds;
        var rail = spline.CreateIsoCurveAtV(bounds.V.Min);
        var relative = rail.Evaluate(bounds.U.Min).OffsetFrom(frame.Origin);
        var height = relative.Dot(frame.ZAxis);
        var radius = relative.Subtract(frame.ZAxis.Scale(height)).Length;
        var point = frame.Origin.Along(frame.ZAxis, height).Along(radial, radius);
        return Brep.FindInteriorRimParameter(new(rail, bounds.U, null, null), point, tolerance);
    }

    private readonly record struct OpenRoundSeamRestore(BrepRoundChainSeamTurn Turn, Vector3d Direction);
}
