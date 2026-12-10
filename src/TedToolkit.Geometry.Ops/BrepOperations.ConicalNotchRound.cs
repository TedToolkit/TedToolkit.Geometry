// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the selected short-seam turn of blend/seam_pieces.rs for a cone rim with a circular notch.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundConicalNotchSelection(BrepRecord body,
        ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken cancellationToken)
    {
        if (rounds.Length is not (3 or 5) || body.Faces.IsDefault ||
            !body.Faces.Any(face => face.SurfaceLabel is ConeSurfaceRecord { HalfAngleRadians: not 0 }) ||
            !body.Faces.Any(face => face.SurfaceLabel is CylinderSurfaceRecord))
            return null;
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        if (PrepareSelectedConicalNotchRound(source, rounds, cancellationToken) is not { } plan)
            return null;

        if (!plan.Body.TryAssembleConicalNotchRound(plan.Cap, plan.Cone, plan.Notch, plan.ConeGuide, plan.NotchGuides,
                plan.NotchGuides[1], plan.FirstSide, plan.SecondSide, plan.Radius, 1e-8, out var result, cancellationToken) ||
            result.Faces.Length != plan.Body.Faces.Length + 2)
            return null;
        var record = BrepConverter.ToRecordWithRadialUses(result);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        cancellationToken.ThrowIfCancellationRequested();
        return (record, [new(plan.Body.Faces.Length), new(plan.Body.Faces.Length + 1)]);
    }

    internal sealed record SelectedConicalNotchRound(Brep Body, BrepFaceId Cap, BrepFaceId Cone, BrepFaceId Notch,
        BrepEdgeId ConeGuide, BrepEdgeId[] NotchGuides, BrepEdgeId FirstSide, BrepEdgeId SecondSide, double Radius);

    private readonly record struct ConicalNotchPickUse(BrepEdgeId Id, BrepFaceId Wall, BrepVertexId From, BrepVertexId To,
        bool Reversed, ParameterInterval Clock, double V);

    private sealed record ConicalNotchPickRim(ConicalNotchPickUse[] Cone, ConicalNotchPickUse[] Notch,
        BrepEdgeId FirstSide, BrepEdgeId SecondSide);

    internal static SelectedConicalNotchRound? PrepareSelectedConicalNotchRound(Brep source,
        ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (rounds.Length is not (3 or 5) || !source.IsManifoldSolid || source.GetMaterialCensus() != (1, 0))
            return null;
        var radius = rounds[0].Radius;
        if (!(radius > 0 && double.IsFinite(radius)))
            return null;
        var picked = new HashSet<BrepEdgeId>();
        foreach (var round in rounds)
            if (round.Radius != radius || (uint)round.Edge.Index >= (uint)source.Edges.Length || !picked.Add(round.Edge))
                return null;

        try
        {
            var radial = source.GetRadialEdgeUses(rounds[0].Edge);
            if (radial is not [var a, var b] || a.Face == b.Face)
                return null;
            var capA = source.GetFace(a.Face).Plane is not null;
            var capB = source.GetFace(b.Face).Plane is not null;
            if (capA == capB)
                return null;
            var cap = capA ? a.Face : b.Face;
            var cone = ReadUniqueSelectedOwner<ConeFaceLabel>();
            var notch = ReadUniqueSelectedOwner<CylinderFaceLabel>();
            if (cone is not { } coneId || notch is not { } notchId || coneId == notchId ||
                source.GetFace(coneId).SurfaceLabel is not ConeFaceLabel { HalfAngleRadians: not 0 } label ||
                ReadConicalNotchPickRim(source, cap, coneId, notchId, conePieces: 2, cancellationToken) is not { } oldRim ||
                !picked.Contains(oldRim.Cone[0].Id) || !picked.Contains(oldRim.Cone[1].Id) ||
                !picked.Contains(oldRim.Notch[1].Id) ||
                picked.Count == 5 && (!picked.Contains(oldRim.Notch[0].Id) || !picked.Contains(oldRim.Notch[2].Id)) ||
                !HasSelectedShortConeSeam(source, coneId, oldRim.Cone, radius, cancellationToken))
                return null;

            var boundary = new List<IReadOnlyList<SurfaceBoundaryEdge>>(oldRim.Cone.Length);
            foreach (var pick in oldRim.Cone)
            {
                var edge = source.GetEdge(pick.Id);
                boundary.Add([new(edge.Curve, edge.Interval), new(edge.Curve, edge.Interval, IsReversed: true)]);
            }
            var placement = SurfaceSeams.PlaceInWidestGap(new ConeSurface3d(label.Frame, label.RadiusAtOrigin, label.HalfAngleRadians),
                boundary, source.Tolerance);
            if (placement is not { Sweep.Gap: { Length: > 0 }, Surface: ConeSurface3d shifted } ||
                !source.TryMoveConicalBandSeam(coneId, shifted.Frame.XAxis, out var candidate, cancellationToken) ||
                candidate.Faces.Length != source.Faces.Length ||
                !ReferenceEquals(candidate.GetFace(cap).Plane, source.GetFace(cap).Plane) ||
                !ReferenceEquals(candidate.GetFace(notchId).NurbsForm, source.GetFace(notchId).NurbsForm) ||
                ReadConicalNotchPickRim(candidate, cap, coneId, notchId, conePieces: 1, cancellationToken) is not { } moved ||
                !RetainsSide(oldRim.FirstSide, moved.FirstSide) || !RetainsSide(oldRim.SecondSide, moved.SecondSide))
                return null;

            for (var i = 0; i < oldRim.Notch.Length; i++)
                if (!RetainsGuide(oldRim.Notch[i].Id, moved.Notch[i].Id) || oldRim.Notch[i].Reversed != moved.Notch[i].Reversed)
                    return null;
            var newCone = candidate.GetEdge(moved.Cone[0].Id);
            foreach (var pick in oldRim.Cone)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var oldEdge = source.GetEdge(pick.Id);
                var midpoint = oldEdge.Curve.Evaluate(oldEdge.Interval.Midpoint);
                var reach = Math.Min(source.Tolerance, radius / 16);
                if (BrepCurveGeometry.SolvePoint(newCone, midpoint, new(CurvePointQuery.Intersect, reach, SingleResult: true))
                    is not [{ Parameters.Min: var at }] || !(newCone.Interval.Min < at && at < newCone.Interval.Max))
                    return null;
            }

            return new(candidate, cap, coneId, notchId, moved.Cone[0].Id, Array.ConvertAll(moved.Notch, entry => entry.Id),
                moved.FirstSide, moved.SecondSide, radius);

            BrepFaceId? ReadUniqueSelectedOwner<T>() where T : class, IBrepFaceLabel
            {
                BrepFaceId? result = null;
                foreach (var id in picked)
                {
                    if (OtherOwner(source, id, cap) is not { } wall || source.GetFace(wall).SurfaceLabel is not T)
                        continue;
                    if (result is { } existing && existing != wall)
                        return null;
                    result = wall;
                }
                return result;
            }

            bool RetainsGuide(BrepEdgeId oldId, BrepEdgeId newId) =>
                source.GetEdge(oldId) is { StartVertex: { } oldLow, EndVertex: { } oldHigh } old &&
                candidate.GetEdge(newId) is { StartVertex: { } newLow, EndVertex: { } newHigh } next &&
                SameHeldCarrier(old, next) && old.Interval == next.Interval && KeepsVertex(oldLow, newLow) && KeepsVertex(oldHigh, newHigh);

            bool RetainsSide(BrepEdgeId oldId, BrepEdgeId mouthId)
            {
                if (RetainsGuide(oldId, mouthId))
                    return true;
                if (source.GetEdge(oldId) is not { StartVertex: { } oldLow, EndVertex: { } oldHigh, MassAttribute: null } original ||
                    candidate.GetEdge(mouthId) is not { StartVertex: { } newLow, EndVertex: { } newHigh } mouth ||
                    !SameHeldCarrier(original, mouth) || !mouth.Interval.IsContainedBy(original.Interval) || mouth.Interval == original.Interval)
                    return false;

                // The new meridian may split a held cone/cylinder intersection below the mouth.
                // Keep the original basis and account for both children on its exact clock.
                var lowChild = mouth.Interval.Min == original.Interval.Min;
                if (lowChild ? !KeepsVertex(oldLow, newLow) : mouth.Interval.Max != original.Interval.Max || !KeepsVertex(oldHigh, newHigh))
                    return false;
                var cut = lowChild ? newHigh : newLow;
                var station = lowChild ? mouth.Interval.Max : mouth.Interval.Min;
                var rest = lowChild ? new ParameterInterval(station, original.Interval.Max) : new(original.Interval.Min, station);
                if (candidate.GetVertex(cut).Point != original.Curve.Evaluate(station))
                    return false;

                var incident = ReadConicalNotchIncident(candidate, cut);
                var continuations = incident.Where(id => id != mouthId && OtherOwner(candidate, id, coneId) == notchId).ToArray();
                if (incident.Length != 3 || continuations is not [var continuation] ||
                    candidate.GetEdge(continuation) is not { StartVertex: { } restLow, EndVertex: { } restHigh } remainder ||
                    remainder.Interval != rest || !SameHeldCarrier(original, remainder) ||
                    (lowChild ? restLow != cut || !KeepsVertex(oldHigh, restHigh) : restHigh != cut || !KeepsVertex(oldLow, restLow)))
                    return false;
                var meridian = incident.Single(id => id != mouthId && id != continuation);
                return candidate.GetRadialEdgeUses(meridian) is [var first, var second] &&
                    first.Face == coneId && second.Face == coneId && first.IsUpper != second.IsUpper;
            }

            bool KeepsVertex(BrepVertexId before, BrepVertexId after)
            {
                var original = source.GetVertex(before);
                var retained = candidate.GetVertex(after);
                return original.Point == retained.Point && original.Tolerance == retained.Tolerance &&
                    original.MassAttribute == retained.MassAttribute;
            }

            static bool SameHeldCarrier(BrepEdge before, BrepEdge after) =>
                ReferenceEquals(before.Curve, after.Curve) && before.Tolerance == after.Tolerance &&
                Equals(before.CurveLabel, after.CurveLabel) && before.MassAttribute == after.MassAttribute &&
                before.RayTraversalIsReversed == after.RayTraversalIsReversed;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static ConicalNotchPickRim? ReadConicalNotchPickRim(Brep body, BrepFaceId cap, BrepFaceId cone, BrepFaceId notch,
        int conePieces, CancellationToken cancellationToken)
    {
        const int notchPieces = 3;
        if (body.GetFace(cap) is not { Plane: not null, Loops: [var outer] })
            return null;
        var loop = body.GetLoop(outer);
        if (loop.TrimCount != conePieces + notchPieces || loop.Vertex.HasValue)
            return null;
        var uses = new ConicalNotchPickUse[loop.TrimCount];
        var distinct = new HashSet<BrepEdgeId>();
        for (var i = 0; i < uses.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var trim = loop.GetTrim(i);
            if (trim.Edge is not { } id || !distinct.Add(id) || OtherOwner(body, id, cap) is not { } wall ||
                (wall != cone && wall != notch) ||
                body.GetEdge(id) is not { StartVertex: { } a, EndVertex: { } b, MassAttribute: null } edge || a == b ||
                !ReadRegisteredConicalNotchRimUse(body, id, edge, wall, out var v))
                return null;
            uses[i] = new(id, wall, trim.IsReversed ? b : a, trim.IsReversed ? a : b, trim.IsReversed, edge.Interval, v);
        }

        var start = -1;
        for (var i = 0; i < uses.Length; i++)
        {
            var next = (i + 1) % uses.Length;
            if (uses[i].To != uses[next].From)
                return null;
            if (uses[i].Wall != notch || uses[next].Wall != cone)
                continue;
            if (start >= 0)
                return null;
            start = next;
        }
        if (start < 0)
            return null;
        var ordered = Enumerable.Range(0, uses.Length).Select(i => uses[(start + i) % uses.Length]).ToArray();
        var coneRun = ordered[..conePieces];
        var notchRun = ordered[conePieces..];
        if (coneRun.Any(use => use.Wall != cone || use.V != coneRun[0].V) ||
            notchRun.Any(use => use.Wall != notch || use.V != notchRun[0].V) ||
            !HasConicalNotchRimCircle(body.GetFace(notch), notchRun[0].V) ||
            !body.TryGetEdgeTurn(notchRun[^1].Id, coneRun[0].Id, coneRun[0].From, out var firstTurn) || firstTurn <= 1e-6 ||
            !body.TryGetEdgeTurn(coneRun[^1].Id, notchRun[0].Id, coneRun[^1].To, out var secondTurn) || secondTurn <= 1e-6)
            return null;

        // The portable Boolean can split one native notch arc at internal chart knots.
        // Only an uninterrupted, registered run on the same circular row can complete the pick.
        for (var i = 1; i < notchRun.Length; i++)
        {
            var previous = notchRun[i - 1];
            var next = notchRun[i];
            if (previous.Reversed != next.Reversed ||
                (previous.Reversed ? previous.Clock.Min != next.Clock.Max : previous.Clock.Max != next.Clock.Min) ||
                body.GetVertex(next.From).MassAttribute.HasValue || ReadConicalNotchIncident(body, next.From).Length != 2 ||
                !body.TryGetEdgeTurn(previous.Id, next.Id, next.From, out var turn) || turn > 1e-6)
                return null;
        }
        if (ReadSide(coneRun[0].From, coneRun[0].Id, notchRun[^1].Id) is not { } first ||
            ReadSide(coneRun[^1].To, coneRun[^1].Id, notchRun[0].Id) is not { } second || first == second)
            return null;
        return new(coneRun, notchRun, first, second);

        BrepEdgeId? ReadSide(BrepVertexId mouth, BrepEdgeId coneRim, BrepEdgeId notchRim)
        {
            var incident = ReadConicalNotchIncident(body, mouth);
            var rest = incident.Where(id => id != coneRim && id != notchRim).ToArray();
            return incident.Length == 3 && rest is [var id] && OtherOwner(body, id, cone) == notch ? id : null;
        }
    }

    private static bool HasConicalNotchRimCircle(BrepFace face, double v)
    {
        if (face.SurfaceLabel is not CylinderFaceLabel cylinder)
            return false;
        var row = face.NurbsForm.CreateIsoCurveAtV(v);
        var axis = cylinder.Frame.ZAxis;
        var station = row.Evaluate(row.DomainStart).GetSignedProjection(cylinder.Frame.Origin, axis);
        var frame = cylinder.Frame.Translate(axis.Scale(station));
        return ConicSectionForm.FromSpline(new Circle3d(frame, cylinder.Radius), row) is { Angles.Length: var sweep } &&
            sweep >= Math.Tau - CertifiedGeometry.Gamma(128) * Math.Tau;
    }

    private static bool ReadRegisteredConicalNotchRimUse(Brep body, BrepEdgeId id, BrepEdge edge, BrepFaceId wall, out double v)
    {
        v = default;
        var face = body.GetFace(wall);
        var form = face.NurbsForm;
        var domain = face.ModeledDomain ?? form.ActiveSurfaceBounds;
        var range = edge.Interval;
        foreach (var use in body.GetRadialEdgeUses(id))
        {
            if (use.Face != wall)
                continue;
            var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            if (trim.Edge != id || !range.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd) ||
                !(range.Length > 0) || !range.IsContainedBy(domain.U) ||
                BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, range) is not { } raw ||
                BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, range) is not { } spatial)
                return false;
            v = raw.Evaluate(range.Midpoint).Y;
            var path = new LineSegment3d(new(range.Min, v, 0), new(range.Max, v, 0)).ToBSplineCurve().Reparameterize(range);
            var chartSlack = CertifiedGeometry.Gamma(32) * Math.Max(1, domain.MaximumMagnitude);
            return domain.V.Contains(v) && raw.FitsAlignedCurve(path, chartSlack) &&
                spatial.FitsAlignedCurve(form.CreateIsoCurveAtV(v).Extract(range), Math.Min(body.Tolerance / 16, 1e-8));
        }
        return false;
    }

    private static bool HasSelectedShortConeSeam(Brep body, BrepFaceId cone, ConicalNotchPickUse[] pair, double radius,
        CancellationToken cancellationToken)
    {
        var joint = pair[0].To;
        var incident = ReadConicalNotchIncident(body, joint);
        if (incident.Length != 3 || body.GetVertex(joint).MassAttribute.HasValue ||
            !body.TryGetEdgeTurn(pair[0].Id, pair[1].Id, joint, out var turn) || turn > 1e-6)
            return false;
        var extras = incident.Where(id => id != pair[0].Id && id != pair[1].Id).ToArray();
        if (extras is not [var seam] || body.GetRadialEdgeUses(seam) is not [var a, var b] ||
            a.Face != cone || b.Face != cone || a.IsUpper == b.IsUpper)
            return false;
        var surface = body.GetFace(cone).NurbsForm;
        var domain = surface.ActiveSurfaceBounds;
        if (!surface.IsClosed(SurfaceParameterAxis.U, distanceTolerance: body.Tolerance) ||
            !body.TryEvaluateEdgeUseUv(a, new(cone, false), .5, out var u, recoverMissingTrim: false, cancellationToken: cancellationToken) ||
            !body.TryEvaluateEdgeUseUv(b, new(cone, false), .5, out var v, recoverMissingTrim: false, cancellationToken: cancellationToken) ||
            u.IsProjected || v.IsProjected)
            return false;
        var slack = CertifiedGeometry.Gamma(32) * Math.Max(1, domain.MaximumMagnitude);
        if (Math.Abs(Math.Min(u.Point.X, v.Point.X) - domain.U.Min) > slack ||
            Math.Abs(Math.Max(u.Point.X, v.Point.X) - domain.U.Max) > slack || Math.Abs(u.Point.Y - v.Point.Y) > slack)
            return false;
        return IsShort(body.GetEdge(pair[0].Id)) || IsShort(body.GetEdge(pair[1].Id));

        bool IsShort(BrepEdge edge) => edge.Curve.TryProveLengthAtMost(edge.Interval, radius, out var atMost, 256, cancellationToken) && atMost;
    }

    private static BrepFaceId? OtherOwner(Brep body, BrepEdgeId edge, BrepFaceId given) =>
        body.GetRadialEdgeUses(edge) is [var a, var b] && a.Face != b.Face ?
            a.Face == given ? b.Face : b.Face == given ? a.Face : null : null;

    private static BrepEdgeId[] ReadConicalNotchIncident(Brep body, BrepVertexId vertex)
    {
        var result = new List<BrepEdgeId>(3);
        for (var i = 0; i < body.Edges.Length; i++)
            if (body.Edges[i].StartVertex == vertex || body.Edges[i].EndVertex == vertex)
                result.Add(new(i));
        return [.. result];
    }
}
