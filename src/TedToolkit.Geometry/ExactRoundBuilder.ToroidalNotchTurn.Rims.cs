// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record ToroidalNotchRims(BrepLoopId OuterLoop, BrepLoopId InnerLoop, BrepEdgeId[] Outer,
        BrepEdgeId[] Inner, BrepEdgeId[] Notch, BrepEdgeId FirstSide, BrepEdgeId SecondSide, BrepEdgeId Meridian);

    private readonly record struct ToroidalNotchRimUse(BrepVertexId From, BrepVertexId To,
        ParameterInterval Sweep, double FromU, double ToU);

    private static bool TryReadToroidalNotchRims(Brep body, BrepFaceId cap, BrepFaceId torus, BrepFaceId notch,
        [NotNullWhen(true)] out ToroidalNotchRims? result)
    {
        result = null;
        var inner = new List<BrepEdgeId>();
        var outer = new List<BrepEdgeId>();
        var cut = new List<BrepEdgeId>();
        BrepLoopId? outerLoop = null;
        BrepLoopId? innerLoop = null;
        foreach (var id in body.GetFace(cap).Loops)
        {
            var loop = body.GetLoop(id);
            var uses = loop.Edges;
            if (loop.Vertex.HasValue || uses.Length != loop.TrimCount || uses.IsEmpty)
                return false;
            var torusEdges = new List<BrepEdgeId>();
            var notchEdges = new List<BrepEdgeId>();
            var seen = new HashSet<BrepEdgeId>();
            foreach (var trim in uses)
            {
                if (!seen.Add(trim.Edge) || body.GetRadialEdgeUses(trim.Edge) is not [var a, var b] ||
                    (a.Face == cap) == (b.Face == cap) ||
                    body.GetEdge(trim.Edge) is not { StartVertex: not null, EndVertex: not null })
                    return false;
                var wall = a.Face == cap ? b.Face : a.Face;
                if (wall == torus)
                    torusEdges.Add(trim.Edge);
                else if (wall == notch)
                    notchEdges.Add(trim.Edge);
                else
                    return false;
            }
            if (torusEdges.Count == 0)
                return false;
            if (notchEdges.Count == 0)
            {
                if (innerLoop.HasValue)
                    return false;
                innerLoop = id;
                inner.AddRange(torusEdges);
            }
            else
            {
                if (outerLoop.HasValue)
                    return false;
                outerLoop = id;
                outer.AddRange(torusEdges);
                cut.AddRange(notchEdges);
            }
        }
        if (outerLoop is not { } outside || innerLoop is not { } inside || inner.Intersect(outer).Any())
            return false;

        var mouths = outer.SelectMany(Ends).Intersect(cut.SelectMany(Ends)).ToArray();
        if (mouths is not [var firstMouth, var secondMouth])
            return false;
        var sides = body.GetFaceEdgeIds(torus).Where(id =>
            body.GetRadialEdgeUses(id) is [var a, var b] &&
            ((a.Face, b.Face) == (torus, notch) || (a.Face, b.Face) == (notch, torus))).ToArray();
        var first = sides.Where(id => Ends(id).Contains(firstMouth)).ToArray();
        var second = sides.Where(id => Ends(id).Contains(secondMouth)).ToArray();
        var seams = body.GetFaceEdgeIds(torus).Where(id =>
            body.GetRadialEdgeUses(id) is [var a, var b] && a.Face == torus && b.Face == torus && a.IsUpper != b.IsUpper).ToArray();
        if (first is not [var firstSide] || second is not [var secondSide] || firstSide == secondSide ||
            seams is not [var seam] || !Ends(seam).Intersect(inner.SelectMany(Ends)).Any())
            return false;
        result = new(outside, inside, outer.ToArray(), inner.ToArray(), cut.ToArray(), firstSide, secondSide, seam);
        return true;

        BrepVertexId[] Ends(BrepEdgeId id) => body.GetEdge(id) is { StartVertex: { } a, EndVertex: { } b } ? [a, b] : [];
    }

    private static BSplineCurve? ReadToroidalNotchCapChain(Brep body, BrepFaceId cap, BrepFaceId wall,
        BrepEdgeId[] selected, BrepEdgeId meridianId, Frame3d frame, double radius, double height, bool closed, CancellationToken token)
    {
        var owner = body.GetFace(wall);
        var form = owner.NurbsForm;
        var domain = form.ActiveSurfaceBounds;
        var angularRoundoff = CertifiedGeometry.Gamma(32) * Math.Max(1, domain.U.MaximumMagnitude);
        var capFace = body.GetFace(cap);
        var wanted = selected.ToHashSet();
        if (wanted.Count == 0 || wanted.Count != selected.Length)
            return null;

        var loops = capFace.Loops.ToArray().Select(id => body.GetLoop(id))
            .Where(candidate => candidate.Edges.ToArray().Any(use => wanted.Contains(use.Edge))).ToArray();
        if (loops is not [var loop] || loop.Vertex.HasValue || loop.TrimCount < wanted.Count)
            return null;

        var count = loop.TrimCount;
        var onChain = Enumerable.Range(0, count).Select(i =>
            loop.GetTrim(i).Edge is { } id && wanted.Contains(id)).ToArray();
        var matching = onChain.Count(member => member);
        var starts = Enumerable.Range(0, count).Where(i => onChain[i] && !onChain[(i + count - 1) % count]).ToArray();
        if (matching != wanted.Count || (closed ? matching != count : starts.Length != 1))
            return null;

        BSplineCurve? row = null;
        var section = 0d;
        var chain = new List<ToroidalNotchRimUse>(matching);
        var found = new HashSet<BrepEdgeId>();
        for (var k = 0; k < matching; k++)
        {
            token.ThrowIfCancellationRequested();
            var slot = ((closed ? 0 : starts[0]) + k) % count;
            var capTrim = loop.GetTrim(slot);
            if (!onChain[slot] || capTrim.Edge is not { } id || !found.Add(id) ||
                body.GetEdge(id) is not { StartVertex: { } start, EndVertex: { } end, MassAttribute: null } edge ||
                body.GetRadialEdgeUses(id) is not [var a, var b] ||
                (a.Face, b.Face) != (cap, wall) && (a.Face, b.Face) != (wall, cap))
                return null;
            var shellUse = a.Face == wall ? a : b;
            var trim = body.GetLoop(owner.Loops[shellUse.LoopIndex]).GetTrim(shellUse.TrimIndex).ParameterCurve;
            var clock = edge.Interval;
            if (!clock.HasSameBounds(trim.DomainStart, trim.DomainEnd) ||
                BrepCurveGeometry.ReadExactAffineSpline(trim, clock) is not { Degree: 1, ControlPoints.Length: 2 } uv ||
                !uv.Weights.IsEmpty && uv.Weights[0] != uv.Weights[1])
                return null;
            var first = uv.ControlPoints[0];
            var last = uv.ControlPoints[1];
            if (first.Y != last.Y || first.X == last.X || !domain.V.Contains(first.Y))
                return null;
            var sweep = new ParameterInterval(first.X, last.X);
            if (!sweep.IsContainedBy(domain.U))
                return null;

            if (row is null)
            {
                section = first.Y;
                row = form.CreateIsoCurveAtV(section);
                var circle = new Circle3d(frame.Translate(new(0, 0, height - frame.Origin.Z)), radius);
                if (ConicSectionForm.FromSpline(circle, row) is not { Angles.Length: var angle } || angle < Math.Tau - 1e-11)
                    return null;
            }
            // Both this trim's fixed station and the common equator must lift over the original
            // edge clock. Lifting affine UV on a constant-V row uses an exact rational isocurve.
            if (Math.Abs(section - first.Y) > angularRoundoff ||
                BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, clock) is not { } carrier)
                return null;
            var room = Math.Min(body.Tolerance, edge.Tolerance > 0 ? edge.Tolerance : body.Tolerance) / 4;
            if (!(room > 0) || !Fits(row) ||
                !Fits(first.Y == section ? row : form.CreateIsoCurveAtV(first.Y)))
                return null;
            chain.Add(new(capTrim.IsReversed ? end : start, capTrim.IsReversed ? start : end, sweep,
                capTrim.IsReversed ? last.X : first.X, capTrim.IsReversed ? first.X : last.X));

            bool Fits(BSplineCurve full)
            {
                var lifted = full.Extract(sweep);
                if (first.X > last.X)
                    lifted = lifted.Reverse();
                return CurveGapQueries.TryProveSplineCorrespondence(carrier, lifted.Reparameterize(clock),
                    clock, room, token, out var gap) && gap <= room;
            }
        }

        var meridian = body.GetEdge(meridianId);
        var orderedUp = chain[0].FromU < chain[0].ToU;
        if (chain.Any(item => (item.FromU < item.ToU) != orderedUp))
            return null;
        var wraps = 0;
        for (var k = 0; k < chain.Count - (closed ? 0 : 1); k++)
        {
            var a = chain[k];
            var b = chain[(k + 1) % chain.Count];
            if (a.To != b.From)
                return null;
            if (Math.Abs(a.ToU - b.FromU) <= angularRoundoff)
                continue;
            var last = orderedUp ? domain.U.Max : domain.U.Min;
            var first = orderedUp ? domain.U.Min : domain.U.Max;
            if (!closed || Math.Abs(a.ToU - last) > angularRoundoff || Math.Abs(b.FromU - first) > angularRoundoff ||
                a.To != meridian.StartVertex && a.To != meridian.EndVertex || ++wraps > 1)
                return null;
        }

        var coverage = new ParameterInterval(chain.Min(item => item.Sweep.Min), chain.Max(item => item.Sweep.Max));
        if (wraps != (closed ? 1 : 0) ||
            (closed ? Math.Abs(coverage.Length - domain.U.Length) > angularRoundoff :
                coverage.Min <= domain.U.Min + angularRoundoff || coverage.Max >= domain.U.Max - angularRoundoff))
            return null;
        return row;
    }

    private static BSplineCurve? ReadToroidalNotchCylinderRow(Brep body, BrepFaceId cap, BrepFaceId notch,
        BrepEdgeId[] guides, CylinderFaceLabel label, double z, CancellationToken token)
    {
        var owner = body.GetFace(notch);
        var chart = owner.NurbsForm.ActiveSurfaceBounds;
        double? station = null;
        foreach (var id in guides)
        {
            token.ThrowIfCancellationRequested();
            if (body.GetRadialEdgeUses(id) is not [var a, var b] ||
                (a.Face, b.Face) != (cap, notch) && (a.Face, b.Face) != (notch, cap))
                return null;
            var use = a.Face == notch ? a : b;
            var raw = body.GetLoop(owner.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
            var clock = body.GetEdge(id).Interval;
            if (!clock.HasSameBounds(raw.DomainStart, raw.DomainEnd) ||
                BrepCurveGeometry.ReadExactAffineSpline(raw, clock) is not { } uv ||
                !chart.V.Contains(uv.ControlPoints[0].Y))
                return null;
            station ??= uv.ControlPoints[0].Y;
            foreach (var control in uv.ControlPoints)
                if (control.Y != station.Value || control.Z != 0)
                    return null;
        }
        if (station is not double v)
            return null;
        var row = owner.NurbsForm.CreateIsoCurveAtV(v);
        var circle = new Circle3d(label.Frame.Translate(new(0, 0, z - label.Frame.Origin.Z)), label.Radius);
        return ConicSectionForm.FromSpline(circle, row) is { Angles.Length: var sweep } && sweep >= Math.Tau - 1e-11
            ? row : null;
    }
}