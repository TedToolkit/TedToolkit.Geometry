// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Closes both prepared section mitres in the SolidCore #23151 rounded window.

using System.Diagnostics.CodeAnalysis;
using WindowRim = TedToolkit.Geometry.ExactRoundBuilder.PreparedUprightWindowRim;
using WindowRoundRails = TedToolkit.Geometry.ExactRoundBuilder.UprightWindowRoundRails;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal bool TryAssembleUprightWindowRound(WindowRim rim, WindowAssemblyRails rails, WindowRoundRails roundRails,
        double tolerance, CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? rounded, out BrepFaceId[] roundFaces)
    {
        rounded = null;
        roundFaces = [];
        if (TryPrepareWindowRetainedOpening(rim, rails, tolerance, cancellationToken) is not { } opening)
            return false;

        try
        {
            var retained = opening.Body;
            var sourceRails = new[] { opening.FirstCap, opening.FirstWall, opening.SecondCap, opening.SecondWall };
            var grown = BuildFill();
            if (grown is null || !grown.IsOrientedSheet || grown.CheckTopology(cancellationToken).Length != 0)
                return false;

            var sewn = BrepStitcher.ClosePreparedOpening(retained, grown, tolerance, opening.OutwardSenses,
                cancellationToken, out var origins);
            if (!IsValidRolloverClosure(sewn, sourceRails.Length, cancellationToken) ||
                (sewn.Body.Faces.Length, sewn.Body.Edges.Length, sewn.Body.Vertices.Length) !=
                    (_faces.Length + 2, _edges.Length + 4, _vertices.Length + 2))
                return false;

            var joined = new HashSet<BrepEdgeId>();
            var held = new Dictionary<BrepEdgeId, BrepEdgeId>();
            var joinedSlots = new bool[sourceRails.Length];
            var mitres = new BrepEdgeId?[2];
            for (var i = 0; i < origins.Length; i++)
            {
                var id = new BrepEdgeId(i);
                if (origins[i] is [var only])
                {
                    if (only < retained.Edges.Length)
                    {
                        if (sourceRails.Contains(new BrepEdgeId(only)) || !held.TryAdd(new(only), id))
                            return false;
                    }
                    else
                    {
                        var mitre = only - retained.Edges.Length - sourceRails.Length;
                        if ((uint)mitre >= (uint)mitres.Length || mitres[mitre].HasValue)
                            return false;
                        mitres[mitre] = id;
                    }
                    continue;
                }

                if (origins[i] is not [var a, var b])
                    return false;
                var source = Math.Min(a, b);
                var fill = Math.Max(a, b) - retained.Edges.Length;
                if ((uint)fill >= (uint)sourceRails.Length || sourceRails[fill].Index != source || joinedSlots[fill] ||
                    sewn.Body.GetRadialEdgeUses(id).Length != 2)
                    return false;
                joinedSlots[fill] = true;
                joined.Add(id);
            }

            if (joinedSlots.Any(present => !present) || mitres.Any(id => !id.HasValue) ||
                held.Count != retained.Edges.Length - sourceRails.Length)
                return false;
            var result = sewn.Body.MatchSewnTrimIntervals(joined, cancellationToken, makePortable: true);

            // Exact previously retained carriers, roles, and pcurve references
            // do not participate in any subsequent trim retiming.
            foreach (var (source, destination) in held)
            {
                if (!RetainsWindowEdge(retained, source, result, destination,
                        source == opening.FirstUpright || source == opening.SecondUpright))
                    return false;
            }
            var bands = new[] { new BrepFaceId(retained.Faces.Length), new BrepFaceId(retained.Faces.Length + 1) };
            if (!ReferenceEquals(result.GetFace(bands[0]).ProceduralBlend, rim.First.Form) ||
                !ReferenceEquals(result.GetFace(bands[1]).ProceduralBlend, rim.Second.Form))
                return false;
            foreach (var edge in joined.Concat(mitres.Select(id => id!.Value)))
                if (!result.TryBoundEdgeTrimGap(edge, Math.Min(tolerance, result.GetEdge(edge).Tolerance),
                        out _, cancellationToken))
                    return false;
            if (!result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !result.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return false;

            rounded = result;
            roundFaces = bands;
            return true;

            Brep? BuildFill()
            {
                BrepVertexId[] originals = [opening.FirstX, opening.SecondX, opening.FirstS, opening.SecondS];
                BrepVertex[] vertices = Array.ConvertAll(originals, retained.GetVertex);
                var map = originals.Select((id, index) => (id, index)).ToDictionary(pair => pair.id, pair => new BrepVertexId(pair.index));
                var capStart = new BrepVertexId(0);
                var capEnd = new BrepVertexId(1);
                var wallStart = new BrepVertexId(2);
                var wallEnd = new BrepVertexId(3);
                var edges = new List<BrepEdge>(6);
                foreach (var id in sourceRails)
                {
                    var edge = retained.GetEdge(id);
                    edges.Add(edge with { StartVertex = map[edge.StartVertex!.Value], EndVertex = map[edge.EndVertex!.Value] });
                }
                var a = rim.A.Mitre.Curve;
                var b = rim.B.Mitre.Curve;
                var mitreA = new BrepEdgeId(edges.Count);
                edges.Add(new(a, new(a.DomainStart, a.DomainEnd), capStart, wallStart) { Tolerance = tolerance });
                var mitreB = new BrepEdgeId(edges.Count);
                edges.Add(new(b, new(b.DomainStart, b.DomainEnd), capEnd, wallEnd) { Tolerance = tolerance });

                BrepTrim[][] paths =
                [
                    [Use(new(0), capStart, roundRails.FirstCapTrim), Use(mitreB, capEnd, rim.B.Mitre.FirstTrim),
                        Use(new(1), wallEnd, roundRails.FirstWallTrim), Use(mitreA, wallStart, rim.A.Mitre.FirstTrim)],
                    [Use(new(2), capStart, roundRails.SecondCapTrim), Use(mitreB, capEnd, rim.B.Mitre.SecondTrim),
                        Use(new(3), wallEnd, roundRails.SecondWallTrim), Use(mitreA, wallStart, rim.A.Mitre.SecondTrim)],
                ];
                // The two material-front cycles traverse each common mitre
                // in opposite directions before normalization to their UV charts.
                Array.Reverse(paths[1]);
                for (var i = 0; i < paths[1].Length; i++)
                    paths[1][i] = paths[1][i] with { IsReversed = !paths[1][i].IsReversed };
                var forms = new[] { rim.First.Form, rim.Second.Form };
                var loops = new BrepLoop[2];
                var faces = new BrepFace[2];
                var senses = new BrepFaceUse[4];
                for (var i = 0; i < paths.Length; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var path = paths[i];
                    var domain = forms[i].Domain;
                    var provisional = new BrepLoop(path);
                    if (!IsWindowTrimCycle(path, edges) ||
                        !HaveWindowRoundUvJoins(path, forms[i], tolerance, cancellationToken))
                        return null;
                    var winding = ReadLoopOrientation(provisional, FaceUvRegion.ReadResolution(domain), cancellationToken);
                    if (winding is not (BrepLoopOrientation.Clockwise or BrepLoopOrientation.Counterclockwise))
                        return null;
                    var reverse = winding == BrepLoopOrientation.Clockwise;
                    if (reverse)
                    {
                        Array.Reverse(path);
                        for (var j = 0; j < path.Length; j++)
                            path[j] = path[j] with { IsReversed = !path[j].IsReversed };
                    }
                    loops[i] = new(path);
                    faces[i] = new BrepFace(forms[i].NurbsForm, [new(i)], reverse).WithPreparedProceduralBlend(forms[i]);
                    senses[2 * i] = new(new(i), reverse);
                    senses[2 * i + 1] = new(new(i), !reverse);
                }
                return new(vertices, edges.ToArray(), loops, faces, [new(new(0), senses)], [new(true, [new(0)])], tolerance);

                BrepTrim Use(BrepEdgeId id, BrepVertexId from, BSplineCurve2d trim)
                {
                    var spatial = edges[id.Index];
                    if (from != spatial.StartVertex && from != spatial.EndVertex ||
                        !spatial.Interval.HasSameBounds(trim.DomainStart, trim.DomainEnd))
                        throw new ArgumentException("The rolling trim does not match the held spatial clock.");
                    return new(id, null, from == spatial.EndVertex, trim);
                }
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool HaveWindowRoundUvJoins(BrepTrim[] cycle, ProceduralBlendSurface3d form, double tolerance,
        CancellationToken cancellationToken)
    {
        var proof = new SurfaceDropBoundaryRepair(form.NurbsForm, form.Domain, cancellationToken);
        for (var i = 0; i < cycle.Length; i++)
        {
            var first = cycle[i];
            var second = cycle[(i + 1) % cycle.Length];
            var p = first.ParameterCurve.Evaluate(first.IsReversed ? first.ParameterCurve.DomainStart : first.ParameterCurve.DomainEnd);
            var q = second.ParameterCurve.Evaluate(second.IsReversed ? second.ParameterCurve.DomainEnd : second.ParameterCurve.DomainStart);
            if (!form.Domain.Contains(new(p.X, p.Y)) || !form.Domain.Contains(new(q.X, q.Y)))
                return false;
            if (p == q)
                continue;
            var u = new RoundedInterval(Math.Min(p.X, q.X), Math.Max(p.X, q.X));
            var v = new RoundedInterval(Math.Min(p.Y, q.Y), Math.Max(p.Y, q.Y));
            if (!proof.TryBoundPartials(u, v, out var speeds))
                return false;
            var debit = ((RoundedInterval)((RoundedInterval)p.X).TightSubtract(q.X).Magnitude).TightMultiply(speeds.X) +
                ((RoundedInterval)((RoundedInterval)p.Y).TightSubtract(q.Y).Magnitude).TightMultiply(speeds.Y);
            if (!(debit.High <= tolerance / 16))
                return false;
        }
        return true;
    }

    private static bool RetainsWindowEdge(Brep source, BrepEdgeId old, Brep target, BrepEdgeId held, bool upright)
    {
        var a = source.GetEdge(old);
        var b = target.GetEdge(held);
        if (!ReferenceEquals(a.Curve, b.Curve) || !Equals(a.CurveLabel, b.CurveLabel) || a.Interval != b.Interval ||
            a.Tolerance != b.Tolerance || source.GetRadialEdgeUses(old) is not [var near, var far] ||
            target.GetRadialEdgeUses(held) is not [_, _] ||
            !SameVertex(a.StartVertex, b.StartVertex) || !SameVertex(a.EndVertex, b.EndVertex))
            return false;
        return HasSameTrim(near) && HasSameTrim(far);

        bool SameVertex(BrepVertexId? first, BrepVertexId? second) =>
            first is { } oldVertex && second is { } heldVertex &&
            source.GetVertex(oldVertex).Point == target.GetVertex(heldVertex).Point &&
            source.GetVertex(oldVertex).Tolerance == target.GetVertex(heldVertex).Tolerance;

        bool HasSameTrim(BrepEdgeUseReference from)
        {
            var owner = source.GetFace(from.Face);
            var trim = source.GetLoop(owner.Loops[from.LoopIndex]).GetTrim(from.TrimIndex);
            foreach (var to in target.GetRadialEdgeUses(held))
            {
                var newOwner = target.GetFace(to.Face);
                if (!ReferenceEquals(owner.NurbsForm, newOwner.NurbsForm) || !ReferenceEquals(owner.Plane, newOwner.Plane))
                    continue;
                var replacement = target.GetLoop(newOwner.Loops[to.LoopIndex]).GetTrim(to.TrimIndex);
                if (trim.IsReversed != replacement.IsReversed ||
                    !ReferenceEquals(trim.ParameterCurve, replacement.ParameterCurve))
                    continue;
                return !upright || a.Interval.HasSameBounds(replacement.ParameterCurve.DomainStart, replacement.ParameterCurve.DomainEnd);
            }
            return false;
        }
    }
}
