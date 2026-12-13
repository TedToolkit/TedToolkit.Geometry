// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Joins the two chamfer faces on the bounded section mitres from blend/blend_corner/section_mitre.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal readonly record struct UprightChamferAssemblyRail(BrepEdgeId Edge, BSplineCurve2d Trim, bool RetainedRunsForward);

    internal sealed record UprightChamferFacePair(BrepLoop ExteriorLoop, BrepFace Exterior,
        BrepLoop NotchLoop, BrepFace Notch);

    internal static bool TryBuildUprightMitredChamferFaces(ExactRoundBuilder.UprightChamferMitres mitres,
        ProceduralBlendSurface3d exterior, ProceduralBlendSurface3d notch, List<BrepEdge> edges,
        UprightChamferAssemblyRail exteriorCap, UprightChamferAssemblyRail exteriorWall,
        UprightChamferAssemblyRail notchCap, UprightChamferAssemblyRail notchWall,
        BrepEdgeId firstMitre, BrepEdgeId lastMitre, BrepLoopId exteriorLoop, BrepLoopId notchLoop,
        CancellationToken token, out UprightChamferFacePair? faces)
    {
        faces = null;
        token.ThrowIfCancellationRequested();
        BrepEdgeId[] all = [exteriorCap.Edge, exteriorWall.Edge, notchCap.Edge, notchWall.Edge, firstMitre, lastMitre];
        if (all.Distinct().Count() != all.Length || all.Any(edge => (uint)edge.Index >= (uint)edges.Count) ||
            exteriorLoop == notchLoop || !ReferenceEquals(edges[firstMitre.Index].Curve, mitres.First.Curve) ||
            !ReferenceEquals(edges[lastMitre.Index].Curve, mitres.Last.Curve))
            return false;

        if (!TryBuildFace(exterior, exteriorCap, exteriorWall, mitres.First.ExteriorTrim, mitres.Last.ExteriorTrim,
                exteriorLoop, out var exteriorBoundary, out var exteriorFace, out var exteriorFirstReversed) ||
            !TryBuildFace(notch, notchCap, notchWall, mitres.First.NotchTrim, mitres.Last.NotchTrim,
                notchLoop, out var notchBoundary, out var notchFace, out var notchFirstReversed) ||
            exteriorFirstReversed == notchFirstReversed)
            return false;
        faces = new(exteriorBoundary, exteriorFace, notchBoundary, notchFace);
        return true;

        bool TryBuildFace(ProceduralBlendSurface3d form, UprightChamferAssemblyRail cap, UprightChamferAssemblyRail wall,
            BSplineCurve2d firstUv, BSplineCurve2d lastUv, BrepLoopId loopId, out BrepLoop loop, out BrepFace face,
            out bool firstReversed)
        {
            loop = null!;
            face = null!;
            firstReversed = false;
            var capTrim = new BrepTrim(cap.Edge, null, cap.RetainedRunsForward, cap.Trim);
            var wallTrim = new BrepTrim(wall.Edge, null, wall.RetainedRunsForward, wall.Trim);
            var first = new BrepTrim(firstMitre, null, false, firstUv);
            var last = new BrepTrim(lastMitre, null, false, lastUv);
            if (End(capTrim) is not { } capEnd)
                return false;
            firstReversed = Start(first) != capEnd;
            var exit = firstReversed ? last : first;
            var enter = firstReversed ? first : last;
            BrepTrim[] cycle = [capTrim, exit, wallTrim, enter with { IsReversed = true }];
            if (!IsWindowTrimCycle(cycle, edges) || cycle.Select(Start).Distinct().Count() != 4 ||
                cycle.Any(trim => !edges[trim.Edge!.Value.Index].Interval.HasSameBounds(
                    trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd)))
                return false;

            loop = new(cycle);
            var winding = ReadLoopOrientation(loop, FaceUvRegion.ReadResolution(form.Domain),
                token, requireConnected: true, out _);
            if (winding is not (BrepLoopOrientation.Clockwise or BrepLoopOrientation.Counterclockwise))
                return false;
            var reverse = winding == BrepLoopOrientation.Clockwise;
            if (reverse)
            {
                Array.Reverse(cycle);
                for (var i = 0; i < cycle.Length; i++)
                    cycle[i] = cycle[i] with { IsReversed = !cycle[i].IsReversed };
                loop = new(cycle);
            }
            face = new BrepFace(form.NurbsForm, [loopId], reverse).WithPreparedProceduralBlend(form);
            return true;
        }

        BrepVertexId? Start(BrepTrim trim)
        {
            var edge = edges[trim.Edge!.Value.Index];
            return trim.IsReversed ? edge.EndVertex : edge.StartVertex;
        }

        BrepVertexId? End(BrepTrim trim)
        {
            var edge = edges[trim.Edge!.Value.Index];
            return trim.IsReversed ? edge.StartVertex : edge.EndVertex;
        }
    }
}
