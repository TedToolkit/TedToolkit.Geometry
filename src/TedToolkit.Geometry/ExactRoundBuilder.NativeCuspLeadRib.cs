// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/fillet_geom/p5.rs::tangent_end_rib for the convex lead.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryFitNativeCuspLeadRib(Brep lead, BrepEdgeId remnant, BrepFaceId roundId,
        double fitTolerance, double radius, CancellationToken cancellationToken,
        out BrepEdgeId ribId, out BSplineCurve? spatial, out BSplineCurve? filletUv, out BSplineCurve? endUv,
        out BrepFace? preparedCap)
    {
        ribId = default;
        spatial = filletUv = endUv = null;
        preparedCap = null;
        cancellationToken.ThrowIfCancellationRequested();

        var held = lead.GetEdge(remnant);
        var heldUses = lead.GetRadialEdgeUses(remnant);
        var roundFace = lead.GetFace(roundId);
        if (heldUses.Length != 2 || roundFace.Loops.Length != 1 || roundFace.SurfaceLabel is not CylinderFaceLabel ||
            held.StartVertex is not { } start || held.EndVertex is not { } end || start == end)
            return false;

        var round = roundFace.Surface;
        BrepTrim? ribOnRound = null;
        BrepTrim? ribOnCap = null;
        BrepFace? cap = null;
        var tangentIsFirst = false;
        var roundLoop = lead.GetLoop(roundFace.Loops[0]);
        for (var i = 0; i < roundLoop.TrimCount; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var onRound = roundLoop.GetTrim(i);
            if (onRound.Edge is not { } id || id == remnant)
                continue;
            var edge = lead.GetEdge(id);
            if (edge.StartVertex is not { } a || edge.EndVertex is not { } b || a == b)
                continue;
            var startJoins = a == start || a == end;
            var endJoins = b == start || b == end;
            if (startJoins == endJoins)
                continue;
            foreach (var use in lead.GetRadialEdgeUses(id))
            {
                if (use.Face == roundId || use.Face != heldUses[0].Face && use.Face != heldUses[1].Face)
                    continue;
                var side = lead.GetFace(use.Face);
                if (side.SurfaceLabel is not CylinderFaceLabel)
                    continue;
                if (ribOnRound.HasValue)
                    return false;
                cap = side;
                ribOnRound = onRound;
                ribOnCap = lead.GetLoop(side.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                ribId = id;
                tangentIsFirst = !startJoins;
            }
        }

        if (ribOnRound is not { } roundTrim || ribOnCap is not { } capTrim || cap is null ||
            !TryContinueNativeCuspLeadCap(cap, radius, out preparedCap))
            return false;
        var capSurface = preparedCap.Surface;
        var heldRib = lead.GetEdge(ribId);
        var first = ReadEnd(tangentIsFirst, out var firstSection);
        var last = ReadEnd(!tangentIsFirst, out var lastSection);
        if (firstSection == lastSection || first.Along == last.Along)
            return false;

        // The tangent Cone/Cone end uses the ordinary stations without the
        // regular torus/plane span certificate.
        if (!TryFitNativeRegularTangentRib(round, capSurface, firstSection, lastSection,
                sectionIsU: false, reverse: !tangentIsFirst, adaptive: false, first, last, fitTolerance,
                Solve, null, cancellationToken, out var fitted, out _))
            return false;
        (spatial, filletUv, endUv) = (fitted.Spatial, fitted.FilletUv, fitted.EndUv);
        return true;

        NativeTangentRibStation ReadEnd(bool atStart, out double section)
        {
            var fit = roundTrim.ParameterCurve;
            var endFit = capTrim.ParameterCurve;
            var uv = fit.Evaluate(atStart ? fit.DomainStart : fit.DomainEnd);
            var endParameters = endFit.Evaluate(atStart ? endFit.DomainStart : endFit.DomainEnd);
            var point = lead.GetVertex(atStart ? heldRib.StartVertex!.Value : heldRib.EndVertex!.Value).Point;
            section = uv.Y;
            return new(uv.X, new(endParameters.X, endParameters.Y), point);
        }

        NativeTangentRibStation? Solve(double section, double along, Point2d uv) =>
            SolveNativeRegularTangentRibPoint(round, capSurface, sectionIsU: false, section, along, uv,
                first.Along, last.Along, settle: false, cancellationToken);
    }
}
