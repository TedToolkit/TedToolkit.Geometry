// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the inward offset and opening-wall construction in offset/offset_executive/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryShellMitredBottomOpening(BrepFaceId opening, double wall, double tolerance,
        CancellationToken cancellationToken, ShellLineage? lineage = null)
    {
        if (TryReadMitredBottomOpeningStock(opening, wall, cancellationToken) is not { } stock ||
            !HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
            return null;

        var radius = stock.Radius;
        var insetRadius = radius - wall;
        var width = stock.Width;
        var depth = stock.Depth;
        var height = stock.Height;
        var scale = Math.Max(width, Math.Max(depth, height));
        var budget = ((RoundedInterval)scale).TightMultiply(CertifiedGeometry.Gamma(1024)).High;
        if (!(budget > 0 && budget < tolerance / 8 && stock.GeometryError < wall / 8 &&
            insetRadius > tolerance && radius < 2 * wall &&
            Math.Min(width, depth) - 2 * radius > tolerance && height - wall - radius > tolerance))
            return null;

        // Above the step the four displaced cylinders have radius R-t. Below it the full
        // opening retains its authored footprint and is continued inward by four planar walls.
        cancellationToken.ThrowIfCancellationRequested();
        var upper = BrepPrimitives.CreateMixedBoxRounds(At(wall, wall, wall), new(width - 2 * wall, depth - 2 * wall, height - 2 * wall),
            [3, 3, 3, 3, 0, 0, 0, 0], [insetRadius, insetRadius, insetRadius, insetRadius, 0, 0, 0, 0], tolerance);
        var step = BrepPrimitives.CreateBox(At(radius, radius, 0), width - 2 * radius, depth - 2 * radius, wall);
        if (AlignGeneratedMitres(upper, budget, cancellationToken) is not { } aligned ||
            ReadPortal(step, wall) is not { } stepTop || ReadPortal(aligned, wall) is not { } upperBottom ||
            Join(step, stepTop, aligned, upperBottom, subtract: false) is not { } combined ||
            CoverGeneratedPortalRoundoff(combined, budget, cancellationToken) is not { } cavity ||
            ReadPortal(cavity, 0) is not { } portal)
            return null;

        ShellLineage? assembly = null;
        MitredBottomCavityOrigins? cavityOrigins = null;
        if (lineage is not null)
        {
            if (ReadPortal(step, 0) is not { } stepBottom || ReadPortal(aligned, height - wall) is not { } upperLid ||
                ReadMitredBottomCavityOrigins(stock, step, stepTop, stepBottom, aligned, upperBottom, upperLid, cavity,
                    portal, wall, budget, cancellationToken) is not { } mapped)
                return null;
            cavityOrigins = mapped;
            assembly = new ShellLineage(outerOffset: false);
            assembly.ReadOpenBranchCells(this, mapped.Origins);
        }
        if (Join(this, opening, cavity, portal, subtract: true, assembly) is not { } result ||
            !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return null;

        foreach (var authored in stock.MouthEdges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var original = GetEdge(authored);
            var matches = Enumerable.Range(0, result._edges.Length).Select(i => new BrepEdgeId(i)).Where(id =>
            {
                var current = result.GetEdge(id);
                return ReferenceEquals(original.Curve, current.Curve) && original.Interval == current.Interval;
            }).ToArray();
            if (matches is not [var retained] || !result.TryBoundEdgeTrimGap(retained, tolerance, out _, cancellationToken))
                return null;
        }
        if (assembly is not null && !ReadMitredBottomResultOrigins(cavity, result, cavityOrigins!, assembly, lineage!, cancellationToken))
            return null;
        return result;

        Frame3d At(double x, double y, double z) => stock.Frame.Translate(stock.Frame.ToWorld(new Vector3d(x, y, z)));

        BrepFaceId? ReadPortal(Brep body, double elevation)
        {
            BrepFaceId? match = null;
            for (var i = 0; i < body._faces.Length; i++)
            {
                var face = body._faces[i];
                if (face.Loops.Length != 1 || body.GetLoop(face.Loops[0]).TrimCount != 4)
                    continue;
                var onPlane = true;
                foreach (var control in face.Surface.ControlPoints)
                    onPlane &= Math.Abs(stock.Frame.ToLocal(control).Z - elevation) <= budget;
                if (!onPlane)
                    continue;
                if (match.HasValue)
                    return null;
                match = new(i);
            }
            return match;
        }

        Brep? Join(Brep first, BrepFaceId firstPortal, Brep second, BrepFaceId secondPortal, bool subtract,
            ShellLineage? tracked = null)
        {
            var left = first.GetFaceEdgeIds(firstPortal).ToArray();
            var right = second.GetFaceEdgeIds(secondPortal).ToArray();
            if (left.Length != 4 || right.Length != 4 || !left.All(id => IsAffine(first.GetEdge(id))) ||
                !right.All(id => IsAffine(second.GetEdge(id))) ||
                FindBooleanPerimeterMates(first, second, left, right, budget, cancellationToken, certifyCurves: true) is null)
                return null;

            // The whole four-edge portals coincide. Removing the complete temporary caps
            // keeps the original mouth's edge curves, clocks and surrounding face charts.
            return AssemblePlanarInterface(CompletePortal(first), [firstPortal], CompletePortal(second), [secondPortal],
                subtract, keepPlanarSeams: true, tolerance, cancellationToken, tracked);

            PlanarBooleanImprint CompletePortal(Brep body) => tracked is null ? new(body, [], null) :
                new(body, Enumerable.Range(0, body._faces.Length).Select(i => (new BrepFaceId(i), (Point3d?)null)).ToArray(),
                    Enumerable.Range(0, body._edges.Length).ToArray());
        }

        static bool IsAffine(BrepEdge edge) => BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is
            { Degree: 1, ControlPoints.Length: 2, Weights.IsEmpty: true };
    }

    private static Brep? AlignGeneratedMitres(Brep upper, double budget, CancellationToken cancellationToken)
    {
        var edges = (BrepEdge[])upper._edges.Clone();
        for (var i = 0; i < edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = edges[i];
            if (edge.Curve is not BSplineCurve { Degree: 2, IsClamped: true, ControlPoints.Length: 3, Weights.Length: 3 } curve)
                continue;
            if (edge.StartVertex is not { } a || edge.EndVertex is not { } b || edge.Interval != new ParameterInterval(0, 1))
                return null;
            var first = upper.GetVertex(a).Point;
            var last = upper.GetVertex(b).Point;
            if (first == curve.ControlPoints[0] && last == curve.ControlPoints[^1])
                continue;
            if (!CurveGapQueries.TryBoundPointDistance(first, curve.ControlPoints[0], out var firstGap) ||
                !CurveGapQueries.TryBoundPointDistance(last, curve.ControlPoints[^1], out var lastGap) ||
                Math.Max(firstGap, lastGap) > budget)
                return null;

            // The clamped positive-weight conic moves by at most the greatest endpoint
            // control displacement. The tangent rails and shared vertices already agree.
            edges[i] = edge with { Curve = new BSplineCurve(2, [first, curve.ControlPoints[1], last], curve.Knots, curve.Weights) };
        }
        var aligned = new Brep(upper._vertices, edges, upper._loops, upper._faces, upper._shells, upper._regions,
            upper._authoredRadialUses, tolerance: upper.Tolerance);
        return aligned.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ? aligned : null;
    }

    private static Brep? CoverGeneratedPortalRoundoff(Brep cavity, double budget, CancellationToken cancellationToken)
    {
        var report = cavity.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken);
        if (report.IsValid)
            return cavity;
        if (report.ToleranceGaps is not { UnmeasuredGapCount: 0 } before ||
            report.Findings.Any(finding => finding.Kind != BrepValidationKind.ToleranceGap))
            return null;
        var edges = new HashSet<BrepEdgeId>();
        foreach (var issue in before.Issues)
        {
            var face = cavity.GetFace(issue.Occurrence.Face);
            var loop = cavity.GetLoop(face.Loops[issue.Occurrence.LoopIndex]);
            if (!(issue.Distance <= budget) || loop.GetTrim(issue.Occurrence.TrimIndex).Edge is not { } edge ||
                !cavity.TryBoundEdgeTrimGap(edge, budget, out _, cancellationToken))
                return null;
            edges.Add(edge);
        }
        var (covered, changes) = cavity.RunToleranceGapPass(update: true, BrepToleranceScope.Body, cancellationToken, edgesToMeasure: edges);
        return changes.Passes && Math.Max(changes.MaximumEdgeFaceGap,
            Math.Max(changes.MaximumVertexEdgeGap, changes.MaximumVertexFaceGap)) <= budget &&
            covered.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ? covered : null;
    }
}
