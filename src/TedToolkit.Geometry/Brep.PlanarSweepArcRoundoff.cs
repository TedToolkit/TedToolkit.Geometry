// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep WithCoveredPlanarSweepArcRailRoundoff(IReadOnlySet<BrepEdgeId> rails, double modelTolerance)
    {
        var limit = Math.Min(Tolerance, modelTolerance);
        var budget = Math.Min(limit / 2,
            ((RoundedInterval)GetSweepSewingVertexSpan()).TightMultiply(CertifiedGeometry.Gamma(512)).Low);
        if (!(budget > 0 && double.IsFinite(budget)))
            return this;
        try
        {
            foreach (var id in rails)
            {
                var edge = GetEdge(id);
                if (edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
                    edge.Curve is not BSplineCurve curve || edge.Interval != new ParameterInterval(0, 1) ||
                    curve.DomainStart != 0 || curve.DomainEnd != 1 || curve.Weights.IsEmpty ||
                    !CurveGapQueries.TryBoundPointDistance(GetVertex(start).Point, curve.Evaluate(0), out var firstGap) ||
                    !CurveGapQueries.TryBoundPointDistance(GetVertex(end).Point, curve.Evaluate(1, SplineKnotSide.Left), out var lastGap) ||
                    !(Math.Max(firstGap, lastGap) <= budget) || !HasPlanarSweepArcRailRows(id, curve))
                    return this;
            }

            // Section vertices are placed independently of the arc's revolved end controls.
            // Measure only the generated rails once both incident charts prove the same curve.
            var (covered, gaps) = RunToleranceGapPass(update: true, BrepToleranceScope.Body, CancellationToken.None,
                edgesToMeasure: rails);
            if (ReferenceEquals(covered, this) || gaps.UnmeasuredGapCount != 0 ||
                !(Math.Max(gaps.MaximumEdgeFaceGap, Math.Max(gaps.MaximumVertexEdgeGap, gaps.MaximumVertexFaceGap)) <= budget))
                return this;
            return covered.CheckBrep(BrepValidationLevel.Full).IsValid ? covered : this;
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException or ArgumentOutOfRangeException)
        {
            return this;
        }
    }

    private bool HasPlanarSweepArcRailRows(BrepEdgeId edge, BSplineCurve curve)
    {
        var uses = GetRadialEdgeUses(edge);
        if (uses.Length != 2 || uses[0].Face == uses[1].Face)
            return false;
        foreach (var use in uses)
        {
            var face = GetFace(use.Face);
            var trim = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            var surface = face.Surface;
            if (trim.Edge != edge || trim.ParameterCurve is not LineSegment3d uv || face.Plane is not null ||
                face.ProceduralBlend is not null || face.ProceduralSweep is not null || face.ModeledDomain.HasValue ||
                surface.DomainU != (0d, 1d) || uv.Start.X != 0 || uv.End.X != 1 ||
                uv.Start.Y != uv.End.Y || uv.Start.Z != 0 || uv.End.Z != 0)
                return false;

            // Traversal may reverse, but each held affine guide has the intrinsic U clock.
            // A clamped V boundary selects exactly one stored rational control column.
            var v = uv.Start.Y;
            var multiplicity = surface.DegreeV + 1;
            if (!(v == surface.DomainV.Start && surface.KnotsV[..multiplicity].IndexOfAnyExcept(v) < 0 ||
                  v == surface.DomainV.End && surface.KnotsV[^multiplicity..].IndexOfAnyExcept(v) < 0))
                return false;
            var row = surface.CreateIsoCurveAtV(v);
            if (curve.Degree != row.Degree || !curve.Knots.SequenceEqual(row.Knots) ||
                !curve.Weights.SequenceEqual(row.Weights) || !curve.ControlPoints.SequenceEqual(row.ControlPoints))
                return false;
        }
        return true;
    }
}
