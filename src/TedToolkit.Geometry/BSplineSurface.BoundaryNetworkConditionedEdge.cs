// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the lone conditioned edge and its one-sided derivative operator in solidcore/src/nurbs/network.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private static GordonNetworkSurface CreateSingleConditionedBoundaryNetwork(ReadOnlySpan<BoundaryNetworkCurve> edgeSource,
        ReadOnlySpan<BoundaryNetworkCurve> transSources, bool edgeAlongU, double crossingTolerance, double fitTolerance,
        CancellationToken cancellationToken)
    {
        var edgeName = edgeAlongU ? "curvesAlongU" : "curvesAlongV";
        var crossName = edgeAlongU ? "curvesAlongV" : "curvesAlongU";
        var edge = ReadBoundaryNetworkFamily(edgeSource, crossingTolerance, edgeName, out var edgeGap, allowSingle: true)[0];
        var curves = ReadBoundaryNetworkFamily(transSources, crossingTolerance, crossName, out var transGap, allowSingle: true);
        var condition = edgeSource[0].EndCondition!;
        var apex = ReadBoundaryNetworkApex(transSources, !edgeAlongU);
        if (apex >= 0)
            throw BoundaryLoftRefusal(GordonNetworkFailure.CollapsedSidePlacement, !edgeAlongU, apex);
        if (HasBoundaryFaceCondition(transSources))
            throw BoundaryLoftRefusal(GordonNetworkFailure.ConditionPlacement, edgeAlongU, 0);

        var hits = new BoundaryNetworkCrossing[curves.Length];
        for (var i = 0; i < curves.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            hits[i] = edgeAlongU ? ReadBoundaryNetworkCrossing(edge, curves[i], crossingTolerance, 0, i, out _) :
                ReadBoundaryNetworkCrossing(curves[i], edge, crossingTolerance, i, 0, out _);
        }
        var order = Enumerable.Range(0, curves.Length).OrderBy(i => edgeAlongU ? hits[i].U : hits[i].V).ToArray();
        var onEdge = new double[order.Length];
        var targets = new Point3d[order.Length];
        var guides = new BSplineCurve[order.Length];
        var baseline = condition.Strength == 1 ? null : new BSplineCurve[order.Length];
        var movement = 0d;
        for (var i = 0; i < guides.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var originalIndex = order[i];
            var crossing = hits[originalIndex];
            var guide = curves[originalIndex];
            onEdge[i] = edgeAlongU ? crossing.U : crossing.V;
            var at = edgeAlongU ? crossing.V : crossing.U;
            if (at > .5)
            {
                guide = guide.Reverse();
                at = 1 - at;
            }
            if (at > 0 && guide.GetArcLength(new(0, at)) > crossingTolerance)
                throw new GordonNetworkException(GordonNetworkFailure.TransversalMustStartOnBoundary,
                    edgeAlongU ? 0 : originalIndex, edgeAlongU ? originalIndex : 0);
            targets[i] = crossing.Target;
            guides[i] = PlaceSingleTransversalSection(guide, at, 0, crossing.Target, crossingTolerance, !edgeAlongU, originalIndex,
                ref movement);
            if (baseline is null)
                continue;
            baseline[i] = guides[i];
            var shift = crossing.Target.OffsetFrom(guide.Evaluate(at));
            guides[i] = PlaceBoundaryCurveWithSpeed(guide, [0, 1], [0, 1],
                [crossing.Target, guide.Evaluate(1, SplineKnotSide.Left).Along(shift, 1)], condition.Strength, 1,
                ref movement, cancellationToken);
        }

        var along = ReadLoneBoundarySites(edge, onEdge, cancellationToken);
        var start = guides.Length == 1 ? PlaceSingleTransversalSection(edge, onEdge[0], along[0], targets[0], crossingTolerance,
            edgeAlongU, 0, ref movement) : PlaceBoundaryCurve(edge, onEdge, along, targets, crossingTolerance, edgeAlongU ? 0 : null,
            edgeAlongU ? null : 0, ref movement);
        var move = AddBoundaryGap(Math.Max(edgeGap, transGap), movement, fitTolerance);
        var remaining = move == 0 ? fitTolerance : Math.BitDecrement(fitTolerance - move);
        if (!(remaining > 0))
            throw new GordonNetworkException(GordonNetworkFailure.InsufficientTolerance, deviationBound: move);
        var axis = edgeAlongU ? SurfaceParameterAxis.U : SurfaceParameterAxis.V;
        var loft = guides.Length == 1 ? ExtrudeNetworkField(guides[0], edgeAlongU) : CreateLoft(guides, new(Axis: axis), along).Surface;
        var bounds = Bounds3d.Empty;
        foreach (var control in loft.ControlPoints)
            bounds = bounds.Include(control);
        var size = Math.Max(bounds.Size.Length, 1e-9);
        if (!double.IsFinite(size))
            throw new ArithmeticException("The boundary network size exceeds the finite range.");
        var end = new CrossedBoundaryEnd(start, null, guides, along, 1, condition, edgeAlongU, true, 0, order, size, baseline);
        var field = FitCrossedBoundaryResidual(loft, end, cancellationToken);
        var boundaryIso = edgeAlongU ? loft.CreateIsoCurveAtV(0) : loft.CreateIsoCurveAtU(0);
        var position = ReadNetworkDifference(start, boundaryIso);
        var correction = FitConditionedEdgeCorrection(position, field.Residual, edgeAlongU);
        var surface = CombinePolynomialSurfaceBlends(loft, correction,
            new BSplineSurface(1, 1, [default, default, default, default], [0, 0, 1, 1], [0, 0, 1, 1]), knotTolerance: 0);
        VerifyCrossedEnd(surface, end, field.Corrections, cancellationToken);
        if (condition.Strength > 1 && surface.CheckOffsetRegularity(0, cancellationToken: cancellationToken).Status != SurfaceOffsetRegularity.Regular)
            throw end.Refuse(GordonNetworkFailure.StrengthRegularity);
        BSplineCurve[] one = [start];
        var u = edgeAlongU ? one : guides;
        var v = edgeAlongU ? guides : one;
        var sites = edgeAlongU ? PlacedBoundarySites(along, [0]) : PlacedBoundarySites([0], along);
        var origin = start.ControlPoints[0];
        var deviation = BoundNetworkIsocurves(surface, LocalNetworkCurves(u, origin), LocalNetworkCurves(v, origin), sites,
            origin, cancellationToken);
        return new(surface, AddBoundaryGap(deviation, move, fitTolerance), [.. sites.U], [.. sites.V], true);
    }

    private static double[] ReadLoneBoundarySites(BSplineCurve edge, double[] crossings, CancellationToken cancellationToken)
    {
        if (crossings.Length > 1)
            return ReadSingleTransversalSections(edge, crossings, cancellationToken);
        var at = ReadArcFraction(edge, crossings[0], edge.GetArcLength());
        return [at <= MinimumNetworkParameterGap ? 0 : at >= 1 - MinimumNetworkParameterGap ? 1 : at];
    }

    private static BSplineSurface FitConditionedEdgeCorrection(BSplineCurve position, BoundaryLoftFields residual, bool edgeAlongU)
    {
        var compatible = BSplineCurve.MakeCompatible(residual.Second is { } second ? [position, residual.First, second] :
            [position, residual.First], knotTolerance: 0);
        var point = compatible[0];
        var order = residual.Order;
        var width = order + 1;
        var controls = new Point3d[width * point.ControlPoints.Length];
        for (var i = 0; i < point.ControlPoints.Length; i++)
        {
            var firstDerivative = compatible[1].ControlPoints[i].OffsetFrom(default);
            var offset = i * width;
            controls[offset] = point.ControlPoints[i];
            controls[offset + 1] = controls[offset].Along(firstDerivative, 1d / order);
            if (order == 2)
                controls[offset + 2] = controls[offset].Along(firstDerivative, 1).Along(compatible[2].ControlPoints[i].OffsetFrom(default), .5);
        }
        var patch = new BSplineSurface(point.Degree, order, controls, point.Knots, BernsteinPolynomial.UnitKnots(width));
        return edgeAlongU ? patch : patch.SwapUV();
    }
}
