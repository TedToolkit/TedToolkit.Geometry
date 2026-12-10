// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryCertifySteppedWallAffineTrim(Brep body, BrepEdgeId id, double reach, double roundoff,
        CancellationToken token)
    {
        if (body.TryBoundEdgeTrimGap(id, reach, out _, token))
            return true;
        if (body.GetRadialEdgeUses(id) is not [var first, var last] || first.Face == last.Face)
            return false;
        var edge = body.GetEdge(id);
        var spatial = ReadInnerLPrismAffineForm(edge.Curve, edge.Interval);
        return Certify(first) && Certify(last);

        bool Certify(BrepEdgeUseReference use)
        {
            token.ThrowIfCancellationRequested();
            var face = body.GetFace(use.Face);
            var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            if (face.Plane is not { } plane || face.ProceduralBlend is not null || trim.Edge != id ||
                trim.ParameterCurve is not { } pcurve || !(pcurve.DomainStart <= edge.Interval.Min && edge.Interval.Max <= pcurve.DomainEnd))
                return false;
            while (pcurve is BoundedUvCurve window)
                pcurve = window.Source;
            var limit = face.ModeledDomain ?? face.NurbsForm.ActiveSurfaceBounds;
            if (!limit.IsValid)
                return false;
            var authoredClock = new ParameterInterval(pcurve.DomainStart, pcurve.DomainEnd);
            var authored = ReadInnerLPrismAffineForm(pcurve, authoredClock);
            var start = authored.ControlPoints[0];
            var end = authored.ControlPoints[^1];
            if (start.Z != 0 || end.Z != 0)
                return false;

            var startUv = At(edge.Interval.Min);
            var endUv = At(edge.Interval.Max);
            var axisU = new RoundedVector3d(plane.AxisU);
            var axisV = new RoundedVector3d(plane.AxisV);
            // The authored line and its unbounded planar lift are affine on the same clock.
            // Each endpoint's residual bounds its contribution to any interpolated residual.
            var firstGap = Gap(startUv, spatial.ControlPoints[0]);
            var lastGap = Gap(endUv, spatial.ControlPoints[^1]);

            // Some native controls miss a nominal chart boundary by a few ulps. Clamping a
            // coordinate can move the planar lift by at most its maximum endpoint excess.
            var u = Math.Max(Excess(startUv.X, limit.U), Excess(endUv.X, limit.U));
            var v = Math.Max(Excess(startUv.Y, limit.V), Excess(endUv.Y, limit.V));
            var clamp = axisU.ScaledLength().TightMultiply(u).TightAdd(axisV.ScaledLength().TightMultiply(v));
            var deviation = Brep.BoundEdgeTrimPlaneForm(plane, face.NurbsForm);
            return clamp.High <= roundoff && clamp.TightAdd(Math.Max(firstGap, lastGap)).TightAdd(deviation).High <= reach;

            RoundedVector3d At(double station)
            {
                var fraction = ((RoundedInterval)station).TightSubtract(authoredClock.Min)
                    .TightDivide(((RoundedInterval)authoredClock.Max).TightSubtract(authoredClock.Min));
                return new(RoundedInterval.InterpolateConvex(start.X, end.X, fraction),
                    RoundedInterval.InterpolateConvex(start.Y, end.Y, fraction), default);
            }

            double Gap(RoundedVector3d uv, Point3d actual)
            {
                var lift = new RoundedVector3d(plane.Origin) + axisU * uv.X + axisV * uv.Y;
                return (new RoundedVector3d(actual) - lift).ScaledLength().High;
            }
        }

        static double Excess(RoundedInterval coordinate, ParameterInterval domain) =>
            Math.Max(0, Math.Max(((RoundedInterval)domain.Min).TightSubtract(coordinate.Low).High,
                ((RoundedInterval)coordinate.High).TightSubtract(domain.Max).High));
    }
}
