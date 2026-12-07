// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts reuse of classified seam vertices in topology/face/p1.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool TryReadSeamVertices(BrepFace source, SurfaceParameterAxis axis, Bounds2d domain,
        List<FaceSeamCrossing> crossings, bool lifted, bool deferTransverseSeam, CancellationToken cancellationToken,
        Dictionary<BrepEdgeId, ParameterInterval>? coincident = null)
    {
        var alongU = axis == SurfaceParameterAxis.U;
        var wrap = alongU ? domain.U : domain.V;
        var vary = alongU ? domain.V : domain.U;
        var resolution = FaceUvRegion.ReadResolution(domain);
        for (var loopIndex = 0; loopIndex < source.Loops.Length; loopIndex++)
        {
            var loop = GetLoop(source.Loops[loopIndex]);
            for (var i = 0; i < loop.TrimCount; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var incoming = loop.GetTrim(i);
                var outgoing = loop.GetTrim((i + 1) % loop.TrimCount);
                if (incoming.Edge is not { } inId || outgoing.Edge is not { } outId)
                    continue;
                var from = GetEdge(inId);
                var to = GetEdge(outId);
                var contact = incoming.IsReversed ? from.StartVertex : from.EndVertex;
                if (contact is not { } vertex || contact != (outgoing.IsReversed ? to.EndVertex : to.StartVertex))
                    continue;

                var arrived = EndJet(incoming, atStart: false);
                var leaving = EndJet(outgoing, atStart: true);
                var a = alongU ? arrived.Position.X : arrived.Position.Y;
                var b = alongU ? leaving.Position.X : leaving.Position.Y;
                var incomingOnSeam = IsCoincident(incoming, coincident);
                var outgoingOnSeam = IsCoincident(outgoing, coincident);
                if (lifted)
                {
                    if (crossings.Any(crossing => crossing.Vertex == vertex && crossing.LoopIndex == loopIndex))
                        continue;
                    var incomingRate = alongU ? arrived.FirstDerivative.X : arrived.FirstDerivative.Y;
                    var outgoingRate = alongU ? leaving.FirstDerivative.X : leaving.FirstDerivative.Y;
                    if (incoming.IsReversed)
                        incomingRate = -incomingRate;
                    if (outgoing.IsReversed)
                        outgoingRate = -outgoingRate;
                    if (incomingOnSeam != outgoingOnSeam)
                    {
                        var fixedSide = incomingOnSeam ? a : b;
                        var offSeamRate = incomingOnSeam ? outgoingRate : -incomingRate;
                        var neighborSide = offSeamRate > 0 ? wrap.Min : wrap.Max;
                        if (offSeamRate == 0 || SameParameter(fixedSide, neighborSide) ||
                            !OnLiftedSeam(incomingOnSeam ? b : a))
                            continue;
                    }
                    else if (!SameParameter(a, b) || !OnLiftedSeam(a) ||
                             incomingRate == 0 || Math.Sign(incomingRate) != Math.Sign(outgoingRate))
                        continue;
                }
                // A chart jump beside a relocated edge in a lifted loop needs its one-sided direction checked first.
                else if (incomingOnSeam || outgoingOnSeam ||
                         !(SameParameter(a, wrap.Min) && SameParameter(b, wrap.Max) ||
                           SameParameter(a, wrap.Max) && SameParameter(b, wrap.Min)))
                    continue;

                var left = alongU ? arrived.Position.Y : arrived.Position.X;
                var right = alongU ? leaving.Position.Y : leaving.Position.X;
                var along = deferTransverseSeam ? left : vary.Clamp(left);
                if (!SameParameter(left, along) || !SameParameter(right, along))
                    return false;
                var modeled = deferTransverseSeam ? PeriodicParameterMath.WrapInto(along, vary) : along;
                var point = alongU ? source.Surface.Evaluate(wrap.Min, modeled) : source.Surface.Evaluate(modeled, wrap.Min);
                var existing = GetVertex(vertex);
                if (point.OffsetFrom(existing.Point).Length > Math.Max(Tolerance, existing.Tolerance))
                    return false;
                crossings.Add(new(default, 0, along, point, loopIndex, vertex));
            }
        }
        return true;

        bool SameParameter(double a, double b) => Math.Abs(a - b) <= resolution * 8;

        bool OnLiftedSeam(double value)
        {
            var period = Math.Round((value - wrap.Min) / wrap.Length);
            return SameParameter(value, Math.FusedMultiplyAdd(period, wrap.Length, wrap.Min));
        }

        static CurveDerivatives3d EndJet(BrepTrim trim, bool atStart)
        {
            var curve = trim.ParameterCurve;
            return atStart != trim.IsReversed ? curve.EvaluateJet(curve.DomainStart, SplineKnotSide.Right) :
                curve.EvaluateJet(curve.DomainEnd, SplineKnotSide.Left);
        }
    }
}
