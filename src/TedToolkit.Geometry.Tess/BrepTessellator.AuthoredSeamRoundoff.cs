// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Retains the two fixed chart sides of the spline coil in solidcore-tess/src/mesher/tests.rs.

namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    private sealed partial class Plan
    {
        private bool TryReadAuthoredSeamEnd(BrepFaceId face, BrepTrim trim, PeriodicFaceChart periodic,
            out bool alongU, out double end)
        {
            alongU = periodic.UPeriod > 0;
            end = 0;
            if (alongU == (periodic.VPeriod > 0) || trim.Edge is not { } edge)
                return false;
            var occurrences = body.GetRadialEdgeUses(edge);
            if (occurrences.Length != 2 || occurrences[0].Face != face || occurrences[1].Face != face ||
                occurrences[0].LoopIndex != occurrences[1].LoopIndex || occurrences[0].IsUpper == occurrences[1].IsUpper)
                return false;

            var source = body.GetFace(face);
            var index = occurrences[0].IsUpper == trim.IsReversed ? 1 : 0;
            var mate = body.GetLoopTrim(new(face, false), source.Loops[occurrences[index].LoopIndex], occurrences[index].TrimIndex);
            var bounds = source.Surface.ActiveSurfaceBounds;
            var axis = alongU ? bounds.U : bounds.V;
            var other = alongU ? bounds.V : bounds.U;
            var endTolerance = SurfaceChartPoles.BoundedEndpointRoundoff(axis, 2);
            var otherTolerance = SurfaceChartPoles.BoundedEndpointRoundoff(other, 2);
            var interval = body.GetEdge(edge).Interval;
            if (!TryReadSeamLine(trim, interval, out var a, out var b) || !TryReadSeamLine(mate, interval, out var c, out var d))
                return false;

            var first = alongU ? a.X : a.Y;
            var last = alongU ? b.X : b.Y;
            var oppositeFirst = alongU ? c.X : c.Y;
            var oppositeLast = alongU ? d.X : d.Y;
            var aOther = alongU ? a.Y : a.X;
            var bOther = alongU ? b.Y : b.X;
            var cOther = alongU ? c.Y : c.X;
            var dOther = alongU ? d.Y : d.X;
            if (!(Math.Abs(aOther - bOther) > otherTolerance &&
                  Math.Abs(aOther - cOther) <= otherTolerance && Math.Abs(bOther - dOther) <= otherTolerance))
                return false;

            if (OnEnd(first, last, axis.Min) && OnEnd(oppositeFirst, oppositeLast, axis.Max))
                end = axis.Min;
            else if (OnEnd(first, last, axis.Max) && OnEnd(oppositeFirst, oppositeLast, axis.Min))
                end = axis.Max;
            else
                return false;
            return true;

            bool OnEnd(double firstParameter, double lastParameter, double boundary) =>
                Math.Abs(firstParameter - boundary) <= endTolerance && Math.Abs(lastParameter - boundary) <= endTolerance;
        }

        private static bool TryReadSeamLine(BrepTrim item, ParameterInterval interval, out Point3d start, out Point3d finish)
        {
            start = finish = default;
            var curve = item.ParameterCurve;
            if (!interval.HasSameBounds(curve.DomainStart, curve.DomainEnd))
                return false;
            try
            {
                if (BrepCurveGeometry.ReadExactAffineSpline(curve, interval) is not
                    { Degree: 1, ControlPoints.Length: 2 } line ||
                    !line.Weights.IsEmpty && line.Weights[0] != line.Weights[1])
                    return false;
                start = line.ControlPoints[0];
                finish = line.ControlPoints[1];
                return true;
            }
            catch (Exception error) when (IsGeometryRefusal(error))
            {
                return false;
            }
        }

        private sealed record SeamCornerRoundoff(int Lower, int Upper, int Rim, Bounds2d Domain);

        private SeamCornerRoundoff? ReadSeamCornerRoundoff(BrepFaceId id, BrepLoopId loopId, PeriodicFaceChart periodic)
        {
            var face = body.GetFace(id);
            if (periodic is not { UPeriod: 0, VPeriod: > 0 } ||
                face is not { Plane: null, SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null,
                    DraftedSurface: null, OffsetDefinition: null, ScrewSweepDefinition: null, NativeScrewProvenance: null } ||
                face.Surface is not { DegreeU: 2, DegreeV: 2, ControlPointCountU: <= 256, ControlPointCountV: <= 32 } form ||
                form.Weights.IsEmpty || body.GetLoop(loopId) is not { TrimCount: 4, Edges.Length: 4 } loop)
                return null;

            var bounds = form.ActiveSurfaceBounds;
            if (!form.KnotsV[..3].SequenceEqual([bounds.V.Min, bounds.V.Min, bounds.V.Min]) ||
                !form.KnotsV[^3..].SequenceEqual([bounds.V.Max, bounds.V.Max, bounds.V.Max]) ||
                !form.KnotsU[^3..].SequenceEqual([bounds.U.Max, bounds.U.Max, bounds.U.Max]))
                return null;

            for (var lowerIndex = 0; lowerIndex < 4; lowerIndex++)
            {
                var upperIndex = (lowerIndex + 2) % 4;
                var rimIndex = (lowerIndex + 1) % 4;
                var lower = loop.GetTrim(lowerIndex);
                var upper = loop.GetTrim(upperIndex);
                var rim = loop.GetTrim(rimIndex);
                var other = loop.GetTrim((lowerIndex + 3) % 4);
                if (lower is not { Edge: { } seamId, IsReversed: false } || upper.Edge != seamId || !upper.IsReversed ||
                    rim is not { Edge: { } rimId, IsReversed: false } || other.Edge is not { } otherId ||
                    seamId == rimId || seamId == otherId || rimId == otherId)
                    continue;
                if (body.GetRadialEdgeUses(seamId) is not [var first, var second] || first.Face != id || second.Face != id ||
                    first.LoopIndex != second.LoopIndex || first.IsUpper == second.IsUpper)
                    return null;

                var seam = body.GetEdge(seamId);
                var terminal = body.GetEdge(rimId);
                var startRim = body.GetEdge(otherId);
                if (seam.StartVertex is not { } start || seam.EndVertex is not { } finish || start == finish ||
                    terminal.StartVertex != finish || terminal.EndVertex != finish || startRim.StartVertex != start || startRim.EndVertex != start ||
                    seam.Interval.Max != bounds.U.Max || !seam.Interval.IsContainedBy(bounds.U) || terminal.Interval != bounds.V ||
                    !TryReadSeamLine(lower, seam.Interval, out var a, out var b) ||
                    !TryReadSeamLine(upper, seam.Interval, out var c, out var d) ||
                    !TryReadSeamLine(rim, terminal.Interval, out var p, out var q) ||
                    a.X != c.X || !bounds.U.Contains(a.X) || b.X != bounds.U.Max || d.X != b.X || p != b || q != d)
                    return null;

                var du = ((RoundedInterval)a.X).TightSubtract(seam.Interval.Min).Magnitude;
                var dv = Math.Max(Math.Max(((RoundedInterval)a.Y).TightSubtract(bounds.V.Min).Magnitude,
                    ((RoundedInterval)b.Y).TightSubtract(bounds.V.Min).Magnitude),
                    Math.Max(((RoundedInterval)c.Y).TightSubtract(bounds.V.Max).Magnitude,
                        ((RoundedInterval)d.Y).TightSubtract(bounds.V.Max).Magnitude));
                if (!(dv > SurfaceChartPoles.BoundedEndpointRoundoff(bounds.V, 2) &&
                    dv <= SurfaceChartPoles.BoundedEndpointRoundoff(bounds.V, 4) &&
                    du <= SurfaceChartPoles.BoundedEndpointRoundoff(bounds.U, 2)))
                    return null;

                try
                {
                    var oldStart = body.EvaluateParameterTrim(other, 0);
                    var oldEnd = body.EvaluateParameterTrim(other, 1);
                    if (oldStart.Y != bounds.V.Max || oldEnd.Y != bounds.V.Min ||
                        ((RoundedInterval)oldStart.X).TightSubtract(a.X).Magnitude > SurfaceChartPoles.BoundedEndpointRoundoff(bounds.U, 2) ||
                        ((RoundedInterval)oldEnd.X).TightSubtract(a.X).Magnitude > SurfaceChartPoles.BoundedEndpointRoundoff(bounds.U, 2) ||
                        !CertifySeamCornerRoundoff(face, seam, terminal, start, finish, bounds, a.X, du, dv))
                        return null;
                    return new(lowerIndex, upperIndex, rimIndex, bounds);
                }
                catch (Exception error) when (IsGeometryRefusal(error))
                {
                    return null;
                }
            }
            return null;
        }

        private bool CertifySeamCornerRoundoff(BrepFace face, BrepEdge seam, BrepEdge rim, BrepVertexId start, BrepVertexId finish,
            Bounds2d domain, double authoredStart, double du, double dv)
        {
            var surface = face.Surface;
            var scale = 0d;
            foreach (var control in surface.ControlPoints)
                scale = Math.Max(scale, control.MaximumMagnitude);
            var roundoff = (RoundedInterval)CertifiedGeometry.Gamma(512) * scale;
            if (!(roundoff.Low > 0 && double.IsFinite(roundoff.Low)) ||
                !TryBoundSeamSpatialRow(seam, surface.CreateIsoCurveAtV(domain.V.Min), roundoff.Low, out var lowerGap) ||
                !TryBoundSeamSpatialRow(seam, surface.CreateIsoCurveAtV(domain.V.Max), roundoff.Low, out var upperGap) ||
                !TryBoundSeamSpatialRow(rim, surface.CreateIsoCurveAtU(domain.U.Max), roundoff.Low, out var rimGap) ||
                !MatchesVertex(seam, seam.Interval.Min, start) || !MatchesVertex(seam, seam.Interval.Max, finish) ||
                !MatchesVertex(rim, rim.Interval.Min, finish) || !MatchesVertex(rim, rim.Interval.Max, finish))
                return false;

            // A periodic endpoint that crosses the seam can lie on either boundary collar.
            // Compare both collars, including the longitudinal difference of the affine clocks.
            var derivative = new SurfaceDropBoundaryRepair(surface, domain, default);
            var u = new RoundedInterval(Math.Min(authoredStart, seam.Interval.Min), domain.U.Max);
            var lowerV = new RoundedInterval(domain.V.Min, domain.V.Clamp(((RoundedInterval)domain.V.Min + dv).High));
            var upperV = new RoundedInterval(domain.V.Clamp(((RoundedInterval)domain.V.Max - dv).Low), domain.V.Max);
            if (!derivative.TryBoundPartials(u, lowerV, out var lowerSpeed) ||
                !derivative.TryBoundPartials(u, upperV, out var upperSpeed) ||
                !derivative.TryBoundPartials(domain.U.Max, new(domain.V.Min, domain.V.Max), out var rimSpeed))
                return false;

            var first = (RoundedInterval)du * lowerSpeed.X + (RoundedInterval)dv * lowerSpeed.Y + lowerGap;
            var last = (RoundedInterval)du * upperSpeed.X + (RoundedInterval)dv * upperSpeed.Y + upperGap;
            var ring = (RoundedInterval)dv * rimSpeed.Y + rimGap;
            return Math.Max(first.High, last.High) <= Reach(seam) && ring.High <= Reach(rim);

            bool MatchesVertex(BrepEdge edge, double parameter, BrepVertexId vertex) =>
                CurveGapQueries.TryBoundPointDistance(edge.Curve.Evaluate(parameter), body.GetVertex(vertex).Point, out var gap) &&
                gap <= roundoff.Low;

            double Reach(BrepEdge edge)
            {
                var reach = body.Tolerance;
                if (face.Tolerance > 0)
                    reach = Math.Min(reach, face.Tolerance);
                if (edge.Tolerance > 0)
                    reach = Math.Min(reach, edge.Tolerance);
                return reach;
            }
        }

        private static bool TryBoundSeamSpatialRow(BrepEdge edge, BSplineCurve section, double limit, out double bound)
        {
            bound = 0;
            var range = edge.Interval;
            if (edge.Curve is not HomogeneousBSplineCurve { Degree: 2, ControlPoints.Length: <= 256 } spatial ||
                section.Degree != spatial.Degree || !range.HasSameBounds(spatial.DomainStart, spatial.DomainEnd) ||
                !InteriorKnots(spatial.Knots).SequenceEqual(InteriorKnots(section.Knots)) ||
                !CertifiedCurveSegments.TryRead(spatial, range, reversed: false, subdivisionDepth: 0, out var raw) ||
                !CertifiedCurveSegments.TryRead(section, range, reversed: false, subdivisionDepth: 0, out var lifted) ||
                raw.Count == 0 || raw.Count != lifted.Count)
                return false;

            var largest = 0d;
            for (var i = 0; i < raw.Count; i++)
            {
                if (!TryBoundSeamBezierCell(raw[i], lifted[i], out var gap) || !(gap <= limit))
                    return false;
                largest = Math.Max(largest, gap);
            }
            bound = largest;
            return true;

            double[] InteriorKnots(ReadOnlySpan<double> knots) => knots.ToArray().Where(k => range.Min < k && k < range.Max).Distinct().ToArray();
        }

        private static bool TryBoundSeamBezierCell(RoundedSplineControl[] first, RoundedSplineControl[] second, out double bound)
        {
            bound = 0;
            if (first.Length != second.Length)
                return false;
            var firstWeight = first.Min(point => point.Weight.Low);
            var secondWeight = second.Min(point => point.Weight.Low);
            if (!(firstWeight > 0 && secondWeight > 0))
                return false;
            var weight = ((RoundedInterval)firstWeight * secondWeight).Low;
            if (!(weight > 0 && double.IsFinite(weight)))
                return false;
            // Cross multiply the positive rational curves. The symmetrized coefficients are
            // combined with B_i² and 2 B_i B_j, a nonnegative partition of unity.
            for (var i = 0; i < first.Length; i++)
            for (var j = i; j < first.Length; j++)
            {
                var coefficient = Cross(i, j);
                if (i != j)
                    coefficient = (coefficient + Cross(j, i)) * .5;
                var upper = (coefficient / weight).ScaledLength().High;
                if (!double.IsFinite(upper))
                    return false;
                bound = Math.Max(bound, upper);
            }
            return true;

            RoundedVector3d Cross(int i, int j) => Numerator(first[i]) * second[j].Weight - Numerator(second[i]) * first[j].Weight;

            static RoundedVector3d Numerator(RoundedSplineControl control) => new(control.X, control.Y, control.Z);
        }

        private bool ApplySeamCornerRoundoff(SeamCornerRoundoff proof, int index, BrepTrim trim, Node[] samples)
        {
            if (index == proof.Rim)
            {
                var sampled = SampleEdge(trim.Edge!.Value);
                for (var i = 0; i < samples.Length; i++)
                {
                    var fraction = sampled.Fractions?[i] ?? (double)i / (samples.Length - 1);
                    var v = proof.Domain.V.Evaluate(fraction);
                    samples[i] = samples[i] with { Uv = new(proof.Domain.U.Max, v) };
                }
                return true;
            }
            if (index != proof.Lower && index != proof.Upper)
                return false;
            var end = index == proof.Lower ? proof.Domain.V.Min : proof.Domain.V.Max;
            for (var i = 0; i < samples.Length; i++)
                samples[i] = samples[i] with { Uv = new(samples[i].Uv.X, end) };
            return true;
        }
    }
}
