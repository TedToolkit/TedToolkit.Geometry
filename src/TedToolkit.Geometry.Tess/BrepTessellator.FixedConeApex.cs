// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the pole fan in solidcore-tess/src/mesher/mod.rs for held fixed-sample cone rims.

namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    private sealed partial class Plan
    {
        private bool TryFillFixedConeApex(BrepFaceId id, BrepFace face, BrepLoopId loopId, bool reverse)
        {
            if (face.SurfaceLabel is not ConeFaceLabel cone || !ReferenceEquals(face.Surface, face.NurbsForm) ||
                face.ProceduralBlend is not null || face.ProceduralSweep is not null || face.DraftedSurface is not null)
                return false;
            var loop = body.GetLoop(loopId);
            if (loop.TrimCount is not (3 or 4) || loop.Edges.Length != 3)
                return false;
            var trims = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
            var carriers = trims.Where(trim => trim.Edge.HasValue).GroupBy(trim => trim.Edge!.Value).OrderBy(group => group.Count()).ToArray();
            if (carriers.Length != 2 || carriers[0].Count() != 1 || carriers[1].Count() != 2)
                return false;
            var rim = carriers[0].Single();
            var seam = carriers[1].ToArray();
            var rimEdge = body.GetEdge(carriers[0].Key);
            var seamEdge = body.GetEdge(carriers[1].Key);
            if (rimEdge is not { CurveLabel: Circle3d { Radius: > 0 } circle, StartVertex: { } anchor } || rimEdge.EndVertex != anchor ||
                seamEdge.StartVertex is not { } first || seamEdge.EndVertex is not { } last || first == last ||
                (first != anchor && last != anchor) || seam[0].IsReversed == seam[1].IsReversed || !IsAffineSegment(seamEdge.Curve))
                return false;
            var apexId = first == anchor ? last : first;
            if (trims.Any(trim => !trim.Edge.HasValue && trim.SingularVertex != apexId))
                return false;

            var surface = face.Surface;
            var periodic = PeriodicFaceChart.FromSurface(surface);
            var alongU = periodic.UPeriod > 0;
            if (alongU == (periodic.VPeriod > 0) ||
                !surface.LiesOnAnalyticSupport(new ConeSurface3d(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians)) ||
                !TryReadAuthoredSeamEnd(id, seam[0], periodic, out _, out var firstSide) ||
                !TryReadAuthoredSeamEnd(id, seam[1], periodic, out _, out var secondSide) || firstSide == secondSide ||
                rimEdge.Interval != new ParameterInterval(rimEdge.Curve.DomainStart, rimEdge.Curve.DomainEnd) ||
                !HomogeneousBSplineCurve.TryMeasureConicSweep(rimEdge.Curve, circle.Frame, circle.Radius, circle.Radius, out var sweep) ||
                !(Math.Abs(sweep - Math.Tau) <= 1e-9))
                return false;

            var domain = surface.ActiveSurfaceBounds;
            var along = alongU ? domain.U : domain.V;
            var across = alongU ? domain.V : domain.U;
            var rimUv = SurfaceChartPoles.ClampEndpointRoundoff(body.EvaluateParameterTrim(rim, 0), domain);
            var rimRow = Across(rimUv);
            if (rimRow != across.Min && rimRow != across.Max)
                return false;
            var poleRow = rimRow == across.Min ? across.Max : across.Min;
            var apex = body.GetVertex(apexId).Point;
            var anchorPoint = body.GetVertex(anchor).Point;
            var height = apex.OffsetFrom(circle.Center);
            var scale = Math.Max(1, Math.Max(apex.OffsetFrom(default).MaximumMagnitude, circle.Center.OffsetFrom(default).MaximumMagnitude));
            var reach = Math.Min(64 * (double.BitIncrement(scale) - scale), circle.Radius * 1e-9);
            if (!(reach > 0 && Math.Abs(height.Dot(circle.Frame.ZAxis)) > reach && height.Cross(circle.Frame.ZAxis).Length <= reach) ||
                !HasFixedConeRulings(surface, alongU, poleRow == across.Min, poleRow, apex, reach) ||
                !SpansGenerator(seam[0], firstSide) || !SpansGenerator(seam[1], secondSide) ||
                !(rimEdge.Curve.Evaluate(rimEdge.Interval.Min).OffsetFrom(anchorPoint).Length <= reach) ||
                !(rimEdge.Curve.Evaluate(rimEdge.Interval.Max, SplineKnotSide.Left).OffsetFrom(anchorPoint).Length <= reach) ||
                !(seamEdge.Curve.Evaluate(seamEdge.Interval.Min).OffsetFrom(body.GetVertex(first).Point).Length <= reach) ||
                !(seamEdge.Curve.Evaluate(seamEdge.Interval.Max, SplineKnotSide.Left).OffsetFrom(body.GetVertex(last).Point).Length <= reach))
                return false;

            var apexVertex = TopologicalVertex(apexId);
            var anchorVertex = TopologicalVertex(anchor);
            if (SampleEdge(carriers[1].Key).Vertices is not [var a, var b] ||
                !((a == apexVertex && b == anchorVertex) || (a == anchorVertex && b == apexVertex)))
                return false;
            var samples = ReadBoundary(id, rim, allowCollapsed: false, useSharedEdgeClock: true);
            if (samples.Length < 4 || samples[0].Vertex != anchorVertex || samples[^1].Vertex != anchorVertex)
                return false;
            for (var i = 0; i < samples.Length; i++)
                samples[i] = samples[i] with { Uv = SurfaceChartPoles.ClampEndpointRoundoff(samples[i].Uv, domain) };
            samples[0] = SnapRimEnd(samples[0]);
            samples[^1] = SnapRimEnd(samples[^1]);
            var start = Along(samples[0].Uv);
            var end = Along(samples[^1].Uv);
            if (!Ends(start, end, along) || !samples.All(FitsRim))
                return false;

            // A complete affine generator needs only its held apex. Each ordered rim side
            // forms one facet, including the two opposite uses of the original straight seam.
            var normal = rim.IsReversed ? circle.Frame.ZAxis.Scale(-1) : circle.Frame.ZAxis;
            for (var i = 1; i < samples.Length; i++)
            {
                var previous = samples[i - 1];
                var current = samples[i];
                var area = current.Uv.OffsetFrom(previous.Uv).Cross(ApexUv(previous, current).OffsetFrom(previous.Uv));
                var previousPoint = Held(previous.Vertex);
                var currentPoint = Held(current.Vertex);
                // On the certified single turn, each held angular step must be strictly less than half a turn.
                if (!(start < end ? Along(previous.Uv) < Along(current.Uv) : Along(previous.Uv) > Along(current.Uv)) ||
                    !(area > 0 && double.IsFinite(area)) ||
                    previous.Vertex == current.Vertex ||
                    !previousPoint.OffsetFrom(circle.Center).TryNormalizeDirection(out var previousRadial) ||
                    !currentPoint.OffsetFrom(circle.Center).TryNormalizeDirection(out var currentRadial) ||
                    !(previousRadial.Cross(currentRadial).Dot(normal) > 0) ||
                    !currentPoint.OffsetFrom(previousPoint).Cross(apex.OffsetFrom(previousPoint)).TryNormalizeDirection(out _))
                    return false;
            }
            for (var i = 1; i < samples.Length; i++)
                Triangle(id, reverse, samples[i - 1], samples[i], new(ApexUv(samples[i - 1], samples[i]), apexVertex));
            return true;

            double Along(Point2d uv) => alongU ? uv.X : uv.Y;
            double Across(Point2d uv) => alongU ? uv.Y : uv.X;
            Point2d ChartPoint(double alongCoordinate, double acrossCoordinate) =>
                alongU ? new(alongCoordinate, acrossCoordinate) : new(acrossCoordinate, alongCoordinate);

            Node SnapRimEnd(Node node) =>
                node with { Uv = ChartPoint(SnapChartEnd(Along(node.Uv), along), Across(node.Uv)) };

            Point2d ApexUv(Node a, Node b)
            {
                var alongMiddle = .5 * (Along(a.Uv) + Along(b.Uv));
                return ChartPoint(alongMiddle, poleRow);
            }

            bool SpansGenerator(BrepTrim trim, double seamSide)
            {
                var seamStart = SurfaceChartPoles.ClampEndpointRoundoff(body.EvaluateParameterTrim(trim, 0), domain);
                var seamEnd = SurfaceChartPoles.ClampEndpointRoundoff(body.EvaluateParameterTrim(trim, 1), domain);
                var a = SnapChartEnd(Across(seamStart), across);
                var b = SnapChartEnd(Across(seamEnd), across);
                return Ends(a, b, across) && FitsGeneratorEnd(a) && FitsGeneratorEnd(b);

                bool FitsGeneratorEnd(double row)
                {
                    var uv = ChartPoint(seamSide, row);
                    var held = row == poleRow ? apex : anchorPoint;
                    return surface.Evaluate(uv.X, uv.Y).OffsetFrom(held).Length <= reach;
                }
            }

            Point3d Held(int index)
            {
                var point = _vertices[index];
                return new(point.X, point.Y, point.Z);
            }

            bool FitsRim(Node sample) => sample.Vertex != apexVertex && Across(sample.Uv) == rimRow && domain.Contains(sample.Uv) &&
                (surface.Evaluate(sample.Uv.X, sample.Uv.Y).OffsetFrom(Held(sample.Vertex)).Length <= reach);

            // Authored pcurve endpoints may lie within roundoff on either side of an exact chart end.
            static double SnapChartEnd(double value, ParameterInterval range)
            {
                var roundoff = SurfaceChartPoles.BoundedEndpointRoundoff(range);
                if (Math.Abs(value - range.Min) <= roundoff)
                    return range.Min;
                return Math.Abs(value - range.Max) <= roundoff ? range.Max : value;
            }
        }

        private static bool HasFixedConeRulings(BSplineSurface surface, bool alongU, bool apexAtStart, double poleRow,
            Point3d apex, double reach)
        {
            var acrossKnots = alongU ? surface.KnotsV : surface.KnotsU;
            if ((alongU ? surface.DegreeV : surface.DegreeU) != 1 || acrossKnots.Length != 4 ||
                acrossKnots[0] != acrossKnots[1] || acrossKnots[2] != acrossKnots[3] ||
                (apexAtStart ? acrossKnots[0] : acrossKnots[^1]) != poleRow)
                return false;

            var alongCount = alongU ? surface.ControlPointCountU : surface.ControlPointCountV;
            var weights = surface.Weights;
            for (var i = 0; i < alongCount; i++)
            {
                var first = alongU ? 2 * i : i;
                var second = alongU ? first + 1 : first + alongCount;
                var control = surface.ControlPoints[apexAtStart ? first : second];
                if (!(control.OffsetFrom(apex).Length <= reach) || !weights.IsEmpty && weights[first] != weights[second])
                    return false;
            }
            return true;
        }
    }
}
