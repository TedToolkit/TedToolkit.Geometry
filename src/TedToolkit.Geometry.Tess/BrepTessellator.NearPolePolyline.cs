// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the vertex-zone pole decision in solidcore-tess/src/mesher/poles.rs.

namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    private sealed partial class Plan
    {
        private sealed record NearPolePolyline(BrepEdgeId Rim, BrepEdgeId Left, BrepEdgeId Right, BrepVertexId Pole,
            ICurve3d RimTrim, Bounds2d Chart, RoundedVector3d FirstNormal, RoundedVector3d SecondNormal, bool OutsideVertexZone);

        private NearPolePolyline? ReadNearPolePolyline(BrepFaceId id, BrepFace face, BrepLoopId loopId)
        {
            if (face is not { Plane: null, SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null,
                    DraftedSurface: null, OffsetDefinition: null, NativeScrewProvenance: null, Loops.Length: 1 } ||
                face.Surface is not { DegreeU: 1, DegreeV: 1, ControlPointCountU: 3, ControlPointCountV: 2, Weights.IsEmpty: true } form ||
                face.NurbsForm is not { DegreeU: 1, DegreeV: 1, ControlPointCountU: 5, ControlPointCountV: 2, Weights.IsEmpty: true } authored ||
                body.GetLoop(loopId) is not { TrimCount: 3, Edges.Length: 3 } loop)
                return null;

            var chart = form.ActiveSurfaceBounds;
            if (!form.KnotsU.SequenceEqual([0, 0, 1, 2, 2]) ||
                !form.KnotsV.SequenceEqual([chart.V.Min, chart.V.Min, chart.V.Max, chart.V.Max]) ||
                !authored.KnotsU.SequenceEqual([0, 0, 1, 2, 3, 4, 4]) || !authored.KnotsV.SequenceEqual(form.KnotsV) ||
                !authored.ControlPoints[..6].SequenceEqual(form.ControlPoints) ||
                !authored.ControlPoints[..2].SequenceEqual(authored.ControlPoints[^2..]))
                return null;

            for (var i = 0; i < loop.TrimCount; i++)
            {
                var trim = loop.GetTrim(i);
                if (trim is not { Edge: { } rimId, IsReversed: false } ||
                    body.GetEdge(rimId) is not { Curve: Polyline3d polyline, StartVertex: { } first, EndVertex: { } last } rim)
                    continue;

                if (first == last || rim.Interval != chart.U || polyline.Points.Length != 3 || !IsSoleOwner(rimId) ||
                    !HasLinearNearPoleClock(trim.ParameterCurve, rim.Interval, chart.Min, new(chart.U.Max, chart.V.Min)) ||
                    !ReadSide(loop.GetTrim((i + 2) % 3), 0, chart.U.Min, first, reversed: true, out var left, out var poleId) ||
                    !ReadSide(loop.GetTrim((i + 1) % 3), 2, chart.U.Max, last, reversed: false, out var right, out var rightPole) ||
                    left == right || poleId != rightPole || poleId == first || poleId == last)
                    return null;

                for (var row = 0; row < 3; row++)
                    if (polyline.Points[row] != form.ControlPoints[2 * row])
                        return null;

                var pole = body.GetVertex(poleId);
                var chord = options?.ChordTolerance ?? double.PositiveInfinity;
                var weldReach = Math.Min(pole.Tolerance, chord);
                var collapseReach = Math.Min(2 * pole.Tolerance, chord);
                var apex = new RoundedVector3d(pole.Point);
                if (ReadNearPoleCellNormal(form, 0, apex) is not { } firstNormal ||
                    ReadNearPoleCellNormal(form, 1, apex) is not { } secondNormal ||
                    !(firstNormal.Cross(secondNormal).LengthSquared().Low > 0))
                    return null;

                // The native isocurve test uses the full tolerance band. Managed vertex
                // tolerances store the radius used to weld positions to the held vertex.
                if (!double.IsFinite(collapseReach) ||
                    !authored.TryClassifyCollapsedIsocurve(SurfaceParameterAxis.U, chart.V.Max, out var collapsed,
                        reach: collapseReach, fixedSide: SplineKnotSide.Left))
                    return null;

                // The native pole test bounds the full closed isocurve. Separately prove that
                // the modeled half-row can be welded to this held vertex within that reach.
                var within = true;
                var outside = !collapsed;
                for (var row = 0; row < 3; row++)
                {
                    var gap = (new RoundedVector3d(form.ControlPoints[2 * row + 1]) - apex).ScaledLength();
                    within &= gap.High <= weldReach;
                    outside |= gap.Low > weldReach;
                }
                return within || outside ? new(rimId, left, right, poleId, trim.ParameterCurve, chart,
                    firstNormal, secondNormal, outside) : null;
            }
            return null;

            bool IsSoleOwner(BrepEdgeId edge) => body.GetRadialEdgeUses(edge) is [var owner] && owner.Face == id;

            bool ReadSide(BrepTrim trim, int row, double u, BrepVertexId start, bool reversed,
                out BrepEdgeId edgeId, out BrepVertexId poleId)
            {
                edgeId = default;
                poleId = default;
                if (trim.Edge is not { } edge || trim.IsReversed != reversed || !IsSoleOwner(edge) ||
                    body.GetEdge(edge) is not { Curve: LineSegment3d segment, EndVertex: { } end } generator ||
                    generator.StartVertex != start || !HasLinearNearPoleClock(trim.ParameterCurve, generator.Interval,
                        new(u, chart.V.Min), new(u, chart.V.Max)) ||
                    segment.Evaluate(generator.Interval.Min) != form.ControlPoints[2 * row] ||
                    segment.Evaluate(generator.Interval.Max) != form.ControlPoints[2 * row + 1] ||
                    body.GetVertex(start).Point != form.ControlPoints[2 * row])
                    return false;
                edgeId = edge;
                poleId = end;
                return true;
            }
        }

        private static bool HasLinearNearPoleClock(ICurve3d curve, ParameterInterval clock, Point2d start, Point2d end) =>
            curve is BSplineCurve2d { Degree: 1, ControlPoints: [var first, var last] } line && first == start && last == end &&
            line.Knots.SequenceEqual([clock.Min, clock.Min, clock.Max, clock.Max]);

        private static RoundedVector3d? ReadNearPoleCellNormal(BSplineSurface form, int row, RoundedVector3d apex)
        {
            var bottomLeft = new RoundedVector3d(form.ControlPoints[2 * row]);
            var topLeft = new RoundedVector3d(form.ControlPoints[2 * row + 1]);
            var bottomRight = new RoundedVector3d(form.ControlPoints[2 * row + 2]);
            var topRight = new RoundedVector3d(form.ControlPoints[2 * row + 3]);
            var bottom = bottomRight - bottomLeft;
            var top = topRight - topLeft;
            var left = topLeft - bottomLeft;
            var right = topRight - bottomRight;
            var normal = bottom.Cross(apex - bottomLeft);
            // The four projected derivative crosses are the Bernstein coefficients of the
            // projected Jacobian on this bilinear cell.
            return bottom.Cross(left).Dot(normal).Low > 0 && bottom.Cross(right).Dot(normal).Low > 0 &&
                top.Cross(left).Dot(normal).Low > 0 && top.Cross(right).Dot(normal).Low > 0 ? normal : null;
        }

        private bool TryFillFixedNearPolePolyline(BrepFaceId id, NearPolePolyline proof, bool reverse)
        {
            if (!_edges[proof.Rim.Index].Vertices.IsDefault)
                return false;
            var edge = body.GetEdge(proof.Rim);
            var polyline = (Polyline3d)edge.Curve;
            var crease = edge.Interval.Min + 1;
            _ = checked(curvedEdgeSegments + 1);
            var stations = ReadFixedPolylineStations(edge, crease).ToArray();
            if (!FixedPolylineStationsAreDistinct(polyline, proof.RimTrim, stations))
                return false;

            var apex = new RoundedVector3d(body.GetVertex(proof.Pole).Point);
            for (var i = 1; i < stations.Length; i++)
            {
                var a = stations[i - 1];
                var b = stations[i];
                var area = (b.Parameter - a.Parameter) * proof.Chart.Height;
                if (!(area > 0 && double.IsFinite(area)) || a.Parameter < crease && b.Parameter > crease)
                    return false;
                var first = new RoundedVector3d(ReadFixedPolylinePosition(polyline, a));
                var second = new RoundedVector3d(ReadFixedPolylinePosition(polyline, b));
                var normal = b.Parameter <= crease ? proof.FirstNormal : proof.SecondNormal;
                if (!((second - first).Cross(apex - first).Dot(normal).Low > 0))
                    return false;
            }

            // Replacing the entire top control row by the held vertex changes either cell
            // by at most the certified vertex zone and maps it onto its own triangular fan.
            var indices = (_edges[proof.Rim.Index] = AppendFixedPolylineSamples(polyline, stations, stations.Length,
                new double[stations.Length])).Vertices;
            _ = SampleEdge(proof.Left);
            _ = SampleEdge(proof.Right);
            var poleVertex = TopologicalVertex(proof.Pole);
            for (var i = 1; i < indices.Length; i++)
            {
                var a = stations[i - 1].Parameter;
                var b = stations[i].Parameter;
                Triangle(id, reverse, new(new(a, proof.Chart.V.Min), indices[i - 1]), new(new(b, proof.Chart.V.Min), indices[i]),
                    new(new(a, proof.Chart.V.Max), poleVertex));
            }
            return true;
        }
    }
}
