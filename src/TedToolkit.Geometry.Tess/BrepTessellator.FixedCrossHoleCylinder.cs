// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the trimmed periodic chart in solidcore-tess/src/mesher/mod.rs.

namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    private sealed partial class Plan
    {
        private bool TryFillCrossHoleCylinder(BrepFaceId id, BrepFace face, BrepLoopId[] loops, int[] orientations, bool reverse)
        {
            // Limit the constrained chart work before reading the shared edge arrays.
            if (loops.Length != 3 ||
                face.SurfaceLabel is not CylinderFaceLabel { Radius: > 0 and < double.PositiveInfinity } cylinder ||
                face.ProceduralBlend is not null || face.ProceduralSweep is not null || face.DraftedSurface is not null ||
                !TryReadCrossHoleGrid(cylinder.Radius, out var alongSteps, out var budget))
                return false;
            var surface = face.Surface;
            if (!HasBoundedNet(surface))
                return false;
            var loopTrims = new BrepTrim[3][];
            for (var i = 0; i < loops.Length; i++)
            {
                var loop = body.GetLoop(loops[i]);
                var expected = i == 0 ? 4 : 1;
                if (loop.TrimCount != expected || loop.Edges.Length != expected)
                    return false;
                var trims = Enumerable.Range(0, expected).Select(loop.GetTrim).ToArray();
                foreach (var trim in trims)
                    if (trim.Edge is not { } edge || !HasBoundedCurve(trim.ParameterCurve) || !HasBoundedCurve(body.GetEdge(edge).Curve))
                        return false;
                loopTrims[i] = trims;
            }
            if (!surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)))
                return false;
            var bounds = surface.ActiveSurfaceBounds;
            var periodic = PeriodicFaceChart.FromSurface(surface);
            var alongU = periodic.UPeriod > 0;
            if (alongU == (periodic.VPeriod > 0))
                return false;
            var along = alongU ? bounds.U : bounds.V;
            var across = alongU ? bounds.V : bounds.U;

            var outerTrims = loopTrims[0];
            var seamIndex = Array.FindIndex(outerTrims, trim => outerTrims.Count(other => other.Edge == trim.Edge) == 2);
            if (seamIndex < 0)
                return false;
            var seamTrim = outerTrims[seamIndex];
            var mate = outerTrims[(seamIndex + 2) % 4];
            var firstRim = outerTrims[(seamIndex + 1) % 4];
            var secondRim = outerTrims[(seamIndex + 3) % 4];
            if (seamTrim.Edge is not { } seamId || mate.Edge != seamId || firstRim.Edge == secondRim.Edge ||
                !TryReadAuthoredSeamEnd(id, seamTrim, periodic, out _, out var seamSide) ||
                !TryReadAuthoredSeamEnd(id, mate, periodic, out _, out var mateSide) || !Ends(seamSide, mateSide, along) ||
                !TryReadRim(firstRim, out var firstRow) || !TryReadRim(secondRim, out var secondRow) ||
                !Ends(firstRow, secondRow, across))
                return false;
            var seam = body.GetEdge(seamId);
            if (seam.StartVertex is not { } first || seam.EndVertex is not { } last || first == last || !IsAffineSegment(seam.Curve) ||
                !Ends(Across(Normalize(body.EvaluateParameterTrim(seamTrim, 0))),
                    Across(Normalize(body.EvaluateParameterTrim(seamTrim, 1))), across))
                return false;
            var holeA = loopTrims[1][0];
            var holeB = loopTrims[2][0];
            if (holeA.Edge == holeB.Edge || !TryReadHole(holeA, out var acrossFaceA, out var rangeA) ||
                !TryReadHole(holeB, out var acrossFaceB, out var rangeB) || acrossFaceA != acrossFaceB ||
                !(rangeA.Max < rangeB.Min || rangeB.Max < rangeA.Min))
                return false;
            var opposite = body.GetFace(acrossFaceA);
            if (opposite.SurfaceLabel is not CylinderFaceLabel { Radius: > 0 and < double.PositiveInfinity } bore ||
                !(Math.Abs(cylinder.Frame.ZAxis.Dot(bore.Frame.ZAxis)) <= 1e-10) || !HasBoundedNet(opposite.Surface) ||
                !opposite.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(bore.Frame, bore.Radius)))
                return false;

            var chart = new List<Point2d>();
            var vertices = new List<int>();
            var rings = new int[3][];
            if (!ReadRing(0, outerTrims) || !ReadRing(1, [holeA]) || !ReadRing(2, [holeB]))
                return false;

            var circumference = Math.Tau * cylinder.Radius;
            var height = body.GetVertex(first).Point.OffsetFrom(body.GetVertex(last).Point).Length;
            if (!(circumference > 0 && double.IsFinite(circumference) && height > 0 && double.IsFinite(height)))
                return false;
            var acrossSteps = (int)Math.Ceiling(Math.Clamp(alongSteps * (height / circumference), 4, 32));
            var alongGrid = Divide(along, alongSteps);
            var acrossGrid = Divide(across, acrossSteps);
            var angularScale = circumference / along.Length;
            var axialScale = height / across.Length;
            // The existing grid and constrained band fill leave the three authored rings intact.
            var fill = TrimmedFaceGrid.TryCreate(chart, rings, alongU ? alongGrid : acrossGrid, alongU ? acrossGrid : alongGrid,
                alongU ? new(angularScale, axialScale) : new(axialScale, angularScale), maximumPoints: budget);
            if (fill is null)
                return false;

            var vertexStart = _vertices.Count;
            foreach (var uv in fill.Interior)
            {
                vertices.Add(Add(surface.Evaluate(uv.X, uv.Y)));
                chart.Add(uv);
            }
            if (!HasWeldedPeriodicIncidence(rings, vertices, fill.Triangles) || !fill.Triangles.All(HasArea))
            {
                _vertices.RemoveRange(vertexStart, _vertices.Count - vertexStart);
                return false;
            }
            foreach (var (a, b, c) in fill.Triangles)
                Triangle(id, reverse, new(chart[a], vertices[a]), new(chart[b], vertices[b]), new(chart[c], vertices[c]));
            return true;

            bool ReadRing(int index, BrepTrim[] trims)
            {
                var start = chart.Count;
                Node firstNode = default;
                Node lastNode = default;
                for (var i = 0; i < trims.Length; i++)
                {
                    var nodes = ReadBoundary(id, trims[i], allowCollapsed: false, useSharedEdgeClock: true);
                    if (nodes.Length > 513)
                        return false;
                    var edge = body.GetEdge(trims[i].Edge!.Value);
                    var lift = 1e-6 + edge.Tolerance;
                    for (var j = 0; j < nodes.Length; j++)
                    {
                        var node = nodes[j];
                        if (index == 0)
                            node = node with { Uv = Normalize(node.Uv) };
                        var uv = node.Uv;
                        if (!bounds.Contains(uv) || !(surface.Evaluate(uv.X, uv.Y).OffsetFrom(Held(node.Vertex)).Length <= lift))
                            return false;
                        if (j == 0)
                        {
                            if (i == 0)
                                firstNode = node;
                            else if (lastNode != node)
                                return false;
                        }
                        if (j == nodes.Length - 1)
                            lastNode = node;
                        else
                        {
                            chart.Add(uv);
                            vertices.Add(node.Vertex);
                        }
                    }
                }
                if (lastNode != firstNode || chart.Count - start < 3)
                    return false;
                rings[index] = Enumerable.Range(start, chart.Count - start).ToArray();
                return true;
            }

            bool TryReadRim(BrepTrim trim, out double row)
            {
                row = 0;
                if (trim.Edge is not { } edgeId)
                    return false;
                var edge = body.GetEdge(edgeId);
                if (edge.CurveLabel is not Circle3d circle || edge.StartVertex is null || edge.StartVertex != edge.EndVertex ||
                    edge.Interval != new ParameterInterval(edge.Curve.DomainStart, edge.Curve.DomainEnd) ||
                    !HomogeneousBSplineCurve.TryMeasureConicSweep(edge.Curve, circle.Frame, circle.Radius, circle.Radius, out var sweep) ||
                    !(Math.Abs(sweep - Math.Tau) <= 1e-9) ||
                    ReadChartSpline(trim) is not { Degree: 1, ControlPoints.Length: 2 } uv ||
                    !uv.Weights.IsEmpty && uv.Weights[0] != uv.Weights[1])
                    return false;
                var a = Normalize(new(uv.ControlPoints[0].X, uv.ControlPoints[0].Y));
                var b = Normalize(new(uv.ControlPoints[1].X, uv.ControlPoints[1].Y));
                row = Across(a);
                return (row == across.Min || row == across.Max) && row == Across(b) && Ends(Along(a), Along(b), along);
            }

            bool TryReadHole(BrepTrim trim, out BrepFaceId other, out ParameterInterval range)
            {
                other = default;
                range = default;
                if (trim.Edge is not { } edgeId || ReadChartSpline(trim) is not { } uv)
                    return false;
                var edge = body.GetEdge(edgeId);
                var radial = body.GetRadialEdgeUses(edgeId);
                if (edge.StartVertex is null || edge.StartVertex != edge.EndVertex || edge.CurveLabel is not null ||
                    radial is not [var a, var b] || a.Face == b.Face || (a.Face != id && b.Face != id) ||
                    Math.Abs(orientations[a.Face.Index]) != 1 || Math.Abs(orientations[b.Face.Index]) != 1 ||
                    (a.IsUpper ^ (orientations[a.Face.Index] < 0)) == (b.IsUpper ^ (orientations[b.Face.Index] < 0)))
                    return false;
                foreach (var weight in uv.Weights)
                    if (!(weight > 0 && double.IsFinite(weight)))
                        return false;
                var min = double.PositiveInfinity;
                var max = double.NegativeInfinity;
                foreach (var control in uv.ControlPoints)
                {
                    var point = new Point2d(control.X, control.Y);
                    var angular = Along(point);
                    var axial = Across(point);
                    if (!(angular > along.Min && angular < along.Max && axial > across.Min && axial < across.Max))
                        return false;
                    min = Math.Min(min, angular);
                    max = Math.Max(max, angular);
                }
                if (!(max > min))
                    return false;
                other = a.Face == id ? b.Face : a.Face;
                range = new(min, max);
                return true;
            }

            static BSplineCurve? ReadChartSpline(BrepTrim trim)
            {
                var curve = trim.ParameterCurve;
                try
                {
                    return BrepCurveGeometry.ReadExactAffineSpline(curve, new(curve.DomainStart, curve.DomainEnd));
                }
                catch (Exception error) when (IsGeometryRefusal(error))
                {
                    return null;
                }
            }

            static double[] Divide(ParameterInterval range, int count) =>
                Enumerable.Range(0, count + 1).Select(i => range.Evaluate((double)i / count)).ToArray();

            static bool HasBoundedNet(BSplineSurface form) => form.DegreeU is >= 1 and <= 4 && form.DegreeV is >= 1 and <= 4 &&
                (long)form.ControlPointCountU * form.ControlPointCountV <= 64;

            static bool HasBoundedCurve(ICurve3d source)
            {
                if (source is BoundedUvCurve bounded)
                    source = bounded.Source;
                return source switch
                {
                    Line3d or LineSegment3d => true,
                    BSplineCurve form => InRange(form.Degree, form.ControlPoints.Length),
                    BSplineCurve2d form => InRange(form.Degree, form.ControlPoints.Length),
                    HomogeneousBSplineCurve form => InRange(form.Degree, form.ControlPoints.Length),
                    HomogeneousBSplineCurve2d form => InRange(form.Degree, form.ControlPoints.Length),
                    _ => false,
                };

                static bool InRange(int degree, int count) => degree is >= 1 and <= 4 && count <= 256;
            }

            bool HasArea(PlanarTriangulation.ChartTriangle triangle)
            {
                var (a, b, c) = triangle;
                var area = chart[b].OffsetFrom(chart[a]).Cross(chart[c].OffsetFrom(chart[a]));
                var p = Held(vertices[a]);
                return area > 0 && double.IsFinite(area) &&
                    Held(vertices[b]).OffsetFrom(p).Cross(Held(vertices[c]).OffsetFrom(p)).TryNormalizeDirection(out _);
            }

            Point3d Held(int index)
            {
                var p = _vertices[index];
                return new(p.X, p.Y, p.Z);
            }

            double Along(Point2d point) => alongU ? point.X : point.Y;
            double Across(Point2d point) => alongU ? point.Y : point.X;
            Point2d Normalize(Point2d point) => new(SnapEnd(point.X, bounds.U), SnapEnd(point.Y, bounds.V));
            static double SnapEnd(double value, ParameterInterval range)
            {
                var epsilon = SurfaceChartPoles.BoundedEndpointRoundoff(range);
                if (Math.Abs(value - range.Min) <= epsilon)
                    return range.Min;
                return Math.Abs(value - range.Max) <= epsilon ? range.Max : value;
            }
        }

        private bool TryReadCrossHoleGrid(double radius, out int alongSteps, out int budget)
        {
            alongSteps = 0;
            budget = 4096;
            if (options is null)
            {
                if (curvedEdgeSegments is < 3 or > 512)
                    return false;
                alongSteps = Math.Clamp(curvedEdgeSegments / 2, 16, 64);
                return true;
            }
            if (refusals is not null || options is not
                {
                    MaximumInteriorPointsPerFace: > 0,
                    MaximumEdgeLength: null,
                    FacetAngleRadians: null,
                    UsesFaceRefinement: false,
                    UseFaceSizing: false,
                    UseQualityMeshSizing: false,
                    UseStructuredFaceGrids: false,
                } chordOnly)
                return false;

            // Use a quarter of the requested chord departure on the interior cylinder rows.
            // One angular interval with half-angle 2a has radius departure 2R sin²(a).
            var quarterAngle = Math.Asin(Math.Sqrt(Math.Min(1, chordOnly.ChordTolerance / radius / 8)));
            var intervals = Math.Tau / (4 * quarterAngle);
            if (!(intervals <= 64))
                return false;
            alongSteps = (int)Math.Ceiling(Math.Max(16, intervals));
            budget = Math.Min(budget, chordOnly.MaximumInteriorPointsPerFace);
            return true;
        }
    }
}
