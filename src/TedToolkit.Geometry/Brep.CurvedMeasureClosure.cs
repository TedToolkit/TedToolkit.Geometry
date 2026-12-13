// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts nearest_on_edge, ruled_column, and gap_closure in mass/integrator/properties.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed partial class FaceIntegration
    {
        private const int ClosureStations = 64;
        private const double ClosureRoundoff = 5.684341886080802e-14;

        private readonly record struct CurvedClosureSide(CurveOnSurface Trace, BrepEdge? Edge, bool Reversed, ClosureEnds Ends);

        private static BSplineSurface? TryContinueMeasureSurface(BSplineSurface support, Bounds2d chart)
        {
            try
            {
                // Maximum continuity continues the terminal polynomial spans. The continued
                // spline can be constructed only when its rational control weights stay positive.
                var continuation = support.ExtendToParameter(chart.Min.X, SurfaceParameterAxis.U)
                    .ExtendToParameter(chart.Max.X, SurfaceParameterAxis.U)
                    .ExtendToParameter(chart.Min.Y, SurfaceParameterAxis.V)
                    .ExtendToParameter(chart.Max.Y, SurfaceParameterAxis.V);
                var domain = continuation.ActiveSurfaceBounds;
                return domain.Contains(chart.Min) && domain.Contains(chart.Max) ? continuation : null;
            }
            catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
            {
                return null;
            }
        }

        private void IntegrateCurvedClosure(Brep body, BrepLoop loop, PlanarSurface3d? plane, int trimOffset)
        {
            var sides = new CurvedClosureSide[loop.TrimCount];
            for (var i = 0; i < sides.Length; i++)
            {
                var trim = loop.GetTrim(i);
                var trace = new CurveOnSurface(_surface, _trims[trimOffset + i].Curve, _chart, _continueEndSpans);
                var start = trim.IsReversed ? 1d : 0d;
                var end = 1 - start;
                var uvStart = trace.EvaluateUv(start);
                var uvEnd = trace.EvaluateUv(end);
                var liftStart = Normalize(trace.Evaluate(start));
                var liftEnd = Normalize(trace.Evaluate(end));
                BrepEdge? rail = null;
                Vector3d edgeStart;
                Vector3d edgeEnd;
                Vector3d corner;
                if (trim.Edge is { } edgeId)
                {
                    var edge = body.GetEdge(edgeId);
                    edgeStart = Normalize(edge.Curve.Evaluate(edge.Interval.Evaluate(start),
                        start == 0 ? SplineKnotSide.Right : SplineKnotSide.Left));
                    edgeEnd = Normalize(edge.Curve.Evaluate(edge.Interval.Evaluate(end),
                        end == 0 ? SplineKnotSide.Right : SplineKnotSide.Left));
                    var vertex = trim.IsReversed ? edge.EndVertex : edge.StartVertex;
                    corner = vertex is { } id ? Normalize(body.GetVertex(id).Point) : edgeStart;
                    if (edge.Interval.Length > 0)
                        rail = edge;
                }
                else if (trim.SingularVertex is { } vertex)
                    edgeStart = edgeEnd = corner = Normalize(body.GetVertex(vertex).Point);
                else
                    return;
                sides[i] = new(trace, rail, trim.IsReversed,
                    new(uvStart, uvEnd, liftStart, liftEnd, edgeStart, edgeEnd, corner));
            }

            for (var i = 0; i < sides.Length; i++)
            {
                var side = sides[i];
                var ends = side.Ends;
                var next = sides[(i + 1) % sides.Length].Ends;
                if (side.Edge is not { } edge || !HasMatchingClosureRails(side.Trace, edge, plane))
                    IntegrateRuledClosure(side.Trace, side.Edge, ends.EdgeStart, side.Reversed ? 1 : -1);

                if (ShouldCloseUvGap(ends.UvEnd, next.UvStart))
                {
                    // Integrate the omitted UV segment on the face and close its lift onto the corner.
                    var segment = IntegrateClosingUvSegment(ends.UvEnd, next.UvStart);
                    var connector = new CurveOnSurface(_surface, segment, _chart, _continueEndSpans);
                    IntegrateRuledClosure(connector, null, next.Corner, -1);
                    IntegrateClosurePolygon([ends.LiftEnd, ends.EdgeEnd, next.Corner]);
                    IntegrateClosurePolygon([next.Corner, next.EdgeStart, next.LiftStart]);
                }
                else
                    IntegrateClosurePolygon([ends.LiftEnd, ends.EdgeEnd, next.Corner, next.EdgeStart, next.LiftStart]);
            }
        }

        private bool ShouldCloseUvGap(Point2d end, Point2d start) => end != start &&
            (Math.Abs(end.X - start.X) <= _chart.Width / 2 || !_surface.IsClosed(SurfaceParameterAxis.U, _chart)) &&
            (Math.Abs(end.Y - start.Y) <= _chart.Height / 2 || !_surface.IsClosed(SurfaceParameterAxis.V, _chart));

        private bool HasMatchingClosureRails(CurveOnSurface trace, BrepEdge edge, PlanarSurface3d? plane)
        {
            try
            {
                var spatial = BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval)?.Reparameterize(new(0, 1));
                if (spatial is null)
                    return false;
                var lift = trace.ParameterCurve;
                if (plane is null)
                {
                    if (!trace.TryExtractExactIsoparametricCurve(new(0, 1), out var section))
                        return false;
                    lift = section;
                }
                if (lift.Degree != spatial.Degree || !lift.Knots.SequenceEqual(spatial.Knots) ||
                    !lift.Weights.SequenceEqual(spatial.Weights))
                    return false;
                for (var i = 0; i < lift.ControlPoints.Length; i++)
                {
                    var point = lift.ControlPoints[i];
                    var world = plane is null ? point : plane.Evaluate(point.X, point.Y);
                    if (!(spatial.ControlPoints[i].OffsetFrom(world).Divide(_scale).Length <= ClosureRoundoff))
                        return false;
                }
                return true;
            }
            catch (ArithmeticException)
            {
                return false;
            }
        }

        private void IntegrateRuledClosure(CurveOnSurface trace, BrepEdge? edge, Vector3d vertex, int sign)
        {
            var table = edge is { } rail ? ReadClosureAlignment(trace, rail) : [];
            var breaks = new SortedSet<double>(trace.GetBreaks().Select(site => site.Parameter));
            if (edge is { } spatial)
                AddMappedClosureBreaks(spatial, table, breaks);
            var stations = breaks.ToArray();
            var piece = default(ParameterInterval);
            var from = 0d;
            var to = 0d;
            BoundaryDensity density = Sample;
            Span<double> sum = stackalloc double[_total.Length];
            for (var i = 1; i < stations.Length; i++)
            {
                piece = new(stations[i - 1], stations[i]);
                if (edge is { } railEdge)
                {
                    if (table.Length == 0)
                    {
                        from = railEdge.Interval.Evaluate(piece.Min);
                        to = railEdge.Interval.Evaluate(piece.Max);
                    }
                    else
                    {
                        var j = Math.Clamp((int)(ClosureStations * piece.Midpoint), 0, ClosureStations - 1);
                        var start = table[j];
                        var step = table[j + 1] - start;
                        from = start + Math.Clamp(piece.Min * ClosureStations - j, 0, 1) * step;
                        to = start + Math.Clamp(piece.Max * ClosureStations - j, 0, 1) * step;
                    }
                }
                IntegrateBoundarySpan(density, sum);
                Accumulate(sum);
            }

            void Sample(double fraction, Span<double> derivative)
            {
                var parameter = piece.Evaluate(fraction);
                var limit = fraction == 1 ? SplineKnotSide.Left : SplineKnotSide.Right;
                var (lift, first) = trace.EvaluateWithDerivative(parameter, limit);
                var a = Normalize(lift);
                var da = first.Divide(_scale).Scale(piece.Length);
                var c = vertex;
                var dc = default(Vector3d);
                if (edge is { } railCurve)
                {
                    var spatialLimit = (fraction == 1) == (to >= from) ? SplineKnotSide.Left : SplineKnotSide.Right;
                    // The native ruled strip evaluates from its grid anchor and slope. A
                    // constant clock stays at its endpoint even without hardware intrinsics.
                    var step = to - from;
                    var (point, rate) = EvaluateClosureRail(railCurve.Curve, from + fraction * step, spatialLimit);
                    c = Normalize(point);
                    dc = rate.Divide(_scale).Scale(step);
                }
                derivative.Clear();
                var radial = c.Subtract(a);
                Span<double> density = stackalloc double[MassPropertyComponents];
                foreach (var station in GaussLegendreRule.GetNodes(3))
                {
                    var node = station.MapTo(0, 1);
                    var point = a.Add(radial.Scale(node.Location));
                    var tangent = da.Add(dc.Subtract(da).Scale(node.Location));
                    var normal = tangent.Cross(radial).Scale(sign * node.Weight);
                    if (_integral == FaceIntegral.Volume)
                        derivative[0] += point.Z * normal.Z;
                    else
                    {
                        EvaluateMassDensity(point, normal, density);
                        for (var i = 1; i < derivative.Length; i++)
                            derivative[i] += density[i];
                    }
                }
            }
        }

        private double[] ReadClosureAlignment(CurveOnSurface trace, BrepEdge edge)
        {
            var table = new double[ClosureStations + 1];
            var interval = edge.Interval;
            table[0] = interval.Min;
            table[^1] = interval.Max;
            var linear = true;
            for (var i = 1; i < ClosureStations; i++)
            {
                var fraction = (double)i / ClosureStations;
                var target = trace.Evaluate(fraction);
                var uniform = interval.Evaluate(fraction);
                if (edge.Curve.Evaluate(uniform).OffsetFrom(target).Divide(_scale).Length <= ClosureRoundoff)
                    table[i] = uniform;
                else if (!TryFindClosureParameter(edge, target, table[i - 1], out table[i]) &&
                    !TryFindClosureParameter(edge, target, uniform, out table[i]))
                    throw new ArithmeticException("A closure strip could not align its trim with the spatial edge.");
                linear &= Math.Abs(table[i] - uniform) <= ClosureRoundoff * interval.Length;
            }
            return linear ? [] : table;
        }

        private bool TryFindClosureParameter(BrepEdge edge, Point3d target, double seed, out double parameter)
        {
            parameter = seed;
            for (var iteration = 0; iteration < 64; iteration++)
            {
                var (point, derivative) = EvaluateClosureRail(edge.Curve, parameter,
                    parameter == edge.Interval.Max ? SplineKnotSide.Left : SplineKnotSide.Right);
                var direction = derivative.Divide(_scale);
                var length = direction.Length;
                if (!(length > 0 && double.IsFinite(length)))
                    return false;
                var axial = point.OffsetFrom(target).Divide(_scale).Dot(direction.Divide(length));
                var next = edge.Interval.Clamp(parameter - axial / length);
                if (!double.IsFinite(next))
                    return false;
                var step = Math.Abs(next - parameter);
                parameter = next;
                if (step <= 1e-15 * (1 + Math.Abs(next)))
                    break;
            }
            return true;
        }

        private static (Point3d Point, Vector3d Derivative) EvaluateClosureRail(ICurve3d curve, double parameter, SplineKnotSide limit)
        {
            if (curve is BSplineCurve spline)
                return spline.EvaluateWithDerivative(parameter, limit);
            if (curve is HomogeneousBSplineCurve rational)
                return rational.EvaluateWithDerivative(parameter, limit);
            if (curve is CurveOnSurface trace)
                return trace.EvaluateWithDerivative(parameter, limit);
            var sample = curve.EvaluateJet(parameter, limit);
            return (sample.Position, sample.FirstDerivative);
        }

        private static void AddMappedClosureBreaks(BrepEdge edge, double[] table, SortedSet<double> breaks)
        {
            ReadOnlySpan<double> knots = edge.Curve switch
            {
                BSplineCurve spline => spline.Knots,
                HomogeneousBSplineCurve rational => rational.Knots,
                CompositeCurve3d composite => composite.GetKnots(edge.Interval),
                CurveOnSurface trace => trace.GetBreaks(edge.Interval).Select(site => site.Parameter).ToArray(),
                Polyline3d polyline => [.. Enumerable.Range(1, Math.Max(0, polyline.Points.Length - 2)).Select(i => (double)i)],
                _ => [],
            };
            var segments = table.Length == 0 ? 1 : ClosureStations;
            for (var j = 0; j < segments; j++)
            {
                if (j != 0)
                    breaks.Add((double)j / segments);
                var a = table.Length == 0 ? edge.Interval.Min : table[j];
                var b = table.Length == 0 ? edge.Interval.Max : table[j + 1];
                foreach (var knot in knots)
                    if (Math.Min(a, b) < knot && knot < Math.Max(a, b))
                        breaks.Add((j + (knot - a) / (b - a)) / segments);
            }
        }
    }
}
