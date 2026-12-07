using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    internal static bool CertifyInjectiveProjection(BSplineSurface surface, Bounds2d domain, Vector3d direction)
    {
        var patch = surface.Extract(domain).Reparameterize(new(0, 0, 1, 1));
        var jet = patch.EvaluateJet(.5, .5);
        var east = jet.DerivativeU.Subtract(direction.Scale(jet.DerivativeU.Dot(direction)));
        var north = jet.DerivativeV.Subtract(direction.Scale(jet.DerivativeV.Dot(direction)));
        return SplinePairSection.ProjectionIsInjective(patch, jet.Position, east, north, direction);
    }

    private sealed partial class SplinePairSection
    {
        private bool TryIntersectMatchedProjection()
        {
            var domainA = first.ValidateActiveDomain(null, nameof(first));
            var domainB = second.ValidateActiveDomain(null, nameof(second));
            var mapA = new SplineChartMap(domainA, false, false, false);
            var a = first.Extract(domainA).Reparameterize(UnitSquare);
            var b = second.Extract(domainB).Reparameterize(UnitSquare);
            var scale = Math.Max(Math.Max(first.GetControlNetBounds().Size.Length, second.GetControlNetBounds().Size.Length), 1);
            var roundoff = Math.Min(tolerance / 64, 64 * AngularRoundoff * scale);
            a = NormalizeProjectiveChart(a, scale, roundoff, out var warpA);
            b = NormalizeProjectiveChart(b, scale, roundoff, out var warpB);
            mapA = mapA with { WarpU = warpA.X, WarpV = warpA.Y };
            if (useTrimBoundaries)
                foreach (var (candidate, mapB) in OrientSplineCharts(b, domainB, warpB))
                    if (HaveIdenticalSplineCharts(a, candidate))
                    {
                        // Choose the exact chart map before trying projected residuals in other orientations.
                        _trimCharts = CoincidentSplineTrimCharts.ForWholeCurves(
                            uv => MapTrim(uv, mapA, mapB), uv => MapTrim(uv, mapB, mapA));
                        return true;
                    }
            foreach (var (candidate, mapB) in OrientSplineCharts(b, domainB, warpB))
            {
                if (MayMatchProjection(a, candidate, roundoff) &&
                    TryBuildResidual(a, candidate, roundoff, scale, out var residual))
                {
                    TraceClippedResidual(residual, mapA, mapB, scale);
                    return true;
                }
                if (TryIntersectAffineProjection(a, candidate, mapA, mapB, roundoff, scale))
                    return true;
            }
            return TryIntersectSeparableProjection(a, b, mapA, domainB, warpB, roundoff, scale);
        }

        private static IEnumerable<(BSplineSurface Surface, SplineChartMap Map)> OrientSplineCharts(
            BSplineSurface surface, Bounds2d domain, Vector2d warp)
        {
            for (var orientation = 0; orientation < 8; orientation++)
            {
                var map = new SplineChartMap(domain, (orientation & 4) != 0, (orientation & 1) != 0,
                    (orientation & 2) != 0, warp.X, warp.Y);
                var candidate = map.Swap ? surface.SwapUV() : surface;
                if (map.ReverseU)
                    candidate = candidate.ReverseU();
                if (map.ReverseV)
                    candidate = candidate.ReverseV();
                yield return (candidate, map);
            }
        }

        private static BSplineSurface NormalizeProjectiveChart(BSplineSurface surface, double scale, double roundoff,
            out Vector2d warp)
        {
            warp = new(1, 1);
            var weights = surface.Weights;
            if (weights.IsEmpty || surface.ControlPointCountU != surface.DegreeU + 1 ||
                surface.ControlPointCountV != surface.DegreeV + 1)
                return surface;
            var nu = weights[surface.ControlPointCountV] / weights[0];
            var nv = weights[1] / weights[0];
            if (!(nu > 0 && nv > 0 && double.IsFinite(nu) && double.IsFinite(nv) &&
                double.IsFinite(1 / nu) && double.IsFinite(1 / nv)))
                return surface;
            var weightScale = weights.ToArray().Max();
            var row = weights[0] / weightScale;
            var limit = Math.Min(AngularRoundoff, roundoff / (16 * scale));
            for (var i = 0; i < surface.ControlPointCountU; i++, row *= nu)
            {
                var power = row;
                for (var j = 0; j < surface.ControlPointCountV; j++, power *= nv)
                {
                    var observed = weights[i * surface.ControlPointCountV + j] / weightScale;
                    if (!(power > 0 && double.IsFinite(power)) || Math.Abs(power - observed) > limit * observed)
                        return surface;
                }
            }
            // Multiplying the Bernstein weights by geometric progressions
            // composes each parameter with a fractional-linear map.
            warp = new(nu, nv);
            return new(surface.DegreeU, surface.DegreeV, surface.ControlPoints, surface.KnotsU, surface.KnotsV);
        }

        private void TraceClippedResidual(BSplineSurface residual, SplineChartMap mapA, SplineChartMap mapB, double scale)
        {
            if (useTrimBoundaries && IsZeroResidual(residual) &&
                (mapA.IsAffine && mapB.IsAffine || mapA.WorkingRange is null && mapB.WorkingRange is null))
            {
                // The control net verifies coincidence over the aligned domains. A face pair
                // then clips its own trim loops instead of tracing the rectangular support limits.
                _trimCharts = CoincidentSplineTrimCharts.ForWholeCurves(
                    uv => MapTrim(uv, mapA, mapB), uv => MapTrim(uv, mapB, mapA));
                return;
            }
            if (mapA.ToUnit(firstDomain).TryIntersect(mapB.ToUnit(secondDomain), out var common))
                TraceResidual(residual, common, mapA, mapB, scale);
        }

        private static bool IsZeroResidual(BSplineSurface residual)
        {
            foreach (var control in residual.ControlPoints)
                if (control.Z != 0)
                    return false;
            return true;
        }

        private static bool MayMatchProjection(BSplineSurface a, BSplineSurface b, double roundoff)
        {
            Span<Vector3d> offsets = stackalloc Vector3d[5];
            Vector3d direction = default;
            Point2d[] samples = [new(0, 0), new(0, 1), new(1, 0), new(1, 1), new(.5, .5)];
            for (var i = 0; i < samples.Length; i++)
            {
                var q = samples[i];
                offsets[i] = b.Evaluate(q.X, q.Y).OffsetFrom(a.Evaluate(q.X, q.Y));
                if (offsets[i].MaximumMagnitude > direction.MaximumMagnitude)
                    direction = offsets[i];
            }
            if (!direction.TryNormalizeDirection(out var unit))
                return true;
            foreach (var offset in offsets)
                if (offset.Cross(unit).Length > roundoff)
                    return false;
            return true;
        }

        private static bool TryBuildResidual(BSplineSurface a, BSplineSurface b, double roundoff, double scale,
            out BSplineSurface residual)
        {
            residual = null!;
            if (HasDiscontinuity(a.KnotsU, a.DegreeU) || HasDiscontinuity(a.KnotsV, a.DegreeV) ||
                HasDiscontinuity(b.KnotsU, b.DegreeU) || HasDiscontinuity(b.KnotsV, b.DegreeV))
                return false;
            var degreeU = Math.Max(a.DegreeU, b.DegreeU);
            var degreeV = Math.Max(a.DegreeV, b.DegreeV);
            a = a.ElevateDegreeU(degreeU).ElevateDegreeV(degreeV);
            b = b.ElevateDegreeU(degreeU).ElevateDegreeV(degreeV);
            AlignAxis(ref a, ref b, alongU: true);
            AlignAxis(ref a, ref b, alongU: false);
            var wa = a.Weights;
            var wb = b.Weights;
            for (var i = 0; i < a.ControlPoints.Length; i++)
            {
                var x = wa.IsEmpty ? 1 : wa[i] / wa[0];
                var y = wb.IsEmpty ? 1 : wb[i] / wb[0];
                if (!double.IsFinite(x) || !double.IsFinite(y) || Math.Abs(x - y) > AngularRoundoff * Math.Max(x, y))
                    return false;
            }

            var controls = new Point3d[a.ControlPoints.Length];
            Vector3d direction = default;
            for (var i = 0; i < controls.Length; i++)
            {
                var difference = b.ControlPoints[i].OffsetFrom(a.ControlPoints[i]);
                if (difference.MaximumMagnitude > direction.MaximumMagnitude)
                    direction = difference;
            }

            var origin = a.Evaluate(0, 0);
            var east = a.Evaluate(1, 0).OffsetFrom(origin);
            var north = a.Evaluate(0, 1).OffsetFrom(origin);
            if (direction.Length <= roundoff)
                direction = east.Cross(north);
            if (!direction.TryNormalizeDirection(out var normal))
                return false;
            for (var i = 0; i < a.ControlPointCountU; i++)
            for (var j = 0; j < a.ControlPointCountV; j++)
            {
                var index = i * a.ControlPointCountV + j;
                var difference = b.ControlPoints[index].OffsetFrom(a.ControlPoints[index]);
                if (difference.Cross(normal).Length > roundoff)
                    return false;
                var height = direction.Length <= roundoff ? 0 : difference.Dot(normal) / scale;
                controls[index] = new(Greville(a.KnotsU, i, degreeU), Greville(a.KnotsV, j, degreeV),
                    Math.Abs(height) <= roundoff / scale && difference.Length <= roundoff ? 0 : height);
            }

            if (!ProjectionIsInjective(a, origin, east, north, normal))
                return false;
            residual = new(degreeU, degreeV, controls, a.KnotsU, a.KnotsV, wa);
            return true;
        }

        internal static bool ProjectionIsInjective(BSplineSurface surface, Point3d origin, Vector3d east,
            Vector3d north, Vector3d normal)
        {
            var across = north.Cross(normal);
            var along = normal.Cross(east);
            var determinant = east.Dot(across);
            if (Math.Abs(determinant) <= AngularRoundoff * east.Length * north.Length ||
                HasDiscontinuity(surface.KnotsU, surface.DegreeU) || HasDiscontinuity(surface.KnotsV, surface.DegreeV))
                return false;
            across = across.Divide(determinant);
            along = along.Divide(determinant);
            // In projected coordinates a strictly positive symmetric part of
            // the Jacobian makes the UV map injective over the whole rectangle.
            foreach (var u in SplitAtKnots(surface.KnotsU, UnitSquare.U))
            foreach (var v in SplitAtKnots(surface.KnotsV, UnitSquare.V))
            {
                var patch = surface.Extract(new(u, v));
                var da = DerivativeRanges(patch, origin, across, along, true);
                var db = DerivativeRanges(patch, origin, across, along, false);
                var cross = ((da.Y / u.Length + db.X / v.Length) * .5).Magnitude;
                var dx = da.X.Low / u.Length;
                var dy = db.Y.Low / v.Length;
                if (!(dx > AngularRoundoff && dy > AngularRoundoff && Math.Sqrt(dx) * Math.Sqrt(dy) > cross))
                    return false;
            }
            return true;
        }

        private static (Interval X, Interval Y) DerivativeRanges(BSplineSurface patch, Point3d origin,
            Vector3d dualU, Vector3d dualV, bool variesU) =>
            (DerivativeRange(patch, origin, dualU, variesU), DerivativeRange(patch, origin, dualV, variesU));

        private static Interval DerivativeRange(BSplineSurface patch, Point3d origin, Vector3d direction, bool variesU)
        {
            var degree = variesU ? patch.DegreeU : patch.DegreeV;
            var stride = variesU ? patch.ControlPointCountV : 1;
            var count = variesU ? patch.ControlPointCountV : patch.ControlPointCountU;
            var weights = patch.Weights;
            var weightScale = weights.IsEmpty ? 1 : weights.ToArray().Max();
            var values = new Interval[patch.ControlPoints.Length];
            var normalizedWeights = new Interval[values.Length];
            for (var i = 0; i < values.Length; i++)
            {
                var point = patch.ControlPoints[i];
                values[i] = ((Interval)point.X - origin.X) * direction.X +
                    ((Interval)point.Y - origin.Y) * direction.Y + ((Interval)point.Z - origin.Z) * direction.Z;
                normalizedWeights[i] = weights.IsEmpty ? 1 : (Interval)weights[i] / weightScale;
            }
            var positions = values.Aggregate((x, y) => x.Hull(y));
            var w = normalizedWeights.Aggregate((x, y) => x.Hull(y));
            var derivative = new Interval(double.PositiveInfinity, double.NegativeInfinity);
            for (var line = 0; line < count; line++)
            {
                var index = variesU ? line : line * patch.ControlPointCountV;
                for (var i = 0; i < degree; i++, index += stride)
                {
                    var next = index + stride;
                    var a = normalizedWeights[index];
                    var b = normalizedWeights[next];
                    var slope = weights.IsEmpty ? values[next] - values[index] :
                        (values[next] * b - values[index] * a - positions * (b - a)) / w;
                    derivative = derivative.Hull(slope * degree);
                }
            }
            return derivative;
        }

        private void TraceResidual(BSplineSurface residual, Bounds2d common, SplineChartMap mapA, SplineChartMap mapB,
            double scale) => TraceResidual(residual, common, mapA.ToInput, mapB.ToInput, scale);

        private void TraceResidual(BSplineSurface residual, Bounds2d common, Func<Point2d, Point2d> mapA,
            Func<Point2d, Point2d> mapB, double scale, Plane3d[]? projectedKnots = null)
        {
            var fieldTolerance = Math.Min(1e-8, tolerance / scale / 16);
            if (common.Width == 0 || common.Height == 0)
            {
                TraceCommonBoundary();
                return;
            }
            var hit = residual.TracePlaneSection(common, ResidualPlane, new(-1, -1, 2, 2), fieldTolerance);
            var sections = hit.Curves.ToArray();
            var junctions = hit.TopologyIsResolved ? null : SectionJunctions(sections, fieldTolerance);
            for (var i = 0; i < sections.Length; i++)
            {
                var source = sections[i].SurfaceParameters;
                var previous = source.DomainStart;
                IEnumerable<double> breaks = junctions is null ? [source.DomainEnd] : junctions[i].Append(source.DomainEnd);
                foreach (var end in breaks)
                {
                    var resolution = 8 * AngularRoundoff * Math.Max(source.DomainEnd - source.DomainStart, Math.Abs(end));
                    if (end <= previous + resolution)
                        continue;
                    Lift(source.Extract(new(previous, end)), sections[i].IsCoincidentBoundary);
                    previous = end;
                }
            }
            foreach (var point in hit.Points)
                AddContact(Read(point.FirstParameters));
            foreach (var area in hit.CoincidentSurfaceCells)
                _overlaps.Add(new(new(mapA(area.Min), mapA(area.Max)), new(mapB(area.Min), mapB(area.Max))));

            SectionUvPair Read(Point2d unit) => new(firstDomain.Clamp(mapA(unit)), secondDomain.Clamp(mapB(unit)));

            void Lift(BSplineCurve uv, bool boundary)
            {
                var range = new ParameterInterval(uv.DomainStart, uv.DomainEnd);
                var fit = new SectionTraceFit(_origin, tolerance);
                var tangent = true;
                foreach (var span in LiftSpans(uv, range))
                {
                    var piece = uv.Extract(span);
                    FitSpan(fit, span, fraction =>
                    {
                        var p = piece.Evaluate(span.Evaluate(fraction));
                        return Read(new(p.X, p.Y));
                    });
                    foreach (var fraction in new[] { .25, .5, .75 })
                    {
                        var p = piece.Evaluate(span.Evaluate(fraction));
                        tangent &= IsTangent(Read(new(p.X, p.Y)));
                    }
                }
                AddFit(fit, boundary ? SplineSectionKind.CoincidentBoundary : tangent ?
                    SplineSectionKind.Tangent : SplineSectionKind.Crossing);
            }

            ParameterInterval[] LiftSpans(BSplineCurve uv, ParameterInterval range)
            {
                if (projectedKnots is not { Length: > 0 })
                    return SplitAtKnots(uv.Knots, range);

                var cuts = new SortedSet<double>(uv.Knots.ToArray());
                foreach (var plane in projectedKnots)
                foreach (var hit in uv.IntersectPlane(plane, coplanarTolerance: AngularRoundoff))
                {
                    AddSectionCut(uv, cuts, hit.Parameters.Min);
                    AddSectionCut(uv, cuts, hit.Parameters.Max);
                }
                return SplitAtKnots(cuts.ToArray(), range);
            }

            void TraceCommonBoundary()
            {
                if (common.Width == 0 && common.Height == 0)
                {
                    if (Math.Abs(residual.Evaluate(common.Min.X, common.Min.Y).Z) <= fieldTolerance / 8)
                        AddContact(Read(common.Min));
                    return;
                }
                var alongU = common.Width > 0;
                var edge = alongU ? residual.CreateIsoCurveAtV(common.Min.Y, common.U) :
                    residual.CreateIsoCurveAtU(common.Min.X, common.V);
                foreach (var hit in edge.IntersectPlane(new(default, new(0, 0, 1)), coplanarTolerance: fieldTolerance / 8))
                {
                    if (!hit.IsRange)
                    {
                        AddContact(Read(At(hit.Parameters.Min)));
                        continue;
                    }
                    var fit = new SectionTraceFit(_origin, tolerance);
                    var tangent = true;
                    foreach (var span in LiftSpans(edge, hit.Parameters))
                    {
                        FitSpan(fit, span, f => Read(At(span.Evaluate(f))));
                        tangent &= IsTangent(Read(At(span.Midpoint)));
                    }
                    AddFit(fit, tangent ? SplineSectionKind.Tangent : SplineSectionKind.Crossing);
                }

                Point2d At(double t) => alongU ? new(t, common.Min.Y) : new(common.Min.X, t);
            }
        }

        private static SortedSet<double>[] SectionJunctions(SplinePlaneIntersectionCurve[] curves, double tolerance)
        {
            var cuts = Array.ConvertAll(curves, _ => new SortedSet<double>());
            for (var i = 0; i < curves.Length; i++)
            for (var j = i + 1; j < curves.Length; j++)
            {
                var a = curves[i].SurfaceParameters;
                var b = curves[j].SurfaceParameters;
                foreach (var hit in a.IntersectCurve(b, tolerance).Points)
                {
                    AddSectionCut(a, cuts[i], hit.FirstParameter);
                    AddSectionCut(b, cuts[j], hit.SecondParameter);
                }
            }
            return cuts;
        }

        private static void AddSectionCut(BSplineCurve curve, SortedSet<double> sites, double parameter)
        {
            var resolution = 8 * AngularRoundoff * Math.Max(curve.DomainEnd - curve.DomainStart, Math.Abs(parameter));
            if (parameter > curve.DomainStart + resolution && parameter < curve.DomainEnd - resolution &&
                !sites.GetViewBetween(parameter - resolution, parameter + resolution).Any())
                sites.Add(parameter);
        }

        private static double Greville(ReadOnlySpan<double> knots, int index, int degree)
        {
            var value = 0d;
            for (var n = 1; n <= degree; n++)
                value += knots[index + n] / degree;
            return value;
        }

        private static bool HasDiscontinuity(ReadOnlySpan<double> knots, int degree)
        {
            var count = 1;
            for (var i = 1; i < knots.Length; i++)
            {
                count = knots[i] == knots[i - 1] ? count + 1 : 1;
                if (knots[i] > 0 && knots[i] < 1 && count > degree)
                    return true;
            }
            return false;
        }

        private static void AlignAxis(ref BSplineSurface a, ref BSplineSurface b, bool alongU)
        {
            var x = alongU ? a.KnotsU : a.KnotsV;
            var y = alongU ? b.KnotsU : b.KnotsV;
            if (x.SequenceEqual(y))
                return;
            var toA = MissingKnots(x, y);
            var toB = MissingKnots(y, x);
            if (alongU)
            {
                a = a.InsertKnotsU(toA);
                b = b.InsertKnotsU(toB);
            }
            else
            {
                a = a.InsertKnotsV(toA);
                b = b.InsertKnotsV(toB);
            }
        }

        private static double[] MissingKnots(ReadOnlySpan<double> source, ReadOnlySpan<double> other)
        {
            var knots = new List<double>();
            for (var i = 0; i < other.Length;)
            {
                var knot = other[i];
                var end = i + 1;
                while (end < other.Length && other[end] == knot)
                    end++;
                var count = 0;
                foreach (var value in source)
                    if (value == knot)
                        count++;
                for (; count < end - i; count++)
                    knots.Add(knot);
                i = end;
            }
            return knots.ToArray();
        }

        private readonly record struct SplineChartMap(Bounds2d Domain, bool Swap, bool ReverseU, bool ReverseV,
            double WarpU = 1, double WarpV = 1, Bounds2d? WorkingRange = null)
        {
            public bool IsAffine => WarpU == 1 && WarpV == 1;
            public Bounds2d ToInput(Bounds2d unit) => new(ToInput(unit.Min), ToInput(unit.Max));
            public Bounds2d ToUnit(Bounds2d input) => new(ToUnit(input.Min), ToUnit(input.Max));

            public Point2d ToInput(Point2d unit)
            {
                var p = WorkingRange is { } working ? new Point2d(working.U.Evaluate(unit.X), working.V.Evaluate(unit.Y)) : unit;
                var u = ReverseU ? 1 - p.X : p.X;
                var v = ReverseV ? 1 - p.Y : p.Y;
                return new(Domain.U.Evaluate(Projective(Swap ? v : u, 1 / WarpU)),
                    Domain.V.Evaluate(Projective(Swap ? u : v, 1 / WarpV)));
            }

            public Point2d ToUnit(Point2d input)
            {
                var x = Projective((input.X - Domain.Min.X) / Domain.Width, WarpU);
                var y = Projective((input.Y - Domain.Min.Y) / Domain.Height, WarpV);
                var u = Swap ? y : x;
                var v = Swap ? x : y;
                var p = new Point2d(ReverseU ? 1 - u : u, ReverseV ? 1 - v : v);
                return WorkingRange is { } working ? new((p.X - working.Min.X) / working.Width,
                    (p.Y - working.Min.Y) / working.Height) : p;
            }

            internal static double Projective(double value, double weight)
            {
                if (weight == 1)
                    return value;
                var numerator = weight * value;
                return numerator / ((1 - value) + numerator);
            }
        }
    }
}
