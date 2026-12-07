using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplinePairSection
    {
        private bool TryIntersectRevolved()
        {
            var scale = Math.Max(1, Math.Max(first.GetControlNetBounds().Size.Length, second.GetControlNetBounds().Size.Length));
            var roundoff = Math.Min(tolerance / 256, 8 * AngularRoundoff * scale);
            var chartsA = ReadRevolutionCharts(first, firstDomain, roundoff, scale).ToArray();
            if (chartsA.Length == 0)
                return false;
            var chartsB = ReadRevolutionCharts(second, secondDomain, roundoff, scale).ToArray();
            foreach (var a in chartsA)
            foreach (var b in chartsB)
            {
                var shift = b.Center.OffsetFrom(a.Center);
                if (a.Axis.Cross(b.Axis).Length * scale > roundoff || shift.Cross(a.Axis).Length > roundoff)
                    continue;
                var radial = a.Angular.Evaluate(a.Angular.DomainStart).OffsetFrom(default);
                if (!radial.TryNormalizeDirection(out var x))
                    continue;
                var frame = new AngularFrame(a.Axis, x, a.Axis.Cross(x));
                try
                {
                    var firstArcs = ReadAngularPieces(a.Angular, a.Active.U, frame);
                    var secondArcs = ReadAngularPieces(b.Angular, b.Active.U, frame);
                    if (firstArcs is null || secondArcs is null)
                        continue;
                    var angles = ReadAngularIntersection(firstArcs, secondArcs);
                    var flip = Math.CopySign(1, a.Axis.Dot(b.Axis));
                    var meridianB = PlaceMeridian(b.Meridian, flip, shift.Dot(a.Axis));
                    if (TraceSharedRevolution(a, b, meridianB, angles, roundoff))
                        return true;
                }
                catch (ArithmeticException)
                {
                    ResetSectionOutput();
                }
            }
            return false;
        }

        private static IEnumerable<RevolutionChart> ReadRevolutionCharts(BSplineSurface surface, Bounds2d active,
            double roundoff, double scale)
        {
            var natural = surface.ValidateActiveDomain(null, nameof(surface));
            var unit = surface.Extract(natural).Reparameterize(UnitSquare);
            foreach (var swap in new[] { false, true })
            {
                var map = new SplineChartMap(natural, swap, false, false);
                var candidate = swap ? unit.SwapUV() : unit;
                if (ReadRevolutionChart(candidate, map, map.ToUnit(active), roundoff, scale) is { } chart)
                    yield return chart;
            }
        }

        private static RevolutionChart? ReadRevolutionChart(BSplineSurface surface, SplineChartMap map, Bounds2d active,
            double roundoff, double scale)
        {
            if (surface.Weights.IsEmpty || HasDiscontinuity(surface.KnotsU, surface.DegreeU) ||
                HasDiscontinuity(surface.KnotsV, surface.DegreeV))
                return null;
            var stride = surface.ControlPointCountV;
            var count = surface.ControlPointCountU;
            var source = surface.ControlPoints;
            var rim = 0;
            var distance = 0d;
            for (var j = 0; j < stride; j++)
            for (var i = 1; i < count; i++)
            {
                var length = source[i * stride + j].OffsetFrom(source[j]).Length;
                if (length > distance)
                    (rim, distance) = (j, length);
            }
            if (!(distance > roundoff) ||
                !TryFactorWeights(surface, Math.Min(AngularRoundoff, roundoff / (8 * scale)), out var weightU, out var weightV) ||
                weightU.Length == 0)
                return null;

            var ring = new Point3d[count];
            for (var i = 0; i < count; i++)
                ring[i] = source[i * stride + rim];
            var rimCurve = new BSplineCurve(surface.DegreeU, ring, surface.KnotsU, weightU);
            var longest = SplitAtKnots(rimCurve.Knots, UnitSquare.U)
                .MaxBy(span => rimCurve.Evaluate(span.Min).OffsetFrom(rimCurve.Evaluate(span.Max, SplineKnotSide.Left)).Length);
            var start = rimCurve.Evaluate(longest.Min);
            if (!Circle3d.TryGetCircumcenter(start, rimCurve.Evaluate(longest.Midpoint),
                rimCurve.Evaluate(longest.Max, SplineKnotSide.Left), out var center, out var axis))
                return null;
            var radius = start.OffsetFrom(center).Length;
            if (!(radius > roundoff && double.IsFinite(radius)))
                return null;
            for (var i = 0; i < ring.Length; i++)
            {
                var radial = ring[i].OffsetFrom(center);
                var height = radial.Dot(axis);
                if (Math.Abs(height) > roundoff)
                    return null;
                ring[i] = radial.Subtract(axis.Scale(height)).Divide(radius).AsPoint();
            }
            if (!ring[0].OffsetFrom(default).TryNormalizeDirection(out var radialAxis))
                return null;
            var meridian = new Point3d[stride];
            for (var j = 0; j < stride; j++)
            {
                var relative = source[j].OffsetFrom(center);
                var r = relative.Dot(radialAxis);
                var h = relative.Dot(axis);
                if (r < -roundoff)
                    return null;
                r = Math.Max(0, r);
                meridian[j] = new(r, h, 0);
                for (var i = 0; i < count; i++)
                {
                    var expected = ring[i].OffsetFrom(default).Scale(r).Add(axis.Scale(h));
                    if (source[i * stride + j].OffsetFrom(center).Subtract(expected).Length > roundoff)
                        return null;
                }
            }

            var angular = new BSplineCurve(surface.DegreeU, ring, surface.KnotsU, weightU);
            foreach (var span in SplitAtKnots(angular.Knots, UnitSquare.U))
                if (!HasUnitCircularNet(angular.Extract(span), Math.Min(32 * AngularRoundoff, roundoff / radius)))
                    return null;
            return new(center, axis, angular, new(surface.DegreeV, meridian, surface.KnotsV, weightV), map, active);
        }

        private static bool HasUnitCircularNet(BSplineCurve curve, double roundoff)
        {
            var controls = curve.ControlPoints;
            var weights = curve.Weights;
            var scale = weights.IsEmpty ? 1 : weights.ToArray().Max();
            var w = new Interval[controls.Length];
            var x = new Interval[controls.Length];
            var y = new Interval[controls.Length];
            var z = new Interval[controls.Length];
            var floor = 1d;
            for (var i = 0; i < controls.Length; i++)
            {
                w[i] = weights.IsEmpty ? 1 : (Interval)weights[i] / scale;
                x[i] = w[i] * controls[i].X;
                y[i] = w[i] * controls[i].Y;
                z[i] = w[i] * controls[i].Z;
                floor = Math.Min(floor, w[i].Low);
            }
            var xx = RoundedBernstein.Product(x, x);
            var yy = RoundedBernstein.Product(y, y);
            var zz = RoundedBernstein.Product(z, z);
            var ww = RoundedBernstein.Product(w, w);
            var allowed = (Interval)floor * floor * roundoff;
            for (var i = 0; i < ww.Length; i++)
                if (!((xx[i] + yy[i] + zz[i] - ww[i]).Magnitude <= allowed.Low))
                    return false;
            return true;
        }

        private static BSplineCurve PlaceMeridian(BSplineCurve curve, double scale, double offset)
        {
            var points = curve.ControlPoints.ToArray();
            for (var i = 0; i < points.Length; i++)
                points[i] = new(points[i].X, Math.FusedMultiplyAdd(points[i].Y, scale, offset), 0);
            return new(curve.Degree, points, curve.Knots, curve.Weights);
        }

        private readonly record struct RevolutionChart(Point3d Center, Vector3d Axis, BSplineCurve Angular, BSplineCurve Meridian,
            SplineChartMap Map, Bounds2d Active);
    }
}
