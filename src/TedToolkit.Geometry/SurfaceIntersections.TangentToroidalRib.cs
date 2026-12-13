// Adapts the continuation from the tangent contact in SolidCore's blend/fillet_geom/tangent_end_rib.rs. See NOTICE.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    internal static double InnerTorusTangentOffset(double inner, double minor, double angle)
    {
        var rootInset = Math.Sqrt(minor) * (Math.Sqrt(2) * Math.Sin(angle / 2));
        return rootInset * Math.Sqrt(2 * inner + rootInset * rootInset);
    }

    internal static TorusPlaneIntersectionCurve FitInnerTangentTorusEnd(TorusFaceLabel torus, Bounds2d angles,
        PlanarSurface3d plane, Bounds2d planeDomain, bool atStart, bool innerFirst, double tolerance) =>
        new TorusPlaneSection(torus, angles, plane, planeDomain, tolerance).FitInnerEnd(atStart, innerFirst);

    internal static TorusPlaneIntersection FitInnerTangentTorusEndWithChart(TorusFaceLabel torus, Bounds2d angles,
        PlanarSurface3d plane, Bounds2d planeDomain, bool atStart, double tolerance) =>
        new TorusPlaneSection(torus, angles, plane, planeDomain, tolerance).FitInnerWallFirstEndWithChart(atStart);

    private sealed partial class TorusPlaneSection
    {
        internal TorusPlaneIntersection FitInnerWallFirstEndWithChart(bool atStart) =>
            new(_chart, [FitInnerEnd(atStart, innerFirst: true)], []);

        public TorusPlaneIntersectionCurve FitInnerEnd(bool atStart, bool innerFirst)
        {
            var inner = _major - _minor;
            var corner = atStart ? 0 : _sweep;
            var direction = atStart ? 1 : -1;
            var tubeEnd = Math.PI / 2;
            var change = SweepChange(tubeEnd);
            if (!(inner > 0 && change < _sweep))
                throw new ArithmeticException("The inner tangent section does not fit the available sweep.");

            var cuts = new List<double> { 0, tubeEnd };
            var sweepEnd = corner + direction * change;
            for (var quarter = Math.PI / 2; quarter < _sweep; quarter += Math.PI / 2)
            {
                if (quarter <= Math.Min(corner, sweepEnd) || quarter >= Math.Max(corner, sweepEnd))
                    continue;
                var angle = Math.Abs(quarter - corner);
                var halfSine = Math.Sin(angle / 2);
                var inset = inner * (2 * halfSine * halfSine / Math.Cos(angle));
                cuts.Add(2 * Math.Asin(Math.Sqrt(Math.Clamp(inset / (2 * _minor), 0, 1))));
            }
            cuts.Sort();
            var trace = new TorusSplineTrace();
            for (var i = 0; i + 1 < cuts.Count; i++)
            {
                var span = new ParameterInterval(cuts[i], cuts[i + 1]);
                FitTraceSpan(trace, span, fraction =>
                {
                    var angle = span.Evaluate(fraction);
                    return _chart.ModeledDomain.Clamp(new(
                        SnapTorusParameter(ToParameter(corner + direction * SweepChange(angle), true)),
                        SnapTorusParameter(ToParameter(innerFirst ? angle : tubeEnd - angle, false))));
                });
            }
            CommitTrace(trace);
            return _curves.Single();

            double SweepChange(double angle)
            {
                // Use the factored distance along the tangent plane near contact.
                return Math.Atan2(InnerTorusTangentOffset(inner, _minor, angle), inner);
            }
        }
    }
}
