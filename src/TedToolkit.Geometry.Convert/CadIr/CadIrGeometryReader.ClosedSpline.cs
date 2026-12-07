using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryReader
{
    private sealed partial class RegionAssembly
    {
        private static LinearExtrusionSurfaceRecord AlignSweepDirectrix(LinearExtrusionSurfaceRecord sweep, double start)
        {
            var profile = (BSplineCurve)CurveConverter.ToKernel(sweep.Profile);
            return sweep with { Profile = BrepConverter.WriteCurve(profile.MoveSeam(start)) };
        }

        private static BSplineSurface AlignSplineBoundary(BSplineSurface spline, IReadOnlyList<SurfaceBoundaryEdge>[] loops, double tolerance)
        {
            var (closedU, closedV) = SplineClosure.GetClosedAxes(spline);
            if (closedU)
                spline = AlignClosedU(spline, loops, tolerance);
            return closedV ? AlignClosedU(spline.SwapUV(), loops, tolerance).SwapUV() : spline;
        }

        private static BSplineSurface AlignClosedU(BSplineSurface spline, IReadOnlyList<SurfaceBoundaryEdge>[] loops, double tolerance)
        {
            var support = new PeriodicSplineSurface3d(spline);
            var projector = new SurfaceProjector(support);
            var poles = StepGeometryReader.ReadSplineChartPoles(spline, support);
            var domain = support.DomainU;
            var occupied = new ParameterInterval[loops.Length];
            for (var i = 0; i < loops.Length; i++)
                if (!StepGeometryReader.TryTraceSplineChart(loops[i], projector, domain.Length, poles, tolerance,
                    out occupied[i], out var winds) || winds)
                    return spline;

            var slack = 1e-9 * domain.Length;
            if (!occupied.Any(span => span.Min < domain.Min - slack || span.Max > domain.Max + slack))
                return spline;
            var seam = StepGeometryReader.FindSplineSeamGap(occupied, domain);
            return seam is double start ? spline.MoveClosedUSeam(start) ?? spline : spline;
        }
    }
}
