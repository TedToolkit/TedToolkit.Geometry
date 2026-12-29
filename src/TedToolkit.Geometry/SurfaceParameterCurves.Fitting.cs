// Supplies the managed fallback for SolidCore's Trims contract in solidcore-ops/src/pcurve.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class SurfaceParameterCurves
{
    /// <summary>Fits a UV spline to the spatial edge in its own parameters.</summary>
    /// <param name="surface">The analytic, tensor-product spline, or placed revolution support.</param>
    /// <param name="edge">The spatial curve and its active interval.</param>
    /// <param name="curve">The fitted UV spline in the spatial curve's direction on success.</param>
    /// <param name="tolerance">The finite positive lift tolerance in model units, at most 1000.</param>
    /// <param name="faceDomain">The optional chart rectangle used to select a preimage and bound the fit.</param>
    /// <returns>True when the candidate lifts within tolerance at the checked edge parameters.</returns>
    /// <remarks>Periodic coordinates can extend across the seam. The fit checks both sides of source knot breaks.</remarks>
    /// <exception cref="ArgumentNullException">The surface or spatial curve is null.</exception>
    /// <exception cref="ArgumentException">The edge interval, tolerance, or face rectangle is invalid.</exception>
    /// <exception cref="NotSupportedException">The surface has no supported projection domain.</exception>
    public static bool TryFit(ISurface3d surface, SurfaceBoundaryEdge edge,
        [NotNullWhen(true)] out ICurve2d? curve, double tolerance = 1e-7, Bounds2d? faceDomain = null)
    {
        ArgumentNullException.ThrowIfNull(surface);
        ValidateRecoveryOptions(tolerance, faceDomain);
        ValidateEdgeInterval(edge, evaluateSpatialCurve: true);
        return TryFit(surface, SurfaceBoundaryExtent.ExtentChart.FromSurface(surface), edge, out curve, tolerance, faceDomain);
    }

    private static bool TryFit(ISurface3d surface, SurfaceBoundaryExtent.ExtentChart chart, SurfaceBoundaryEdge edge,
        [NotNullWhen(true)] out ICurve2d? curve, double tolerance, Bounds2d? faceDomain, double shortKnotSpanLimit = 0)
    {
        var range = edge.Interval;
        curve = null;
        if (surface is (PlanarSurface3d or CylinderSurface3d or SphereSurface3d) &&
            edge.Curve is (Circle3d or Ellipse3d or CircularArc3d or EllipticalArc3d) &&
            edge.Curve.ProvesClearOfSurfaceBand(range, surface, tolerance))
            return false;
        // Folded spline shapes have higher-order endpoint data in the analytic chart.
        if (faceDomain is null && edge.Curve is (BSplineCurve or HomogeneousBSplineCurve))
        {
            IBrepFaceLabel? radial = surface switch
            {
                CylinderSurface3d cylinder => new CylinderFaceLabel(cylinder.Frame, cylinder.Radius),
                ConeSurface3d cone => new ConeFaceLabel(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians),
                _ => null,
            };
            if (radial is not null && TryRecoverFoldedEdge(radial, surface, edge, out var folded, form: null, tolerance))
            {
                curve = folded;
                return true;
            }
        }
        if (surface is BSplineSurface spline && chart.Period(0) == 0 && chart.Period(1) == 0 &&
            edge.Curve.DomainStart <= range.Min && range.Max <= edge.Curve.DomainEnd)
        {
            if (TryRecoverBoundaryPace(spline, edge, tolerance, faceDomain, out curve) ||
                TryFitByDrop(spline, chart, edge, tolerance, faceDomain, out curve, shortKnotSpanLimit))
                return true;
        }
        try
        {
            var result = new ProjectedUvFit(surface, chart, edge, tolerance, faceDomain).Fit();
            if (result is null || !Lifts(surface, chart, edge.Curve, result, range, tolerance))
                return false;
            curve = result;
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static bool TryRecoverBoundaryPace(BSplineSurface surface, SurfaceBoundaryEdge edge, double tolerance,
        Bounds2d? faceDomain, [NotNullWhen(true)] out ICurve2d? curve)
    {
        curve = null;
        var domain = surface.ActiveSurfaceBounds;
        if (edge.Curve is not BSplineCurve spline || !spline.Weights.IsEmpty ||
            faceDomain is { } bounds && bounds != domain)
            return false;

        var first = spline.Evaluate(edge.Interval.Min);
        var last = spline.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
        var low = surface.Evaluate(domain.Min.X, domain.Min.Y);
        var high = surface.Evaluate(domain.Max.X, domain.Max.Y);
        var lowU = surface.Evaluate(domain.Min.X, domain.Max.Y);
        var lowV = surface.Evaluate(domain.Max.X, domain.Min.Y);
        (SurfaceBoundarySides Side, Point3d Start, Point3d End)[] sides =
        [
            (SurfaceBoundarySides.MinimumU, low, lowU),
            (SurfaceBoundarySides.MinimumV, low, lowV),
            (SurfaceBoundarySides.MaximumU, lowV, high),
            (SurfaceBoundarySides.MaximumV, lowU, high),
        ];
        foreach (var (side, start, end) in sides)
        {
            var forward = first.OffsetFrom(start).Length <= tolerance && last.OffsetFrom(end).Length <= tolerance;
            var backward = first.OffsetFrom(end).Length <= tolerance && last.OffsetFrom(start).Length <= tolerance;
            if ((forward || backward) &&
                TryCertifyBoundaryParameterCurve(surface, side, spline, edge.Interval, tolerance, out var proven, !forward))
            {
                curve = proven.Parameters;
                return true;
            }
        }
        return false;
    }

    private static bool TryFitByDrop(BSplineSurface surface, SurfaceBoundaryExtent.ExtentChart chart,
        SurfaceBoundaryEdge edge, double tolerance, Bounds2d? faceDomain, [NotNullWhen(true)] out ICurve2d? curve,
        double shortKnotSpanLimit)
    {
        curve = null;
        var fitTolerance = tolerance / 4;
        if (!(fitTolerance > 0))
            return false;
        if (faceDomain is { } box && !(box.Width > 0 && box.Height > 0 &&
            box.Min.X >= surface.DomainU.Start && box.Max.X <= surface.DomainU.End &&
            box.Min.Y >= surface.DomainV.Start && box.Max.Y <= surface.DomainV.End))
            return false;
        try
        {
            // Leave room for both the fit deviation and the distance of the original edge from the surface.
            foreach (var drop in surface.DropCurve(edge.Curve, SurfaceCurveDropBranchSelection.Closest, fitTolerance,
                edge.Interval, faceDomain, keepDistant: false, CancellationToken.None, shortKnotSpanLimit))
            {
                var source = drop.Trace.ParameterCurve;
                if (source.ControlPoints.Length > MaximumTrimControls || !source.Weights.IsEmpty ||
                    (faceDomain is { } bounds && !FitsRectangle(source, bounds)))
                    continue;
                var controls = source.ControlPoints.ToArray().Select(p => new Point2d(p.X, p.Y)).ToArray();
                var candidate = new BSplineCurve2d(source.Degree, controls, source.Knots);
                if (shortKnotSpanLimit > tolerance && drop.MaximumSampledDeviation > tolerance)
                {
                    // STEP raise_edges records twice the whole-interval bound. Do not
                    // rely on its station fallback for a local excursion this short.
                    if (!edge.Curve.TryBoundStepLiftGap(source, surface, out _, edge.Interval, .01 * tolerance, .5 * tolerance,
                            shortKnotSpanLimit))
                        continue;
                }
                else if (!Lifts(surface, chart, edge.Curve, candidate, edge.Interval, tolerance))
                    continue;
                curve = candidate;
                return true;
            }
        }
        catch (ArithmeticException)
        {
            // An orthogonal trace can fail near a chart boundary. The continuation fit also tries that boundary.
        }
        return false;

        static bool FitsRectangle(BSplineCurve source, Bounds2d bounds)
        {
            foreach (var control in source.ControlPoints)
                if (!bounds.Contains(new(control.X, control.Y)))
                    return false;
            return true;
        }
    }

    private sealed class ProjectedUvFit
    {
        private readonly ISurface3d _surface;
        private readonly SurfaceBoundaryExtent.ExtentChart _chart;
        private readonly SurfaceBoundaryEdge _edge;
        private readonly double _tolerance;
        private readonly Point2d? _seed;
        private readonly ParameterInterval? _u;
        private readonly ParameterInterval? _v;
        private readonly List<Point2d> _controls = [];
        private readonly List<double> _knots = [];

        public ProjectedUvFit(ISurface3d surface, SurfaceBoundaryExtent.ExtentChart chart, SurfaceBoundaryEdge edge,
            double tolerance, Bounds2d? faceDomain)
        {
            _surface = surface;
            _chart = chart;
            _edge = edge;
            _tolerance = tolerance;
            var natural = chart.NaturalBounds;
            _u = BoundedAxis(natural.U, faceDomain?.U, chart.Period(0));
            _v = BoundedAxis(natural.V, faceDomain?.V, chart.Period(1));
            _seed = faceDomain is { } box ? new(box.U.Evaluate(.5), box.V.Evaluate(.5)) : null;
        }

        public BSplineCurve2d? Fit()
        {
            if ((_u is { } u && u.Min > u.Max) || (_v is { } v && v.Min > v.Max))
                return null;
            var cuts = FitStops();
            if (cuts.Length > (MaximumTrimControls - 1) / 3 + 1 ||
                !TrySample(cuts[0], SplineKnotSide.Right, _seed, out var start))
                return null;
            // A point just inside the span supplies the free coordinate at a pole.
            if (start.Slope is null)
                start = AlignPole(start, double.Lerp(start.T, cuts[1], 1d / 1024), start.Uv);
            _controls.Add(start.Uv);
            _knots.AddRange([start.T, start.T, start.T, start.T]);
            for (var k = 1; k < cuts.Length; k++)
            {
                var t = cuts[k];
                if (!TrySample(t, SplineKnotSide.Left, start.Uv, out var end))
                    return null;
                if (end.Slope is null)
                    end = AlignPole(end, double.Lerp(end.T, start.T, 1d / 1024), start.Uv);
                if (!Append(start, end, 0))
                    return null;
                if (k + 1 < cuts.Length)
                {
                    if (!TrySample(t, SplineKnotSide.Right, end.Uv, out var restart) ||
                        !Accepts(restart.Point, end.Uv))
                        return null;
                    start = restart with { Uv = end.Uv };
                }
            }
            _knots.Add(cuts[^1]);
            return new(3, _controls.ToArray(), _knots.ToArray());
        }

        private double[] FitStops()
        {
            var range = _edge.Interval;
            var stops = new SortedSet<double> { range.Min, range.Max };
            ReadOnlySpan<double> knots = _edge.Curve switch
            {
                BSplineCurve spline => spline.Knots,
                HomogeneousBSplineCurve homogeneous => homogeneous.Knots,
                _ => [],
            };
            foreach (var parameter in knots)
                Add(parameter);
            if (_edge.Curve is Polyline3d polyline)
                for (var i = (int)Math.Floor(range.Min) + 1; i < polyline.Points.Length && i < range.Max; i++)
                    Add(i);
            for (var i = 1; i < 16; i++)
            {
                var parameter = range.Evaluate(i / 16d);
                var slack = 1e-12 * range.Length;
                if (stops.GetViewBetween(parameter - slack, parameter + slack).Count == 0)
                    Add(parameter);
            }
            return [.. stops];

            void Add(double parameter)
            {
                if (parameter > range.Min && parameter < range.Max)
                    stops.Add(parameter);
            }
        }

        private bool Append(FitSample a, FitSample b, int depth)
        {
            if (_controls.Count + 3 > MaximumTrimControls)
                return false;
            var h = b.T - a.T;
            var first = a.Slope is { } da ? Clamp(a.Uv.Along(da, h / 3)) : Mix(a.Uv, b.Uv, 1d / 3);
            var second = b.Slope is { } db ? Clamp(b.Uv.Along(db, -h / 3)) : Mix(a.Uv, b.Uv, 2d / 3);
            if (IsFinite(first) && IsFinite(second) && Fits(a, first, second, b))
            {
                _controls.AddRange([first, second, b.Uv]);
                _knots.AddRange([b.T, b.T, b.T]);
                return true;
            }
            var t = a.T + h / 2;
            if (depth >= 24 || t == a.T || t == b.T ||
                !TrySample(t, SplineKnotSide.Right, Mix(a.Uv, b.Uv, .5), out var middle))
                return false;
            return Append(a, middle, depth + 1) && Append(middle, b, depth + 1);
        }

        private bool Fits(FitSample a, Point2d first, Point2d second, FitSample b)
        {
            if (ExcessiveTurn(a.Uv.X, first.X, second.X, b.Uv.X, _chart.Period(0)) ||
                ExcessiveTurn(a.Uv.Y, first.Y, second.Y, b.Uv.Y, _chart.Period(1)))
                return false;
            for (var i = 1; i < 8; i++)
            {
                var f = i / 8d;
                var left = Mix(a.Uv, first, f);
                var middle = Mix(first, second, f);
                var right = Mix(second, b.Uv, f);
                var uv = Mix(Mix(left, middle, f), Mix(middle, right, f), f);
                if (!Accepts(_edge.Curve.Evaluate(a.T + (b.T - a.T) * f), uv))
                    return false;
            }
            return true;
        }

        private bool TrySample(double t, SplineKnotSide side, Point2d? hint, out FitSample sample)
        {
            sample = default;
            var jet = _edge.Curve.EvaluateJet(t, side);
            if (!_chart.TryProject(jet.Position, hint, out var raw, _tolerance, preferHint: true))
                return false;
            var uv = Clamp(raw);
            if (!Accepts(jet.Position, uv))
                return false;
            var wrapped = _chart.WrapForEvaluation(uv);
            var (_, du, dv) = _surface.EvaluateWithDerivatives(wrapped.X, wrapped.Y);
            var slope = Math.Min(du.Length, dv.Length) > _tolerance / 4
                ? SolveUvRate(du, dv, jet.FirstDerivative) : null;
            if (slope is { } derivative)
            {
                if (raw.X != uv.X)
                    derivative = derivative with { X = 0 };
                if (raw.Y != uv.Y)
                    derivative = derivative with { Y = 0 };
                slope = derivative;
            }
            sample = new(t, uv, slope, jet.Position);
            return true;
        }

        private FitSample AlignPole(FitSample point, double inside, Point2d seed)
        {
            var free = _chart.PoleAt(point.Uv, _tolerance / 4);
            if (free == SurfaceSingularDirections.None)
                return point;
            var near = TrySample(inside, SplineKnotSide.Right, seed, out var regular) ? regular.Uv : seed;
            var aligned = Clamp(new((free & SurfaceSingularDirections.U) != 0 ? near.X : point.Uv.X,
                (free & SurfaceSingularDirections.V) != 0 ? near.Y : point.Uv.Y));
            return Accepts(point.Point, aligned) ? point with { Uv = aligned } : point;
        }

        private bool Accepts(Point3d source, Point2d uv)
        {
            if (!source.IsFinite || !IsFinite(uv))
                return false;
            var q = _chart.WrapForEvaluation(uv);
            return _surface.Evaluate(q.X, q.Y).OffsetFrom(source).Length <= _tolerance;
        }

        private Point2d Clamp(Point2d uv) => new(_u?.Clamp(uv.X) ?? uv.X, _v?.Clamp(uv.Y) ?? uv.Y);

        private static ParameterInterval? BoundedAxis(ParameterInterval? natural, ParameterInterval? face, double period)
        {
            if (period > 0)
                return face is { } partial && partial.Length < period * (1 - 1e-9) ? partial : null;
            if (natural is not { } support)
                return face;
            if (face is not { } window)
                return support;
            return support.TryIntersect(window, out var overlap) ? overlap : ParameterInterval.Empty;
        }

        private static bool ExcessiveTurn(double a, double b, double c, double d, double period) =>
            period > 0 && Math.Max(Math.Max(a, b), Math.Max(c, d)) - Math.Min(Math.Min(a, b), Math.Min(c, d)) > period / 4;

        private static Point2d Mix(Point2d a, Point2d b, double t) => new(double.Lerp(a.X, b.X, t), double.Lerp(a.Y, b.Y, t));
    }

    private static Vector2d? SolveUvRate(Vector3d du, Vector3d dv, Vector3d spatial)
    {
        if (!du.TryNormalizeDirection(out var u) || !dv.TryNormalizeDirection(out var v))
            return null;
        var cosine = u.Dot(v);
        var determinant = u.Cross(v).LengthSquared;
        if (!(determinant > 1e-18))
            return null;
        var a = spatial.Dot(u);
        var b = spatial.Dot(v);
        var x = (a - cosine * b) / determinant / du.Length;
        var y = (b - cosine * a) / determinant / dv.Length;
        return double.IsFinite(x) && double.IsFinite(y) ? new(x, y) : null;
    }

    private readonly record struct FitSample(double T, Point2d Uv, Vector2d? Slope, Point3d Point);
}
