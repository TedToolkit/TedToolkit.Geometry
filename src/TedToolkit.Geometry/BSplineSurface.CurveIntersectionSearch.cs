namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal static bool TryBoundLineToleranceTrace(Line3d line, CurveOnSurface trace, double tolerance,
        CancellationToken cancellationToken, out double gap)
    {
        gap = default;
        var guide = trace.ParameterCurve;
        // The guide hull must stay in the trace's own rectangle so its lift and the
        // certification use the same chart, including after a rounded UV extraction.
        if (guide.Degree != 1 || !guide.Weights.IsEmpty || guide.ControlPoints.Length != 2 ||
            !trace.SurfaceDomain.Contains(new(guide.ControlPoints[0].X, guide.ControlPoints[0].Y)) ||
            !trace.SurfaceDomain.Contains(new(guide.ControlPoints[1].X, guide.ControlPoints[1].Y)))
            return false;
        var interval = new ParameterInterval(trace.DomainStart, trace.DomainEnd);
        var start = line.Evaluate(interval.Min);
        var end = line.Evaluate(interval.Max);
        if (!(interval.Length > 0 && double.IsFinite(interval.Length) && start.IsFinite && end.IsFinite))
            return false;
        var heldLine = BSplineCurve.FromControlNet(1, [start, end], [interval.Min, interval.Min, interval.Max, interval.Max]);

        // Both held and analytic spatial lines are affine, so the endpoint discrepancy
        // bounds their entire difference. Debit the public line evaluator's two operations too.
        var stationScale = Math.Max(Math.Abs(interval.Min), Math.Abs(interval.Max));
        var lineScale = (RoundedInterval)line.Origin.MaximumMagnitude + (RoundedInterval)line.Direction.MaximumMagnitude * stationScale;
        var roundoff = lineScale * (2 * CertifiedGeometry.Gamma(2)) + 8 * double.Epsilon;
        var lineGap = ((RoundedInterval)BoundHeldLineGap(line, heldLine) + roundoff).High;
        var available = ((RoundedInterval)tolerance - lineGap).Low;
        if (!(available > 0) || !heldLine.TryBoundLiftGap(guide, trace.Surface, out var liftGap, interval,
            resolution: available / 16, sufficientBound: available, cancellationToken: cancellationToken))
            return false;
        gap = ((RoundedInterval)liftGap + lineGap).High;
        return gap <= tolerance;
    }

    private static double BoundHeldLineGap(Line3d line, BSplineCurve heldLine)
    {
        var origin = new RoundedVector3d(line.Origin);
        var direction = new RoundedVector3d(line.Direction);
        var from = (origin + direction * heldLine.DomainStart - new RoundedVector3d(heldLine.ControlPoints[0])).ScaledLength();
        var to = (origin + direction * heldLine.DomainEnd - new RoundedVector3d(heldLine.ControlPoints[^1])).ScaledLength();
        return Math.Max(from.High, to.High);
    }

    private sealed class CurveSurfaceSearch(BSplineSurface surface, ICurve3d original, BSplineCurve curve,
        ParameterInterval range, Bounds2d bounds, double tolerance, bool includePoints, CancellationToken cancellationToken,
        bool includeToleranceContactRanges)
    {
        private const int MaximumNodes = 200_000;
        private const int MaximumDepth = 57;
        private static readonly ParameterDomain UnitCube = new([new(0, 1), new(0, 1), new(0, 1)]);
        private static readonly LocalSystemOptions SolveOptions = new()
        {
            DesiredAccuracy = 4e-16,
            MaximumIterations = 48,
            BoundaryPolicy = LocalSystemBoundaryPolicy.Ignore,
            StepCuttingEnabled = true,
        };

        private readonly List<CurveSurfacePointIntersection> _points = [];
        private readonly List<CurveSurfaceOverlap> _overlaps = [];
        private int _nodes;
        private double _precision;

        public CurveSurfaceIntersectionResult Run()
        {
            var surfaceBox = surface.GetControlNetBounds();
            var worldScale = Math.Max(surfaceBox.Size.Length, 1);
            if (!double.IsFinite(worldScale))
                throw new ArithmeticException("The surface extent exceeds the finite intersection scale.");
            _precision = Math.Max(32 * (double.BitIncrement(1d) - 1) * Math.Max(1, surfaceBox.MaximumMagnitude),
                1e-14 * worldScale);
            if (original is Line3d line && ProvesLineClear(line))
                return Finish();

            // The original net may have more knot cells than the recursive intersection
            // budget. Prove that the line cannot meet a cell using its untouched local
            // control hull before extracting a solver patch or charging the search budget.
            var screened = ReadLargeLineCells(surfaceBox);
            if (screened is { Length: 0 })
                return Finish();
            if (TryAppendOverlap(range, surfaceBox, screened))
                return Finish();

            SurfacePiece[]? patches = null;
            foreach (var interval in CurveSpans())
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (interval != range && TryAppendOverlap(interval, surfaceBox, screened))
                    continue;
                if (!includePoints)
                    continue;
                var piece = new CurvePiece(curve.Extract(interval));
                foreach (var patch in patches ??= SurfacePatches(screened).ToArray())
                    Intersect(piece, patch);
            }
            return Finish();
        }

        private bool ProvesLineClear(Line3d line)
        {
            if (!line.Origin.IsFinite || !line.Direction.IsFinite || line.Direction == default)
                return false;

            // The ordinary solver uses a spline through the two rounded endpoints. Enclose
            // its difference from the analytic line before using the strip to reject contacts.
            var clearance = ((RoundedInterval)Math.Max(tolerance, 32 * _precision) + BoundHeldLineGap(line, curve)).High;
            if (!(clearance > 0 && double.IsFinite(clearance)))
                return false;

            // A point within the tolerance of a segment endpoint can project just beyond that endpoint.
            var stationPad = ((RoundedInterval)clearance / line.Direction.MaximumMagnitude).High;
            var feet = new ParameterInterval(Math.BitDecrement(range.Min - stationPad), Math.BitIncrement(range.Max + stationPad));
            return feet.Length > 0 && double.IsFinite(feet.Length) &&
                surface.EncloseLineContactBand(line, bounds, feet, clearance, boxBudget: 24, cancellationToken: cancellationToken).IsExcluded;
        }

        private CurveSurfaceIntersectionResult Finish()
        {
            var points = _points.Where(hit => !_overlaps.Any(overlap => CoversContact(overlap, hit)))
                .OrderBy(hit => hit.CurveParameter).ThenBy(hit => hit.SurfaceParameters.X)
                .ThenBy(hit => hit.SurfaceParameters.Y).ToArray();
            var overlaps = _overlaps.OrderBy(hit => hit.CurveParameters.Min).ToArray();
            return includeToleranceContactRanges && overlaps.Length == 0 && points.Length == 2 &&
                TryGetContactLine(points[0].CurveParameter, points[1].CurveParameter, out var line) &&
                TryReadToleranceContactRange(line, points[0], points[1], out var contact)
                ? new(points, overlaps, [contact]) : new(points, overlaps);
        }

        private bool TryGetContactLine(double start, double end, out Line3d line)
        {
            switch (original)
            {
                case Line3d source:
                    line = source;
                    return true;
                case LineSegment3d segment when start > 0 && end < 1:
                    // The segment stores its literal endpoints. Its interior uses this affine evaluator.
                    line = new(segment.Start, segment.End.OffsetFrom(segment.Start));
                    return true;
                default:
                    line = default;
                    return false;
            }
        }

        private bool TryReadToleranceContactRange(Line3d line, CurveSurfacePointIntersection first,
            CurveSurfacePointIntersection last, out CurveSurfaceToleranceContactRange contact)
        {
            contact = default;
            var from = first.SurfaceParameters;
            var to = last.SurfaceParameters;
            var rootGap = Math.Min(8 * _precision, tolerance);
            if (!(first.CurveParameter < last.CurveParameter && first.Distance <= rootGap && last.Distance <= rootGap) ||
                from == to || !InsideSmoothChart(from) || !InsideSmoothChart(to) || !line.Direction.TryNormalizeDirection(out var direction))
                return false;

            try
            {
                var interval = new ParameterInterval(first.CurveParameter, last.CurveParameter);
                var firstCrossing = Crossing(first, direction);
                var lastCrossing = Crossing(last, direction);
                const double transverse = 1e-5;
                if (!(firstCrossing > transverse && lastCrossing < -transverse ||
                    firstCrossing < -transverse && lastCrossing > transverse))
                    return false;

                // p8.rs consolidates nearby line crossings with a midpoint contact. Here the
                // affine UV chord stays in the query rectangle and needs a whole-interval lift bound.
                var guide = BSplineCurve.FromControlNet(1, [new(from.X, from.Y, 0), new(to.X, to.Y, 0)],
                    [interval.Min, interval.Min, interval.Max, interval.Max]);
                var trace = new CurveOnSurface(surface, guide, bounds);
                var middle = interval.Evaluate(.5);
                if (!(line.Evaluate(middle).OffsetFrom(trace.Evaluate(middle)).Length <= tolerance))
                    return false;

                if (!TryBoundLineToleranceTrace(line, trace, tolerance, cancellationToken, out var gap))
                    return false;
                contact = new(line, trace, gap);
                return true;
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                return false;
            }

            bool InsideSmoothChart(Point2d uv) => uv.X > bounds.Min.X && uv.X < bounds.Max.X &&
                uv.Y > bounds.Min.Y && uv.Y < bounds.Max.Y &&
                !NearDerivativeBreak(surface.KnotsU, surface.DegreeU, uv.X, bounds.Width) &&
                !NearDerivativeBreak(surface.KnotsV, surface.DegreeV, uv.Y, bounds.Height);

            static bool NearDerivativeBreak(ReadOnlySpan<double> knots, int degree, double coordinate, double chartLength)
            {
                // Use the same UV window as point deduplication. Outward rounding also
                // covers adjacent representable values when chart coordinates are large.
                var pad = 1e-8 * chartLength;
                var neighborhood = new RoundedInterval(Math.Max(knots[degree], Math.BitDecrement(coordinate - pad)),
                    Math.Min(knots[^(degree + 1)], Math.BitIncrement(coordinate + pad)));
                return SurfaceCertification.CrossesFirstDerivativeBreak(knots, degree, neighborhood);
            }

            double Crossing(CurveSurfacePointIntersection point, Vector3d unitLine)
            {
                var (u, v) = point.SurfaceParameters;
                var (_, derivativeU, derivativeV) = surface.EvaluateWithDerivatives(u, v, point.SurfaceUSide, point.SurfaceVSide);
                return derivativeU.TryNormalizeDirection(out var unitU) && derivativeV.TryNormalizeDirection(out var unitV) &&
                    unitU.Cross(unitV).TryNormalizeDirection(out var normal) ? normal.Dot(unitLine) : 0;
            }
        }

        private bool CoversContact(CurveSurfaceOverlap overlap, CurveSurfacePointIntersection hit)
        {
            var interval = overlap.CurveParameters;
            if (!interval.Contains(hit.CurveParameter, 1e-10 * range.Length))
                return false;
            var t = interval.Clamp(hit.CurveParameter);
            var uv = overlap.Trace.EvaluateUv(t, hit.CurveSide);
            return Math.Abs(uv.X - hit.SurfaceParameters.X) <= 1e-8 * bounds.Width &&
                Math.Abs(uv.Y - hit.SurfaceParameters.Y) <= 1e-8 * bounds.Height &&
                overlap.SourceCurve.Evaluate(t, t == interval.Max ? SplineKnotSide.Left : SplineKnotSide.Right)
                    .OffsetFrom(hit.CurvePoint).Length <= 32 * _precision;
        }

        private ParameterInterval[] CurveSpans()
        {
            var active = surface.ValidateActiveDomain(null, nameof(bounds));
            var spatial = BoundsOf(curve.Extract(range).ControlPoints);
            var sites = new SortedSet<double>(Spans(curve.Knots, range).Select(span => span.Min)) { range.Max };
            BSplineCurve[] boundary =
            [
                surface.CreateIsoCurveAtU(active.Min.X), surface.CreateIsoCurveAtU(active.Max.X),
                surface.CreateIsoCurveAtV(active.Min.Y), surface.CreateIsoCurveAtV(active.Max.Y),
            ];
            foreach (var edge in boundary)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!BoxesMeet(spatial, BoundsOf(edge.ControlPoints), _precision))
                    continue;
                var hits = curve.IntersectCurve(edge, _precision, range);
                foreach (var point in hits.Points)
                    Add(point.FirstParameter);
                foreach (var overlap in hits.LinearOverlaps.Concat(hits.CurvedOverlaps))
                {
                    Add(overlap.FirstParameters.Min);
                    Add(overlap.FirstParameters.Max);
                }
            }
            var values = sites.ToArray();
            var spans = new ParameterInterval[values.Length - 1];
            for (var i = 0; i < spans.Length; i++)
                spans[i] = new(values[i], values[i + 1]);
            return spans;

            void Add(double parameter)
            {
                var resolution = 32 * (double.BitIncrement(1d) - 1) * Math.Max(range.Length, Math.Abs(parameter));
                if (parameter > range.Min && parameter < range.Max &&
                    !sites.GetViewBetween(parameter - resolution, parameter + resolution).Any())
                    sites.Add(parameter);
            }
        }

        private readonly record struct LineCandidateCell(Bounds2d Domain, int SpanU, int SpanV, Bounds3d Hull);

        private LineCandidateCell[]? ReadLargeLineCells(Bounds3d surfaceBox)
        {
            // Keep the existing path for ordinary nets and non-affine curves.
            if (!(range.Length > 0) || surface.ControlPoints.Length <= 16384 || original is not (Line3d or LineSegment3d))
                return null;
            var held = curve.Extract(range);
            if (held.Degree != 1 || held.ControlPoints.Length != 2 || !held.Weights.IsEmpty)
                return null;
            var a = held.ControlPoints[0];
            var b = held.ControlPoints[1];
            if (!a.IsFinite || !b.IsFinite)
                return null;
            var support = original is Line3d line ? line : original is LineSegment3d segment
                ? new Line3d(segment.Start, segment.End.OffsetFrom(segment.Start)) : default;
            var clearance = ((RoundedInterval)Math.Max(tolerance, 32 * _precision) + BoundHeldLineGap(support, held)).High;
            if (!(clearance >= 0 && double.IsFinite(clearance)) ||
                !surfaceBox.Min.IsFinite || !surfaceBox.Max.IsFinite)
                return null;
            var u = ReadSpans(surface.KnotsU, surface.DegreeU, bounds.U);
            var v = ReadSpans(surface.KnotsV, surface.DegreeV, bounds.V);
            var points = surface.ControlPoints;
            var countV = surface.ControlPointCountV;
            var candidates = new List<LineCandidateCell>();
            foreach (var alongU in u)
            {
                cancellationToken.ThrowIfCancellationRequested();
                foreach (var alongV in v)
                {
                    var box = Bounds3d.Empty;
                    var startU = alongU.Span - surface.DegreeU;
                    var startV = alongV.Span - surface.DegreeV;
                    for (var i = 0; i <= surface.DegreeU; i++)
                    for (var j = 0; j <= surface.DegreeV; j++)
                        box = box.Include(points[(startU + i) * countV + startV + j]);
                    if (SegmentCanMeetBox(a, b, box, clearance))
                        candidates.Add(new(new(alongU.Interval, alongV.Interval), alongU.Span, alongV.Span, box));
                }
            }
            return candidates.ToArray();
        }

        private static bool SegmentCanMeetBox(Point3d start, Point3d finish, Bounds3d hull, double clearance)
        {
            if (!hull.IsValid)
                return true;
            var lower = 0d;
            var upper = 1d;
            return Clip(hull.X, start.X, finish.X) && Clip(hull.Y, start.Y, finish.Y) && Clip(hull.Z, start.Z, finish.Z);

            bool Clip(ParameterInterval axis, double a, double b)
            {
                var displacement = (RoundedInterval)b - a;
                var extent = new RoundedInterval(
                    ((RoundedInterval)axis.Min - clearance - a).Low,
                    ((RoundedInterval)axis.Max + clearance - a).High);
                if (displacement.Low <= 0 && displacement.High >= 0)
                    return a != b || extent.Low <= 0 && extent.High >= 0;
                var parameter = extent / displacement;
                if (!parameter.IsFinite)
                    return true;
                lower = Math.Max(lower, parameter.Low);
                upper = Math.Min(upper, parameter.High);
                return lower <= upper;
            }
        }

        private IEnumerable<SurfacePiece> SurfacePatches(LineCandidateCell[]? screened)
        {
            if (screened is not null)
            {
                foreach (var cell in screened)
                    yield return new(ReadLocalPatch(cell));
                yield break;
            }
            var u = Spans(surface.KnotsU, bounds.U);
            var v = Spans(surface.KnotsV, bounds.V);
            foreach (var alongU in u)
                foreach (var alongV in v)
                    yield return new(surface.Extract(new Bounds2d(alongU, alongV)));
        }

        private BSplineSurface ReadLocalPatch(LineCandidateCell cell)
        {
            var width = surface.DegreeU + 1;
            var height = surface.DegreeV + 1;
            var startU = cell.SpanU - surface.DegreeU;
            var startV = cell.SpanV - surface.DegreeV;
            var controls = new Point3d[width * height];
            var weights = surface.Weights.IsEmpty ? [] : new double[controls.Length];
            for (var i = 0; i < width; i++)
            {
                var offset = (startU + i) * surface.ControlPointCountV + startV;
                surface.ControlPoints.Slice(offset, height).CopyTo(controls.AsSpan(i * height));
                if (weights.Length != 0)
                    surface.Weights.Slice(offset, height).CopyTo(weights.AsSpan(i * height));
            }
            // A single span depends only on its p+1 local rows and columns with the
            // original surrounding knots. Clamp that local net, not the entire source.
            var local = FromControlNet(surface.DegreeU, surface.DegreeV, controls,
                surface.KnotsU.Slice(startU, 2 * width), surface.KnotsV.Slice(startV, 2 * height), weights);
            return local.Extract(cell.Domain);
        }

        private static ParameterInterval[] Spans(ReadOnlySpan<double> knots, ParameterInterval interval)
        {
            var result = new List<ParameterInterval>();
            var min = interval.Min;
            foreach (var knot in knots)
            {
                if (knot <= min || knot >= interval.Max)
                    continue;
                result.Add(new(min, knot));
                min = knot;
            }
            result.Add(new(min, interval.Max));
            return result.ToArray();
        }

        private bool TryAppendOverlap(ParameterInterval span, Bounds3d surfaceBox, LineCandidateCell[]? screened)
        {
            // Screen a branch over the whole active surface before clipping its UV trace to the query rectangle.
            var active = surface.ValidateActiveDomain(null, nameof(bounds));
            Point2d? previous = null;
            var coincidence = 32 * _precision;
            if (screened is not null)
            {
                // Reject an overlap from a sample proved outside every candidate hull before
                // invoking an expensive global surface drop at an earlier sample. The cell
                // list covers the whole active chart only when the query has that domain.
                foreach (var fraction in new[] { 0d, .25, .5, .75, 1 })
                {
                    var point = curve.Evaluate(span.Evaluate(fraction), fraction == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
                    if (!SegmentCanMeetBox(point, point, surfaceBox, coincidence) ||
                        bounds == active && !screened.Any(cell => SegmentCanMeetBox(point, point, cell.Hull, coincidence)))
                        return false;
                }
            }
            foreach (var fraction in new[] { 0d, .25, .5, .75, 1 })
            {
                cancellationToken.ThrowIfCancellationRequested();
                var t = span.Evaluate(fraction);
                var point = curve.Evaluate(t, fraction == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
                SurfacePointDrop drop;
                if (previous is not { } seed ||
                    !surface.TryDropPointFromSeed(point, active, seed, out drop) || drop.Distance > coincidence)
                {
                    if (!surface.TryDropPoint(point, out drop, active, SurfacePointDropMode.OnSurface, coincidence))
                        return false;
                }
                if (drop.Distance > coincidence)
                    return false;
                previous = drop.Parameters;
            }

            var fitTolerance = Math.Max(coincidence, tolerance / 1024);
            SurfaceCurveDrop[] candidates;
            try
            {
                candidates = surface.DropCurve(curve, SurfaceCurveDropBranchSelection.AllClosest, fitTolerance,
                    span, active, keepDistant: false, cancellationToken);
            }
            catch (ArithmeticException)
            {
                // Failed projection fitting leaves the span for the isolated-contact search.
                return false;
            }
            var traced = false;
            foreach (var candidate in candidates)
            {
                if (candidate.MaximumSampledDistance > coincidence || !FitsCurve(candidate.Trace, span, fitTolerance))
                    continue;
                surface.AppendUvContacts(original, candidate.Trace.ParameterCurve, bounds, fitTolerance,
                    includePoints ? _points : null, _overlaps);
                traced = true;
            }
            return traced;
        }

        private bool FitsCurve(CurveOnSurface trace, ParameterInterval span, double limit)
        {
            for (var i = 0; i <= 32; i++)
            {
                var t = span.Evaluate(i / 32d);
                var side = i == 32 ? SplineKnotSide.Left : SplineKnotSide.Right;
                if (trace.Evaluate(t, side).OffsetFrom(curve.Evaluate(t, side)).Length > limit)
                    return false;
            }
            return true;
        }

        private void Intersect(CurvePiece first, SurfacePiece second)
        {
            var pending = new Stack<(CurvePiece Curve, SurfacePiece Surface, int Depth)>();
            pending.Push((first, second, 0));
            var limit = Math.Max(16 * _precision, 2e-5 * Math.Max(first.Bounds.MaximumLength, second.Bounds.MaximumLength));
            while (pending.TryPop(out var cell))
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (++_nodes > MaximumNodes)
                    throw new ArithmeticException("Curve/surface subdivision did not isolate a finite set of contacts.");
                var a = cell.Curve;
                var b = cell.Surface;
                var exact = BoxesMeet(a.Bounds, b.Bounds, _precision);
                if (!exact && !BoxesMeet(a.Bounds, b.Bounds, tolerance))
                    continue;
                var size = Math.Max(a.Bounds.MaximumLength, Math.Max(b.UExtent, b.VExtent));
                if (size <= limit || cell.Depth == MaximumDepth || !exact && cell.Depth >= 9)
                {
                    var seed = new Point3d(a.Domain.Midpoint, b.Domain.Midpoint.X, b.Domain.Midpoint.Y);
                    if (TryRefine(first, second, seed, near: !exact, out var hit) &&
                        a.Domain.Contains(hit.CurveParameter, 1e-9 * first.Domain.Length) &&
                        b.Domain.Contains(hit.SurfaceParameters, 1e-9 * Math.Max(second.Domain.Width, second.Domain.Height)))
                        Append(hit);
                    continue;
                }
                if (a.Bounds.MaximumLength >= b.UExtent && a.Bounds.MaximumLength >= b.VExtent &&
                    a.Domain.Min < a.Domain.Midpoint && a.Domain.Midpoint < a.Domain.Max)
                {
                    var (lo, hi) = a.Curve.Split(a.Domain.Midpoint);
                    pending.Push((new(hi), b, cell.Depth + 1));
                    pending.Push((new(lo), b, cell.Depth + 1));
                }
                else
                {
                    var alongU = b.UExtent >= b.VExtent;
                    var domain = alongU ? b.Domain.U : b.Domain.V;
                    if (!(domain.Min < domain.Midpoint && domain.Midpoint < domain.Max))
                        throw new ArithmeticException("Curve/surface subdivision reached the parameter precision limit.");
                    var (lo, hi) = alongU ? b.Surface.SplitU(domain.Midpoint) : b.Surface.SplitV(domain.Midpoint);
                    pending.Push((a, new(hi), cell.Depth + 1));
                    pending.Push((a, new(lo), cell.Depth + 1));
                }
            }
        }

        private bool TryRefine(CurvePiece first, SurfacePiece second, Point3d seed, bool near, out CurveSurfacePointIntersection hit)
        {
            var tRange = first.Domain;
            var uRange = second.Domain.U;
            var vRange = second.Domain.V;
            var scale = Math.Max(_precision, Math.Max(first.Bounds.MaximumLength, second.Bounds.MaximumLength));
            Span<double> guess = [(seed.X - tRange.Min) / tRange.Length, (seed.Y - uRange.Min) / uRange.Length,
                (seed.Z - vRange.Min) / vRange.Length];
            Span<double> answer = stackalloc double[3];
            var refined = new LocalSolverNd(near ? MinimumEquations : Equations, UnitCube, SolveOptions)
                .Solve(guess, 8 * _precision / scale, answer);
            var model = Read(answer);
            if (near)
            {
                if (!refined.HasSolution || model.Residual.Length > tolerance / scale || !IsLocalMinimum(model))
                {
                    hit = default;
                    return false;
                }
                hit = MakeSurfaceContact(model.T, model.CurveSide, model.CurvePoint, model.Uv, model.SurfacePoint, second.Domain);
                return true;
            }
            // Near a tangent root the distance equations lose rank. Locate the stationary contact instead.
            var unitNormal = model.Normal;
            if (unitNormal != default && model.Dt.TryNormalizeDirection(out var tangent) &&
                Math.Abs(tangent.Dot(unitNormal)) < 1e-5 && model.Du.TryNormalizeDirection(out var axis))
            {
                var lateral = unitNormal.Cross(axis);
                var contact = new LocalSolverNd(Tangency, UnitCube, SolveOptions).Solve(answer, 8 * _precision / scale, guess);
                if (contact.HasSolution)
                {
                    var candidate = Read(guess);
                    if (candidate.Residual.Length <= 8 * _precision / scale)
                        model = candidate;
                }

                bool Tangency(ReadOnlySpan<double> p, Span<double> values, DenseMatrix? jacobian, ParameterDomain? _,
                    out LocalSystemEvaluation evaluation)
                {
                    var sample = Read(p);
                    evaluation = default;
                    if (sample.Normal == default)
                        return false;
                    values[0] = sample.Residual.Dot(axis);
                    values[1] = sample.Residual.Dot(lateral);
                    var cross = sample.Du.Cross(sample.Dv);
                    values[2] = sample.Dt.Dot(cross);
                    if (jacobian is not null)
                    {
                        SetRow(jacobian, 0, sample.Dt.Dot(axis), -sample.Du.Dot(axis), -sample.Dv.Dot(axis));
                        SetRow(jacobian, 1, sample.Dt.Dot(lateral), -sample.Du.Dot(lateral), -sample.Dv.Dot(lateral));
                        SetRow(jacobian, 2, sample.Dtt.Dot(cross),
                            sample.Dt.Dot(sample.Duu.Cross(sample.Dv).Add(sample.Du.Cross(sample.Duv))),
                            sample.Dt.Dot(sample.Duv.Cross(sample.Dv).Add(sample.Du.Cross(sample.Dvv))));
                    }
                    return true;
                }
            }

            if (model.Residual.Length > 8 * _precision / scale)
            {
                hit = default;
                return false;
            }
            hit = MakeSurfaceContact(model.T, model.CurveSide, model.CurvePoint, model.Uv, model.SurfacePoint, second.Domain);
            return true;

            bool Equations(ReadOnlySpan<double> p, Span<double> values, DenseMatrix? jacobian, ParameterDomain? _,
                out LocalSystemEvaluation evaluation)
            {
                var sample = Read(p);
                values[0] = sample.Residual.X;
                values[1] = sample.Residual.Y;
                values[2] = sample.Residual.Z;
                if (jacobian is not null)
                {
                    SetRow(jacobian, 0, sample.Dt.X, -sample.Du.X, -sample.Dv.X);
                    SetRow(jacobian, 1, sample.Dt.Y, -sample.Du.Y, -sample.Dv.Y);
                    SetRow(jacobian, 2, sample.Dt.Z, -sample.Du.Z, -sample.Dv.Z);
                }
                evaluation = default;
                return true;
            }

            bool MinimumEquations(ReadOnlySpan<double> p, Span<double> values, DenseMatrix? jacobian, ParameterDomain? _,
                out LocalSystemEvaluation evaluation)
            {
                var sample = Read(p);
                var residual = sample.Residual;
                values[0] = residual.Dot(sample.Dt);
                values[1] = -residual.Dot(sample.Du);
                values[2] = -residual.Dot(sample.Dv);
                if (jacobian is not null)
                {
                    var (tt, uu, vv, tu, tv, uv) = Hessian(sample);
                    SetRow(jacobian, 0, tt, tu, tv);
                    SetRow(jacobian, 1, tu, uu, uv);
                    SetRow(jacobian, 2, tv, uv, vv);
                }
                evaluation = default;
                return true;
            }

            ContactJet Read(ReadOnlySpan<double> parameters)
            {
                var t = tRange.Evaluate(Math.Clamp(parameters[0], 0, 1));
                var u = uRange.Evaluate(Math.Clamp(parameters[1], 0, 1));
                var v = vRange.Evaluate(Math.Clamp(parameters[2], 0, 1));
                var side = t == tRange.Max ? SplineKnotSide.Left : SplineKnotSide.Right;
                var jet = first.Curve.EvaluateJet(t, side);
                Span<Vector3d> derivatives = stackalloc Vector3d[5];
                var point = second.Surface.EvaluateDerivatives(u, v, 2, derivatives,
                    u == uRange.Max ? SplineKnotSide.Left : SplineKnotSide.Right,
                    v == vRange.Max ? SplineKnotSide.Left : SplineKnotSide.Right);
                return new(t, new(u, v), side, jet.Position, point, jet.Position.OffsetFrom(point).Divide(scale),
                    jet.FirstDerivative.Divide(scale).Scale(tRange.Length), derivatives[2].Divide(scale).Scale(uRange.Length),
                    derivatives[0].Divide(scale).Scale(vRange.Length),
                    jet.SecondDerivative.Divide(scale).Scale(tRange.Length).Scale(tRange.Length),
                    derivatives[4].Divide(scale).Scale(uRange.Length).Scale(uRange.Length),
                    derivatives[3].Divide(scale).Scale(uRange.Length).Scale(vRange.Length),
                    derivatives[1].Divide(scale).Scale(vRange.Length).Scale(vRange.Length));
            }
        }

        private static bool IsLocalMinimum(ContactJet jet)
        {
            var (tt, uu, vv, tu, tv, uv) = Hessian(jet);
            var scale = Math.Max(tt, Math.Max(uu, vv));
            var roundoff = 1e-12;
            if (!(scale > 0) || Math.Min(tt, Math.Min(uu, vv)) < -roundoff * scale)
                return false;
            tt /= scale; uu /= scale; vv /= scale;
            tu /= scale; tv /= scale; uv /= scale;
            return tt * uu - tu * tu >= -roundoff && tt * vv - tv * tv >= -roundoff &&
                uu * vv - uv * uv >= -roundoff &&
                tt * (uu * vv - uv * uv) - tu * (tu * vv - tv * uv) + tv * (tu * uv - tv * uu) >= -roundoff;
        }

        private static (double Tt, double Uu, double Vv, double Tu, double Tv, double Uv) Hessian(ContactJet jet)
        {
            var r = jet.Residual;
            return (jet.Dt.Dot(jet.Dt) + r.Dot(jet.Dtt), jet.Du.Dot(jet.Du) - r.Dot(jet.Duu),
                jet.Dv.Dot(jet.Dv) - r.Dot(jet.Dvv), -jet.Dt.Dot(jet.Du), -jet.Dt.Dot(jet.Dv),
                jet.Du.Dot(jet.Dv) - r.Dot(jet.Duv));
        }

        private void Append(CurveSurfacePointIntersection hit)
        {
            for (var i = 0; i < _points.Count; i++)
            {
                var existing = _points[i];
                if (Math.Abs(hit.CurveParameter - existing.CurveParameter) > 1e-8 * range.Length ||
                    Math.Abs(hit.SurfaceParameters.X - existing.SurfaceParameters.X) > 1e-8 * bounds.Width ||
                    Math.Abs(hit.SurfaceParameters.Y - existing.SurfaceParameters.Y) > 1e-8 * bounds.Height ||
                    hit.CurvePoint.OffsetFrom(existing.CurvePoint).Length > 32 * _precision ||
                    hit.SurfacePoint.OffsetFrom(existing.SurfacePoint).Length > 32 * _precision)
                    continue;
                if (hit.Distance < existing.Distance)
                    _points[i] = hit;
                return;
            }
            _points.Add(hit);
        }

        private static void SetRow(DenseMatrix matrix, int row, double x, double y, double z)
        {
            matrix[row, 0] = x;
            matrix[row, 1] = y;
            matrix[row, 2] = z;
        }

        private static bool BoxesMeet(Bounds3d a, Bounds3d b, double padding) =>
            a.Min.X - b.Max.X <= padding && b.Min.X - a.Max.X <= padding &&
            a.Min.Y - b.Max.Y <= padding && b.Min.Y - a.Max.Y <= padding &&
            a.Min.Z - b.Max.Z <= padding && b.Min.Z - a.Max.Z <= padding;

        private sealed class CurvePiece(BSplineCurve curve)
        {
            public BSplineCurve Curve { get; } = curve;
            public ParameterInterval Domain { get; } = new(curve.DomainStart, curve.DomainEnd);
            public Bounds3d Bounds { get; } = BoundsOf(curve.ControlPoints);
        }

        private static Bounds3d BoundsOf(ReadOnlySpan<Point3d> points)
        {
            var box = Bounds3d.Empty;
            foreach (var point in points)
                box = box.Include(point);
            return box;
        }

        private sealed class SurfacePiece(BSplineSurface surface)
        {
            public BSplineSurface Surface { get; } = surface;
            public Bounds2d Domain { get; } = surface.ValidateActiveDomain(null, nameof(surface));
            public Bounds3d Bounds { get; } = surface.GetControlNetBounds();
            public double UExtent { get; } = AxisExtent(surface, alongU: true);
            public double VExtent { get; } = AxisExtent(surface, alongU: false);

            private static double AxisExtent(BSplineSurface surface, bool alongU)
            {
                var extent = 0d;
                var count = alongU ? surface.ControlPointCountU : surface.ControlPointCountV;
                var lines = alongU ? surface.ControlPointCountV : surface.ControlPointCountU;
                for (var i = 0; i < lines; i++)
                {
                    var bounds = Bounds3d.Empty;
                    for (var j = 0; j < count; j++)
                        bounds = bounds.Include(surface.ControlPoints[alongU ? j * lines + i : i * count + j]);
                    extent = Math.Max(extent, bounds.MaximumLength);
                }
                return extent;
            }
        }

        private readonly record struct ContactJet(double T, Point2d Uv, SplineKnotSide CurveSide, Point3d CurvePoint,
            Point3d SurfacePoint, Vector3d Residual, Vector3d Dt, Vector3d Du, Vector3d Dv, Vector3d Dtt,
            Vector3d Duu, Vector3d Duv, Vector3d Dvv)
        {
            public Vector3d Normal => Du.Cross(Dv).TryNormalizeDirection(out var normal) ? normal : default;
        }
    }
}
