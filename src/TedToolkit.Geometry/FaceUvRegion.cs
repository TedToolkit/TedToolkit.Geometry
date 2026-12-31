// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts signed trim crossings in SmFace::PointClassify and SmLoop::ContainsUVPoint, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

internal sealed partial class FaceUvRegion
{
    private readonly BSplineSurface _surface;
    private readonly TrimLoop[] _loops;
    private readonly double _resolution;

    internal Bounds2d Domain { get; }
    internal double Resolution => _resolution;

    internal BrepTrim GetTrim(int loop, int index) => _loops[loop].Pieces[index].Trim;

    internal FaceUvRegion(BSplineSurface surface)
    {
        _surface = surface;
        Domain = surface.ActiveSurfaceBounds;
        _resolution = ReadResolution(Domain);
        _loops = [];
    }

    internal FaceUvRegion(Brep body, BrepFace face, SurfaceParameterAxis? liftedAxis = null,
        double? trimRecoveryTolerance = null, CancellationToken cancellationToken = default,
        SurfaceSeamDirections liftedDirections = SurfaceSeamDirections.None, bool requireAuthoredTrims = false)
    {
        _surface = face.Surface;
        var active = _surface.ValidateActiveDomain(null, nameof(face));
        _resolution = ReadResolution(active);
        _loops = new TrimLoop[face.Loops.Length];
        for (var i = 0; i < _loops.Length; i++)
        {
            var loop = body.GetLoop(face.Loops[i]);
            _loops[i] = requireAuthoredTrims ? new(null, new(() => ConvertLoop(loop))) : new(ConvertLoop(loop), null);
        }

        if (_loops.Length == 0 || _loops[0].Pieces.Length == 0)
        {
            Domain = active;
            return;
        }

        var bounds = Bounds2d.Empty;
        foreach (var piece in _loops[0].Pieces)
            foreach (var point in piece.Curve.ControlPoints)
                bounds = bounds.Include(new(point.X, point.Y));

        TrimPiece[] ConvertLoop(BrepLoop loop)
        {
            var recoveredLoop = RecoverPeriodicLoop(loop);
            var pieces = new TrimPiece[loop.TrimCount];
            for (var j = 0; j < pieces.Length; j++)
            {
                var trim = loop.GetTrim(j);
                if (requireAuthoredTrims && trim.ParameterCurve is null)
                    throw new ArithmeticException("The prepared face requires an authored UV trim curve.");
                if (trimRecoveryTolerance is { } tolerance && trim.ParameterCurve is null)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (trim.Edge is not { } id)
                        throw new ArithmeticException("A singular trim has no authored UV curve.");
                    var edge = body.GetEdge(id);
                    var reach = Math.Clamp(Math.Max(tolerance, Math.Max(body.Tolerance, edge.Tolerance)),
                        1e-12, SurfaceParameterCurves.MaximumTolerance);
                    if (recoveredLoop is not null)
                        trim = trim with { ParameterCurve = (ICurve3d)recoveredLoop[j] };
                    else
                    {
                        if (!SurfaceParameterCurves.TryRecoverFittedEdge((ISurface3d?)face.Plane ?? _surface,
                            new(edge.Curve, edge.Interval, trim.IsReversed), out var recovered, reach, active))
                            throw new ArithmeticException("The face has a trim that could not be recovered.");
                        trim = trim with { ParameterCurve = (ICurve3d)recovered };
                    }
                }
                pieces[j] = CreateTrimPiece(trim, _resolution);
            }
            return pieces;
        }

        ICurve2d[]? RecoverPeriodicLoop(BrepLoop loop)
        {
            if (requireAuthoredTrims || trimRecoveryTolerance is not { } tolerance || face.Plane is not null ||
                !Enumerable.Range(0, loop.TrimCount).Any(index => loop.GetTrim(index).ParameterCurve is null) ||
                SplineClosure.GetClosedAxes(_surface) == (false, false))
                return null;

            // A seam edge has one spatial curve but distinct UV occurrences. Recovering
            // each occurrence independently can put both on the same side of the chart,
            // leaving an apparently open loop that excludes its interior.
            var uses = new SurfaceParameterEdgeUse[loop.TrimCount];
            var reach = Math.Clamp(Math.Max(tolerance, body.Tolerance), 1e-12, SurfaceParameterCurves.MaximumTolerance);
            for (var j = 0; j < uses.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var trim = loop.GetTrim(j);
                if (trim.Edge is not { } id)
                    return null;
                var edge = body.GetEdge(id);
                ICurve2d? authored = null;
                if (trim.ParameterCurve is { } curve)
                {
                    if (curve.DomainStart != edge.Interval.Min || curve.DomainEnd != edge.Interval.Max)
                        return null;
                    authored = ReadAuthoredGuide(curve);
                    if (authored is null)
                        return null;
                }
                uses[j] = new(new(edge.Curve, edge.Interval, trim.IsReversed), authored,
                    Math.Clamp(edge.Tolerance, 0, SurfaceParameterCurves.MaximumTolerance));
            }
            if (!SurfaceParameterCurves.TryRecoverFittedLoop(_surface, uses, out var recovered, reach, active))
                return null;
            cancellationToken.ThrowIfCancellationRequested();
            for (var j = 0; j < uses.Length; j++)
            {
                // Authored occurrences are already in the face's chart; recovery may
                // move the missing ones by whole periods, but must preserve these.
                if (uses[j].AuthoredCurve is { } authored && !ReferenceEquals(authored, recovered[j]))
                    return null;
            }
            return recovered;
        }

        // A fitted or rounded trim can slightly underestimate an active boundary.
        var liftedU = liftedAxis == SurfaceParameterAxis.U || (liftedDirections & SurfaceSeamDirections.U) != 0;
        var liftedV = liftedAxis == SurfaceParameterAxis.V || (liftedDirections & SurfaceSeamDirections.V) != 0;
        var min = new Point2d(liftedU ? bounds.Min.X - _resolution : Math.Max(active.Min.X, bounds.Min.X - _resolution),
            liftedV ? bounds.Min.Y - _resolution : Math.Max(active.Min.Y, bounds.Min.Y - _resolution));
        var max = new Point2d(liftedU ? bounds.Max.X + _resolution : Math.Min(active.Max.X, bounds.Max.X + _resolution),
            liftedV ? bounds.Max.Y + _resolution : Math.Min(active.Max.Y, bounds.Max.Y + _resolution));
        if (!(min.X < max.X && min.Y < max.Y))
            throw new ArithmeticException("The trim boundary does not enclose a positive UV search rectangle.");
        Domain = new(min.X, min.Y, max.X, max.Y);
    }

    internal static ICurve2d? ReadAuthoredGuide(ICurve3d curve)
    {
        if (curve is BSplineCurve2d or HomogeneousBSplineCurve2d)
            return (ICurve2d)curve;
        if (curve is LineSegment3d line)
            curve = line.ToBSplineCurve();
        if (curve is not BSplineCurve spline)
            return null;
        if (spline.Weights.IsEmpty)
            return BSplineCurve2d.FromPolynomialFit(spline);
        var controls = new HomogeneousPoint2d[spline.ControlPoints.Length];
        for (var j = 0; j < controls.Length; j++)
        {
            var point = spline.ControlPoints[j];
            var weight = spline.Weights[j];
            var numerator = new Vector2d(point.X * weight, point.Y * weight);
            if (!double.IsFinite(numerator.X) || !double.IsFinite(numerator.Y))
                return null;
            controls[j] = new(numerator, weight);
        }
        return new HomogeneousBSplineCurve2d(spline.Degree, controls, spline.Knots);
    }

    internal static double ReadResolution(Bounds2d active) => Math.Max(
        64 * (double.BitIncrement(1d) - 1) * active.MaximumMagnitude, 1e-12 * Math.Max(active.Width, active.Height));

    internal IEnumerable<BSplineCurve> ReadTrimCurves()
    {
        foreach (var loop in _loops)
        foreach (var piece in loop.Pieces)
            yield return piece.Curve;
    }

    internal bool Contains(Point2d uv, double modelTolerance = 0, Point3d? surfacePoint = null)
    {
        if (_loops.Length == 0)
            return true;
        if (Classify(uv) != UvLocation.Outside)
            return true;
        return modelTolerance > 0 && IsNearBoundary(uv, surfacePoint ?? _surface.Evaluate(uv.X, uv.Y), modelTolerance);
    }

    internal bool IsNearBoundary(Point2d uv, Point3d point, double modelTolerance)
    {
        foreach (var loop in _loops)
            foreach (var trim in loop.Pieces)
            {
                var closest = Closest(trim.Curve, uv);
                var u = Math.Clamp(closest.Point.X, _surface.DomainU.Start, _surface.DomainU.End);
                var v = Math.Clamp(closest.Point.Y, _surface.DomainV.Start, _surface.DomainV.End);
                if (_surface.Evaluate(u, v).OffsetFrom(point).Length <= modelTolerance)
                    return true;
            }
        return false;
    }

    internal bool IsInterior(Point2d uv) => Classify(uv) == UvLocation.Inside;

    internal SurfaceNodeClassification ClassifyPatch(Bounds2d patch)
    {
        foreach (var loop in _loops)
        foreach (var trim in loop.Pieces)
            if (!trim.Bounds.IsDisjointFrom(patch, _resolution))
                return SurfaceNodeClassification.Boundary;

        var center = new Point2d(double.Lerp(patch.Min.X, patch.Max.X, .5), double.Lerp(patch.Min.Y, patch.Max.Y, .5));
        return Classify(center) switch
        {
            UvLocation.Inside => SurfaceNodeClassification.Inside,
            UvLocation.Outside => SurfaceNodeClassification.Outside,
            _ => SurfaceNodeClassification.Boundary,
        };
    }

    internal BrepTrim? FindBoundaryTrim(Point2d uv, double tolerance)
    {
        tolerance = Math.Max(tolerance, _resolution);
        foreach (var loop in _loops)
            foreach (var piece in loop.Pieces)
                if (piece.Bounds.Contains(uv, tolerance) && Closest(piece.Curve, uv).Distance <= tolerance)
                    return piece.Trim;
        return null;
    }

    internal Point2d? FirstInteriorIsocurveSample(bool fixedU, double coordinate, double fraction, Bounds2d? domain = null,
        CancellationToken cancellationToken = default)
    {
        foreach (var sample in InteriorIsocurveSamples(fixedU, coordinate, fraction, domain, cancellationToken))
            return sample;
        return null;
    }

    internal IEnumerable<Point2d> InteriorIsocurveSamples(bool fixedU, double coordinate, double fraction, Bounds2d? domain = null,
        CancellationToken cancellationToken = default)
    {
        var chart = domain ?? Domain;
        var fixedRange = fixedU ? chart.U : chart.V;
        if (!fixedRange.Contains(coordinate))
            yield break;
        var range = fixedU ? chart.V : chart.U;
        Point3d start = fixedU ? new(coordinate, range.Min, 0) : new(range.Min, coordinate, 0);
        Point3d end = fixedU ? new(coordinate, range.Max, 0) : new(range.Max, coordinate, 0);
        var uvCurve = new BSplineCurve(1, [start, end], [range.Min, range.Min, range.Max, range.Max]);
        var trace = new CurveOnSurface(_surface, uvCurve, chart);
        var overlaps = new List<CurveSurfaceOverlap>();
        Clip(new(trace, trace), [], overlaps, cancellationToken);
        foreach (var overlap in overlaps)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var parameters = overlap.CurveParameters;
            if (!IsInterior(trace.EvaluateUv(parameters.Midpoint)))
                continue;
            var sample = trace.EvaluateUv(parameters.Evaluate(fraction));
            if (IsInterior(sample))
                yield return sample;
        }
    }

    internal void Clip(CurveSurfaceOverlap overlap, List<CurveSurfacePointIntersection> points, List<CurveSurfaceOverlap> overlaps,
        CancellationToken cancellationToken = default)
    {
        if (_loops.Length == 0)
        {
            overlaps.Add(overlap);
            return;
        }

        var trace = overlap.Trace;
        var curve = trace.ParameterCurve;
        var range = overlap.CurveParameters;
        var accepted = ClipParameterIntervals(curve, out var cuts, out var parameterResolution, cancellationToken);
        foreach (var interval in accepted)
        {
            cancellationToken.ThrowIfCancellationRequested();
            overlaps.Add(interval == range ? overlap : new(overlap.SourceCurve, trace.Extract(interval)));
        }
        foreach (var t in cuts)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var side = t == range.Max ? SplineKnotSide.Left : SplineKnotSide.Right;
            AddIsolated(t, side);
            if (range.Min < t && t < range.Max && curve.HasPointQueryBreak(t))
                AddIsolated(t, SplineKnotSide.Left);
        }

        void AddIsolated(double t, SplineKnotSide side)
        {
            if (accepted.Any(interval => interval.Contains(t) && (!curve.HasPointQueryBreak(t) ||
                !(side == SplineKnotSide.Left && t == interval.Min || side == SplineKnotSide.Right && t == interval.Max))))
                return;
            var uv = trace.EvaluateUv(t, side);
            if (Classify(uv) != UvLocation.Boundary ||
                points.Any(point => Math.Abs(point.CurveParameter - t) <= parameterResolution &&
                    double.Hypot(point.SurfaceParameters.X - uv.X, point.SurfaceParameters.Y - uv.Y) <= _resolution))
                return;
            var domain = trace.SurfaceDomain;
            points.Add(new(t, side, uv, overlap.SourceCurve.Evaluate(t, side), trace.Evaluate(t, side),
                uv.X == domain.Max.X ? SplineKnotSide.Left : SplineKnotSide.Right,
                uv.Y == domain.Max.Y ? SplineKnotSide.Left : SplineKnotSide.Right));
        }
    }

    internal List<ParameterInterval> ClipParameterIntervals(BSplineCurve curve, CancellationToken cancellationToken) =>
        ClipParameterIntervals(curve, out _, out _, cancellationToken);

    internal List<ParameterInterval> ClipInteriorParameterIntervals(BSplineCurve curve, CancellationToken cancellationToken) =>
        ClipParameterIntervals(curve, out _, out _, cancellationToken, requireInterior: true);

    private List<ParameterInterval> ClipParameterIntervals(BSplineCurve curve, out double[] cuts, out double parameterResolution,
        CancellationToken cancellationToken = default, bool requireInterior = false)
    {
        var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        if (_loops.Length == 0)
        {
            cuts = [range.Min, range.Max];
            parameterResolution = ParameterResolution(range);
            return [range];
        }
        cuts = FindCurveCuts(curve, out parameterResolution, cancellationToken);
        var accepted = new List<ParameterInterval>();
        for (var i = 1; i < cuts.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var from = cuts[i - 1];
            var to = cuts[i];
            var middle = curve.Evaluate(double.Lerp(from, to, .5));
            var location = Classify(new(middle.X, middle.Y));
            if (location == UvLocation.Outside || requireInterior && location != UvLocation.Inside)
                continue;
            if (accepted.Count > 0 && accepted[^1].Max == from && !curve.HasPointQueryBreak(from))
                accepted[^1] = new(accepted[^1].Min, to);
            else
                accepted.Add(new(from, to));
        }
        return accepted;
    }

    internal double[] FindCurveCuts(BSplineCurve curve, out double parameterResolution, CancellationToken cancellationToken,
        Bounds2d? chart = null, bool preferTrimContacts = false) =>
        FindCurveCuts(curve, _loops, out parameterResolution, cancellationToken, chart, preferTrimContacts);

    private double[] FindCurveCuts(BSplineCurve curve, ReadOnlySpan<TrimLoop> loops, out double parameterResolution,
        CancellationToken cancellationToken, Bounds2d? chart = null, bool preferTrimContacts = false)
    {
        var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        var sites = new SortedSet<double> { range.Min, range.Max };
        var resolution = ParameterResolution(range);
        parameterResolution = resolution;
        List<BSplineCurve>? contactedLineTrims = null;
        foreach (var knot in curve.Knots)
            if (range.Min < knot && knot < range.Max && curve.HasPointQueryBreak(knot))
                sites.Add(knot);
        foreach (var loop in loops)
            foreach (var trim in loop.Pieces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (ReferenceEquals(curve, trim.Curve))
                    continue;
                var contacts = curve.IntersectCurve(trim.Curve, _resolution);
                if (preferTrimContacts && trim.Curve.Degree == 1 && trim.Curve.ControlPoints.Length == 2 &&
                    (contacts.Points.Length != 0 || contacts.LinearOverlaps.Length != 0 || contacts.CurvedOverlaps.Length != 0))
                    (contactedLineTrims ??= []).Add(trim.Curve);
                foreach (var point in contacts.Points)
                    AddSite(point.FirstParameter);
                foreach (var match in contacts.LinearOverlaps.Concat(contacts.CurvedOverlaps))
                {
                    AddSite(match.FirstParameters.Min);
                    AddSite(match.FirstParameters.Max);
                }
            }
        if (chart is { } domain)
        {
            var hull = Bounds2d.Empty;
            foreach (var point in curve.ControlPoints)
                hull = hull.Include(new(point.X, point.Y));
            AddChartSide(domain.Min.X, isU: true, hull);
            AddChartSide(domain.Max.X, isU: true, hull);
            AddChartSide(domain.Min.Y, isU: false, hull);
            AddChartSide(domain.Max.Y, isU: false, hull);
        }
        return sites.ToArray();

        void AddSite(double parameter)
        {
            if (range.Contains(parameter) &&
                !sites.GetViewBetween(parameter - resolution, parameter + resolution).Any())
                sites.Add(parameter);
        }

        void AddChartSide(double value, bool isU, Bounds2d hull)
        {
            var minimum = isU ? hull.Min.X : hull.Min.Y;
            var maximum = isU ? hull.Max.X : hull.Max.Y;
            if (!(minimum < maximum && minimum <= value && value <= maximum))
                return;
            cancellationToken.ThrowIfCancellationRequested();
            if (contactedLineTrims is not null)
            {
                // The bounded trim solve already covers this chart side across the curve's entire hull.
                var transverseMin = isU ? hull.Min.Y : hull.Min.X;
                var transverseMax = isU ? hull.Max.Y : hull.Max.X;
                foreach (var trim in contactedLineTrims)
                {
                    var start = trim.ControlPoints[0];
                    var end = trim.ControlPoints[1];
                    if ((isU ? start.X : start.Y) != value || (isU ? end.X : end.Y) != value)
                        continue;
                    var first = isU ? start.Y : start.X;
                    var second = isU ? end.Y : end.X;
                    if (Math.Min(first, second) <= transverseMin && transverseMax <= Math.Max(first, second))
                        return;
                }
            }
            var plane = isU ? new Plane3d(new(value, 0, 0), new(1, 0, 0)) : new Plane3d(new(0, value, 0), new(0, 1, 0));
            foreach (var part in curve.ClassifyAgainstPlane(plane))
            {
                AddSite(part.Parameters.Min);
                AddSite(part.Parameters.Max);
            }
        }
    }

    private static double ParameterResolution(ParameterInterval range) => 64 * (double.BitIncrement(1d) - 1) *
        Math.Max(range.Length, Math.Max(Math.Abs(range.Min), Math.Abs(range.Max)));

    private UvLocation Classify(Point2d uv) => Classify(uv, out _);

    internal UvLocation Classify(Point2d uv, out BrepTrim? boundary)
    {
        boundary = null;
        var inside = true;
        var rayPlane = new Plane3d(new(0, uv.Y, 0), new(0, 1, 0));
        for (var i = 0; i < _loops.Length; i++)
        {
            var loop = _loops[i].Pieces;
            if (FindLoopWinding(loop, uv, rayPlane, _resolution, _resolution, out var winding, out boundary, out _))
                return UvLocation.Boundary;
            if (loop.Length != 0)
                inside &= i == 0 ? winding != 0 : winding == 0;
        }
        return inside ? UvLocation.Inside : UvLocation.Outside;
    }

    internal UvLocation ClassifyPrepared(Point2d uv, double boundaryTolerance,
        Func<BrepTrim, bool> onSpatialEdge, out BrepTrim? boundary)
    {
        boundary = null;
        var ray = new Plane3d(new(0, uv.Y, 0), new(0, 1, 0));
        for (var i = 0; i < _loops.Length; i++)
        {
            var loop = _loops[i].Pieces;
            if (FindLoopWinding(loop, uv, ray, _resolution, Math.Max(boundaryTolerance, _resolution),
                    out var winding, out boundary, out _, onSpatialEdge))
                return UvLocation.Boundary;
            if (i == 0 ? winding == 0 : winding != 0)
                return UvLocation.Outside;
        }
        return UvLocation.Inside;
    }

    internal static bool FindLoopWinding(List<BrepTrim> trims, Point2d uv, double resolution, double boundaryTolerance,
        out int winding, out BrepTrim? boundary, out double fraction)
    {
        var pieces = new TrimPiece[trims.Count];
        for (var i = 0; i < pieces.Length; i++)
            pieces[i] = CreateTrimPiece(trims[i], resolution);
        var ray = new Plane3d(new(0, uv.Y, 0), new(0, 1, 0));
        return FindLoopWinding(pieces, uv, ray, resolution, Math.Max(boundaryTolerance, resolution),
            out winding, out boundary, out fraction);
    }

    private static TrimPiece CreateTrimPiece(BrepTrim trim, double resolution)
    {
        var curve = trim.ParameterCurve;
        var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        if (!(range.Length > 0 && double.IsFinite(range.Length)))
            throw new ArithmeticException("A face trim requires a finite positive curve domain.");
        var spline = BSplineSurface.ProjectToUvPlane(BrepCurveGeometry.ToBoundedSpline(curve, range, resolution));
        return new(spline, trim);
    }

    private static bool FindLoopWinding(TrimPiece[] loop, Point2d uv, Plane3d rayPlane, double resolution,
        double boundaryTolerance, out int winding, out BrepTrim? boundary, out double fraction,
        Func<BrepTrim, bool>? onSpatialEdge = null)
    {
        winding = 0;
        boundary = null;
        fraction = 0;
        foreach (var trim in loop)
        {
            if (onSpatialEdge?.Invoke(trim.Trim) == true)
            {
                boundary = trim.Trim;
                return true;
            }
            var bounds = trim.Bounds;
            if (bounds.Contains(uv, boundaryTolerance))
            {
                var closest = Closest(trim.Curve, uv);
                if (closest.Distance <= boundaryTolerance)
                {
                    boundary = trim.Trim;
                    fraction = (closest.Parameters.Min - trim.Curve.DomainStart) / (trim.Curve.DomainEnd - trim.Curve.DomainStart);
                    return true;
                }
            }
            if (bounds.Max.X < uv.X || uv.Y < bounds.Min.Y - resolution || uv.Y > bounds.Max.Y + resolution)
                continue;

            // Each positive interval owns its ends on the ray. The two contributions from a tangent cancel.
            foreach (var interval in trim.Curve.ClassifyAgainstPlane(rayPlane, coplanarTolerance: resolution))
            {
                if (interval.Side != CurvePlaneSide.Positive)
                    continue;
                var start = trim.Curve.Evaluate(interval.Parameters.Min, SplineKnotSide.Right);
                var end = trim.Curve.Evaluate(interval.Parameters.Max, SplineKnotSide.Left);
                var sign = trim.Reversed ? -1 : 1;
                if (start.X > uv.X && Math.Abs(start.Y - uv.Y) <= resolution)
                    winding += sign;
                if (end.X > uv.X && Math.Abs(end.Y - uv.Y) <= resolution)
                    winding -= sign;
            }
        }
        return false;
    }

    private static CurvePointSolution Closest(BSplineCurve curve, Point2d uv)
    {
        var interval = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        var solutions = curve.SolvePointInSpans(new(uv.X, uv.Y, 0), new CurvePointSearchOptions(SingleResult: true), interval);
        return solutions.Length != 0 ? solutions[0] : throw new ArithmeticException("The UV trim has no closest point.");
    }

    internal enum UvLocation
    {
        Outside,
        Inside,
        Boundary,
    }

    private readonly record struct TrimLoop(TrimPiece[]? Ready, Lazy<TrimPiece[]>? Deferred)
    {
        internal TrimPiece[] Pieces => Ready ?? Deferred!.Value;
    }

    private sealed class TrimPiece(BSplineCurve curve, BrepTrim trim)
    {
        internal BSplineCurve Curve { get; } = curve;
        internal BrepTrim Trim { get; } = trim;
        internal bool Reversed => Trim.IsReversed;
        internal Bounds2d Bounds { get; } = ControlBounds(curve);

        private static Bounds2d ControlBounds(BSplineCurve curve)
        {
            var bounds = Bounds2d.Empty;
            foreach (var point in curve.ControlPoints)
                bounds = bounds.Include(new(point.X, point.Y));
            return bounds;
        }
    }
}
