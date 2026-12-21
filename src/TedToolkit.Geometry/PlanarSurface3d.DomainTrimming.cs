// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts SolidCore surface/plane/p2.rs::Plane::trim_curve_to_plane_domain.

namespace TedToolkit.Geometry;

public sealed partial class PlanarSurface3d
{
    /// <summary>Trims a spatial curve to the requested rectangle on this plane.</summary>
    /// <param name="curve">The source line, conic, or curve with an exact bounded spline representation.</param>
    /// <param name="domain">The finite requested UV rectangle.</param>
    /// <param name="tolerance">A finite model-space tolerance. A nonpositive value uses the scaled zero of the clipped rectangle.</param>
    /// <param name="planeDomain">The optional natural rectangle owned by the plane. The request is clamped into it before clipping.</param>
    /// <param name="curveDomain">The finite active source interval, or the finite natural interval of the curve.</param>
    /// <param name="cancellationToken">Cancels boundary intersection and interval classification.</param>
    /// <returns>The retained disjoint intervals in the original curve's parameterization, including zero-length contacts.</returns>
    /// <remarks>Evaluate the original curve at the returned parameters to obtain the clipped geometry.
    /// A tiny analytic line or ellipse piece is represented by its midpoint as a zero-length contact.
    /// Coincident boundary ranges are retained once. The curve is not replaced by its perpendicular projection.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A rectangle, interval, or tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">The curve has no supported exact trim evaluator.</exception>
    /// <exception cref="ArithmeticException">The boundary geometry or its classification cannot be represented.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public ParameterInterval[] TrimCurveToDomain(ICurve3d curve, Bounds2d domain, double tolerance = 0,
        Bounds2d? planeDomain = null, ParameterInterval? curveDomain = null, CancellationToken cancellationToken = default)
    {
        if (!double.IsFinite(tolerance))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var range = BSplineSurface.ResolveIntersectionCurveDomain(curve, 0, curveDomain);
        ValidateTrimRectangle(domain, nameof(domain));
        if (planeDomain is { } own)
        {
            ValidateTrimRectangle(own, nameof(planeDomain));
            // Evaluate the boundary lines and classify against the same clamped rectangle.
            domain = new(own.Clamp(domain.Min), own.Clamp(domain.Max));
        }
        cancellationToken.ThrowIfCancellationRequested();

        var min = domain.Min;
        var max = domain.Max;
        Point2d[] corners = [min, new(max.X, min.Y), max, new(min.X, max.Y)];
        var positions = Array.ConvertAll(corners, uv => Evaluate(uv.X, uv.Y));
        if (tolerance <= 0)
            tolerance = 1e-12 * (1 + positions.Max(point => point.MaximumMagnitude));
        var uvTolerance = tolerance / Math.Max(AxisU.Length, AxisV.Length);

        if (range.Length == 0)
            return domain.Contains(GetParameters(curve.Evaluate(range.Min)), uvTolerance) ? [range] : [];

        var points = new SortedSet<double>();
        var overlaps = new List<ParameterInterval>();
        switch (curve)
        {
            case Circle3d circle:
                ReadConic(circle.Frame, circle.Radius, circle.Radius, range, 0, 1);
                break;
            case CircularArc3d arc:
                ReadConic(arc.Circle.Frame, arc.Circle.Radius, arc.Circle.Radius, range, 0, 1);
                break;
            case Ellipse3d ellipse:
                ReadConic(ellipse.Frame, ellipse.XRadius, ellipse.YRadius, range, 0, 1);
                break;
            case EllipticalArc3d arc:
                ReadConic(arc.Ellipse.Frame, arc.Ellipse.XRadius, arc.Ellipse.YRadius,
                    new(arc.StartAngleRadians + arc.SweepRadians * range.Min,
                        arc.StartAngleRadians + arc.SweepRadians * range.Max),
                    arc.StartAngleRadians, arc.SweepRadians);
                break;
            case Hyperbola3d hyperbola:
                var exactBranch = hyperbola.WithDomain(range).ToBSplineCurve();
                ReadSpline(exactBranch, t => t == range.Min || t == range.Max ? t :
                    range.Clamp(hyperbola.GetParameterCandidate(exactBranch.Evaluate(t))));
                break;
            default:
                var spline = curve is HermiteCurve3d hermite
                    ? hermite.ToBSplineCurve().Extract(range)
                    : BrepCurveGeometry.ReadExactAffineSpline(curve, range);
                if (spline is null)
                    throw new NotSupportedException("The curve has no exact spline representation for trimming to a plane.");
                if (spline.DomainStart != range.Min || spline.DomainEnd != range.Max)
                    spline = spline.Reparameterize(range);
                ReadSpline(spline);
                break;
        }

        var events = overlaps.Concat(points.Select(t => new ParameterInterval(t)))
            .OrderBy(hit => hit.Min).ThenByDescending(hit => hit.Length);
        var intervals = new List<(ParameterInterval Span, bool Coincident)>();
        var intervalStart = range.Min;
        foreach (var hit in events)
        {
            cancellationToken.ThrowIfCancellationRequested();
            // A solution beginning inside the preceding accepted coincident range
            // extends that range instead of producing an interval back into it.
            if (hit.Min < intervalStart && intervals.Count > 0 && intervals[^1].Coincident)
            {
                if (hit.Length > 0)
                {
                    intervalStart = Math.Max(intervalStart, hit.Max);
                    intervals[^1] = (new(intervals[^1].Span.Min, intervalStart), true);
                }
                continue;
            }
            // Native ignores a near-zero interval preceding a solution (including a
            // solution at the source start). The final source tail is handled separately.
            var jet = curve.EvaluateJet(intervalStart, SplineKnotSide.Right);
            var speed = jet.FirstDerivative.Length;
            var distance = jet.Position.OffsetFrom(curve.Evaluate(hit.Min)).Length;
            if (Math.Abs(intervalStart - hit.Min) <= 10 * tolerance / Math.Max(1, speed) && distance < tolerance)
                continue;
            intervals.Add((new(intervalStart, hit.Min), false));
            intervalStart = hit.Min;
            if (hit.Length > 0)
            {
                intervals.Add((hit, true));
                intervalStart = hit.Max;
            }
        }
        if (intervals.Count == 0 || Math.Abs(intervalStart - range.Max) > 1e-12)
            intervals.Add((new(intervalStart, range.Max), false));

        var retained = new List<ParameterInterval>();
        bool? previousKept = null;
        foreach (var (interval, coincident) in intervals)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var keep = coincident || IsInside(interval);
            if (keep)
                retained.Add(interval);
            else if (previousKept == false)
                retained.Add(new(interval.Min));
            previousKept = keep;
        }

        for (var i = 0; i < retained.Count; i++)
            if (IsPointContact(retained[i]))
                retained[i] = new(retained[i].Midpoint);
        return [.. retained];

        bool IsInside(ParameterInterval interval)
        {
            var uv = GetParameters(curve.Evaluate(interval.Midpoint));
            if (!domain.Contains(uv, uvTolerance))
                return false;
            // Native uses a second station when the normalized midpoint is on the rectangle boundary.
            uv = domain.Clamp(uv);
            var near = Math.Min(Math.Min(uv.X - min.X, max.X - uv.X), Math.Min(uv.Y - min.Y, max.Y - uv.Y));
            if (near <= 2 * tolerance)
            {
                const double fraction = .3579;
                var t = interval.Min * fraction + interval.Max * (1 - fraction);
                return domain.Contains(GetParameters(curve.Evaluate(t)), uvTolerance);
            }
            return true;
        }

        void ReadSpline(BSplineCurve spline, Func<double, double>? toSource = null)
        {
            // Solve degree-one coplanar pieces in their original clock. A general curve-pair
            // solver can move a crossing at an almost coincident endpoint to that endpoint,
            // thereby losing the (possibly point-sized) final stretch of the source line.
            if (spline.Degree == 1 && spline.Weights.IsEmpty && IsCoplanar(spline))
            {
                ReadLinearSpans(spline);
                return;
            }
            for (var i = 0; i < positions.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var first = positions[i];
                var last = positions[(i + 1) % positions.Length];
                if (first == last)
                {
                    foreach (var hit in spline.SolvePoint(first, new(CurvePointQuery.Intersect, tolerance), range))
                    {
                        if (hit.IsRange)
                            overlaps.Add(SourceRange(hit.Parameters));
                        else
                            points.Add(SourceParameter(hit.Parameters.Min));
                    }
                    continue;
                }
                var boundary = new LineSegment3d(first, last).ToBSplineCurve();
                SplineCurveIntersections intersections;
                try
                {
                    intersections = spline.IntersectCurve(boundary, tolerance, range);
                }
                catch (ArithmeticException)
                {
                    // As with the native Trim purpose, a refused boundary solve contributes no solutions.
                    continue;
                }
                foreach (var hit in intersections.Points)
                {
                    var source = SourceParameter(hit.FirstParameter);
                    if (!IsGrazing(source, last.OffsetFrom(first)))
                        points.Add(source);
                }
                foreach (var overlap in intersections.LinearOverlaps.Concat(intersections.CurvedOverlaps))
                    if (overlap.FirstParameters.TryIntersect(range, out var inside))
                        overlaps.Add(SourceRange(inside));
            }

            double SourceParameter(double t) => toSource is null ? t : toSource(t);
            ParameterInterval SourceRange(ParameterInterval span) => new(SourceParameter(span.Min), SourceParameter(span.Max));
        }

        bool IsCoplanar(BSplineCurve spline)
        {
            foreach (var p in spline.ControlPoints)
            {
                var uv = GetParameters(p);
                if (p.OffsetFrom(Evaluate(uv.X, uv.Y)).Length > tolerance)
                    return false;
            }
            return true;
        }

        void ReadLinearSpans(BSplineCurve spline)
        {
            List<ParameterInterval>[] sideOverlaps = [[], [], [], []];
            var knotStations = spline.Knots.ToArray().Where(t => range.Contains(t)).Distinct().ToArray();
            for (var i = 1; i < knotStations.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var a = knotStations[i - 1];
                var b = knotStations[i];
                var first = spline.EvaluateJet(a, SplineKnotSide.Right).Position;
                var last = spline.EvaluateJet(b, SplineKnotSide.Left).Position;
                var uv0 = GetParameters(first);
                var uv1 = GetParameters(last);
                ReadSide(min.X, true, sideOverlaps[0]);
                ReadSide(max.X, true, sideOverlaps[1]);
                ReadSide(min.Y, false, sideOverlaps[2]);
                ReadSide(max.Y, false, sideOverlaps[3]);

                void ReadSide(double boundary, bool fixedU, List<ParameterInterval> coincidentSpans)
                {
                    var from = (fixedU ? uv0.X : uv0.Y) - boundary;
                    var to = (fixedU ? uv1.X : uv1.Y) - boundary;
                    var other0 = fixedU ? uv0.Y : uv0.X;
                    var other1 = fixedU ? uv1.Y : uv1.X;
                    var other = fixedU ? domain.V : domain.U;
                    var target0 = fixedU ? Evaluate(boundary, other0) : Evaluate(other0, boundary);
                    var target1 = fixedU ? Evaluate(boundary, other1) : Evaluate(other1, boundary);
                    // A straight span within tolerance of the supporting side is coincident
                    // on its portion bounded by the side's two actual endpoint coordinates.
                    if (first.OffsetFrom(target0).Length <= tolerance && last.OffsetFrom(target1).Length <= tolerance)
                    {
                        if (other0 == other1)
                        {
                            if (other.Contains(other0, uvTolerance))
                                coincidentSpans.Add(new(a, b));
                            return;
                        }
                        var side = new ParameterInterval((other.Min - other0) / (other1 - other0),
                            (other.Max - other0) / (other1 - other0));
                        if (side.TryIntersect(new(0, 1), out var span))
                        {
                            var start = new ParameterInterval(a, b).Evaluate(span.Min);
                            var end = new ParameterInterval(a, b).Evaluate(span.Max);
                            if (start == end)
                                points.Add(start);
                            else
                                coincidentSpans.Add(new(start, end));
                        }
                        return;
                    }
                    if (from == to || from < 0 && to < 0 || from > 0 && to > 0)
                        return;
                    var fixed0 = fixedU ? uv0.X : uv0.Y;
                    var fixed1 = fixedU ? uv1.X : uv1.Y;
                    var fraction = (boundary - fixed0) / (fixed1 - fixed0);
                    var t = new ParameterInterval(a, b).Evaluate(fraction);
                    var p = spline.Evaluate(t);
                    var uv = GetParameters(p);
                    var target = fixedU ? Evaluate(boundary, other.Clamp(uv.Y)) : Evaluate(other.Clamp(uv.X), boundary);
                    if (p.OffsetFrom(target).Length <= tolerance)
                        points.Add(t);
                }
            }

            // A single native side intersection reports continuous coincident pieces as a
            // range even across source knots. Keep this merge local to the individual side;
            // ranges from different sides are resolved in source order above.
            foreach (var side in sideOverlaps)
            {
                if (side.Count == 0)
                    continue;
                var current = side[0];
                foreach (var next in side.Skip(1))
                {
                    if (next.Min <= current.Max)
                        current = new(current.Min, Math.Max(current.Max, next.Max));
                    else
                    {
                        overlaps.Add(current);
                        current = next;
                    }
                }
                overlaps.Add(current);
            }
        }

        void ReadConic(Frame3d frame, double radiusX, double radiusY, ParameterInterval angles, double phaseOrigin, double phaseScale)
        {
            if (phaseScale == 0 || !(radiusX > 0 && radiusY > 0))
                return;
            var uv = GetParameters(frame.Origin);
            var x = ParametersOfOffset(ScaledVector3d.From(frame.XAxis).Scale(ScaledNumber.From(radiusX)));
            var y = ParametersOfOffset(ScaledVector3d.From(frame.YAxis).Scale(ScaledNumber.From(radiusY)));
            ReadSide(uv.X, x.X, y.X, min.X, fixedU: true);
            ReadSide(uv.X, x.X, y.X, max.X, fixedU: true);
            ReadSide(uv.Y, x.Y, y.Y, min.Y, fixedU: false);
            ReadSide(uv.Y, x.Y, y.Y, max.Y, fixedU: false);

            void ReadSide(double center, double a, double b, double boundary, bool fixedU)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var amplitude = double.Hypot(a, b);
                if (!(amplitude > 0 && double.IsFinite(amplitude)))
                {
                    // The projected conic may lie on the entire side coordinate, while its
                    // spatial curve crosses the side line. Recover these contacts in the
                    // conic's own plane instead of dropping the indeterminate UV equation.
                    if (Math.Abs(boundary - center) <= uvTolerance)
                        ReadSpatialSide();
                    return;
                }
                var ratio = (boundary - center) / amplitude;
                if (!(ratio >= -1 && ratio <= 1))
                    return;
                var phase = Math.Atan2(b, a);
                var delta = Math.Acos(ratio);
                Add(phase - delta);
                Add(phase + delta);

                void ReadSpatialSide()
                {
                    var other = fixedU ? domain.V : domain.U;
                    var first = fixedU ? Evaluate(boundary, other.Min) : Evaluate(other.Min, boundary);
                    var last = fixedU ? Evaluate(boundary, other.Max) : Evaluate(other.Max, boundary);
                    var firstOffset = first.OffsetFrom(frame.Origin);
                    var lastOffset = last.OffsetFrom(frame.Origin);
                    var z0 = frame.ZAxis.Dot(firstOffset);
                    var z1 = frame.ZAxis.Dot(lastOffset);
                    var x0 = frame.XAxis.Dot(firstOffset) / radiusX;
                    var y0 = frame.YAxis.Dot(firstOffset) / radiusY;
                    var x1 = frame.XAxis.Dot(lastOffset) / radiusX;
                    var y1 = frame.YAxis.Dot(lastOffset) / radiusY;
                    var dx = x1 - x0;
                    var dy = y1 - y0;
                    if (Math.Abs(z0) <= tolerance && Math.Abs(z1) <= tolerance)
                    {
                        // A side contained in the conic plane meets the unit circle in the
                        // frame scaled by the semiaxes. Tangencies are filtered in Add.
                        var quadratic = dx * dx + dy * dy;
                        if (quadratic == 0)
                        {
                            Add(Math.Atan2(y0, x0));
                            return;
                        }
                        var linear = x0 * dx + y0 * dy;
                        var constant = x0 * x0 + y0 * y0 - 1;
                        var discriminant = linear * linear - quadratic * constant;
                        if (discriminant < 0)
                            return;
                        var q = -linear - Math.CopySign(Math.Sqrt(discriminant), linear);
                        if (q == 0)
                            AddAt(-linear / quadratic);
                        else
                        {
                            AddAt(q / quadratic);
                            AddAt(constant / q);
                        }
                    }
                    else if (z0 != z1)
                    {
                        // Otherwise the supporting line can meet the conic only where it
                        // crosses the conic plane. Add verifies the point on the actual side.
                        AddAt(z0 / (z0 - z1));
                    }

                    void AddAt(double fraction)
                    {
                        if (!(fraction >= 0 && fraction <= 1))
                            return;
                        Add(Math.Atan2(y0 + fraction * dy, x0 + fraction * dx));
                    }
                }

                void Add(double angle)
                {
                    var shift = (angle - angles.Min) % Math.Tau;
                    if (shift < 0)
                        shift += Math.Tau;
                    if (shift > angles.Length)
                        return;
                    var theta = angles.Min + shift;
                    var t = (theta - phaseOrigin) / phaseScale;
                    if (!range.Contains(t))
                        return;
                    var point = curve.Evaluate(t);
                    var projected = GetParameters(point);
                    if (!domain.Contains(projected, uvTolerance))
                        return;
                    var target = fixedU ? Evaluate(boundary, domain.V.Clamp(projected.Y)) :
                        Evaluate(domain.U.Clamp(projected.X), boundary);
                    if (point.OffsetFrom(target).Length > tolerance ||
                        IsGrazing(t, fixedU ? AxisV : AxisU))
                        return;
                    points.Add(t);
                }
            }
        }

        bool IsGrazing(double parameter, Vector3d edgeDirection)
        {
            const double angle = 1e-4 * (Math.PI / 180);
            var jet = curve.EvaluateJet(parameter, SplineKnotSide.Right);
            var tangent = jet.FirstDerivative;
            return tangent.TryNormalizeDirection(out var along) && edgeDirection.TryNormalizeDirection(out var edge) &&
                along.Cross(edge).Length <= Math.Sin(angle) && tangent.Cross(jet.SecondDerivative).LengthSquared > 1e-24;
        }

        bool IsPointContact(ParameterInterval interval)
        {
            if (interval.Length == 0)
                return false;
            var span = ((RoundedInterval)interval.Max).TightSubtract(interval.Min);
            var length = curve switch
            {
                Line3d line => new RoundedVector3d(line.Direction).ScaledLength().TightMultiply(span).High,
                LineSegment3d line => (new RoundedVector3d(line.End) - new RoundedVector3d(line.Start))
                    .ScaledLength().TightMultiply(span).High,
                Circle3d c => BoundEllipse(c.Radius, span),
                CircularArc3d c => BoundEllipse(c.Circle.Radius, span),
                Ellipse3d e => BoundEllipse(Math.Max(e.XRadius, e.YRadius), span),
                EllipticalArc3d e => BoundEllipse(Math.Max(e.Ellipse.XRadius, e.Ellipse.YRadius),
                    span.TightMultiply(Math.Abs(e.SweepRadians))),
                _ => double.PositiveInfinity,
            };
            return double.IsFinite(length) && length < tolerance;

            static double BoundEllipse(double radius, RoundedInterval angle) =>
                Math.Min(2 * radius, angle.TightMultiply(radius).High);
        }
    }

    private static void ValidateTrimRectangle(Bounds2d rectangle, string parameter)
    {
        if (rectangle.IsInitial || !rectangle.IsValid || !rectangle.Min.IsFinite || !rectangle.Max.IsFinite ||
            !double.IsFinite(rectangle.Width) || !double.IsFinite(rectangle.Height))
            throw new ArgumentOutOfRangeException(parameter);
    }
}
