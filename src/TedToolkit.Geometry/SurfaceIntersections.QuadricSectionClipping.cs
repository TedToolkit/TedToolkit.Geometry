// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Clips the plane sections in ssi/src/quadric.rs against the bounded charts.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed class QuadricSectionClipper(PreparedSplineIntersectionPatch planeChart, PreparedSplineIntersectionPatch other,
        PlanarSurface3d plane, bool planeFirst, double tolerance, CancellationToken cancellationToken)
    {
        private const double DomainSlack = 1e-12;
        private readonly Bounds2d _planeDomain = planeChart.Surface.ActiveSurfaceBounds;
        private readonly Bounds2d _otherDomain = other.Surface.ActiveSurfaceBounds;
        private readonly double _modelSize = other.Surface.GetControlNetBounds().Size.Length;

        public bool TryClip(ClosedQuadricSection section, SplineAlgebraicForm? form, SplinePatchSearchState? state,
            [NotNullWhen(true)] out SplineTraceIntersection? result)
        {
            result = null;
            if (section.Kind != ClosedQuadricKind.Ellipse)
            {
                SurfaceIntersectionSample[] points = [];
                if (section.Kind == ClosedQuadricKind.Touch && TryContact(section.Point, form, out var point))
                    points = [point];
                result = new([], points, []);
                return true;
            }

            var ellipse = section.Ellipse;
            var cuts = new List<CircleCut>();
            if (!TryAddPlaneCuts(ellipse, cuts) || !TryAddSplineCuts(ellipse, cuts))
                return false;
            var clipped = ClipPeriodicSection(ellipse.Evaluate, cuts, Contains);
            if (state is not null)
                state.ArcsBeforeAssembly += clipped.Arcs.Count(static arc => arc.Length < Math.Tau - AngularRoundoff);
            var curves = new FittedSplineIntersectionTrace[clipped.Arcs.Length];
            for (var i = 0; i < curves.Length; i++)
            {
                if (!TryFitArc(ellipse, clipped.Arcs[i], out var curve))
                {
                    state?.Fail(SplinePatchSearchFailureKind.FitFailed, ellipse.Evaluate(clipped.Arcs[i].Midpoint));
                    return false;
                }
                curves[i] = curve;
            }
            var contacts = new List<SurfaceIntersectionSample>(clipped.Points.Length);
            foreach (var point in clipped.Points)
            {
                if (TryContact(point, form, out var touch))
                    contacts.Add(touch);
            }
            result = new(curves, contacts.ToArray(), []);
            return true;
        }

        private bool Contains(Point3d point)
        {
            cancellationToken.ThrowIfCancellationRequested();
            return TryPlaceOnPlane(point, out _) && TryPlaceOnOther(point, null, tolerance / 4, out _);
        }

        private bool TryContact(Point3d point, SplineAlgebraicForm? form, out SurfaceIntersectionSample sample)
        {
            sample = default;
            if (!TryPlaceOnPlane(point, out var uv))
                return false;
            var foot = point;
            if (other.AnalyticSupport is { } support && TryGetImplicitSurfaceFoot(support, point, out var sphereFoot))
                foot = sphereFoot;
            else if (form is not null && form.TryProjectPoint(point, out var algebraicFoot))
                foot = algebraicFoot;
            if (foot.OffsetFrom(point).Length > tolerance || !TryPlaceOnOther(foot, null, tolerance, out var st))
                return false;
            var a = plane.Evaluate(uv.X, uv.Y);
            var b = other.Surface.Evaluate(st.X, st.Y);
            if (!(a.OffsetFrom(b).Length <= tolerance))
                return false;
            var witness = a.Midpoint(b);
            sample = planeFirst ? new(witness, uv, st) : new(witness, st, uv);
            return true;
        }

        private bool TryAddPlaneCuts(Ellipse3d ellipse, List<CircleCut> cuts)
        {
            if (SurfaceProjector.ProjectPlaneDisplacement(plane, ellipse.Center.OffsetFrom(plane.Origin)) is not { IsFinite: true } center ||
                SurfaceProjector.ProjectPlaneDisplacement(plane, ellipse.Frame.XAxis.Scale(ellipse.XRadius)) is not { IsFinite: true } x ||
                SurfaceProjector.ProjectPlaneDisplacement(plane, ellipse.Frame.YAxis.Scale(ellipse.YRadius)) is not { IsFinite: true } y)
                return false;
            AddCircularRoots(cuts, _planeDomain.Min.X - center.X, x.X, y.X);
            AddCircularRoots(cuts, _planeDomain.Max.X - center.X, x.X, y.X);
            AddCircularRoots(cuts, _planeDomain.Min.Y - center.Y, x.Y, y.Y);
            AddCircularRoots(cuts, _planeDomain.Max.Y - center.Y, x.Y, y.Y);
            return true;
        }

        private bool TryAddSplineCuts(Ellipse3d ellipse, List<CircleCut> cuts)
        {
            var closedU = other.ClosedDirections.HasFlag(SurfaceSeamDirections.U);
            var closedV = other.ClosedDirections.HasFlag(SurfaceSeamDirections.V);
            foreach (var piece in other.Pieces.Span)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var cell = piece.Surface;
                var bounds = cell.ActiveSurfaceBounds;
                var lowU = bounds.Min.X == _otherDomain.Min.X;
                var highU = bounds.Max.X == _otherDomain.Max.X;
                var lowV = bounds.Min.Y == _otherDomain.Min.Y;
                var highV = bounds.Max.Y == _otherDomain.Max.Y;
                if (!(lowU || highU || lowV || highV))
                    continue;
                if (!piece.TryComposeImplicitField(plane, out var field) ||
                    lowU && !AddEdge(cell, field.Polynomial, SurfaceParameterAxis.U, 0, closedU) ||
                    highU && !AddEdge(cell, field.Polynomial, SurfaceParameterAxis.U, 1, closedU) ||
                    lowV && !AddEdge(cell, field.Polynomial, SurfaceParameterAxis.V, 0, closedV) ||
                    highV && !AddEdge(cell, field.Polynomial, SurfaceParameterAxis.V, 1, closedV))
                    return false;
            }
            return true;

            bool AddEdge(BSplineSurface cell, BernsteinSurfacePolynomial polynomial, SurfaceParameterAxis axis, int end, bool seam)
            {
                var coefficients = polynomial.GetIsoparametricCoefficients(axis, end);
                var scale = coefficients.Max(Math.Abs);
                double[] roots = [0, 1];
                if (scale > 0 && !Bezier.TryFindBernsteinRoots(coefficients, 8 * QuadricMachineEpsilon * scale, out roots))
                    return false;
                var domain = cell.ActiveSurfaceBounds;
                foreach (var t in roots)
                {
                    var uv = axis == SurfaceParameterAxis.U ? domain.Evaluate(end, t) : domain.Evaluate(t, end);
                    var point = cell.Evaluate(uv.X, uv.Y);
                    var offset = point.OffsetFrom(ellipse.Center);
                    var x = offset.Dot(ellipse.Frame.XAxis) / ellipse.XRadius;
                    var y = offset.Dot(ellipse.Frame.YAxis) / ellipse.YRadius;
                    if (!(double.IsFinite(x) && double.IsFinite(y)) || (x == 0 && y == 0))
                        continue;
                    var angle = Math.Atan2(y, x);
                    if (ellipse.Evaluate(angle).OffsetFrom(point).Length <= tolerance / 4)
                        cuts.Add(new(NormalizeCircleCut(angle), seam && scale > 0));
                }
                return true;
            }
        }

        private bool TryFitArc(Ellipse3d ellipse, ParameterInterval arc, [NotNullWhen(true)] out FittedSplineIntersectionTrace? fit)
        {
            fit = null;
            var middle = ellipse.EvaluateJet(arc.Midpoint);
            if (!TryPlaceOnPlane(middle.Position, out var uv) ||
                !TryPlaceOnOther(middle.Position, null, tolerance / 4, out var st))
                return false;
            var direction = 1;
            if (TryReadTraceJet(other.Surface, st, allowContinuation: false, out var otherJet) &&
                TryReadTraceJet(planeChart.Surface, uv, allowContinuation: false, out var planeJet))
            {
                var orientation = planeJet.Normal.Cross(otherJet.Normal).Dot(middle.FirstDerivative);
                direction = (planeFirst ? orientation : -orientation) < 0 ? -1 : 1;
            }
            var steps = Math.Max(1, (int)Math.Ceiling(arc.Length / (Math.PI / 2)));
            var controls = new List<Point3d>();
            var weights = new List<double>();
            var otherControls = new List<Point3d>();
            var breaks = new List<double> { 0 };
            var maximumGap = 0d;
            var previousEnd = (Point2d?)null;
            for (var i = 0; i < steps; i++)
            {
                var start = (double)i / steps;
                var end = (double)(i + 1) / steps;
                var angle = arc.Evaluate(direction > 0 ? start : 1 - start);
                var sweep = direction * arc.Length / steps;
                var local = new EllipticalArc3d(ellipse, angle, sweep).ToBSplineCurve();
                var spanControls = local.ControlPoints.ToArray();
                if (i > 0)
                    spanControls[0] = controls[^1];
                if (i == steps - 1 && arc.Length >= Math.Tau - AngularRoundoff && controls.Count > 0)
                    spanControls[^1] = controls[0];
                var span = new BSplineCurve(2, spanControls, [start, start, start, end, end, end], local.Weights);
                if (!Append(span, 0))
                    return false;
            }

            var spatial = new BSplineCurve(2, controls.ToArray(), ClampedKnots(breaks, 2), weights.ToArray()).ElevateDegree(3);
            var (planeTrim, planeGap) = ProjectSectionToPlane(plane, spatial, tolerance, _planeDomain);
            var otherTrim = new BSplineCurve(3, otherControls.ToArray(), ClampedKnots(breaks, 3));
            fit = planeFirst
                ? new(spatial, planeTrim, otherTrim, false, Math.Max(planeGap, maximumGap))
                : new(spatial, otherTrim, planeTrim, false, Math.Max(planeGap, maximumGap));
            return true;

            bool Append(BSplineCurve span, int depth)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var interval = new ParameterInterval(span.DomainStart, span.DomainEnd);
                if (!TryPlaceOnOther(span.Evaluate(interval.Midpoint), previousEnd, tolerance / 4, out var seed))
                    return false;
                var startUv = previousEnd.GetValueOrDefault();
                if ((previousEnd.HasValue || TryPlaceOnOther(span.Evaluate(interval.Min), seed, tolerance / 4, out startUv)) &&
                    TryPlaceOnOther(span.Evaluate(interval.Evaluate(1d / 3)), seed, tolerance / 4, out var one) &&
                    TryPlaceOnOther(span.Evaluate(interval.Evaluate(2d / 3)), seed, tolerance / 4, out var two) &&
                    TryPlaceOnOther(span.Evaluate(interval.Max), seed, tolerance / 4, out var endUv))
                {
                    // Interpolate interior UVs and keep the entire Bézier trim in its chart.
                    var inner1 = _otherDomain.Clamp(SolveInterior(one, two, startUv, endUv));
                    var inner2 = _otherDomain.Clamp(SolveInterior(two, one, endUv, startUv));
                    Point3d[] uvControls = [UvPoint(startUv), UvPoint(inner1), UvPoint(inner2), UvPoint(endUv)];
                    var trim = new BSplineCurve(3, uvControls,
                        [interval.Min, interval.Min, interval.Min, interval.Min, interval.Max, interval.Max, interval.Max, interval.Max]);
                    var gap = 0d;
                    for (var i = 0; i <= 8; i++)
                    {
                        var t = interval.Evaluate(i / 8d);
                        var q = trim.Evaluate(t);
                        gap = Math.Max(gap, span.Evaluate(t).OffsetFrom(other.Surface.Evaluate(q.X, q.Y)).Length);
                    }
                    if (gap <= tolerance / 2)
                    {
                        var skip = controls.Count == 0 ? 0 : 1;
                        controls.AddRange(span.ControlPoints[skip..]);
                        weights.AddRange(span.Weights[skip..]);
                        otherControls.AddRange(uvControls.AsSpan(skip));
                        breaks.Add(interval.Max);
                        maximumGap = Math.Max(maximumGap, gap);
                        previousEnd = endUv;
                        return true;
                    }
                }
                if (depth == 18 || !(interval.Min < interval.Midpoint && interval.Midpoint < interval.Max))
                    return false;
                var (left, right) = span.Split(interval.Midpoint);
                return Append(left, depth + 1) && Append(right, depth + 1);
            }

            static Point2d SolveInterior(Point2d forward, Point2d back, Point2d start, Point2d end) =>
                start.Along(forward.OffsetFrom(start), 3).Along(back.OffsetFrom(start), -1.5).Along(end.OffsetFrom(start), 1d / 3);

            static Point3d UvPoint(Point2d p) => new(p.X, p.Y, 0);
        }

        private bool TryPlaceOnPlane(Point3d point, out Point2d uv)
        {
            uv = default;
            if (SurfaceProjector.ProjectPlaneDisplacement(plane, point.OffsetFrom(plane.Origin)) is not { IsFinite: true } found ||
                DomainMargin(_planeDomain, found) < -DomainSlack)
                return false;
            uv = _planeDomain.Clamp(found);
            return true;
        }

        private bool TryPlaceOnOther(Point3d point, Point2d? hint, double maximumGap, out Point2d uv)
        {
            uv = default;
            if (other.AnalyticSupport is SphereSurface3d &&
                TryLocateRadialChart(other, point, hint, _modelSize, maximumGap, DomainSlack, out var radial, out _))
            {
                if (radial is not { } parameters)
                    return false;
                uv = parameters;
                return true;
            }

            if (!other.TryPlacePoint(point, out var found, hint ?? _otherDomain.Midpoint) ||
                DomainMargin(_otherDomain, found) < -DomainSlack)
                return false;
            uv = _otherDomain.Clamp(found);
            return other.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length <= maximumGap;
        }
    }
}
