// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the bounded intersection cases and the #4547 nets from solidcore-ssi/src/lib.rs.

using static TedToolkit.Geometry.SurfaceIntersections;

namespace TedToolkit.Geometry.Tests;

internal sealed class BoundedSplineParityTests
{
    private const double Tolerance = 1e-5;
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);
    private static readonly Bounds2d PlaneBox = new(-3, -3, 3, 3);

    // issue_4547_wavy_bspline_coincident_identical_reversed_and_subpatch
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_trace_the_entire_wavy_boundary_before_visiting_cell_pairs(
        bool reverse, CancellationToken cancellationToken)
    {
        var parent = Wave();
        var other = reverse ? parent.ReverseV().Reparameterize(new(-5, 3, -3, 4)) : Wave();
        Point2d ToOther(Point2d q) => reverse ? new(2 * q.X - 5, 4 - q.Y) : q;
        var hit = await CheckRim(parent, other, Unit, ToOther, false, cancellationToken);
        var cells = hit.Overlaps.ToArray();
        await Assert.That(cells.Length).IsEqualTo(64);
        var expected = new HashSet<SplineSurfaceOverlap>();
        for (var i = 0; i < 16; i++)
        for (var j = 0; j < 4; j++)
        {
            var cell = new Bounds2d(i / 16d, j / 4d, (i + 1) / 16d, (j + 1) / 4d);
            expected.Add(new(cell, new(ToOther(cell.Min), ToOther(cell.Max))));
        }
        await Assert.That(expected.SetEquals(cells)).IsTrue();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_retain_both_charts_of_the_exact_swapped_subpatch(
        bool swapInputs, CancellationToken cancellationToken)
    {
        var parent = Dyadic();
        var window = new Bounds2d(0, 0, .5, .5);
        var child = Subpatch(parent, window);
        var hit = await CheckRim(parent, child, window, ToSubpatch, swapInputs, cancellationToken);
        var overlap = hit.Overlaps.ToArray().Single();
        await Assert.That(swapInputs ? overlap.SecondDomain : overlap.FirstDomain).IsEqualTo(window);
        await Assert.That(swapInputs ? overlap.FirstDomain : overlap.SecondDomain).IsEqualTo(new Bounds2d(2, -1.25, 2.75, -1));
    }

    [Test]
    public async Task Should_bound_the_rounded_middle_subpatch_without_claiming_zero_gap(CancellationToken cancellationToken)
    {
        var parent = Wave();
        var window = new Bounds2d(.25, .25, .75, .75);
        var child = Subpatch(parent, window);
        var cover = parent.CoverCoincidentSurface(child, 1e-9, cancellationToken: cancellationToken);
        await Assert.That(cover.Status).IsEqualTo(CoincidentSurfaceCoverStatus.Covered);
        await Assert.That(cover.MaximumGap.GetValueOrDefault()).IsGreaterThan(0);
        await Assert.That(cover.MaximumGap.GetValueOrDefault()).IsLessThanOrEqualTo(1e-9);
        var map = new SurfaceCoverMap(new(2.375, -1.375, 3.125, -1.125), window, SwapAxes: true, ReverseU: true);
        await Assert.That(cover.OtherMap.GetValueOrDefault()).IsEqualTo(map);
    }

    // All four boundary curves still agree. A small interior change rules out exact coincidence.
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_not_publish_a_region_from_proximity_alone(bool crop, CancellationToken cancellationToken)
    {
        var parent = crop ? Dyadic() : Wave();
        var child = crop ? Subpatch(parent, new(0, 0, .5, .5)) : parent.ReverseV().Reparameterize(new(-5, 3, -3, 4));
        var controls = child.ControlPoints.ToArray();
        var index = child.ControlPointCountV + 1;
        controls[index] = controls[index] with { Z = controls[index].Z + 1e-8 };
        var moved = new BSplineSurface(3, 3, controls, child.KnotsU, child.KnotsV);
        var search = SearchSplinePatchSets([PrepareSplineIntersectionPatch(parent)], [PrepareSplineIntersectionPatch(moved)],
            Tolerance, maximumCellPairs: 0, cancellationToken: cancellationToken);
        await Assert.That(search.Intersection).IsNull();
        await Assert.That(search.Failure.GetValueOrDefault().Kind).IsEqualTo(SplinePatchSearchFailureKind.CellPairBudgetExceeded);
    }

    private static async Task<SplineSurfaceIntersection> CheckRim(BSplineSurface parent, BSplineSurface child,
        Bounds2d window, Func<Point2d, Point2d> map, bool swap, CancellationToken token)
    {
        var (a, b) = swap ? (child, parent) : (parent, child);
        var hit = IntersectSplines(a, a.ActiveSurfaceBounds, b, b.ActiveSurfaceBounds, Tolerance);
        await Assert.That(hit.Points.Length + hit.Junctions.Length + hit.OverlapPolygons.Length).IsEqualTo(0);
        var rim = hit.Curves.ToArray().Single();
        await Assert.That(rim.Kind).IsEqualTo(SplineSectionKind.CoincidentBoundary);
        await Assert.That(Math.Max(rim.FirstLiftDeviationBound, rim.SecondLiftDeviationBound)).IsLessThanOrEqualTo(Tolerance);
        await Sample(rim.Curve, rim.FirstParameters, rim.SecondParameters);

        var first = PrepareSplineIntersectionPatch(a);
        var second = PrepareSplineIntersectionPatch(b);
        var search = SearchSplinePatchSets([first], [second], Tolerance, maximumCellPairs: 0, cancellationToken: token);
        await Assert.That(search.Failure).IsNull();
        await Assert.That(search.Statistics.VisitedCellPairs).IsEqualTo(0L);
        var closed = search.Intersection!.Curves.ToArray().Single();
        await Assert.That(closed.IsClosed).IsTrue();
        await Assert.That(closed.Pieces.ToArray().Single().Trace.IsCoincidentBoundary).IsTrue();

        // Exercise the public fitted path as well as the bounded chart and patch-set entry points.
        await Assert.That(TryIntersectSplineTraces(first, second, Tolerance, out var fitted, token)).IsTrue();
        await Assert.That(fitted!.Points.Length + fitted.Junctions.Length).IsEqualTo(0);
        var piece = fitted.Curves.ToArray().Single();
        await Assert.That(piece.IsCoincidentBoundary).IsTrue();
        await Assert.That(piece.MaximumSampledDeviation).IsLessThanOrEqualTo(Tolerance);
        await Sample(piece.Curve, piece.FirstParameters, piece.SecondParameters);
        return hit;

        async Task Sample(BSplineCurve curve, BSplineCurve left, BSplineCurve right)
        {
            var (source, target) = swap ? (right, left) : (left, right);
            var stations = curve.Knots.ToArray().Distinct().ToArray();
            var sides = new HashSet<int>();
            var worst = 0d;
            var mappingError = 0d;
            for (var i = 1; i < stations.Length; i++)
            for (var k = 0; k <= 8; k++)
            {
                var t = double.Lerp(stations[i - 1], stations[i], k / 8d);
                var uv = Parameters(source, t, window);
                var st = Parameters(target, t, child.ActiveSurfaceBounds);
                var p = curve.Evaluate(t);
                worst = Math.Max(worst, Gap(p, parent.Evaluate(uv.X, uv.Y)));
                worst = Math.Max(worst, Gap(p, child.Evaluate(st.X, st.Y)));
                mappingError = Math.Max(mappingError, map(uv).DistanceTo(st));
                double[] distances = [uv.X - window.Min.X, window.Max.X - uv.X, uv.Y - window.Min.Y, window.Max.Y - uv.Y];
                var edge = Array.IndexOf(distances, distances.Min());
                if (distances[edge] > 1e-9)
                    throw new InvalidOperationException($"Interior witness {uv} on a region boundary.");
                if (k == 4)
                    sides.Add(edge);
            }
            await Assert.That(sides.Count).IsEqualTo(4);
            await Assert.That(mappingError).IsLessThan(1e-9);
            await Assert.That(worst).IsLessThan(Tolerance);
            await Assert.That(Gap(curve.Evaluate(curve.DomainStart), curve.Evaluate(curve.DomainEnd))).IsLessThan(1e-9);
        }
    }

    // patches/intersect.rs::{trace_leaf, settle, march, exit_point}. Check the two
    // pole exits, the opposite copies of a seam and a closed interior section.
    [Test]
    [Arguments("a_great_circle_through_the_poles")]
    [Arguments("an_ellipse_across_the_seam")]
    [Arguments("plane_cuts_a_sphere_in_one_circle")]
    public async Task Should_place_both_uv_traces_at_the_exit_of_each_crossing(string name, CancellationToken cancellationToken)
    {
        var poles = name == "a_great_circle_through_the_poles";
        var seam = name == "an_ellipse_across_the_seam";
        var plane = poles ? new PlanarSurface3d(default, new(0, 1, 0), new(0, 0, 1)) :
            seam ? new PlanarSurface3d(new(0, 0, .2), new(1, 0, -.3), new(0, 1, -.1)) :
            new PlanarSurface3d(new(0, 0, .5), new(1, 0, 0), new(0, 1, 0));
        var planar = PrepareAnalyticIntersectionPatch(plane, PlaneBox);
        var radial = seam ? PrepareAnalyticIntersectionPatch(SurfaceSplineForm.CreateOnOwnArcs(
            new CylinderFaceLabel(Frame3d.Identity, 1), new(0, -2, Math.Tau, 2))) : Sphere();
        var (first, second) = seam ? (radial, planar) : (planar, radial);
        await Assert.That(TryIntersectSplineTraces(first, second, 1e-6, out var hit, cancellationToken)).IsTrue();
        await Assert.That(hit!.Junctions.Length + hit.Points.Length).IsEqualTo(0);
        var pieces = hit.Curves.ToArray();
        await Assert.That(pieces.Length).IsEqualTo(poles ? 2 : 1);
        var bound = poles ? 1e-6 : 1e-7;
        var meridians = new HashSet<int>();
        foreach (var piece in pieces)
        {
            await Assert.That(piece.IsCoincidentBoundary || piece.IsTangent).IsFalse();
            await Assert.That(piece.MaximumSampledDeviation).IsLessThan(bound);
            var span = new ParameterInterval(piece.Curve.DomainStart, piece.Curve.DomainEnd);
            var a = piece.Curve.Evaluate(span.Min);
            var b = piece.Curve.Evaluate(span.Max);
            if (poles)
            {
                await Assert.That(Math.Abs(a.Z - b.Z)).IsEqualTo(2d).Within(bound);
                meridians.Add(Math.Sign(piece.Curve.Evaluate(span.Midpoint).Y));
            }
            else
                await Assert.That(Gap(a, b)).IsLessThan(bound);
            if (seam)
            {
                var delta = piece.FirstParameters.Evaluate(span.Min).X - piece.FirstParameters.Evaluate(span.Max).X;
                await Assert.That(Math.Abs(delta)).IsEqualTo(radial.Surface.ActiveSurfaceBounds.Width).Within(1e-9);
            }
            var worst = 0d;
            for (var i = 0; i <= 400; i++)
            {
                var t = span.Evaluate(i / 400d);
                var point = piece.Curve.Evaluate(t);
                var uv = Parameters(piece.FirstParameters, t, first.Surface.ActiveSurfaceBounds);
                var st = Parameters(piece.SecondParameters, t, second.Surface.ActiveSurfaceBounds, poles ? 0 : 1e-9);
                var error = poles ? Math.Max(Math.Abs(point.X), Math.Abs(double.Hypot(point.Y, point.Z) - 1)) :
                    seam ? Math.Max(Math.Abs(double.Hypot(point.X, point.Y) - 1),
                        Math.Abs(.3 * point.X + .1 * point.Y + point.Z - .2) / Math.Sqrt(1.1)) :
                    Math.Max(Math.Abs(point.Z - .5), Math.Abs(double.Hypot(point.X, point.Y) - Math.Sqrt(.75)));
                worst = Math.Max(worst, error);
                worst = Math.Max(worst, Gap(point, first.Surface.Evaluate(uv.X, uv.Y)));
                worst = Math.Max(worst, Gap(point, second.Surface.Evaluate(st.X, st.Y)));
            }
            await Assert.That(worst).IsLessThan(bound);
        }
        if (poles)
            await Assert.That(meridians.SetEquals([-1, 1])).IsTrue();
    }

    [Test]
    public async Task Should_report_the_single_polar_touch_without_a_spurious_crossing(CancellationToken cancellationToken)
    {
        var plane = PrepareAnalyticIntersectionPatch(new PlanarSurface3d(new(0, 0, 1), new(1, 0, 0), new(0, 1, 0)), PlaneBox);
        var sphere = Sphere();
        await Assert.That(TryIntersectSplineTraces(plane, sphere, 1e-6, out var hit, cancellationToken)).IsTrue();
        await Assert.That(hit!.Curves.Length + hit.Junctions.Length).IsEqualTo(0);
        var point = hit.Points.ToArray().Single();
        await Assert.That(Gap(point.Point, new(0, 0, 1))).IsLessThan(1e-7);
        await Assert.That(Gap(point.Point, plane.Surface.Evaluate(point.FirstParameters.X, point.FirstParameters.Y))).IsLessThan(1e-7);
        await Assert.That(Gap(point.Point, sphere.Surface.Evaluate(point.SecondParameters.X, point.SecondParameters.Y))).IsLessThan(1e-7);
    }

    private static PreparedSplineIntersectionPatch Sphere() => PrepareAnalyticIntersectionPatch(
        SurfaceSplineForm.CreateOnOwnArcs(new SphereFaceLabel(Frame3d.Identity, 1), new(0, -Math.PI / 2, Math.Tau, Math.PI / 2)));

    private static Point2d Parameters(BSplineCurve curve, double t, Bounds2d box, double slack = 1e-9)
    {
        var p = curve.Evaluate(t);
        var uv = new Point2d(p.X, p.Y);
        return box.Contains(uv, slack) ? box.Clamp(uv) :
            throw new InvalidOperationException($"UV {uv} outside {box} at {t:R}.");
    }

    private static double Gap(Point3d a, Point3d b) => a.OffsetFrom(b).Length;
    private static Point2d ToSubpatch(Point2d p) => new(2 + 1.5 * p.Y, -1 - .5 * p.X);
    private static BSplineSurface Subpatch(BSplineSurface parent, Bounds2d box) =>
        parent.Extract(box).ReverseU().SwapUV().Reparameterize(new(ToSubpatch(box.Min), ToSubpatch(box.Max)));

    private static BSplineSurface Wave() => new(3, 3, (from i in Enumerable.Range(0, 19)
        from j in Enumerable.Range(0, 7)
        let x = -45d + 5 * i
        let y = -45d + 15 * j
        select new Point3d(x, y, 48 + 3 * Math.Sin(x / 20) + 2.5 * Math.Cos(y / 18) + 1.2 * Math.Sin((x + y) / 25)))
        .ToArray(), Knots(16), Knots(4));

    private static BSplineSurface Dyadic() => new(3, 3, (from i in Enumerable.Range(0, 5)
        from j in Enumerable.Range(0, 5)
        let x = -20d + 10 * i
        let y = -16d + 8 * j
        select new Point3d(x, y, 40 + x * x / 16 - y * y / 32 + x * y / 32)).ToArray(), Knots(2), Knots(2));

    private static double[] Knots(int spans) =>
        [0, 0, 0, .. Enumerable.Range(0, spans + 1).Select(i => (double)i / spans), 1, 1, 1];
}
