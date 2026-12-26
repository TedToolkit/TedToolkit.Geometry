// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class SurfaceDropBoundaryMoveTests
{
    private static readonly Bounds2d Domain = new(0, 0, 1, 1);
    private static readonly Vector2d ParameterTolerance = new(1e-6, 1e-6);

    [Test]
    [Arguments("isoline", 10, 1e-5, 1d, 2d, .4, 1e-7, .5e-6, .6, -1e-7)]
    [Arguments("shallow", 100, 1e-5, 9d, 9.05, .45, 9e-6, 1e-7, .501, 1e-7)]
    [Arguments("tight", 100, 1e-12, 1d, 2d, .45, 9e-6, 1e-7, .55, 5e-6)]
    [Arguments("outside", 100, 1e-2, 1d, 2d, .45, -1e-5, 1e-7, .55, 5e-6)]
    [Arguments("refused", 100, 1e-6, 1d, 2d, .45, -1e-5, 1e-7, .55, 5e-6)]
    [Arguments("negative", 10, -1e-3, 1d, 2d, .4, 1e-4, 0d, .6, 2e-4)]
    public async Task Should_match_pinned_boundary_moves_on_every_side(string name, int scale, double budget, double joint,
        double end, double ax, double ay, double ky, double bx, double by)
    {
        var observations = await ReadObservations();
        var support = Plane(scale);
        var repair = new SurfaceDropBoundaryRepair(support, Domain);
        for (var side = 0; side < 4; side++)
        {
            (double Along, double Across)[] coordinates = [(.1, .3), (.2, .2), (ax, ay), (.5, ky), (bx, by), (.8, .2), (.9, .3)];
            var traced = Array.ConvertAll(coordinates, p => Map(side, p.Along, p.Across));
            var accepted = repair.TryRepair(traced, [0, joint, end], ParameterTolerance, budget, out var moved, out var spent);
            await Compare(observations[$"{name}-{side}"], accepted, moved, spent);
            if (accepted)
                await CheckDistance(traced, moved, support, spent);
        }
    }

    [Test]
    [Arguments("fold-net", false, .4, .7)]
    [Arguments("fold-offset", true, .4, .7)]
    [Arguments("fold-offset-local", true, .1, .4)]
    public async Task Should_bound_a_fold_and_refuse_an_offset_discontinuity(string name, bool offset, double start, double end)
    {
        var observations = await ReadObservations();
        var basis = new BSplineSurface(1, 1,
            [new(0, 0, .5), new(0, 1, .5), new(.5, 0, 0), new(.5, 1, 0), new(1, 0, .5), new(1, 1, .5)],
            [0, 0, .5, 1, 1], [0, 0, 1, 1]);
        var repair = new SurfaceDropBoundaryRepair(basis, Domain, offset: offset ? .1 : null);
        Point3d[] traced = [new(start, 0, 0), new(start + .1, -1e-5, 0), new(end - .1, .2, 0), new(end, .3, 0)];
        var accepted = repair.TryRepair(traced, [0, 1], ParameterTolerance, 1, out var moved, out var spent);
        await Compare(observations[name], accepted, moved, spent);
        if (accepted)
            await CheckDistance(traced, moved, offset ? new OffsetSurface3d(basis, .1) : basis, spent);
    }

    [Test]
    public async Task Should_enclose_the_true_differentials_of_a_rational_offset()
    {
        var net = new BSplineSurface(2, 2,
            [new(0, 0, 0), new(0, 2, .9), new(0, 4, 0), new(2.5, 0, 1.2), new(2.5, 2, 3),
                new(2.5, 4, .6), new(5, 0, 0), new(5, 2, 1.5), new(5, 4, .3)],
            [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1], [1, 1.1, 1, .95, 1.05, 1, 1, 1.05, 1]);
        var carrier = new OffsetSurface3d(net, .2);
        var repair = new SurfaceDropBoundaryRepair(net, Domain, offset: .2);
        var bounded = repair.TryBoundPartials(new(.4, .6), new(.4, .6), out var speed);
        await Assert.That(bounded).IsTrue();
        for (var i = 0; i <= 8; i++)
        for (var j = 0; j <= 8; j++)
        {
            var (_, du, dv) = carrier.EvaluateWithDerivatives(.4 + i / 40d, .4 + j / 40d);
            await Assert.That(du.Length).IsLessThanOrEqualTo(speed.X);
            await Assert.That(dv.Length).IsLessThanOrEqualTo(speed.Y);
        }
    }

    [Test]
    public async Task Should_certify_a_rational_sphere_pole_clamp_with_local_span_subdivision()
    {
        // Native near_pole_sphere_clamp_is_certified_by_span_bisection: its sphere is
        // evaluated over its rational NURBS coordinates, with both full axes normalized.
        const double budget = 5.5e-6;
        var sphere = SurfaceOfRevolution3d.CreateSphere(Frame3d.Identity, 5.4)
            .WithStepDomain(new(0, -90, 360, 90)).ToBSplineSurface().Reparameterize(Domain);
        var domain = new Bounds2d(0, .99418644, .0001463895, .99994048);
        Point3d[] traced = [new(0, .999940475, 0), new(.000488319, .999772662, 0),
            new(.000140881, .999604898, 0), new(.000141361, .999437184, 0)];
        var expected = traced.ToArray();
        expected[1] = expected[1] with { X = domain.U.Max };
        var repair = new SurfaceDropBoundaryRepair(sphere, domain);

        // Unrestricted budget takes the first, coarse single-box proof without subdivision.
        await Assert.That(repair.TryRepair(traced, [0, 1], ParameterTolerance, double.PositiveInfinity,
            out var coarseControls, out var coarse)).IsTrue();
        await Assert.That(coarseControls.SequenceEqual(expected)).IsTrue();
        await Assert.That(coarse).IsGreaterThan(budget);

        await Assert.That(repair.TryRepair(traced, [0, 1], ParameterTolerance, budget,
            out var refinedControls, out var refined)).IsTrue();
        await Assert.That(refinedControls.SequenceEqual(expected)).IsTrue();
        await Assert.That(refined).IsGreaterThan(0d);
        await Assert.That(refined).IsLessThanOrEqualTo(budget);

        var oldCurve = new BSplineCurve(3, traced, [0, 0, 0, 0, 1, 1, 1, 1]);
        var newCurve = new BSplineCurve(3, expected, [0, 0, 0, 0, 1, 1, 1, 1]);
        var actual = DistanceAt(.125);
        await Assert.That(actual).IsGreaterThan(0d);
        await Assert.That(refined).IsGreaterThanOrEqualTo(actual);
        await Assert.That(repair.TryRepair(traced, [0, 1], ParameterTolerance, actual / 2, out _, out _)).IsFalse();
        for (var i = 0; i <= 256; i++)
            await Assert.That(DistanceAt(i / 256d)).IsLessThanOrEqualTo(refined);

        double DistanceAt(double parameter)
        {
            var old = oldCurve.Evaluate(parameter);
            var moved = newCurve.Evaluate(parameter);
            var first = sphere.Evaluate(domain.U.Clamp(old.X), domain.V.Clamp(old.Y));
            return first.OffsetFrom(sphere.Evaluate(moved.X, moved.Y)).Length;
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_report_the_cost_of_a_boundary_move_in_the_public_projection(bool trim)
    {
        const double tolerance = 1e-6;
        var source = new BSplineCurve(3,
            [At(0, .05), At(1d / 6, .02), At(1d / 3, 2e-9), At(.5, 1e-9),
                At(2d / 3, 0), At(5d / 6, .02), At(1, .05)],
            [0, 0, 0, 0, .5, .5, .5, 1, 1, 1, 1]);
        var support = Plane(100);
        var drop = (trim ? support.DropAndTrimCurve(source, tolerance) : support.DropCurve(source, tolerance)).Single();
        var trace = drop.Trace.ParameterCurve;
        var left = trace.EvaluateWithDerivative(.5, SplineKnotSide.Left).Derivative;
        var right = trace.EvaluateWithDerivative(.5, SplineKnotSide.Right).Derivative;
        await Assert.That(Math.Abs(left.Y)).IsLessThanOrEqualTo(1e-13);
        await Assert.That(Math.Abs(right.Y)).IsLessThanOrEqualTo(1e-13);
        await Assert.That(drop.MaximumSampledDeviation).IsGreaterThan(1e-9);
        await Assert.That(drop.MaximumSampledDeviation).IsLessThanOrEqualTo(tolerance);
        foreach (var control in trace.ControlPoints.ToArray())
            await Assert.That(Domain.Contains(new Point2d(control.X, control.Y))).IsTrue();
        for (var i = 0; i <= 256; i++)
        {
            var t = i / 256d;
            var distance = drop.Trace.Evaluate(t).OffsetFrom(source.Evaluate(t)).Length;
            await Assert.That(distance).IsLessThanOrEqualTo(drop.MaximumSampledDeviation + 1e-11);
        }

        static Point3d At(double u, double v) => new(u * 100, v * 100, 0);
    }

    [Test]
    public async Task Should_leave_the_original_polygon_untouched_when_cancelled()
    {
        var repair = new SurfaceDropBoundaryRepair(Plane(10), Domain, new CancellationToken(canceled: true));
        Point3d[] polygon = [new(.1, .2, 0), new(.2, -.01, 0), new(.3, .1, 0), new(.4, .2, 0)];
        var snapshot = polygon.ToArray();
        await Assert.That(() => repair.TryRepair(polygon, [0, 1], ParameterTolerance, .01, out _, out _))
            .Throws<OperationCanceledException>();
        await Assert.That(snapshot.SequenceEqual(polygon)).IsTrue();
    }

    private static BSplineSurface Plane(double scale) => new(1, 1,
        [default, new(0, scale, 0), new(scale, 0, 0), new(scale, scale, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);

    private static Point3d Map(int side, double along, double across) => side switch
    {
        0 => new(along, across, 0),
        1 => new(along, 1 - across, 0),
        2 => new(across, along, 0),
        _ => new(1 - across, along, 0),
    };

    private static async Task Compare(double[] expected, bool accepted, Point3d[] moved, double spent)
    {
        await Assert.That(accepted).IsEqualTo(expected[0] == 1);
        await Assert.That(Math.Abs(spent - expected[1])).IsLessThanOrEqualTo(5e-12);
        await Assert.That(moved.Length * 2).IsEqualTo(expected.Length - 2);
        for (var j = 0; j < moved.Length; j++)
        {
            await Assert.That(Math.Abs(moved[j].X - expected[2 + j * 2])).IsLessThanOrEqualTo(1e-13);
            await Assert.That(Math.Abs(moved[j].Y - expected[3 + j * 2])).IsLessThanOrEqualTo(1e-13);
        }
    }

    private static async Task CheckDistance(Point3d[] traced, Point3d[] moved, ISurface3d surface, double bound)
    {
        for (var start = 0; start < traced.Length - 1; start += 3)
        {
            var before = Span(traced, start);
            var after = Span(moved, start);
            for (var i = 0; i <= 32; i++)
            {
                var old = before.Evaluate(i / 32d);
                var next = after.Evaluate(i / 32d);
                var first = surface.Evaluate(Math.Clamp(old.X, 0, 1), Math.Clamp(old.Y, 0, 1));
                var last = surface.Evaluate(next.X, next.Y);
                await Assert.That(first.OffsetFrom(last).Length).IsLessThanOrEqualTo(bound + 1e-12);
            }
        }

        static BSplineCurve Span(Point3d[] points, int start) =>
            new(3, points.AsSpan(start, 4), [0, 0, 0, 0, 1, 1, 1, 1]);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadObservations() =>
        SolidCoreReference.ReadObservations("surface_drop_boundary_moves", "TEDTOOLKIT_SURFACE_DROP_BOUNDARY_MOVES_REFERENCE");
}
