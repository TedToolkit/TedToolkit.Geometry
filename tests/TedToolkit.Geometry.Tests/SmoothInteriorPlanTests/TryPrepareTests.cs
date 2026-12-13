// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using Fixture = TedToolkit.Geometry.Tests.ExactRoundBuilderTests.ReadSmoothInteriorStationSectionsTests;

namespace TedToolkit.Geometry.Tests.SmoothInteriorPlanTests;

internal sealed class TryPrepareTests
{
    /// <summary>Freezes the original width and encloses the first station derivative jump on the isolated contact pair.</summary>
    [Test]
    public async Task Should_prepare_the_isolated_pinned_cubic_crossing()
    {
        var crossing = Fixture.Crossing(curved: true);
        var definition = Fixture.CreateFixture(curved: true);
        double[] partition = [0, crossing, 1];
        await Assert.That(SmoothInteriorPlan.TryPrepareIsolatedStation(definition, partition, out var plan)).IsTrue();
        await AssertPublicEligibility(definition, partition, plan!, "Curved");
        await Assert.That(plan!.Station.HasValue).IsTrue();
        var station = plan.Station!.Value;
        var width = plan.MaximumHalfWidth;
        var measuredLimit = .5 * Math.Min(crossing, 1 - crossing);
        await Assert.That(station.Min).IsLessThanOrEqualTo(crossing + 2e-14);
        await Assert.That(station.Max).IsGreaterThanOrEqualTo(crossing - 2e-14);
        await Assert.That(station.Length).IsLessThanOrEqualTo(3e-13);
        await Assert.That(width).IsGreaterThan(measuredLimit - 3e-13);
        await Assert.That(2 * width).IsLessThanOrEqualTo(Math.Min(station.Min, 1 - station.Max));

        partition[1] = .5;
        await Assert.That(plan.Station!.Value).IsEqualTo(station);
        await Assert.That(plan.MaximumHalfWidth).IsEqualTo(width);
        await Assert.That(plan.TryReadJumpEnclosure(0, out _)).IsTrue();
        await Assert.That(plan.TryReadJumpEnclosure(1, out _)).IsTrue();
        await Assert.That(plan.TryReadJumpEnclosure(.5, out var jump)).IsTrue();
        await Assert.That(jump.First.Value.ScaledLength().Low).IsGreaterThan(.03);
        await Assert.That(plan.TryReadJumpEnclosure(double.NaN, out _)).IsFalse();
        await Assert.That(plan.TryReadJumpEnclosure(Math.BitIncrement(1), out _)).IsFalse();
    }

    /// <summary>Encloses the near-zero jumps of the nominally flat crossing and measures the uncertainty.</summary>
    [Test]
    public async Task Should_read_zero_jumps_at_the_flat_authored_crossing()
    {
        var definition = Fixture.CreateFixture(curved: false);
        var crossing = Fixture.Crossing(curved: false);
        double[] partition = [0, crossing, 1];
        await Assert.That(ExactRoundBuilder.HasIdenticalCubicKnotSides((BSplineSurface)definition.Second.Surface, alongU: true)).IsFalse();
        await Assert.That(SmoothInteriorPlan.TryPrepareIsolatedStation(definition, partition, out var plan)).IsTrue();
        await AssertPublicEligibility(definition, partition, plan!, "Flat");
        await Assert.That(plan!.TryReadJumpEnclosure(.5, out var jump)).IsTrue();
        var errorCap = 0d;
        foreach (var row in new[] { jump.First, jump.Second })
        {
            foreach (var vector in new[] { row.Value, row.HeightDerivative, row.HeightSecondDerivative })
            {
                await Assert.That(vector.X.Low <= 0 && vector.X.High >= 0 &&
                    vector.Y.Low <= 0 && vector.Y.High >= 0 && vector.Z.Low <= 0 && vector.Z.High >= 0).IsTrue();
                var norm = vector.ScaledLength();
                await Assert.That(norm.IsFinite).IsTrue();
                errorCap = Math.Max(errorCap, norm.High);
            }
        }
        Console.WriteLine($"Near-flat midpoint jump norm upper bound = {errorCap:R}");
    }

    /// <summary>Accepts a redundant cubic knot when the exact span identity proves zero jumps and the rail frames are regular.</summary>
    [Test]
    public async Task Should_publish_a_plan_for_an_exact_redundant_cubic_knot()
    {
        var definition = CreateExactAffineFixture();
        var top = (BSplineSurface)definition.Second.Surface;
        await Assert.That(ExactRoundBuilder.HasIdenticalCubicKnotSides(top, alongU: true)).IsTrue();
        var controls = top.ControlPoints.ToArray();
        controls[2] = controls[2] with { Z = Math.BitIncrement(controls[2].Z) };
        var changed = new BSplineSurface(3, 1, controls, top.KnotsU, top.KnotsV);
        await Assert.That(ExactRoundBuilder.HasIdenticalCubicKnotSides(changed, alongU: true)).IsFalse();

        await Assert.That(SmoothInteriorPlan.TryPrepare(definition, [0, .5, 1], out var plan)).IsTrue();
        await Assert.That(plan!.Station.HasValue).IsTrue();
        await Assert.That(plan.MaximumHalfWidth).IsGreaterThan(.249999999999);
        var zero = new Bounds3d(default(Point3d));
        foreach (var height in new[] { 0d, .5, 1d })
        {
            await Assert.That(plan.TryReadJump(height, out var first, out var second)).IsTrue();
            foreach (var row in new[] { first, second })
            {
                await Assert.That(row.Value).IsEqualTo(zero);
                await Assert.That(row.HeightDerivative).IsEqualTo(zero);
                await Assert.That(row.HeightSecondDerivative).IsEqualTo(zero);
            }
        }
    }

    /// <summary>Preserves the caller's endpoint-only partition as an empty plan.</summary>
    [Test]
    public async Task Should_prepare_an_empty_plan_for_two_endpoints()
    {
        var definition = Fixture.CreateFixture(curved: true);
        await Assert.That(SmoothInteriorPlan.TryPrepareIsolatedStation(definition, [0, 1], out var isolated)).IsTrue();
        await Assert.That(isolated!.HasCompatibleRails()).IsTrue();
        await Assert.That(SmoothInteriorPlan.TryPrepare(definition, [0, 1], out var plan)).IsTrue();
        await Assert.That(plan!.Station.HasValue).IsFalse();
        await Assert.That(plan.MaximumHalfWidth).IsEqualTo(0d);
        await Assert.That(plan.TryReadJump(.5, out _, out _)).IsFalse();
    }

    /// <summary>Rejects an incorrect knot location, a crossing without room, and invalid partitions.</summary>
    [Test]
    public async Task Should_reject_an_unproved_or_unusable_station_partition()
    {
        var definition = Fixture.CreateFixture(curved: true);
        var crossing = Fixture.Crossing(curved: true);
        double[][] rejected =
        [
            [0, Fixture.Crossing(curved: false), 1],
            [Math.BitDecrement(crossing), crossing, 1],
            [0, crossing, crossing, 1],
            [0, crossing, 0],
            [0, double.NaN, 1],
            [-1, crossing, 1],
            [0],
        ];
        foreach (var partition in rejected)
        {
            await Assert.That(SmoothInteriorPlan.TryPrepare(definition, partition, out var plan)).IsFalse();
            await Assert.That(plan).IsNull();
        }
    }

    private static async Task AssertPublicEligibility(HighOrderRoundSurface3d definition, double[] partition,
        SmoothInteriorPlan isolated, string fixture)
    {
        var eligible = isolated.HasCompatibleRails();
        var accepted = SmoothInteriorPlan.TryPrepare(definition, partition, out var published);
        Console.WriteLine($"{fixture} same-crossing rail eligibility = {eligible}");
        await Assert.That(accepted).IsEqualTo(eligible);
        if (!eligible)
        {
            await Assert.That(published).IsNull();
            return;
        }

        await Assert.That(published!.Station).IsEqualTo(isolated.Station);
        await Assert.That(published.MaximumHalfWidth).IsEqualTo(isolated.MaximumHalfWidth);
        await Assert.That(published.TryReadJump(.5, out var first, out var second)).IsTrue();
        await Assert.That(isolated.TryReadJumpEnclosure(.5, out var jump)).IsTrue();
        await CheckBounds(first.Value, jump.First.Value);
        await CheckBounds(first.HeightDerivative, jump.First.HeightDerivative);
        await CheckBounds(first.HeightSecondDerivative, jump.First.HeightSecondDerivative);
        await CheckBounds(second.Value, jump.Second.Value);
        await CheckBounds(second.HeightDerivative, jump.Second.HeightDerivative);
        await CheckBounds(second.HeightSecondDerivative, jump.Second.HeightSecondDerivative);
        await Assert.That(published.TryReadJump(double.NaN, out _, out _)).IsFalse();
        await Assert.That(published.TryReadJump(Math.BitIncrement(1), out _, out _)).IsFalse();

        static async Task CheckBounds(Bounds3d exposed, RoundedVector3d enclosed)
        {
            await Assert.That(exposed.IsBounded).IsTrue();
            await Assert.That(exposed.Min).IsEqualTo(new Point3d(enclosed.X.Low, enclosed.Y.Low, enclosed.Z.Low));
            await Assert.That(exposed.Max).IsEqualTo(new Point3d(enclosed.X.High, enclosed.Y.High, enclosed.Z.High));
        }
    }

    private static HighOrderRoundSurface3d CreateExactAffineFixture()
    {
        var wall = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 0, 8), new(6, 0, 0), new(6, 0, 8)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        double[] greville = [0, 1, 3, 5, 6];
        var controls = new Point3d[10];
        for (var i = 0; i < greville.Length; i++)
        {
            var x = greville[i];
            controls[2 * i] = new(x, 0, Z(x, 0));
            controls[2 * i + 1] = new(x, 8, Z(x, 8));
        }
        var top = new BSplineSurface(3, 1, controls, [0, 0, 0, 0, .5, 1, 1, 1, 1], [0, 0, 1, 1]);
        var normal = new Vector3d(-.25, -.25, 1);
        normal = normal.Divide(normal.Length);
        var y = 2 - 2 * normal.Y;
        var a = Center(1);
        var b = Center(5);
        return ExactRoundBuilder.CreateHighOrderRoundSurface(new(wall, -2), new(top, 2), new LineSegment3d(a, b),
            new BSplineCurve2d(1, [new(a.X / 6, a.Z / 8), new(b.X / 6, b.Z / 8)], [0, 0, 1, 1]),
            new BSplineCurve2d(1, [new(1d / 6, y / 8), new(5d / 6, y / 8)], [0, 0, 1, 1]), 2, tolerance: 1e-11);

        Point3d Center(double x) => new Point3d(x, y, Z(x, y)).Along(normal, 2);
        static double Z(double x, double y) => .25 * (x - 3) + .25 * y;
    }
}
