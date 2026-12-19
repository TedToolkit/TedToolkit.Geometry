// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses solidcore-tess/src/ray/face.rs::{trim_spline, same_endpoint, native_trim_join}
// and solidcore-kernel/src/eval/ray_spline.rs::trim_parity. These new rays have no saved Rust observations.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class TessRayCurvedTrimTests
{
    [Test]
    [Arguments(3d, 4d, 12d, -2d, BrepRaySceneOutcome.Hit)]
    [Arguments(3d, 4d, -7d, 2d, BrepRaySceneOutcome.Hit)]
    [Arguments(0d, 0d, 12d, -2d, BrepRaySceneOutcome.Hit)]
    [Arguments(8d, 8d, 12d, -2d, BrepRaySceneOutcome.Miss)]
    [Arguments(6d, 8d, 12d, -2d, BrepRaySceneOutcome.Unresolved)]
    public async Task Should_resolve_the_native_circular_caps_before_and_after_json(double x, double y,
        double z, double dz, BrepRaySceneOutcome expected)
    {
        // The two caps traverse their rational rims in opposite directions. Each ray reaches only
        // the nearer cap. All probes lie inside its rectangular slab, including the exterior (8, 8).
        var cylinder = TessRaySceneFixture.ReadNativeCylinder();
        var reopened = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(cylinder))!;
        reopened.ValidateStructure();
        var direct = await CheckCylinder(cylinder);
        var exchanged = await CheckCylinder(reopened);
        await Assert.That(exchanged).IsEqualTo(direct);

        async Task<(BrepRaySceneResult<int> Result, ulong Cost)> CheckCylinder(BrepRecord record)
        {
            var scene = await Prepare(record, [17, 23, 42], [], 363);
            var origin = new Point3d(x, y, z);
            var direction = new Vector3d(0, 0, dz);
            var work = 8_000_000UL;
            var ok = scene.TryFront(origin, direction, 0, 5, ref work, out var cold, out var error);
            await Assert.That(ok).IsTrue();
            await Assert.That(error).IsEqualTo(BrepRaySceneError.None);
            await Assert.That(cold.Outcome).IsEqualTo(expected);
            if (expected == BrepRaySceneOutcome.Hit)
            {
                await Assert.That(cold.Owner.GetValueOrDefault()).IsEqualTo(dz < 0 ? 23 : 42);
                await CheckCapDepth(cold);
            }
            else
            {
                await Assert.That(cold.Owner).IsNull();
                await Assert.That(cold.Depth).IsNull();
            }

            // The cap and cylindrical wall are both candidates. Arbitration spends two units at once.
            var charge = 8_000_000UL - work;
            work = charge - 1;
            ok = scene.TryFront(origin, direction, 0, 5, ref work, out _, out error);
            await Assert.That(ok).IsFalse();
            await Assert.That(error).IsEqualTo(BrepRaySceneError.ProofWorkExhausted);
            await Assert.That(work).IsEqualTo(1UL);
            work = charge;
            ok = scene.TryFront(origin, direction, 0, 5, ref work, out var warm, out error);
            await Assert.That(ok).IsTrue();
            await Assert.That(error).IsEqualTo(BrepRaySceneError.None);
            await Assert.That(work).IsEqualTo(0UL);
            await Assert.That(warm).IsEqualTo(cold);
            return (cold, charge);
        }
    }

    [Test]
    public async Task Should_distinguish_an_unowned_cap_from_an_opaque_context_cap()
    {
        var cylinder = TessRaySceneFixture.ReadNativeCylinder();
        var foreign = await Prepare(cylinder, [17, null, 42], [], 363);
        var context = await Prepare(BowedSquare(false), [37], [cylinder], 363 + 65);
        await Check(foreign, BrepRaySceneOutcome.Foreign);
        await Check(context, BrepRaySceneOutcome.Occluded);

        static async Task Check(BrepRayScene<int> scene, BrepRaySceneOutcome expected)
        {
            var work = 8_000_000UL;
            var ok = scene.TryFront(new(3, 4, 12), new(0, 0, -2), 0, 5, ref work, out var result, out var error);
            await Assert.That(ok).IsTrue();
            await Assert.That(error).IsEqualTo(BrepRaySceneError.None);
            await Assert.That(result.Outcome).IsEqualTo(expected);
            await Assert.That(result.Owner).IsNull();
            await CheckCapDepth(result);
        }
    }

    private static async Task CheckCapDepth(BrepRaySceneResult<int> result)
    {
        // (12 - 5) / 2 and (0 - (-7)) / 2 are both 3.5 in the supplied ray parameters.
        var interval = result.Depth!.Value;
        await Assert.That(interval.Lower).IsLessThanOrEqualTo(3.5);
        await Assert.That(interval.Upper).IsGreaterThanOrEqualTo(3.5);
        await Assert.That(interval.Upper - interval.Lower).IsLessThan(1e-10);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_use_the_curved_trim_and_reverse_the_complete_piece_sequence(bool reversed)
    {
        var scene = await Prepare(BowedSquare(reversed), [37], [], 65);
        // At x = 3/8 the quadratic is at 15/64. The chord to the knot at x = 1/2 is only
        // at 12/64, so a chord test would incorrectly accept 14/64 as material.
        await CheckSquare(scene, .375, .21875, new(BrepRaySceneOutcome.Miss));
        await CheckSquare(scene, .375, .234375, new(BrepRaySceneOutcome.Unresolved));
        await CheckSquare(scene, .5, .25, new(BrepRaySceneOutcome.Unresolved));
        await CheckSquare(scene, .375, .25, new(BrepRaySceneOutcome.Hit, 37, new(2, 2)));
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_preserve_trim_insertion_and_subdivision_debits_on_retry(bool warm)
    {
        var scene = await Prepare(BowedSquare(false), [37], [], 65);
        var expected = new BrepRaySceneResult<int>(BrepRaySceneOutcome.Hit, 37, new(2, 2));
        if (warm)
            await CheckSquare(scene, .375, .375, expected, 817);

        // 11 candidate units, 64 plane units and 1 + 7 + 16 + 7 to reach the insertion.
        // Grid::insert spends 12*5 + 7, then 8 knots and two copies of three controls.
        foreach (var (initial, remaining) in new[] { (172UL, 66UL), (180UL, 7UL), (183UL, 2UL), (186UL, 2UL) })
            await Exhaust(.375, initial, remaining);

        // Three other trims cost 3*23, bringing us to 256. The bilinear proof costs 464.
        // First parity costs 8*3, and a split of that quadratic costs 8*3*3.
        await Exhaust(.375, 743, 23);
        await Exhaust(.21875, 815, 71);
        // Above the hull, two quadratics and three lines cost 2*24 + 3*16, then one arbitration unit.
        await Exhaust(.375, 816, 0);
        await CheckSquare(scene, .375, .375, expected, 817);

        async Task Exhaust(double y, ulong initial, ulong remaining)
        {
            var work = initial;
            var ok = scene.TryFront(new(.375, y, 2), new(0, 0, -1), 0, 4, ref work, out _, out var error);
            await Assert.That(ok).IsFalse();
            await Assert.That(error).IsEqualTo(BrepRaySceneError.ProofWorkExhausted);
            await Assert.That(work).IsEqualTo(remaining).Because($"initial work {initial}");
        }
    }

    [Test]
    [Arguments(1)]
    [Arguments(-1)]
    public async Task Should_clip_a_shifted_edge_at_either_end_knot_and_prove_the_join(int direction)
    {
        var delta = direction * Math.ScaleB(1, -34);
        var record = ShiftedSquare(delta);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var reopened = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        foreach (var body in new[] { record, reopened })
        {
            var scene = await Prepare(body, [37], [], 65);
            // One knot insertion costs 12*3 + 4 plus one more knot to scan.
            // A single clipped corner costs 96 for the lift, 3 for the band and 16 for parity.
            const ulong cost = 696 + 41 + 115;
            var hit = new BrepRaySceneResult<int>(BrepRaySceneOutcome.Hit, 37, new(2, 2));
            await CheckSquare(scene, .25, .625, hit, cost);
            var work = cost - 1;
            var ok = scene.TryFront(new(.25, .625, 2), new(0, 0, -1), 0, 4, ref work, out _, out var error);
            await Assert.That(ok).IsFalse();
            await Assert.That(error).IsEqualTo(BrepRaySceneError.ProofWorkExhausted);
            await Assert.That(work).IsEqualTo(0UL);
            await CheckSquare(scene, .25, .625, hit, cost);
            await CheckSquare(scene, direction > 0 ? 1 - 1e-7 : 1e-7, 1e-7, new(BrepRaySceneOutcome.Unresolved));
        }
    }

    [Test]
    public async Task Should_keep_a_conflicting_trim_window_or_an_unproved_join_as_a_possible_blocker()
    {
        var delta = Math.ScaleB(1, -34);
        var implicitRange = ShiftedSquare(delta);
        var loop = implicitRange.Loops[0];
        var explicitRange = loop.Trims[0] with { ParameterInterval = new(0, 1) };
        var conflict = implicitRange with { Loops = [loop with { Trims = loop.Trims.SetItem(0, explicitRange) }] };
        foreach (var body in new[] { conflict, ShiftedSquare(1e-6) })
            await CheckSquare(await Prepare(body, [37], [], 65), .25, .625, new(BrepRaySceneOutcome.Unresolved), 89);
        var exact = ShiftedSquare(delta, tolerance: 0);
        await CheckSquare(await Prepare(exact, [37], [], 65), .25, .625, new(BrepRaySceneOutcome.Unresolved));
    }

    private static BrepRecord ShiftedSquare(double delta, double tolerance = 1e-6)
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var square = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(plane, new(0, 0, 1, 1)));
        var spatial = new SplineCurveRecord(1, [default, new(1, 0, 0)], [-delta, -delta, 1 - delta, 1 - delta], []);
        var edge = square.Edges[0] with { Curve = spatial, Start = -delta, End = 1 - delta, Tolerance = tolerance };
        var loop = square.Loops[0];
        var trim = loop.Trims[0] with
        {
            ParameterCurve = new SplineCurve2dRecord(1, [default, new(1, 0)], [0, 0, 1, 1]),
            ParameterInterval = null,
        };
        return square with
        {
            Edges = square.Edges.SetItem(0, edge),
            Loops = [loop with { Trims = loop.Trims.SetItem(0, trim) }],
            Vertices = [.. square.Vertices.Select(v => v with { Tolerance = tolerance })],
        };
    }

    [Test]
    public async Task Should_certify_both_joins_when_equal_positions_have_distinct_homogeneous_controls()
    {
        var body = BowedSquare(false, weight: 2);
        var scene = await Prepare(body, [37], [], 65);
        // Each join needs a 96-unit lift, a 3-unit uncertainty check and a 16-unit connector crossing.
        await CheckSquare(scene, .375, .375, new(BrepRaySceneOutcome.Hit, 37, new(2, 2)), 817 + 2 * (96 + 3 + 16));
    }

    [Test]
    [Arguments(0d)]
    [Arguments(-1d)]
    public async Task Should_keep_a_possible_blocker_for_a_nonpositive_trim_weight(double weight)
    {
        var scene = await Prepare(BowedSquare(false, weight), [37], [], 65);
        // The grid charge precedes positive(). A refused trim cannot clear the candidate.
        await CheckSquare(scene, .375, .21875, new(BrepRaySceneOutcome.Unresolved), 11 + 64 + 1 + 7 + 16 + 1);
    }

    private static async Task<BrepRayScene<int>> Prepare(BrepRecord record, int?[] owners, BrepRecord[] context, ulong budget)
    {
        var ok = BrepRayScene<int>.TryPrepare(record, owners, context, ref budget, out var scene, out var error);
        await Assert.That(ok).IsTrue();
        await Assert.That(error).IsEqualTo(BrepRaySceneError.None);
        await Assert.That(budget).IsEqualTo(0UL);
        return scene!;
    }

    private static async Task CheckSquare(BrepRayScene<int> scene, double x, double y, BrepRaySceneResult<int> expected,
        ulong? budget = null)
    {
        var work = budget ?? 8_000_000UL;
        var ok = scene.TryFront(new(x, y, 2), new(0, 0, -1), 0, 4, ref work, out var result, out var error);
        await Assert.That(ok).IsTrue();
        await Assert.That(error).IsEqualTo(BrepRaySceneError.None);
        await Assert.That(result).IsEqualTo(expected);
        if (budget.HasValue)
            await Assert.That(work).IsEqualTo(0UL);
    }

    // The lower side is y = x(1 - x), represented with one simple interior knot.
    // The spatial edge and its trim share a parameter and reverse together.
    private static BrepRecord BowedSquare(bool reversed, double? weight = null)
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var square = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(plane, new(0, 0, 1, 1)));
        Coordinate2[] points = [new(0, 0), new(.25, .25), new(.75, .25), new(1, 0)];
        if (reversed)
            Array.Reverse(points);
        var spatial = new SplineCurveRecord(2, [.. points.Select(p => new Coordinate3(p.X, p.Y, 0))],
            [0, 0, 0, .5, 1, 1, 1], []);
        CurveRecord uv = weight is { } w
            ? new HomogeneousSplineCurve2dRecord(2, [.. points.Select(p =>
                new HomogeneousCoordinate2(new(p.X * w, p.Y * w), w))], spatial.Knots)
            : new SplineCurve2dRecord(2, [.. points], spatial.Knots);
        var edge = square.Edges[0] with
        {
            Curve = spatial,
            StartVertex = reversed ? 1 : 0,
            EndVertex = reversed ? 0 : 1,
            Tolerance = 1e-6,
        };
        var loop = square.Loops[0];
        var trim = loop.Trims[0] with { ParameterCurve = uv, IsReversed = reversed };
        var body = square with
        {
            Edges = square.Edges.SetItem(0, edge),
            Loops = [loop with { Trims = loop.Trims.SetItem(0, trim) }],
            Vertices = [.. square.Vertices.Select(v => v with { Tolerance = 1e-6 })],
        };
        body.ValidateTopology(requireMatchingTrimParameters: true);
        return body;
    }
}
