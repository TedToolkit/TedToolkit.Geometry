// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the planar boundary history cases in solidcore-ops/tests/prism.rs.

using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.PlanarProfileOperationsTests;

internal sealed class PlanarRegionBooleanHistoryTests
{
    // SolidCore prism.rs::apart_face_working and apart_regions_working (e0bc42b).
    // solidcore-ops/tests/prism.rs::slotted_plate and both feature=profile intersections.
    [Test]
    public async Task Should_preserve_the_sixteen_fixed_slots_as_holes_and_as_independent_regions()
    {
        var slots = (from i in Enumerable.Range(0, 4)
                     from j in Enumerable.Range(0, 4)
                     let x = 10 + 20 * i
                     let y = 10 + 12 * j
                     select Polygon(new(x, y), new(x, y + 4), new(x + 6, y + 4), new(x + 6, y))).ToArray();
        var outline = Rect(0, 0, 100, 60);
        var narrow = outline with { Holes = [.. slots.Select(slot => slot.Outer)] };
        var wide = Rect(0, 0, 101, 60) with { Holes = narrow.Holes };
        var match = PlanarProfileOperations.Boolean([narrow], [wide], PlanarBooleanOperation.Intersection, 1e-7).Single();
        await Assert.That(match.Holes.Length).IsEqualTo(16);
        await Assert.That(PlanarProfileConverter.ToKernel(match).GetSignedArea().Value).IsEqualTo(5616d).Within(1e-6);

        var windows = PlanarProfileOperations.Boolean(slots, [outline], PlanarBooleanOperation.Intersection, 1e-7);
        await Assert.That(windows.Length).IsEqualTo(16);
        await Assert.That(windows.Sum(item => PlanarProfileConverter.ToKernel(item).GetSignedArea().Value))
            .IsEqualTo(384d).Within(1e-6);
    }

    [Test]
    public async Task Should_batch_isolated_slots_and_preserve_the_original_hole_addresses()
    {
        var sheet = Rect(0, 0, 100, 20) with
        {
            Holes = [.. Enumerable.Range(0, 30).Select(i => Rect(2 + 3 * i, 2, 3 + 3 * i, 18).Outer)],
        };
        var clip = Rect(-1, -1, 101, 21);
        var result = (await Combine([sheet], [clip], PlanarBooleanOperation.Intersection)).Single();
        await Assert.That(Area(result)).IsEqualTo(1520d).Within(1e-9);
        await Assert.That(result.HoleSources.Length).IsEqualTo(30);
        var owners = new HashSet<int>();
        foreach (var hole in result.HoleSources)
        {
            var addresses = hole.Select(source => source!.Value.Single()).ToArray();
            await Assert.That(addresses.All(source => source.IsWhole && source.Operand == 0 && source.Region == 0)).IsTrue();
            await Assert.That(addresses.Select(source => source.Segment).Order().SequenceEqual([0, 1, 2, 3])).IsTrue();
            owners.Add(addresses.Select(source => source.Hole!.Value).Distinct().Single());
        }
        await Assert.That(owners.Count).IsEqualTo(30);
    }

    [Test]
    public async Task Should_only_batch_separate_faces_and_keep_interacting_and_outside_slots_for_subtraction()
    {
        var panel = Rect(0, 0, 20, 10) with
        {
            Holes = [Rect(2, 2, 3, 6).Outer, Rect(5, 2, 6, 6).Outer, Rect(8, 2, 10, 6).Outer,
                Rect(9, 2, 11, 6).Outer, Rect(14, 12, 15, 14).Outer],
        };
        var frame = Rect(-1, -1, 21, 11);
        var kept = (await Combine([panel], [frame], PlanarBooleanOperation.Intersection)).Single();
        await Assert.That(Area(kept)).IsEqualTo(180d).Within(1e-9);
        await Assert.That(kept.Region.Holes.Length).IsEqualTo(3);

        var parts = new[] { Rect(9, 2, 11, 6), Rect(5, 2, 6, 6), Rect(8, 2, 10, 6), Rect(2, 2, 3, 6) };
        var cut = await Combine([frame], parts, PlanarBooleanOperation.Difference);
        await Assert.That(cut.Single().Region.Holes.Length).IsEqualTo(3);
        await Assert.That(Area(cut.Single())).IsEqualTo(244d).Within(1e-9);
    }

    [Test]
    public async Task Should_name_each_source_of_a_clipped_intersection_in_canonical_order()
    {
        var first = Rect(0, 0, 10, 10);
        var second = Rect(5, -5, 15, 5);
        var region = (await Combine([first], [second], PlanarBooleanOperation.Intersection)).Single();
        await Assert.That(Area(region)).IsEqualTo(25d).Within(1e-12);
        await Assert.That(region.OuterSources.Length).IsEqualTo(4);
        await Assert.That(region.HoleSources.IsEmpty).IsTrue();
        await AssertSources(region.OuterSources[0], new PlanarProfileBoundarySourceRecord(0, 0, null, 0, false));
        await AssertSources(region.OuterSources[1], new PlanarProfileBoundarySourceRecord(0, 0, null, 1, false));
        await AssertSources(region.OuterSources[2], new PlanarProfileBoundarySourceRecord(1, 0, null, 2, false));
        await AssertSources(region.OuterSources[3], new PlanarProfileBoundarySourceRecord(1, 0, null, 3, false));
    }

    [Test]
    public async Task Should_keep_both_exact_whole_sources_of_coincident_rectangles()
    {
        var rectangle = Rect(0, 0, 10, 10);
        var region = (await Combine([rectangle], [rectangle], PlanarBooleanOperation.Union)).Single();
        await Assert.That(Area(region)).IsEqualTo(100d).Within(1e-12);
        await Assert.That(region.OuterSources.Length).IsEqualTo(4);
        for (var i = 0; i < 4; i++)
            await AssertSources(region.OuterSources[i], new(0, 0, null, i, true), new(1, 0, null, i, true));
    }

    [Test]
    public async Task Should_preserve_original_slots_after_outer_and_hole_winding_changes()
    {
        var ccw = Rect(0, 0, 10, 10).Outer;
        var clockwise = new PlanarProfileLoopRecord([.. ccw.Segments.Reverse().Cast<ProfileLineRecord>()
            .Select(line => new ProfileLineRecord(line.End, line.Start))]);
        var hole = Rect(2, 2, 4, 4).Outer;
        var authored = new PlanarProfileRegionRecord(clockwise, [hole]);
        var region = (await Combine([authored], [Rect(-1, -1, 11, 11)], PlanarBooleanOperation.Intersection)).Single();
        await Assert.That(Area(region)).IsEqualTo(96d).Within(1e-12);
        await CheckLoop(region.Region.Outer, region.OuterSources, clockwise, null);
        await CheckLoop(region.Region.Holes.Single(), region.HoleSources.Single(), hole, 0);

        static async Task CheckLoop(PlanarProfileLoopRecord geometry,
            ImmutableArray<ImmutableArray<PlanarProfileBoundarySourceRecord>?> history, PlanarProfileLoopRecord input, int? holeIndex)
        {
            await Assert.That(history.Length).IsEqualTo(geometry.Segments.Length);
            for (var i = 0; i < history.Length; i++)
            {
                await Assert.That(history[i].HasValue).IsTrue();
                var source = history[i]!.Value.Single();
                await Assert.That((source.Operand, source.Region, source.Hole)).IsEqualTo((0, 0, holeIndex));
                await Assert.That(source.IsWhole).IsTrue();
                var line = (ProfileLineRecord)geometry.Segments[i];
                var original = (ProfileLineRecord)input.Segments[source.Segment];
                await Assert.That(line == original || line.Start == original.End && line.End == original.Start).IsTrue();
            }
        }
    }

    [Test]
    public async Task Should_keep_empty_operand_authored_geometry_and_exact_source_slots()
    {
        var original = Rect(0, 0, 10, 10);
        var region = PlanarProfileOperations.BooleanWithHistory([], [original], PlanarBooleanOperation.Union, maximumWork: 0).Single();
        await Assert.That(ReferenceEquals(region.Region, original)).IsTrue();
        for (var i = 0; i < region.OuterSources.Length; i++)
            await AssertSources(region.OuterSources[i], new PlanarProfileBoundarySourceRecord(1, 0, null, i, true));
        await Assert.That(PlanarProfileOperations.BooleanWithHistory([], [original], PlanarBooleanOperation.Intersection, maximumWork: 0).IsEmpty).IsTrue();
    }

    [Test]
    public async Task Should_keep_sources_through_a_straight_join_and_not_claim_an_unproved_restriction()
    {
        PlanarProfileRegionRecord[] joined = [Rect(0, 0, 5, 10), Rect(5, 0, 10, 10)];
        var kept = (await Combine(joined, [Rect(-1, -1, 11, 11)], PlanarBooleanOperation.Intersection)).Single();
        await Assert.That(Area(kept)).IsEqualTo(100d).Within(1e-12);
        await AssertSources(kept.OuterSources[0], new(0, 0, null, 0, true), new(0, 1, null, 0, true));
        var clipped = (await Combine(joined, [Rect(-1, -1, 2, 11)], PlanarBooleanOperation.Intersection)).Single();
        await Assert.That(Area(clipped)).IsEqualTo(20d).Within(1e-12);
        await Assert.That(clipped.OuterSources[0]).IsNull();
        await AssertSources(clipped.OuterSources[1], new PlanarProfileBoundarySourceRecord(1, 0, null, 1, false));
        await Assert.That(clipped.OuterSources[2]).IsNull();
        await AssertSources(clipped.OuterSources[3], new PlanarProfileBoundarySourceRecord(0, 0, null, 3, true));
    }

    [Test]
    public async Task Should_report_a_tolerance_overlap_as_unknown_when_the_paired_run_cannot_be_proved()
    {
        var first = Rect(0, 0, 10, 10);
        var almost = Rect(0, 0, 10, 10 + 5e-9);
        var region = (await Combine([first], [almost], PlanarBooleanOperation.Union)).Single();
        await AssertSources(region.OuterSources[0], new(0, 0, null, 0, true), new(1, 0, null, 0, true));
        await Assert.That(region.OuterSources[2]).IsNull();
    }

    [Test]
    public async Task Should_not_claim_a_tilted_peer_whose_two_clipped_endpoints_round_to_the_primary_line()
    {
        var y = Math.ScaleB(1, 24);
        var primary = Rect(1, y, 2, y + 2);
        var peer = RampBottom(y);
        var source = PlanarProfileConverter.ToKernel(peer).Outer.Segments[0];
        await Assert.That(source.End.Y).IsGreaterThan(y);
        await Assert.That(source.Evaluate(.1)).IsEqualTo(new Point2d(1, y));
        await Assert.That(source.Evaluate(.2)).IsEqualTo(new Point2d(2, y));

        var region = (await Combine([primary], [peer], PlanarBooleanOperation.Intersection)).Single();
        await Assert.That(region.Region.Outer.Segments[0]).IsEqualTo(primary.Outer.Segments[0]);
        await Assert.That(region.OuterSources[0]).IsNull();
        await AssertSources(region.OuterSources[2], new PlanarProfileBoundarySourceRecord(0, 0, null, 2, true));
    }

    [Test]
    public async Task Should_not_claim_a_clipped_line_when_the_emitted_endpoints_are_off_its_authored_support()
    {
        var y = Math.ScaleB(1, 24);
        var source = RampBottom(y);
        var cutter = Rect(1, y - 2, 2, y + 6);
        var region = (await Combine([source], [cutter], PlanarBooleanOperation.Intersection)).Single();
        var output = (ProfileLineRecord)region.Region.Outer.Segments[0];
        await Assert.That(output.Start).IsEqualTo(new Coordinate2(1, y));
        await Assert.That(output.End).IsEqualTo(new Coordinate2(2, y));
        var authored = (ProfileLineRecord)source.Outer.Segments[0];
        // The emitted endpoints have zero rise, while the represented source line rises for every X > 0.
        await Assert.That(authored.End.Y - authored.Start.Y).IsGreaterThan(0d);
        await Assert.That(region.OuterSources[0]).IsNull();
        await AssertSources(region.OuterSources[2], new PlanarProfileBoundarySourceRecord(0, 0, null, 2, false));
    }

    [Test]
    public async Task Should_name_the_source_of_an_exact_diagonal_clip()
    {
        var source = Polygon(new(0, 0), new(10, 10), new(0, 10));
        var cutter = Rect(1, -1, 2, 11);
        var region = (await Combine([source], [cutter], PlanarBooleanOperation.Intersection)).Single();
        await Assert.That(Area(region)).IsEqualTo(8.5).Within(1e-12);
        await Assert.That(region.Region.Outer.Segments[0]).IsEqualTo(new ProfileLineRecord(new(1, 1), new(2, 2)));
        await AssertSources(region.OuterSources[0], new PlanarProfileBoundarySourceRecord(0, 0, null, 0, false));
    }

    [Test]
    public async Task Should_keep_both_complete_sources_when_exact_diagonal_neighbors_join()
    {
        var source = Polygon(new(0, 0), new(5, 5), new(10, 10), new(0, 10));
        var region = (await Combine([source], [Rect(-1, -1, 11, 11)], PlanarBooleanOperation.Intersection)).Single();
        await Assert.That(region.Region.Outer.Segments.Length).IsEqualTo(3);
        await Assert.That(region.Region.Outer.Segments[0]).IsEqualTo(new ProfileLineRecord(new(0, 0), new(10, 10)));
        await AssertSources(region.OuterSources[0], new(0, 0, null, 0, true), new(0, 0, null, 1, true));
    }

    [Test]
    public async Task Should_honor_the_existing_work_limit_and_cancellation_on_nonempty_inputs()
    {
        var first = Rect(0, 0, 10, 10);
        var second = Rect(5, 0, 15, 10);
        await Assert.That(() => PlanarProfileOperations.BooleanWithHistory([first], [second], PlanarBooleanOperation.Union,
            maximumWork: 0)).Throws<PlanarBooleanWorkLimitException>();
        await Assert.That(() => PlanarProfileOperations.BooleanWithHistory([first], [second], PlanarBooleanOperation.Union,
            cancellationToken: new(true), maximumWork: 0)).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_keep_each_authored_half_when_canonical_order_rotates_a_circle()
    {
        var original = new PlanarProfileRegionRecord(new([
            new ProfileArcRecord(default, 5, 0, Math.PI), new ProfileArcRecord(default, 5, Math.PI, Math.PI),
        ]), []);
        var region = (await Combine([original], [Rect(-10, -10, 10, 10)], PlanarBooleanOperation.Intersection)).Single();
        await Assert.That(Area(region)).IsEqualTo(25 * Math.PI).Within(1e-10);
        await Assert.That(region.Region.Outer.Segments.Length).IsEqualTo(2);
        for (var i = 0; i < 2; i++)
        {
            var segment = (ProfileArcRecord)region.Region.Outer.Segments[i];
            var sourceSegment = Math.Sin(segment.StartAngleRadians + .5 * segment.SweepRadians) < 0 ? 1 : 0;
            await AssertSources(region.OuterSources[i], new PlanarProfileBoundarySourceRecord(0, 0, null, sourceSegment, true));
        }
    }

    private static async Task<ImmutableArray<PlanarProfileRegionWithHistoryRecord>> Combine(PlanarProfileRegionRecord[] first,
        PlanarProfileRegionRecord[] second, PlanarBooleanOperation operation)
    {
        var tracked = PlanarProfileOperations.BooleanWithHistory(first, second, operation);
        var plain = PlanarProfileOperations.Boolean(first, second, operation);
        await Assert.That(JsonSerializer.Serialize(tracked.Select(result => result.Region))).IsEqualTo(JsonSerializer.Serialize(plain));
        return tracked;
    }

    private static async Task AssertSources(ImmutableArray<PlanarProfileBoundarySourceRecord>? actual,
        params PlanarProfileBoundarySourceRecord[] expected)
    {
        await Assert.That(actual.HasValue).IsTrue();
        await Assert.That(actual!.Value.SequenceEqual(expected)).IsTrue();
    }

    private static double Area(PlanarProfileRegionWithHistoryRecord value) => PlanarProfileConverter.ToKernel(value.Region).GetSignedArea().Value;

    private static PlanarProfileRegionRecord Polygon(params Coordinate2[] points) =>
        new(new([.. points.Select((point, i) => new ProfileLineRecord(point, points[(i + 1) % points.Length]))]), []);

    private static PlanarProfileRegionRecord RampBottom(double y)
    {
        var raised = Math.BitIncrement(y);
        return new(new([
            new ProfileLineRecord(new(0, y), new(10, raised)), new ProfileLineRecord(new(10, raised), new(10, y + 4)),
            new ProfileLineRecord(new(10, y + 4), new(0, y + 4)), new ProfileLineRecord(new(0, y + 4), new(0, y)),
        ]), []);
    }

    private static PlanarProfileRegionRecord Rect(double left, double bottom, double right, double top) => new(new([
        new ProfileLineRecord(new(left, bottom), new(right, bottom)), new ProfileLineRecord(new(right, bottom), new(right, top)),
        new ProfileLineRecord(new(right, top), new(left, top)), new ProfileLineRecord(new(left, top), new(left, bottom)),
    ]), []);
}
