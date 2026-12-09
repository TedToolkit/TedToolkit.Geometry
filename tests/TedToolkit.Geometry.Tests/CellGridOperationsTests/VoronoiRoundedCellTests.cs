using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.CellGridOperationsTests;

internal sealed class VoronoiRoundedCellTests
{
    private static readonly CellGridSpecificationRecord Voronoi = new(CellGridShapeRecord.Voronoi,
        Clipping: CellGridClippingRecord.Whole) { Irregularity = 0 };

    [Test]
    [Arguments(1d, 1d)]
    [Arguments(100d, 2.25)]
    public async Task Should_round_the_regular_hexagon_with_its_analytic_area_and_preserve_the_web(double requested, double radius)
    {
        var spec = Voronoi with { CornerRadius = requested };
        var index = new CellGridIndex(0, 0);
        var cell = CellGridOperations.GetWholeCell(spec, index);
        await Assert.That(cell.Center).IsEqualTo(CellGridOperations.GetCenter(spec, index));
        var expected = 12.5 * Math.Sqrt(3) - (2 * Math.Sqrt(3) - Math.PI) * radius * radius;
        await Assert.That(cell.Area).IsEqualTo(expected).Within(1e-9);

        var outline = PlanarProfileConverter.ToKernel(cell.Outline);
        await VerifyRound(outline, radius, 6, cell.Area);
        foreach (var arc in outline.Segments.OfType<ProfileArc>())
            await Assert.That(arc.SweepRadians).IsEqualTo(Math.PI / 3).Within(1e-12);

        var next = CellGridOperations.GetWholeCell(spec, new(0, 1));
        var lowerOutline = PlanarProfileConverter.ToKernel(next.Outline);
        var above = outline.Segments.OfType<ProfileLine>().Single(line => OnAxisAtHeight(line, 2.5));
        var below = lowerOutline.Segments.OfType<ProfileLine>().Single(line => OnAxisAtHeight(line, 3.7));
        await Assert.That(below.Start.Y - above.Start.Y).IsEqualTo(spec.Web).Within(1e-10);
    }

    [Test]
    public async Task Should_prune_the_short_side_without_reducing_the_corner_radius()
    {
        var index = new CellGridIndex(9, -2);
        var spec = Voronoi with { Size = 12, Web = 2, Irregularity = .7 };
        var sharp = CellGridOperations.GetWholeCell(spec, index);
        var rounded = CellGridOperations.GetWholeCell(spec with { CornerRadius = 1.5 }, index);
        await Assert.That(sharp.Outline.Segments.Length).IsEqualTo(6);
        var shortest = sharp.Outline.Segments.Cast<ProfileLineRecord>()
            .Min(line => double.Hypot(line.End.X - line.Start.X, line.End.Y - line.Start.Y));
        await Assert.That(shortest).IsEqualTo(.03212585062350807).Within(1e-9);
        await Assert.That(rounded.Center).IsEqualTo(sharp.Center);
        await Assert.That(rounded.Center.X).IsEqualTo(105.80048974181611).Within(1e-9);
        await Assert.That(rounded.Center.Y).IsEqualTo(38.09407320491777).Within(1e-9);
        await Assert.That(rounded.Area).IsEqualTo(112.86988322460412).Within(1e-8);
        await VerifyRound(PlanarProfileConverter.ToKernel(rounded.Outline), 1.5, 5, rounded.Area);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_exact_tangent_joins_at_large_angles_or_coordinates(bool remote)
    {
        var index = remote ? new CellGridIndex(10_000_000_000, 10_000_000_000) : default;
        var original = Voronoi with { Size = remote ? 5 : 1_000_000, CornerRadius = remote ? 1 : 100_000 };
        var spec = original with { AngleRadians = remote ? .37 : 1_000_000 };
        var cell = CellGridOperations.GetWholeCell(spec, index);
        await Assert.That(cell.Center).IsEqualTo(CellGridOperations.GetCenter(spec, index));
        await Assert.That(cell.Area).IsEqualTo(CellGridOperations.GetWholeCell(original, index).Area);

        var outline = PlanarProfileConverter.ToKernel(cell.Outline);
        var segments = outline.Segments;
        await Assert.That(segments.Length).IsEqualTo(12);
        for (var i = 0; i < segments.Length; i += 2)
        {
            var line = (ProfileLine)segments[i];
            var previous = (ProfileArc)segments[(i + segments.Length - 1) % segments.Length];
            var next = (ProfileArc)segments[i + 1];
            await Assert.That(line.Start).IsEqualTo(previous.End);
            await Assert.That(line.End).IsEqualTo(next.Start);
            await Assert.That(next.Radius).IsEqualTo(spec.CornerRadius);

            var direction = line.End.OffsetFrom(line.Start);
            var normal = next.Start.OffsetFrom(next.Center);
            await Assert.That(Math.Abs(direction.Dot(normal)) / (direction.Length * normal.Length)).IsLessThan(1e-4);
        }
    }

    [Test]
    public async Task Should_keep_the_omitted_radius_and_ineffective_rounding_sharp()
    {
        var json = JsonSerializer.Serialize(Voronoi);
        await Assert.That(json.Contains("\"CornerRadius\"", StringComparison.Ordinal)).IsFalse();
        var old = JsonSerializer.Deserialize<CellGridSpecificationRecord>(json)!;
        await Assert.That(old.CornerRadius).IsEqualTo(0d);
        var oldCell = CellGridOperations.GetWholeCell(old, default);
        var tiny = CellGridOperations.GetWholeCell(old with { CornerRadius = 1e-6 }, default);
        await Assert.That(JsonSerializer.Serialize(tiny)).IsEqualTo(JsonSerializer.Serialize(oldCell));

        var roundedSpec = Voronoi with { CornerRadius = 1 };
        var roundTrip = JsonSerializer.Deserialize<CellGridSpecificationRecord>(JsonSerializer.Serialize(roundedSpec))!;
        await Assert.That(roundTrip.CornerRadius).IsEqualTo(1d);
        await Assert.That(CellGridConverter.ToKernel(roundTrip).CornerRadius).IsEqualTo(1d);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_rounded_whole_opening_when_only_its_sharp_corner_crosses(bool reverse)
    {
        var spec = Voronoi with { CornerRadius = 1 };
        var roundedReach = 1 + 3 / Math.Sqrt(3);
        var sharpReach = 5 / Math.Sqrt(3);
        var limit = (sharpReach + roundedReach) / 2;
        var field = Rectangle(-30, -30, limit, 30);
        if (reverse)
            field = PlanarProfileConverter.ToRecord(PlanarProfileConverter.ToKernel(field).Reverse());

        var sharp = CellGridOperations.Plan([field], Voronoi);
        await Assert.That(sharp.Cells.Any(cell => cell.I == 0 && cell.J == 0)).IsFalse();
        var indexed = CellGridOperations.GetWholeCell(spec, default);
        var plan = CellGridOperations.Plan([field], spec);
        var rounded = plan.Cells.Single(cell => cell.I == 0 && cell.J == 0);
        await Assert.That(rounded.Kind).IsEqualTo(CellOpeningKindRecord.Whole);
        await Assert.That(rounded.Center).IsEqualTo(new Coordinate2(0, 0));
        await Assert.That(rounded.Center).IsEqualTo(indexed.Center);
        await Assert.That(rounded.Area).IsEqualTo(21.328126133063005).Within(1e-9);
        await Assert.That(rounded.Area).IsEqualTo(indexed.Area);
        await Assert.That(JsonSerializer.Serialize(rounded.Loops.Single())).IsEqualTo(JsonSerializer.Serialize(indexed.Outline));
        var reach = rounded.Loops.Single().Segments.OfType<ProfileArcRecord>().Max(arc => arc.Center.X + arc.Radius);
        await Assert.That(reach).IsEqualTo(roundedReach).Within(1e-9);
        await Assert.That(limit - reach).IsEqualTo(.0773502691896257).Within(1e-9);
        await Assert.That(plan.PartialCount).IsEqualTo(0);
        await Assert.That(plan.WholeCount).IsEqualTo(plan.Cells.Length);
    }

    [Test]
    [Arguments(1e-6, true)]
    [Arguments(.05, false)]
    public async Task Should_apply_the_native_area_allowance_to_a_cut_rounded_corner(double depth, bool kept)
    {
        var spec = Voronoi with { CornerRadius = 1 };
        var indexed = CellGridOperations.GetWholeCell(spec, default);
        var roundedReach = 1 + 3 / Math.Sqrt(3);
        var capArea = Math.Acos(1 - depth) - (1 - depth) * Math.Sqrt(depth * (2 - depth));
        await Assert.That((capArea <= 1e-9 * indexed.Area)).IsEqualTo(kept);

        var field = Rectangle(-30, -30, roundedReach - depth, 30);
        var plan = CellGridOperations.Plan([field], spec);
        var actual = plan.Cells.SingleOrDefault(cell => cell.I == 0 && cell.J == 0);
        await Assert.That((actual is not null)).IsEqualTo(kept);
        if (actual is not null)
        {
            await Assert.That(actual.Kind).IsEqualTo(CellOpeningKindRecord.Whole);
            await Assert.That(actual.Area).IsEqualTo(indexed.Area);
        }
        await Assert.That(plan.PartialCount).IsEqualTo(0);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_free_clip_through_a_round_and_keep_the_original_circular_arcs(bool reverse)
    {
        const double depth = .05;
        var spec = Voronoi with { CornerRadius = 1, Clipping = CellGridClippingRecord.Free };
        var indexed = CellGridOperations.GetWholeCell(spec, default);
        var reach = 1 + 3 / Math.Sqrt(3);
        var field = Rectangle(-30, -30, reach - depth, 30);
        if (reverse)
            field = PlanarProfileConverter.ToRecord(PlanarProfileConverter.ToKernel(field).Reverse());

        var plan = CellGridOperations.Plan([field], spec);
        var clipped = plan.Cells.Single(cell => cell.I == 0 && cell.J == 0);
        await Assert.That(clipped.Kind).IsEqualTo(CellOpeningKindRecord.Free);
        await Assert.That(clipped.Center).IsEqualTo(indexed.Center);
        await Assert.That(clipped.Area).IsEqualTo(indexed.Area - CapArea(depth)).Within(1e-9);
        await VerifyCut(clipped, reach - depth, depth, expectedLines: 7, expectedArcs: 7);
    }

    [Test]
    public async Task Should_keep_a_clipped_round_cap_whose_site_is_outside_the_field()
    {
        const double depth = .05;
        var spec = Voronoi with { CornerRadius = 1, Clipping = CellGridClippingRecord.Free };
        var limit = -(1 + 3 / Math.Sqrt(3)) + depth;
        var field = Rectangle(-30, -30, limit, 30);
        var plan = CellGridOperations.Plan([field], spec);
        var clipped = plan.Cells.Single(cell => cell.I == 0 && cell.J == 0);
        await Assert.That(clipped.Kind).IsEqualTo(CellOpeningKindRecord.Free);
        await Assert.That(clipped.Center).IsEqualTo(new Coordinate2(0, 0));
        await Assert.That(clipped.Center.X).IsGreaterThan(limit);
        await Assert.That(clipped.Area).IsEqualTo(CapArea(depth)).Within(1e-9);
        await VerifyCut(clipped, limit, depth, expectedLines: 1, expectedArcs: 1);
    }

    [Test]
    public async Task Should_omit_a_tangent_rounded_free_opening_without_a_clipping_warning()
    {
        var spec = Voronoi with { CornerRadius = 1, Clipping = CellGridClippingRecord.Free };
        var field = Rectangle(-30, -30, -1 - 3 / Math.Sqrt(3), 30);

        // The field crosses the sharp outline at the same index, so it reaches edge clipping.
        var sharp = CellGridOperations.Plan([field], spec with { CornerRadius = 0 });
        await Assert.That(sharp.Cells.Single(cell => cell.I == 0 && cell.J == 0).Kind).IsEqualTo(CellOpeningKindRecord.Free);

        var rounded = CellGridOperations.Plan([field], spec);
        await Assert.That(rounded.Cells.Any(cell => cell.I == 0 && cell.J == 0)).IsFalse();
        await Assert.That(rounded.Warnings.Any(warning => warning.StartsWith("Cell (0, 0)", StringComparison.Ordinal))).IsFalse();
    }

    [Test]
    public async Task Should_keep_a_nearly_complete_round_whole_in_free_mode()
    {
        var spec = Voronoi with { CornerRadius = 1, Clipping = CellGridClippingRecord.Free };
        var indexed = CellGridOperations.GetWholeCell(spec, default);
        var field = Rectangle(-30, -30, 1 + 3 / Math.Sqrt(3) - 1e-6, 30);
        var kept = CellGridOperations.Plan([field], spec).Cells.Single(cell => cell.I == 0 && cell.J == 0);
        await Assert.That(kept.Kind).IsEqualTo(CellOpeningKindRecord.Whole);
        await Assert.That(kept.Area).IsEqualTo(indexed.Area);
        await Assert.That(JsonSerializer.Serialize(kept.Loops.Single())).IsEqualTo(JsonSerializer.Serialize(indexed.Outline));
    }

    /// <summary>Verifies the area, new corner rounds and one-web clearance of a snapped regular half-cell.</summary>
    [Test]
    [Arguments(1.2, false)]
    [Arguments(1e-3, true)]
    public async Task Should_round_the_new_corners_after_insetting_the_field_by_one_web(double web, bool reverse)
    {
        const double radius = .5;
        var spec = Voronoi with { Web = web, CornerRadius = radius, Clipping = CellGridClippingRecord.Snap };
        var field = Rectangle(-30, -30, web, 30);
        if (reverse)
            field = PlanarProfileConverter.ToRecord(PlanarProfileConverter.ToKernel(field).Reverse());

        var plan = CellGridOperations.Plan([field], spec);
        var opening = plan.Cells.Single(cell => cell.I == 0 && cell.J == 0);
        await Assert.That(opening.Kind).IsEqualTo(CellOpeningKindRecord.Free);
        var indexed = CellGridOperations.GetWholeCell(spec, default);
        await Assert.That(opening.Center).IsEqualTo(indexed.Center);

        // The five corners of the half-hexagon have angles 90, 90, 120, 120 and 120 degrees.
        var expected = 6.25 * Math.Sqrt(3) - (2 + Math.Sqrt(3) - Math.PI) * radius * radius;
        await Assert.That(opening.Area).IsEqualTo(expected).Within(1e-9);
        var outline = PlanarProfileConverter.ToKernel(opening.Loops.Single());
        await VerifyRound(outline, radius, 5, opening.Area);

        // Each arc lies in its supporting disk, and each line lies between its endpoints.
        var reach = outline.Segments.Max(segment => segment is ProfileArc arc
            ? arc.Center.X + arc.Radius
            : Math.Max(segment.Start.X, segment.End.X));
        await Assert.That(web - reach).IsEqualTo(web).Within(1e-9);
        var cut = outline.Segments.OfType<ProfileLine>()
            .Single(line => Math.Abs(line.Start.X) <= 1e-9 && Math.Abs(line.End.X) <= 1e-9);
        await Assert.That(cut.Start.Y).IsEqualTo(-2).Within(1e-9);
        await Assert.That(cut.End.Y).IsEqualTo(2).Within(1e-9);
        var newCorners = outline.Segments.OfType<ProfileArc>().Where(arc => Math.Abs(arc.Center.X + radius) <= 1e-9).ToArray();
        await Assert.That(newCorners.Length).IsEqualTo(2);
        foreach (var arc in newCorners)
            await Assert.That(arc.SweepRadians).IsEqualTo(Math.PI / 2).Within(1e-9);

        var free = CellGridOperations.Plan([Rectangle(-30 + web, -30 + web, 0, 30 - web)],
            spec with { Clipping = CellGridClippingRecord.Free });
        var freeHalf = free.Cells.Single(cell => cell.I == 0 && cell.J == 0);
        await Assert.That(freeHalf.Area).IsEqualTo(indexed.Area / 2).Within(1e-9);
        await Assert.That(freeHalf.Area).IsGreaterThan(opening.Area);
    }

    /// <summary>Verifies that a field edge exhausted by the inset warns and falls back to whole openings.</summary>
    [Test]
    public async Task Should_keep_only_whole_rounded_openings_when_the_inset_uses_up_a_chamfer()
    {
        var field = Polygon([new(0, 0), new(40, 0), new(40, 29.5), new(39.5, 30), new(0, 30)]);
        var spec = Voronoi with { CornerRadius = 1, Seed = 4, Irregularity = .6 };
        var whole = CellGridOperations.Plan([field], spec);
        var snap = CellGridOperations.Plan([field], spec with { Clipping = CellGridClippingRecord.Snap });

        await Assert.That(whole.WholeCount).IsGreaterThan(0);
        await Assert.That(snap.PartialCount).IsEqualTo(0);
        await Assert.That(snap.WholeCount).IsEqualTo(whole.WholeCount);
        await Assert.That(snap.OpenArea).IsEqualTo(whole.OpenArea);
        await Assert.That(JsonSerializer.Serialize(snap.Cells)).IsEqualTo(JsonSerializer.Serialize(whole.Cells));
        await Assert.That(snap.Warnings.Single()).IsEqualTo("The field's outline could not be moved in by the web, so only whole cells were kept.");
    }

    /// <summary>Verifies the public snapped-field limits for web, lattice inset and keep-out geometry.</summary>
    [Test]
    public async Task Should_refuse_zero_web_a_lattice_line_inset_and_keepout_geometry_when_snapping()
    {
        var field = Rectangle(-15, -15, 15, 15);
        var spec = Voronoi with { Clipping = CellGridClippingRecord.Snap, CornerRadius = 1 };
        await Assert.That(() => CellGridOperations.Plan([field], spec with { Web = 0 })).Throws<ArgumentException>();
        await Assert.That(() => CellGridOperations.Plan([field], spec with { SnapInset = 1 })).Throws<ArgumentException>();
        await Assert.That(() => CellGridOperations.Plan([field, Rectangle(-2, -2, 2, 2)], spec)).Throws<NotSupportedException>();
    }

    /// <summary>Verifies the signed loops, source edges, site and neighbors for a contained keep-out.</summary>
    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    public async Task Should_subtract_a_contained_keepout_from_a_complete_rounded_free_opening(bool reverse, bool subdivided)
    {
        const double holeArea = .5;
        var spec = Voronoi with { CornerRadius = 1, Clipping = CellGridClippingRecord.Free };
        var outer = Rectangle(-15, -15, 15, 15);
        var hole = subdivided
            ? Polygon([new(-.5, -.25), new(-.5, -.2499995), new(-.5, .25), new(.5, .25), new(.5, -.25)])
            : Rectangle(-.5, -.25, .5, .25);
        var indexed = CellGridOperations.GetWholeCell(spec, default);
        var original = CellGridOperations.Plan([outer], spec);

        PlanarProfileLoopRecord[] field = reverse ? [Reverse(hole), Reverse(outer)] : [outer, hole];
        var plan = CellGridOperations.Plan(field,
            spec with { KeepoutClipping = reverse ? CellGridClippingRecord.Free : null });
        var opening = plan.Cells.Single(cell => cell.I == 0 && cell.J == 0);
        await Assert.That(opening.Kind).IsEqualTo(CellOpeningKindRecord.Free);
        await Assert.That(opening.Center).IsEqualTo(new Coordinate2(0, 0));
        await Assert.That(opening.Center).IsEqualTo(indexed.Center);
        await Assert.That(opening.Loops.Length).IsEqualTo(2);
        await Assert.That(JsonSerializer.Serialize(opening.Loops[0])).IsEqualTo(JsonSerializer.Serialize(indexed.Outline));
        var positive = PlanarProfileConverter.ToKernel(opening.Loops[0]);
        var negative = PlanarProfileConverter.ToKernel(opening.Loops[1]);
        await Assert.That(positive.IsClosed(1e-9)).IsTrue();
        await Assert.That(negative.IsClosed(1e-9)).IsTrue();
        await Assert.That(positive.GetSignedArea().Value).IsEqualTo(indexed.Area).Within(1e-9);
        await Assert.That(negative.GetSignedArea().Value).IsEqualTo(-holeArea).Within(1e-9);
        await Assert.That(negative.Segments.Length).IsEqualTo(hole.Segments.Length);
        await Assert.That(negative.Segments.All(segment => segment is ProfileLine)).IsTrue();
        var holeVertices = hole.Segments.Cast<ProfileLineRecord>().Select(line => line.Start).ToHashSet();
        await Assert.That(holeVertices.SetEquals(opening.Loops[1].Segments.Cast<ProfileLineRecord>().Select(line => line.Start))).IsTrue();
        if (subdivided)
            await Assert.That(opening.Loops[1].Segments.SequenceEqual(hole.Segments)).IsTrue();
        await Assert.That(opening.Area).IsEqualTo(indexed.Area - holeArea).Within(1e-9);
        await Assert.That(plan.OpenArea).IsEqualTo(original.OpenArea - holeArea).Within(1e-9);
        await Assert.That(plan.PartialCount).IsEqualTo(original.PartialCount + 1);
        await Assert.That(plan.WholeCount).IsEqualTo(original.WholeCount - 1);
        await Assert.That(plan.Cells.Select(cell => (cell.I, cell.J))
            .SequenceEqual(original.Cells.Select(cell => (cell.I, cell.J)))).IsTrue();
        await Assert.That(JsonSerializer.Serialize(plan.Cells.Where(cell => cell.I != 0 || cell.J != 0)))
            .IsEqualTo(JsonSerializer.Serialize(original.Cells.Where(cell => cell.I != 0 || cell.J != 0)));
        await Assert.That(JsonSerializer.Serialize(plan.Warnings)).IsEqualTo(JsonSerializer.Serialize(original.Warnings));
    }

    /// <summary>Verifies that a transverse strip produces two positive rounded components with the original site.</summary>
    [Test]
    public async Task Should_split_one_rounded_opening_where_a_keepout_crosses_both_corners()
    {
        const double halfWidth = .25;
        var spec = Voronoi with { CornerRadius = 1, Clipping = CellGridClippingRecord.Free };
        var outer = Rectangle(-15, -15, 15, 15);
        var keepout = Rectangle(-3, -halfWidth, 3, halfWidth);
        var indexed = CellGridOperations.GetWholeCell(spec, default);
        var wholeField = CellGridOperations.Plan([outer], spec);
        var plan = CellGridOperations.Plan([outer, keepout], spec);
        var opening = plan.Cells.Single(cell => cell.I == 0 && cell.J == 0);

        // Across the strip the horizontal supports are the two opposing unit arcs.
        var root = Math.Sqrt(1 - halfWidth * halfWidth);
        var reach = Math.Sqrt(3) + root;
        var stripArea = 4 * Math.Sqrt(3) * halfWidth + 2 * (halfWidth * root + Math.Asin(halfWidth));
        var expectedArea = indexed.Area - stripArea;
        await Assert.That(opening.Kind).IsEqualTo(CellOpeningKindRecord.Free);
        await Assert.That(opening.Center).IsEqualTo(indexed.Center);
        await Assert.That(opening.Center).IsEqualTo(new Coordinate2(0, 0));
        await Assert.That(opening.Area).IsEqualTo(expectedArea).Within(1e-9);
        await Assert.That(opening.Loops.Length).IsEqualTo(2);
        var sides = new HashSet<int>();
        foreach (var loop in opening.Loops)
        {
            var outline = PlanarProfileConverter.ToKernel(loop);
            await Assert.That(outline.IsClosed(1e-9)).IsTrue();
            await Assert.That(outline.GetSignedArea().Value).IsEqualTo(expectedArea / 2).Within(1e-9);
            var arcs = outline.Segments.OfType<ProfileArc>().ToArray();
            await Assert.That(arcs.Length).IsEqualTo(4);
            await Assert.That(arcs.All(arc => arc.Radius == 1 && arc.SweepRadians > 0)).IsTrue();
            var cut = outline.Segments.OfType<ProfileLine>().Single(line =>
                Math.Abs(Math.Abs(line.Start.Y) - halfWidth) < 1e-9 && Math.Abs(line.End.Y - line.Start.Y) < 1e-9);
            var sign = Math.Sign(cut.Start.Y);
            sides.Add(sign);
            await Assert.That(cut.Start.X).IsEqualTo(-sign * reach).Within(1e-9);
            await Assert.That(cut.End.X).IsEqualTo(sign * reach).Within(1e-9);
        }
        await Assert.That(sides.SetEquals([-1, 1])).IsTrue();
        await Assert.That(plan.OpenArea).IsEqualTo(wholeField.OpenArea - stripArea).Within(1e-9);
        await Assert.That(plan.PartialCount).IsEqualTo(wholeField.PartialCount + 1);
        await Assert.That(plan.WholeCount).IsEqualTo(wholeField.WholeCount - 1);
        await Assert.That(plan.Cells.Select(cell => (cell.I, cell.J))
            .SequenceEqual(wholeField.Cells.Select(cell => (cell.I, cell.J)))).IsTrue();
        await Assert.That(JsonSerializer.Serialize(plan.Cells.Where(cell => cell.I != 0 || cell.J != 0)))
            .IsEqualTo(JsonSerializer.Serialize(wholeField.Cells.Where(cell => cell.I != 0 || cell.J != 0)));
        await Assert.That(JsonSerializer.Serialize(plan.Warnings)).IsEqualTo(JsonSerializer.Serialize(wholeField.Warnings));

        var reversed = CellGridOperations.Plan([Reverse(keepout), Reverse(outer)], spec);
        await Assert.That(JsonSerializer.Serialize(reversed)).IsEqualTo(JsonSerializer.Serialize(plan));
    }

    /// <summary>Verifies that a nearby circle-extension root does not mask a transverse line crossing.</summary>
    [Test]
    public async Task Should_split_a_large_opening_at_a_line_crossing_just_past_the_arc_join()
    {
        const double radius = 100_000;
        const double top = 47401.92380606719;
        const double x = 3 * radius;
        var spec = Voronoi with { Size = 5 * radius, Web = 1.2 * radius, CornerRadius = radius, Clipping = CellGridClippingRecord.Free };
        var outer = Rectangle(-15 * radius, -15 * radius, 15 * radius, 15 * radius);
        var strip = Polygon([new(-x, -.01 * x - .25 * radius), new(x, .01 * x - .25 * radius),
            new(x, .01 * x + top), new(-x, -.01 * x + top)]);
        var plan = CellGridOperations.Plan([outer, strip], spec);
        var opening = plan.Cells.Single(cell => cell.I == 0 && cell.J == 0);
        var indexed = CellGridOperations.GetWholeCell(spec, default);
        await Assert.That(opening.Kind).IsEqualTo(CellOpeningKindRecord.Free);
        await Assert.That(opening.Center).IsEqualTo(indexed.Center);
        await Assert.That(opening.Loops.Length).IsEqualTo(2);
        await Assert.That(opening.Area / indexed.Area).IsGreaterThan(.5);
        await Assert.That(opening.Area).IsLessThan(indexed.Area);

        var outlines = opening.Loops.Select(PlanarProfileConverter.ToKernel).ToArray();
        var signedArea = 0d;
        foreach (var outline in outlines)
        {
            await Assert.That(outline.IsClosed(1e-6)).IsTrue();
            var area = outline.GetSignedArea().Value;
            await Assert.That(area).IsGreaterThan(0);
            signedArea += area;
        }
        await Assert.That(signedArea / opening.Area).IsEqualTo(1).Within(1e-12);
        var crossing = new Point2d(259807.6211253316, 50000.00001732051);
        await Assert.That(outlines.SelectMany(outline => outline.Segments).OfType<ProfileLine>()
            .Any(line => line.Start.DistanceTo(crossing) < 1e-7 && Math.Abs(line.Start.Y - .01 * line.Start.X - top) < 1e-7))
            .IsTrue();
    }

    /// <summary>Verifies that an otherwise split opening refuses a tangent neighbor or an outer co-cut.</summary>
    [Test]
    public async Task Should_refuse_a_split_keepout_that_contacts_another_cell_or_the_outer_field()
    {
        var spec = Voronoi with { CornerRadius = 1, Clipping = CellGridClippingRecord.Free };
        var outer = Rectangle(-15, -15, 15, 15);
        var keepout = Rectangle(-3, -.25, 3, .25);
        var inTheWeb = Rectangle(-.25, -3, .25, 3.65);
        var control = CellGridOperations.Plan([outer, inTheWeb], spec);
        var split = control.Cells.Single(cell => cell.I == 0 && cell.J == 0);
        await Assert.That(split.Loops.Length).IsEqualTo(2);
        var indexed = CellGridOperations.GetWholeCell(spec, default);
        await Assert.That(split.Area).IsEqualTo(indexed.Area - 2.5).Within(1e-9);

        var touchesNextRow = Rectangle(-.25, -3, .25, spec.Size / 2 + spec.Web);
        await Assert.That(() => CellGridOperations.Plan([outer, touchesNextRow], spec)).Throws<NotSupportedException>();
        await Assert.That(() => CellGridOperations.Plan([Rectangle(-15, -15, 15, 2), keepout], spec)).Throws<NotSupportedException>();
        await Assert.That(() => CellGridOperations.Plan([Rectangle(-3, -15, 15, 15), keepout], spec)).Throws<NotSupportedException>();
    }

    /// <summary>Verifies that keep-outs without a supported contained hole or transverse split are refused.</summary>
    [Test]
    [Arguments(-.1, 2.6, .1, 3.6)]
    [Arguments(-.000005, -.000005, .000005, .000005)]
    [Arguments(-.1, 2.4, .1, 2.5)]
    [Arguments(-.1, 2.4, .1, 3.8)]
    [Arguments(2.70, -.05, 2.80, .05)]
    public async Task Should_refuse_a_keepout_without_one_strict_rounded_owner(double x0, double y0, double x1, double y1)
    {
        var spec = Voronoi with { CornerRadius = 1, Clipping = CellGridClippingRecord.Free };
        await Assert.That(() => CellGridOperations.Plan([Rectangle(-15, -15, 15, 15), Rectangle(x0, y0, x1, y1)], spec))
            .Throws<NotSupportedException>();
    }

    /// <summary>Verifies that the keep-out owner must be complete and the field loops must be nested.</summary>
    [Test]
    public async Task Should_refuse_a_keepout_with_an_outer_cut_or_disconnected_field()
    {
        var spec = Voronoi with { CornerRadius = 1, Clipping = CellGridClippingRecord.Free };
        var hole = Rectangle(-.5, -.25, .5, .25);
        await Assert.That(() => CellGridOperations.Plan([Rectangle(-15, -15, 1, 15), hole], spec)).Throws<NotSupportedException>();
        await Assert.That(() => CellGridOperations.Plan([Rectangle(-15, -15, 15, 15), Rectangle(20, 20, 30, 30)], spec))
            .Throws<NotSupportedException>();
    }

    /// <summary>Verifies that a contained keep-out requires Free clipping on its own boundary.</summary>
    [Test]
    [Arguments(CellGridClippingRecord.Whole)]
    [Arguments(CellGridClippingRecord.Snap)]
    public async Task Should_refuse_a_contained_keepout_with_a_different_clipping_mode(CellGridClippingRecord mode)
    {
        var spec = Voronoi with { CornerRadius = 1, Clipping = CellGridClippingRecord.Free, KeepoutClipping = mode };
        await Assert.That(() => CellGridOperations.Plan([Rectangle(-15, -15, 15, 15), Rectangle(-.5, -.25, .5, .25)], spec))
            .Throws<NotSupportedException>();
    }

    [Test]
    [Arguments(0d, .31)]
    [Arguments(32d, 0d)]
    public async Task Should_preserve_a_contained_circular_keepout_in_a_rounded_free_cell(double shift, double phase)
    {
        var spec = Voronoi with { CornerRadius = 1, Clipping = CellGridClippingRecord.Free, Anchor = new(shift, shift) };
        var field = Rectangle(shift - 15, shift - 15, shift + 15, shift + 15);
        const double radius = .5;
        var keepout = new PlanarProfileLoopRecord([new ProfileArcRecord(spec.Anchor, radius, phase, Math.Tau)]);

        var plan = CellGridOperations.Plan([field, keepout], spec);
        var opening = plan.Cells.Single(cell => cell.I == 0 && cell.J == 0);
        var whole = CellGridOperations.GetWholeCell(spec, default);
        await Assert.That(opening.Kind).IsEqualTo(CellOpeningKindRecord.Free);
        await Assert.That(opening.Loops.Length).IsEqualTo(2);
        await Assert.That(opening.Area).IsEqualTo(whole.Area - Math.PI * radius * radius).Within(1e-9);
        var hole = PlanarProfileConverter.ToKernel(opening.Loops[1]);
        var arc = hole.Segments.OfType<ProfileArc>().Single();
        await Assert.That(arc.Radius).IsEqualTo(radius);
        await Assert.That(hole.GetSignedArea().Value).IsEqualTo(-Math.PI * radius * radius).Within(1e-9);

        var tangent = new PlanarProfileLoopRecord([new ProfileArcRecord(spec.Anchor, 2.5, phase, Math.Tau)]);
        await Assert.That(() => CellGridOperations.Plan([field, tangent], spec)).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_measure_clearance_between_disjoint_arcs_at_their_interior_normals()
    {
        var first = CellGridPiece.Arc(default, 2, -Math.PI / 2, Math.PI);
        var second = CellGridPiece.Arc(new(5, 0), 1, Math.PI / 2, Math.PI);

        await Assert.That(first.DistanceToDisjointPiece(second)).IsEqualTo(2d).Within(1e-12);
        await Assert.That(second.DistanceToDisjointPiece(first)).IsEqualTo(2d).Within(1e-12);
    }

    [Test]
    public async Task Should_refuse_margin_curves_and_keepouts_for_rounded_whole_fields()
    {
        var spec = Voronoi with { CornerRadius = 1 };
        var outer = Rectangle(-15, -15, 15, 15);
        var inner = Rectangle(-2, -2, 2, 2);
        var curved = new PlanarProfileLoopRecord([new ProfileArcRecord(default, 15, 0, Math.Tau)]);
        await Assert.That(() => CellGridOperations.Plan([outer], spec with { Margin = .1 })).Throws<NotSupportedException>();
        await Assert.That(() => CellGridOperations.Plan([outer, inner], spec)).Throws<NotSupportedException>();
        await Assert.That(() => CellGridOperations.Plan([curved], spec)).Throws<NotSupportedException>();
    }

    [Test]
    [Arguments(-1d)]
    [Arguments(1_000_000_001d)]
    [Arguments(double.NaN)]
    public async Task Should_refuse_a_corner_radius_outside_the_finite_range(double radius)
    {
        var spec = Voronoi with { CornerRadius = radius };
        await Assert.That(() => CellGridOperations.GetWholeCell(spec, default)).Throws<ArgumentException>();
    }

    private static PlanarProfileLoopRecord Rectangle(double x0, double y0, double x1, double y1) =>
        Polygon([new(x0, y0), new(x1, y0), new(x1, y1), new(x0, y1)]);

    private static PlanarProfileLoopRecord Polygon(Coordinate2[] corners) =>
        new([.. corners.Select((point, index) => new ProfileLineRecord(point, corners[(index + 1) % corners.Length]))]);

    private static PlanarProfileLoopRecord Reverse(PlanarProfileLoopRecord loop) =>
        PlanarProfileConverter.ToRecord(PlanarProfileConverter.ToKernel(loop).Reverse());

    private static double CapArea(double depth) =>
        Math.Acos(1 - depth) - (1 - depth) * Math.Sqrt(depth * (2 - depth));

    private static async Task VerifyCut(CellGridOpeningRecord opening, double limit, double depth, int expectedLines, int expectedArcs)
    {
        var outline = opening.Loops.Single();
        var lines = outline.Segments.OfType<ProfileLineRecord>().ToArray();
        await Assert.That(lines.Length).IsEqualTo(expectedLines);
        var arcs = outline.Segments.OfType<ProfileArcRecord>().ToArray();
        await Assert.That(arcs.Length).IsEqualTo(expectedArcs);
        await Assert.That(arcs.All(arc => arc.Radius == 1 && arc.SweepRadians > 0)).IsTrue();
        var cut = lines.Single(line => Math.Abs(line.Start.X - limit) <= 1e-9 && Math.Abs(line.End.X - limit) <= 1e-9);
        var height = Math.Sqrt(depth * (2 - depth));
        await Assert.That(cut.Start.Y).IsEqualTo(-height).Within(1e-9);
        await Assert.That(cut.End.Y).IsEqualTo(height).Within(1e-9);
        var kernel = PlanarProfileConverter.ToKernel(outline);
        await Assert.That(kernel.IsClosed(1e-9)).IsTrue();
        await Assert.That(kernel.GetSignedArea().Value).IsEqualTo(opening.Area).Within(1e-9);
    }

    private static async Task VerifyRound(PlanarProfileLoop outline, double radius, int sideCount, double area)
    {
        const double tolerance = 1e-9;
        var segments = outline.Segments;
        await Assert.That(segments.Length).IsEqualTo(2 * sideCount);
        await Assert.That(outline.IsClosed(tolerance)).IsTrue();
        await Assert.That(outline.GetSignedArea().Value).IsEqualTo(area).Within(tolerance);
        var turn = 0d;
        for (var i = 0; i < segments.Length; i += 2)
        {
            var before = (ProfileLine)segments[i];
            var arc = (ProfileArc)segments[i + 1];
            var after = (ProfileLine)segments[(i + 2) % segments.Length];
            await Assert.That(arc.Radius).IsEqualTo(radius).Within(tolerance);
            await Assert.That(arc.SweepRadians).IsGreaterThan(0);
            await Assert.That(Math.Abs(arc.Start.OffsetFrom(arc.Center).Dot(before.End.OffsetFrom(before.Start)))).IsLessThan(tolerance);
            await Assert.That(Math.Abs(arc.End.OffsetFrom(arc.Center).Dot(after.End.OffsetFrom(after.Start)))).IsLessThan(tolerance);
            turn += arc.SweepRadians;
        }
        await Assert.That(turn).IsEqualTo(Math.Tau).Within(tolerance);
    }

    private static bool OnAxisAtHeight(ProfileLine line, double height) =>
        Math.Abs(line.Start.Y - height) <= 1e-9 && Math.Abs(line.End.Y - height) <= 1e-9 &&
        Math.Min(line.Start.X, line.End.X) < 0 && Math.Max(line.Start.X, line.End.X) > 0;
}
