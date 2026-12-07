using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.CellGridOperationsTests;

internal sealed class VoronoiWholeCellTests
{
    private static readonly CellGridSpecificationRecord Voronoi = new(CellGridShapeRecord.Voronoi,
        Clipping: CellGridClippingRecord.Whole);

    [Test]
    public async Task Should_keep_the_signed_seeded_site_and_outline_across_fields()
    {
        var index = new CellGridIndex(-2, 1);
        var original = Voronoi with { CenterGrid = CellCenterGridRecord.Square, Seed = 7, Irregularity = .8 };
        var spec = JsonSerializer.Deserialize<CellGridSpecificationRecord>(JsonSerializer.Serialize(original))!;
        await Assert.That(spec).IsEqualTo(original);
        var latticeCenter = CellGridOperations.GetCenter(spec, index);
        await Assert.That(latticeCenter.X).IsEqualTo(-6.2 * Math.Sqrt(3)).Within(1e-12);
        await Assert.That(latticeCenter.Y).IsEqualTo(0d).Within(1e-12);

        var cell = CellGridOperations.GetWholeCell(spec, index);
        await Assert.That(cell.Center.X).IsEqualTo(-11.20526044626326).Within(1e-9);
        await Assert.That(cell.Center.Y).IsEqualTo(-1.3441100134236834).Within(1e-9);
        await Assert.That(cell.Area).IsEqualTo(17.45885836838449).Within(1e-9);
        Coordinate2[] corners =
        [
            new(-9.731854224207089, 1.460656235963619), new(-13.254907275334174, .7656017759297615),
            new(-12.562713889886776, -3.5446812151363956), new(-9.44506819608339, -3.363437467638496),
            new(-8.704446508243564, -1.3179143963667754),
        ];
        await Assert.That(cell.Outline.Segments.Length).IsEqualTo(corners.Length);
        for (var i = 0; i < corners.Length; i++)
        {
            var side = (ProfileLineRecord)cell.Outline.Segments[i];
            await Assert.That(side.Start.X).IsEqualTo(corners[i].X).Within(1e-9);
            await Assert.That(side.Start.Y).IsEqualTo(corners[i].Y).Within(1e-9);
            await Assert.That(side.End).IsEqualTo(((ProfileLineRecord)cell.Outline.Segments[(i + 1) % corners.Length]).Start);
        }

        var first = CellGridOperations.Plan([Rectangle(-18, -8, -5, 6)], spec);
        var second = CellGridOperations.Plan([Rectangle(-30, -15, 30, 15)], spec);
        var small = first.Cells.Single(c => c.I == index.I && c.J == index.J);
        var large = second.Cells.Single(c => c.I == index.I && c.J == index.J);
        await Assert.That(small.Kind).IsEqualTo(CellOpeningKindRecord.Whole);
        await Assert.That(small.Center).IsEqualTo(cell.Center);
        await Assert.That(small.Area).IsEqualTo(cell.Area);
        await Assert.That(JsonSerializer.Serialize(small.Loops.Single())).IsEqualTo(JsonSerializer.Serialize(cell.Outline));
        await Assert.That(JsonSerializer.Serialize(small)).IsEqualTo(JsonSerializer.Serialize(large));

        var another = CellGridOperations.GetWholeCell(spec with { Seed = 8 }, index);
        await Assert.That(another.Center.X).IsEqualTo(-8.364592903971074).Within(1e-9);
        await Assert.That(another.Center.Y).IsEqualTo(.2269473054866596).Within(1e-9);
        await Assert.That(another.Area).IsEqualTo(19.3779891371122).Within(1e-9);

        var placement = spec with { AngleRadians = .27, Anchor = new(1.25, -3.5) };
        var moved = CellGridOperations.GetWholeCell(placement, index);
        var (sin, cos) = Math.SinCos(placement.AngleRadians);
        await Assert.That(moved.Center.X).IsEqualTo(placement.Anchor.X + cell.Center.X * cos - cell.Center.Y * sin).Within(1e-9);
        await Assert.That(moved.Center.Y).IsEqualTo(placement.Anchor.Y + cell.Center.X * sin + cell.Center.Y * cos).Within(1e-9);
        await Assert.That(moved.Area).IsEqualTo(cell.Area);
    }

    [Test]
    public async Task Should_match_the_whole_hexagon_grid_at_zero_irregularity()
    {
        PlanarProfileLoopRecord[] field = [Rectangle(-3, -2, 47, 41)];
        var sharp = Voronoi with { Seed = 3, Irregularity = 0 };
        var hex = CellGridOperations.Plan(field, Voronoi with { Shape = CellGridShapeRecord.Hexagon });
        var plan = CellGridOperations.Plan(field, sharp);
        await Assert.That(plan.WholeCount).IsEqualTo(hex.WholeCount);
        await Assert.That(plan.WholeCount).IsGreaterThan(0);
        await Assert.That(plan.PartialCount).IsEqualTo(0);
        await Assert.That(plan.OpenArea).IsEqualTo(hex.OpenArea).Within(1e-6);
        await Assert.That(plan.Cells.Select(cell => (cell.I, cell.J)).SequenceEqual(hex.Cells.Select(cell => (cell.I, cell.J)))).IsTrue();
        foreach (var cell in plan.Cells)
        {
            var profile = PlanarProfileConverter.ToKernel(cell.Loops.Single());
            await Assert.That(profile.IsClosed(1e-9)).IsTrue();
            await Assert.That(profile.GetSignedArea().Value).IsEqualTo(Math.Sqrt(3) / 2 * 25).Within(1e-6);
        }
    }

    [Test]
    public async Task Should_leave_an_opening_consumed_by_the_web_solid()
    {
        var spec = Voronoi with { Size = 1, Web = 7, Seed = 7, Irregularity = 1 };
        var erased = new CellGridIndex(-2, 1);
        await Assert.That(() => CellGridOperations.GetWholeCell(spec, erased)).Throws<ArithmeticException>();

        var plan = CellGridOperations.Plan([Rectangle(-25, -25, 25, 25)], spec);
        await Assert.That(plan.Cells.Any(cell => cell.I == erased.I && cell.J == erased.J)).IsFalse();
        await Assert.That(plan.Cells.Any(cell => cell.I == 0 && cell.J == 0 && cell.Area > 0)).IsTrue();
    }

    [Test]
    public async Task Should_omit_optional_legacy_settings_and_preserve_an_explicit_zero()
    {
        var legacy = JsonSerializer.Serialize(new CellGridSpecificationRecord());
        await Assert.That(legacy.Contains("\"Seed\"", StringComparison.Ordinal)).IsFalse();
        await Assert.That(legacy.Contains("\"Irregularity\"", StringComparison.Ordinal)).IsFalse();
        var old = JsonSerializer.Deserialize<CellGridSpecificationRecord>(legacy)!;
        await Assert.That(old.Irregularity.HasValue).IsFalse();
        await Assert.That(CellGridConverter.ToKernel(old).Irregularity).IsEqualTo(.7);
        var zero = JsonSerializer.Deserialize<CellGridSpecificationRecord>(JsonSerializer.Serialize(Voronoi with { Irregularity = 0 }))!;
        await Assert.That(zero.Irregularity.HasValue).IsTrue();
        await Assert.That(CellGridConverter.ToKernel(zero).Irregularity).IsEqualTo(0d);
    }

    [Test]
    [Arguments(CellGridClippingRecord.Free, CellGridClippingRecord.Snap)]
    [Arguments(CellGridClippingRecord.Snap, CellGridClippingRecord.Whole)]
    [Arguments(CellGridClippingRecord.Whole, CellGridClippingRecord.Free)]
    [Arguments(CellGridClippingRecord.Whole, CellGridClippingRecord.Snap)]
    public async Task Should_refuse_an_unsupported_outer_or_keep_out_mode(CellGridClippingRecord outside, CellGridClippingRecord holes)
    {
        var spec = Voronoi with { Clipping = outside, KeepoutClipping = holes };
        await Assert.That(() => CellGridOperations.Plan([Rectangle(-10, -10, 10, 10)], spec)).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_refuse_a_snap_inset_and_indices_that_lack_a_complete_neighborhood()
    {
        var spec = Voronoi with { Clipping = CellGridClippingRecord.Snap, SnapInset = 1 };
        await Assert.That(() => CellGridOperations.Plan([Rectangle(-10, -10, 10, 10)], spec)).Throws<ArgumentException>();
        await Assert.That(() => CellGridOperations.GetWholeCell(Voronoi, new(long.MinValue, 0))).Throws<ArithmeticException>();
        await Assert.That(() => CellGridOperations.GetWholeCell(Voronoi, new(0, long.MaxValue))).Throws<ArithmeticException>();
    }

    [Test]
    [Arguments(-.1)]
    [Arguments(1.1)]
    [Arguments(double.NaN)]
    public async Task Should_refuse_irregularity_outside_the_finite_range(double irregularity)
    {
        var spec = Voronoi with { Irregularity = irregularity };
        await Assert.That(() => CellGridOperations.GetCenter(spec, default)).Throws<ArgumentException>();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_free_clip_in_either_winding_and_keep_the_site_outside_the_outline(bool reverse)
    {
        var spec = Voronoi with { Seed = 7, Irregularity = .8 };
        var boundary = Rectangle(-10, -8, 8, 6);
        if (reverse)
            boundary = PlanarProfileConverter.ToRecord(PlanarProfileConverter.ToKernel(boundary).Reverse());

        var plan = CellGridOperations.Plan([boundary], spec with
        {
            Clipping = CellGridClippingRecord.Free,
            KeepoutClipping = reverse ? CellGridClippingRecord.Whole : null,
        });
        (long, long)[] expectedIndices =
        [
            (-2, 0), (-2, 1), (-2, 2), (-1, -1), (-1, 0), (-1, 1), (-1, 2),
            (0, -1), (0, 0), (0, 1), (1, -2), (1, -1), (1, 0), (2, 0),
        ];
        await Assert.That(plan.Cells.Select(cell => (cell.I, cell.J)).SequenceEqual(expectedIndices)).IsTrue();
        await Assert.That(plan.WholeCount).IsEqualTo(3);
        await Assert.That(plan.PartialCount).IsEqualTo(11);
        await Assert.That(plan.OpenArea).IsEqualTo(160.84217796527858).Within(1e-8);
        await Assert.That(plan.Warnings.IsEmpty).IsTrue();

        var clipped = plan.Cells.Single(cell => cell.I == -2 && cell.J == 1);
        var uncut = CellGridOperations.GetWholeCell(spec, new(-2, 1));
        await Assert.That(clipped.Kind).IsEqualTo(CellOpeningKindRecord.Free);
        await Assert.That(clipped.Center).IsEqualTo(uncut.Center);
        await Assert.That(clipped.Center.X).IsLessThan(-10d);
        await Assert.That(clipped.Area).IsEqualTo(4.066888201826267).Within(1e-9);
        var contour = clipped.Loops.Single();
        await Assert.That(contour.Segments.Length).IsEqualTo(5);
        var side = contour.Segments.Cast<ProfileLineRecord>().Single(line =>
            Math.Abs(line.Start.X + 10) <= 1e-9 && Math.Abs(line.End.X + 10) <= 1e-9);
        await Assert.That(side.Start.Y).IsEqualTo(1.4077544162352795).Within(1e-9);
        await Assert.That(side.End.Y).IsEqualTo(-3.3956983239466787).Within(1e-9);
        var kernel = PlanarProfileConverter.ToKernel(contour);
        await Assert.That(kernel.IsClosed(1e-9)).IsTrue();
        await Assert.That(kernel.GetSignedArea().Value).IsEqualTo(clipped.Area).Within(1e-9);

        var whole = plan.Cells.Single(cell => cell.I == 0 && cell.J == 0);
        var wholeCell = CellGridOperations.GetWholeCell(spec, default);
        await Assert.That(whole.Kind).IsEqualTo(CellOpeningKindRecord.Whole);
        await Assert.That(whole.Center).IsEqualTo(wholeCell.Center);
        await Assert.That(whole.Area).IsEqualTo(wholeCell.Area);
        await Assert.That(JsonSerializer.Serialize(whole.Loops.Single())).IsEqualTo(JsonSerializer.Serialize(wholeCell.Outline));
        var wholePlan = CellGridOperations.Plan([boundary], spec);
        await Assert.That(wholePlan.Cells.Any(cell => cell.I == -2 && cell.J == 1)).IsFalse();
    }

    [Test]
    public async Task Should_refuse_curved_concave_self_crossing_and_nested_free_fields()
    {
        var spec = Voronoi with { Clipping = CellGridClippingRecord.Free };
        var curved = new PlanarProfileLoopRecord([new ProfileArcRecord(default, 4, 0, Math.Tau)]);
        var concave = Polygon(new(0, 0), new(8, 0), new(8, 4), new(4, 2), new(0, 4));
        var star = Polygon(new(0, 3), new(2, -3), new(-3, 1), new(3, 1), new(-2, -3));
        await Assert.That(() => CellGridOperations.Plan([curved], spec)).Throws<NotSupportedException>();
        await Assert.That(() => CellGridOperations.Plan([concave], spec)).Throws<NotSupportedException>();
        await Assert.That(() => CellGridOperations.Plan([star], spec)).Throws<NotSupportedException>();
        await Assert.That(() => CellGridOperations.Plan([Rectangle(-10, -10, 10, 10), Rectangle(-1, -1, 1, 1)], spec))
            .Throws<NotSupportedException>();
    }

    private static PlanarProfileLoopRecord Rectangle(double x0, double y0, double x1, double y1) =>
        Polygon(new(x0, y0), new(x1, y0), new(x1, y1), new(x0, y1));

    private static PlanarProfileLoopRecord Polygon(params Coordinate2[] corners) =>
        new([.. corners.Select((point, index) => new ProfileLineRecord(point, corners[(index + 1) % corners.Length]))]);
}
