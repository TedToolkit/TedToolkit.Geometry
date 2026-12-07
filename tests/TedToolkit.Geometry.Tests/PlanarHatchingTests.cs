using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PlanarHatchingTests
{
    private static readonly ImmutableArray<Coordinate2> Rectangle = [new(0, 0), new(8, 0), new(8, 6), new(0, 6)];
    private static readonly ImmutableArray<Coordinate2> Hole = [new(2, 2), new(5, 2), new(5, 4), new(2, 4)];
    private static readonly PolygonHatchRegionRecord Pocket = new(Rectangle, [Hole]);

    /// <summary>Compares the ordered mark, dot identity, and both endpoints after a portable JSON round trip.</summary>
    [Test]
    [Arguments("polygon")]
    [Arguments("reflex-vertex")]
    [Arguments("signed-phase")]
    [Arguments("gaps-only")]
    [Arguments("disk")]
    [Arguments("annulus")]
    [Arguments("annulus-dots")]
    [Arguments("oblique")]
    public async Task Should_match_every_ordered_native_mark(string name)
    {
        var (pattern, region) = Fixture(name);
        var storedPattern = JsonSerializer.Deserialize<HatchPatternRecord>(JsonSerializer.Serialize(pattern))!;
        var storedRegion = JsonSerializer.Deserialize<HatchRegionRecord>(JsonSerializer.Serialize(region))!;
        var marks = HatchOperations.Generate(storedPattern, storedRegion);
        var expected = (await CurvatureSampleReference.Read())[$"hatch-{name}"];
        await Assert.That(marks.Length).IsEqualTo((int)expected[0]);
        await Assert.That(expected.Length).IsEqualTo(marks.Length * 5 + 1);
        for (var i = 0; i < marks.Length; i++)
        {
            var offset = 5 * i + 1;
            var mark = marks[i];
            await Assert.That(mark.Kind).IsEqualTo(expected[offset] == 0 ? HatchMarkKind.Line : HatchMarkKind.Dot);
            await Compare(mark.Start, expected, offset + 1);
            await Compare(mark.End, expected, offset + 3);
            if (mark.Kind == HatchMarkKind.Dot)
                await Assert.That(mark.Start).IsEqualTo(mark.End);
            else
                await Assert.That(mark.Start.DistanceTo(mark.End)).IsGreaterThan(0);
        }
    }

    /// <summary>Checks hole-edge exclusion, strict interior dots, and the independent identities of coincident tokens.</summary>
    [Test]
    public async Task Should_keep_boundary_contacts_and_dot_ownership()
    {
        var horizontal = HatchOperations.Generate(Pattern(1), Pocket);
        foreach (var y in new[] { 2d, 3d, 4d })
        {
            var atHole = horizontal.Where(mark => mark.Start.Y == y).ToArray();
            await Assert.That(atHole.Length).IsEqualTo(2);
            await Assert.That(atHole[0]).IsEqualTo(new HatchMark(HatchMarkKind.Line, new(0, y), new(2, y)));
            await Assert.That(atHole[1]).IsEqualTo(new HatchMark(HatchMarkKind.Line, new(5, y), new(8, y)));
        }
        var flipped = HatchOperations.Generate(Pattern(1), new PolygonHatchRegionRecord(
            Rectangle.Reverse().ToImmutableArray(), [Hole.Reverse().ToImmutableArray()]));
        await Assert.That(flipped.SequenceEqual(horizontal)).IsTrue();

        var marks = HatchOperations.Generate(Pattern(2, 0, [0, 1, -1, 0]), Pocket);
        var dots = marks.Where(mark => mark.Kind == HatchMarkKind.Dot && mark.Start.Y == 2).ToArray();
        await Assert.That(dots.Count(mark => mark.Start.X == 6)).IsEqualTo(2);
        await Assert.That(dots.Any(mark => mark.Start.X is 0 or 2 or 5 or 8)).IsFalse();
        var tangent = HatchOperations.Generate(Pattern(2), new CircularHatchRegionRecord(default, 4, 2));
        await Assert.That(tangent.Count(mark => mark.Start.Y == 2 && (mark.Start.X == 0 || mark.End.X == 0))).IsEqualTo(2);
    }

    /// <summary>Verifies invalid, ambiguous, and over-budget expansions refuse without returning partial geometry.</summary>
    [Test]
    public async Task Should_refuse_invalid_topology_and_numerical_limits()
    {
        var native = (await CurvatureSampleReference.Read())["hatch-invalid"];
        var touching = new PolygonHatchRegionRecord(Rectangle, [[new(0, 2), new(2, 2), new(2, 4), new(0, 4)]]);
        var crossed = new PolygonHatchRegionRecord([new(0, 0), new(4, 4), new(0, 4), new(4, 0)], []);
        await Assert.That(native.SequenceEqual([1d, 1, 1, 1, 1, 1])).IsTrue();
        await Assert.That(() => HatchOperations.Generate(Pattern(1), touching)).Throws<ArgumentException>();
        await Assert.That(() => HatchOperations.Generate(Pattern(1), crossed)).Throws<ArgumentException>();
        await Assert.That(() => HatchOperations.Generate(Pattern(0.0001), Pocket)).Throws<InvalidOperationException>();
        await Assert.That(() => HatchOperations.Generate(Pattern(1, 0, [0, 0]), Pocket)).Throws<ArgumentException>();
        await Assert.That(() => HatchOperations.Generate(Pattern(1, 0, [1, -Math.ScaleB(1, -140)]), Pocket)).Throws<ArithmeticException>();
        await Assert.That(() => HatchOperations.Generate(Pattern(1, 0, [0.0001]), Pocket)).Throws<InvalidOperationException>();
        await Assert.That(() => HatchOperations.Generate(Pattern(1), new CircularHatchRegionRecord(new(99999, 0), 2)))
            .Throws<ArgumentException>();
    }

    /// <summary>Checks portable presets, scalar-count validation, and physical dot geometry.</summary>
    [Test]
    public async Task Should_keep_native_presets_and_representable_dot_disks()
    {
        var line = HatchPatternRecord.Lines45;
        var cross = HatchPatternRecord.CrossHatch;
        var dot = HatchOperations.CreateDotRegion(new(2, 3), .4)!;
        var tiny = HatchOperations.CreateDotRegion(new(1e12, 1e12), 1e-10);
        var actual = line.Families.Concat(cross.Families)
            .SelectMany(f => new[] { f.AngleRadians, f.Origin.X, f.Origin.Y, f.TangentialStep, f.NormalStep, f.Dashes.Length })
            .Concat([dot.Center.X, dot.Center.Y, dot.Radius, tiny is null ? 1d : 0]);
        await Assert.That(actual.SequenceEqual((await CurvatureSampleReference.Read())["hatch-presets-dot"])).IsTrue();
        var description = string.Concat(Enumerable.Repeat("𐐀", 80));
        (line with { Name = "A-_2$", Description = description }).Validate();
        await Assert.That(() => (line with { Name = "-bad" }).Validate()).Throws<ArgumentException>();
        await Assert.That(() => (line with { Description = description + "a" }).Validate()).Throws<ArgumentException>();
        await Assert.That(() => (line with { Description = "bad\n" }).Validate()).Throws<ArgumentException>();
        await Assert.That(() => (line with { Description = "\uD800" }).Validate()).Throws<ArgumentException>();
    }

    /// <summary>Checks outward neighbors and round-to-even on both signs of an exact halfway phase.</summary>
    [Test]
    public async Task Should_round_complete_dyadic_phase_once()
    {
        var half = HatchDyadic.FromDouble(Math.ScaleB(1, -53));
        var midpoint = HatchDyadic.FromDouble(1) + half;
        var positive = midpoint.ToParameter();
        var negative = (-midpoint).ToParameter();
        await Assert.That(positive.Bound.Low).IsEqualTo(1d);
        await Assert.That(positive.Bound.High).IsEqualTo(Math.BitIncrement(1));
        await Assert.That(positive.Nearest).IsEqualTo(1d);
        await Assert.That(negative.Bound.Low).IsEqualTo(Math.BitDecrement(-1));
        await Assert.That(negative.Bound.High).IsEqualTo(-1d);
        await Assert.That(negative.Nearest).IsEqualTo(-1d);
        await Assert.That((midpoint + half.Multiply(2)).ToParameter().Nearest).IsEqualTo(Math.BitIncrement(Math.BitIncrement(1)));
        await Assert.That((long)(-midpoint).FloorRatio(HatchDyadic.FromDouble(1))).IsEqualTo(-2L);
    }

    private static HatchPatternRecord Pattern(double normal, double phase = 0, ImmutableArray<double> dashes = default) =>
        new("fixture", "", [new(0, default, phase, normal, dashes)]);

    private static (HatchPatternRecord Pattern, HatchRegionRecord Region) Fixture(string name) => name switch
    {
        "polygon" => (Pattern(1), Pocket),
        "reflex-vertex" => (Pattern(1), new PolygonHatchRegionRecord(
            [new(0, 0), new(8, 0), new(8, 6), new(5, 6), new(4, 3), new(3, 6), new(0, 6)], [])),
        "signed-phase" => (Pattern(-1, .5, [0, 1, -1, 0]), Pocket),
        "gaps-only" => (Pattern(1, 0, [-1]), Pocket),
        "disk" => (Pattern(1), new CircularHatchRegionRecord(default, 4)),
        "annulus" => (Pattern(1), new CircularHatchRegionRecord(default, 4, 2)),
        "annulus-dots" => (Pattern(2, 0, [0, -1]), new CircularHatchRegionRecord(default, 4, 2)),
        "oblique" => (new("fixture", "", [new(.4, new(.3, .7), .5, .8, [.75, -.5, 0])]), Pocket),
        _ => throw new ArgumentOutOfRangeException(nameof(name)),
    };

    private static async Task Compare(Point2d point, double[] expected, int i)
    {
        await Assert.That(Math.Abs(point.X - expected[i])).IsLessThan(2e-13);
        await Assert.That(Math.Abs(point.Y - expected[i + 1])).IsLessThan(2e-13);
    }
}
