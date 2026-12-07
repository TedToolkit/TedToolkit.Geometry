using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.CellGridOperationsTests;

internal sealed class PlanTests
{
    private static readonly CellGridSpecificationRecord Square = new(CellGridShapeRecord.Square, Size: 2, Web: 1,
        Clipping: CellGridClippingRecord.Whole);
    private static readonly CellGridSpecificationRecord Free = Square with { Size = 5, Web = 5, Clipping = CellGridClippingRecord.Free };

    /// <summary>Compares each planned opening, its boundary primitives, and aggregate counts and area with pinned Rust.</summary>
    [Test]
    [Arguments("whole-rectangle")]
    [Arguments("whole-margin")]
    [Arguments("whole-nested")]
    [Arguments("whole-circle-margin")]
    [Arguments("free-hole")]
    [Arguments("free-split")]
    [Arguments("free-circle-circle")]
    [Arguments("free-square-circle")]
    [Arguments("free-conic")]
    [Arguments("whole-keepout")]
    [Arguments("whole-default-round")]
    [Arguments("empty")]
    [Arguments("snap-aligned")]
    [Arguments("snap-outset")]
    [Arguments("snap-inset")]
    [Arguments("snap-collapsed")]
    [Arguments("snap-merged-step")]
    [Arguments("snap-round-hole")]
    [Arguments("snap-mixed")]
    [Arguments("snap-square")]
    [Arguments("snap-triangle")]
    [Arguments("snap-notched")]
    [Arguments("snap-cubic-hole")]
    public async Task Should_match_native_ordered_plan(string name)
    {
        var (spec, field) = Fixture(name);
        var encoded = JsonSerializer.Serialize(CellGridOperations.Plan(field, spec));
        var plan = JsonSerializer.Deserialize<CellGridPlanRecord>(encoded)!;
        var values = (await CurvatureSampleReference.Read())[$"cell-field-{name}"];
        await Assert.That(plan.Cells.Length).IsEqualTo((int)values[0]);
        await Assert.That(plan.WholeCount).IsEqualTo((int)values[1]);
        await Assert.That(plan.PartialCount).IsEqualTo((int)values[2]);
        await Near(plan.OpenArea, values[3]);
        await Assert.That(plan.Warnings.Length).IsEqualTo((int)values[4]);
        await Near(plan.OpenArea, plan.Cells.Sum(cell => cell.Area));
        var offset = 5;
        var fallback = name.StartsWith("snap-", StringComparison.Ordinal) ? (int)values[offset++] : 0;
        await Assert.That(plan.FallbackCount).IsEqualTo(fallback);
        await Assert.That(plan.Cells.Count(cell => cell.Kind == CellOpeningKindRecord.Fallback)).IsEqualTo(fallback);
        foreach (var cell in plan.Cells)
        {
            await Assert.That(cell.I).IsEqualTo((long)values[offset++]);
            await Assert.That(cell.J).IsEqualTo((long)values[offset++]);
            await Assert.That(cell.Kind).IsEqualTo((CellOpeningKindRecord)(int)values[offset++]);
            await Near(cell.Center.X, values[offset++]);
            await Near(cell.Center.Y, values[offset++]);
            await Near(cell.Area, values[offset++]);
            await Assert.That(cell.Loops.Length).IsEqualTo((int)values[offset++]);
            var measured = 0d;
            foreach (var loop in cell.Loops)
            {
                var boundary = PlanarProfileConverter.ToKernel(loop);
                await Assert.That(boundary.IsClosed(1e-6)).IsTrue();
                measured += boundary.GetSignedArea().Value;
                await Assert.That(loop.Segments.Length).IsEqualTo((int)values[offset++]);
                var data = loop.Segments.Select(EncodeSegment).ToArray();
                if (cell.Kind == CellOpeningKindRecord.Fallback)
                {
                    // A closed single-chord loop can start at any corner. Require the same
                    // directed boundary up to cyclic rotation.
                    var rotation = -1;
                    for (var k = 0; k < data.Length; k++)
                    {
                        if (Enumerable.Range(0, data.Length).All(i => Enumerable.Range(0, 6).All(j =>
                            IsNear(data[(i + k) % data.Length][j], values[offset + 6 * i + j]))))
                        {
                            rotation = k;
                            break;
                        }
                    }
                    if (rotation < 0)
                        throw new InvalidOperationException($"Fallback geometry differs at ({cell.I}, {cell.J}) in {name}. " +
                            $"Managed {JsonSerializer.Serialize(data)}. Rust {JsonSerializer.Serialize(values.Skip(offset).Take(6 * data.Length))}.");
                    offset += 6 * data.Length;
                    continue;
                }
                foreach (var segment in data)
                    foreach (var item in segment)
                        await Near(item, values[offset++]);
            }
            await Near(measured, cell.Area);
        }
        await Assert.That(offset).IsEqualTo(values.Length);
    }

    /// <summary>Checks that contained holes retain clockwise winding and a crossing keep-out can split one opening.</summary>
    [Test]
    public async Task Should_keep_holes_and_disconnected_opening_components()
    {
        var (_, holed) = Fixture("free-hole");
        var opening = CellGridOperations.Plan(holed, Free).Cells.Single();
        var region = PlanarProfileOperations.GroupOrientedLoops(opening.Loops.AsSpan()).Single();
        await Assert.That(region.Holes.Length).IsEqualTo(1);
        await Near(opening.Area, 25 - Math.PI);
        await Assert.That(PlanarProfileOperations.Contains(region.Holes[0], default) == true).IsTrue();
        var (_, split) = Fixture("free-split");
        var parts = CellGridOperations.Plan(split, Free).Cells.Single();
        var regions = PlanarProfileOperations.GroupOrientedLoops(parts.Loops.AsSpan());
        await Assert.That(regions.Length).IsEqualTo(2);
        await Assert.That(regions.All(region => region.Holes.IsEmpty)).IsTrue();
    }

    /// <summary>Checks the aligned hexagon counts, the fallback area fractions, and clearance of every side from a round keep-out.</summary>
    [Test]
    public async Task Should_follow_lattice_chords_and_keep_the_rounded_hole_open()
    {
        var (aligned, box) = Fixture("snap-aligned");
        var regular = CellGridOperations.Plan(box, aligned);
        await Assert.That(regular.WholeCount).IsEqualTo(11);
        await Assert.That(regular.PartialCount).IsEqualTo(12);
        await Assert.That(regular.FallbackCount).IsEqualTo(0);
        var (spec, outline) = Fixture("snap-round-hole");
        var round = CellGridOperations.Plan(outline, spec);
        await Assert.That(round.FallbackCount).IsGreaterThan(0);
        var center = new Point2d(10, 10);
        var wholeArea = Math.Sqrt(3) / 2 * spec.Size * spec.Size;
        foreach (var cell in round.Cells)
        {
            if (cell.Kind == CellOpeningKindRecord.Fallback)
                await Assert.That(new[] { 5d / 6, .5, 1d / 6 }.Any(fraction => Math.Abs(cell.Area / wholeArea - fraction) < 1e-9)).IsTrue();
            foreach (var line in cell.Loops.SelectMany(loop => loop.Segments).OfType<ProfileLineRecord>())
            {
                var a = new Point2d(line.Start.X, line.Start.Y);
                var b = new Point2d(line.End.X, line.End.Y);
                var direction = b.OffsetFrom(a);
                var fraction = Math.Clamp(center.OffsetFrom(a).Dot(direction) / direction.LengthSquared, 0, 1);
                var closest = new Point2d(a.X + direction.X * fraction, a.Y + direction.Y * fraction);
                await Assert.That(closest.DistanceTo(center)).IsGreaterThan(6 - 1e-6);
            }
        }
        var (withFree, mixedOutline) = Fixture("snap-mixed");
        var mixed = CellGridOperations.Plan(mixedOutline, withFree);
        await Assert.That(mixed.Cells.Any(cell => cell.Kind == CellOpeningKindRecord.Snapped)).IsTrue();
        await Assert.That(mixed.Cells.Any(cell => cell.Kind == CellOpeningKindRecord.Free &&
            cell.Loops.Any(loop => loop.Segments.Any(segment => segment is ProfileArcRecord)))).IsTrue();
    }

    /// <summary>Checks that each extra inset line reduces the openings and that snapped straight edges survive a fixed arc.</summary>
    [Test]
    public async Task Should_inset_the_field_and_trim_a_retained_arc_to_its_neighbors()
    {
        var (inset, rectangle) = Fixture("snap-inset");
        var baseline = CellGridOperations.Plan(rectangle, inset with { SnapInset = 0 });
        var shrunk = CellGridOperations.Plan(rectangle, inset);
        await Assert.That(shrunk.OpenArea).IsLessThan(baseline.OpenArea);
        var (spec, notched) = Fixture("snap-notched");
        var plan = CellGridOperations.Plan(notched, spec);
        var right = plan.Cells.SelectMany(cell => cell.Loops).SelectMany(loop => loop.Segments)
            .OfType<ProfileLineRecord>().Max(line => Math.Max(line.Start.X, line.End.X));
        await Near(right, 42);
        await Assert.That(plan.Warnings.IsEmpty).IsTrue();
    }

    /// <summary>Verifies the input, enumeration budget, and cancellation refusals through the portable entry point.</summary>
    [Test]
    public async Task Should_refuse_an_invalid_or_oversized_field()
    {
        var expected = (await CurvatureSampleReference.Read())["cell-field-refusals"];
        await Assert.That(expected.All(flag => flag == 1)).IsTrue();
        var open = new PlanarProfileLoopRecord([new ProfileLineRecord(default, new(3, 1))]);
        var collapsed = new PlanarProfileLoopRecord([new ProfileLineRecord(default, default)]);
        await Assert.That(() => CellGridOperations.Plan([open], Square)).Throws<ArgumentException>();
        await Assert.That(() => CellGridOperations.Plan([collapsed], Square)).Throws<ArgumentException>();
        await Assert.That(() => CellGridOperations.Plan([Rect(-1000, -1000, 1000, 1000)], Square)).Throws<InvalidOperationException>();
        await Assert.That(() => CellGridOperations.Plan([Rect(-2, -2, 2, 2)], Square, new CancellationToken(true)))
            .Throws<OperationCanceledException>();
    }

    private static (CellGridSpecificationRecord Spec, PlanarProfileLoopRecord[] Field) Fixture(string name) => name switch
    {
        "whole-rectangle" => (Square, [Rect(-4, -4, 7, 5)]),
        "whole-margin" => (Square with { Margin = .25 }, [Rect(-4, -4, 7, 5)]),
        "whole-nested" => (new(Size: 2, Web: .75, AngleRadians: .17, Anchor: new(.75, -.5), Clipping: CellGridClippingRecord.Whole),
            [Circle(default, 3.25), Rect(-11, -8, 10, 9), Rect(-6, -5, 6, 5)]),
        "whole-circle-margin" => (Square with { Shape = CellGridShapeRecord.Circle, CenterGrid = CellCenterGridRecord.Square, Web = .5, Margin = .4 },
            [Circle(new(.25, 0), 6)]),
        "free-hole" => (Free, [Rect(-4, -4, 4.25, 4.5), Circle(default, 1)]),
        "free-split" => (Free, [Rect(-4, -4.5, 4, 4.5), Rect(-.65, -4, .5, 4)]),
        "free-circle-circle" => (Free with { Shape = CellGridShapeRecord.Circle }, [Circle(new(1, .6), 2.3)]),
        "free-square-circle" => (Free, [Circle(new(1, .6), 2.3)]),
        "free-conic" => (Free, [new([
            new ProfileLineRecord(new(-3, -2), new(3, -2)), new ProfileLineRecord(new(3, -2), new(3, 0)),
            new ProfileConicRecord(new(3, 0), new(0, 3.2), new(-3, 0), .8), new ProfileLineRecord(new(-3, 0), new(-3, -2)),
        ])]),
        "whole-keepout" => (Free with { KeepoutClipping = CellGridClippingRecord.Whole }, [Rect(-4, -4, 4.25, 4.5), Circle(default, 1)]),
        "whole-default-round" => (new(CellGridShapeRecord.Circle, Size: 2, Web: .5), [Rect(-4, -4, 4, 4)]),
        "empty" => (Square, []),
        _ when name.StartsWith("snap-", StringComparison.Ordinal) => SnapFixture(name),
        _ => throw new ArgumentOutOfRangeException(nameof(name)),
    };

    private static (CellGridSpecificationRecord Spec, PlanarProfileLoopRecord[] Field) SnapFixture(string name)
    {
        var hex = new CellGridSpecificationRecord();
        const double sqrt3 = 1.7320508075688772;
        var r = 5 / sqrt3;
        var h = 6.2 * sqrt3 / 2;
        var x1 = 4 * h + r / 2;
        var y1 = 4 * 6.2;
        var roundHole = new PlanarProfileLoopRecord([new ProfileArcRecord(new(10, 10), 6, 0, Math.PI),
            new ProfileArcRecord(new(10, 10), 6, Math.PI, Math.PI)]);
        return name switch
        {
            "snap-aligned" => (hex, [Rect(-r / 2, 0, x1, y1)]),
            "snap-outset" => (hex, [Rect(-r / 2 - .5, -.5, x1 + .5, y1 + .5)]),
            "snap-inset" => (hex with { SnapInset = 2 }, [Rect(.3, .2, 40.1, 38.7)]),
            "snap-collapsed" => (hex, [Rect(.5, .5, 20, 2.5)]),
            "snap-merged-step" => (hex, [Rect(-30, -20, 30, 20),
                Polygon([new(-6, 0), new(6, 0), new(6, 8), new(-6.3, 8), new(-6.3, 4), new(-6, 4)])]),
            "snap-round-hole" => (hex, [Rect(-15, -12, 25, 25), roundHole]),
            "snap-mixed" => (hex with { KeepoutClipping = CellGridClippingRecord.Free }, [Rect(-15, -12, 25, 25), roundHole]),
            "snap-square" => (hex with { Shape = CellGridShapeRecord.Square, Size = 3, Web = .9 },
                [Polygon([new(-1, -3), new(11.25, -3), new(16.2, 1.95), new(6, 12.15), new(-1, 5.15)])]),
            "snap-triangle" => (hex with { Shape = CellGridShapeRecord.Triangle },
                [Polygon([new(-sqrt3 * 11.8, -11.8), new(sqrt3 * 11.8, -11.8), new(0, 2 * 11.8)])]),
            "snap-notched" => (hex with { Size = 10, Web = 2, AngleRadians = Math.PI / 2 }, [NotchedField()]),
            "snap-cubic-hole" => (hex with { Size = 10, Web = 2, AngleRadians = Math.PI / 2 }, [NotchedField(), new([
                new ProfileBezierRecord([new(6, 0), new(6, 6), new(14, 6), new(14, 0)]),
                new ProfileBezierRecord([new(14, 0), new(14, -6), new(6, -6), new(6, 0)]),
            ])]),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
    }

    private static PlanarProfileLoopRecord Polygon(Coordinate2[] vertices) =>
        new([.. vertices.Select((a, i) => (ProfileSegmentRecord)new ProfileLineRecord(a, vertices[(i + 1) % vertices.Length]))]);

    private static PlanarProfileLoopRecord NotchedField()
    {
        const double radius = 7.1;
        var y = Math.Sqrt(radius * radius - 36);
        var a = Math.Atan2(y, -6);
        return new([
            new ProfileLineRecord(new(-45.5, -24.5), new(47.5, -24.5)),
            new ProfileLineRecord(new(47.5, -24.5), new(47.5, 24.5)),
            new ProfileLineRecord(new(47.5, 24.5), new(-45.5, 24.5)),
            new ProfileLineRecord(new(-45.5, 24.5), new(-45.5, y)),
            new ProfileArcRecord(new(-39.5, 0), radius, a, -2 * a),
            new ProfileLineRecord(new(-45.5, -y), new(-45.5, -24.5)),
        ]);
    }

    private static PlanarProfileLoopRecord Rect(double x0, double y0, double x1, double y1) => new([
        new ProfileLineRecord(new(x0, y0), new(x1, y0)), new ProfileLineRecord(new(x1, y0), new(x1, y1)),
        new ProfileLineRecord(new(x1, y1), new(x0, y1)), new ProfileLineRecord(new(x0, y1), new(x0, y0)),
    ]);

    private static PlanarProfileLoopRecord Circle(Coordinate2 center, double radius) =>
        new([new ProfileArcRecord(center, radius, 0, Math.Tau)]);

    private static double[] EncodeSegment(ProfileSegmentRecord segment) => segment switch
    {
        ProfileLineRecord line => [0, line.Start.X, line.Start.Y, line.End.X, line.End.Y, 0],
        ProfileArcRecord arc => [1, arc.Center.X, arc.Center.Y, arc.Radius, arc.StartAngleRadians, arc.SweepRadians],
        _ => throw new InvalidOperationException("A planned opening must use line and arc segments."),
    };

    private static bool IsNear(double actual, double expected) =>
        Math.Abs(actual - expected) < 4e-12 * (1 + Math.Abs(expected));

    private static async Task Near(double actual, double expected) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThan(4e-12 * (1 + Math.Abs(expected)));
}
