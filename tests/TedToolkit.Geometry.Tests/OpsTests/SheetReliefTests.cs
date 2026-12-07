using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class SheetReliefTests
{
    private static readonly SheetPanelPlacementRecord[] Root = [new(0, RigidTransform2dRecord.Identity)];

    [Test]
    [Arguments("keep")]
    [Arguments("notch")]
    [Arguments("slot")]
    [Arguments("unrelieved")]
    public async Task Should_match_pinned_bend_trims_and_unrelieved_ends(string name)
    {
        var bend = name switch
        {
            "keep" => Bend(5, 95),
            "notch" => Bend(5, 95) with { StartRelief = new SheetBendReliefRecord.Notch() },
            "slot" => Bend(20, 80) with
            {
                StartRelief = new SheetBendReliefRecord.Slot(30, 1),
                EndRelief = new SheetBendReliefRecord.Slot(2, 1),
            },
            _ => Bend(20, 80) with { EndRelief = new SheetBendReliefRecord.Slot(0, 1) },
        };
        var flat = Develop(Bracket(bend));
        var actual = new List<double> { flat.Trims.Length };
        foreach (var trim in flat.Trims)
        {
            actual.AddRange([trim.Panel, trim.Joint, trim.Tangent.Start.X, trim.Tangent.Start.Y, trim.Tangent.End.X, trim.Tangent.End.Y]);
            AppendRegion(actual, PlanarProfileConverter.ToKernel(trim.Region));
        }
        actual.Add(flat.Unrelieved.Length);
        foreach (var end in flat.Unrelieved)
            actual.AddRange([end.Joint, end.Panel, end.Along]);
        await AssertParity(name, actual, 2e-8);

        var baseTrims = flat.Trims.Where(t => t.Panel == 0).ToArray();
        await Assert.That(baseTrims.Length).IsEqualTo(name == "slot" ? 2 : 1);
        if (name is "notch" or "keep")
        {
            var band = baseTrims[0].Tangent;
            await Assert.That(band.End.X).IsEqualTo(95).Within(1e-10);
            if (name == "notch")
                await Assert.That(band.Start.X).IsLessThan(0);
            else
                await Assert.That(band.Start.X).IsEqualTo(5).Within(1e-10);
        }
        if (name == "slot")
        {
            var slot = PlanarProfileConverter.ToKernel(baseTrims[1].Region);
            var vertices = slot.Outer.Segments.Select(s => s.Start).ToArray();
            await Assert.That(vertices.Min(p => p.X)).IsEqualTo(80).Within(1e-10);
            await Assert.That(vertices.Max(p => p.X)).IsEqualTo(82).Within(1e-10);
            await Assert.That(vertices.Max(p => p.Y)).IsEqualTo(5).Within(1e-10);
            await Assert.That(vertices.Min(p => p.Y)).IsLessThan(0);
        }
        if (name == "unrelieved")
            await Assert.That(flat.Unrelieved.Single()).IsEqualTo(new UnrelievedSheetEndRecord(0, 0, 80));
        else
            await Assert.That(flat.Unrelieved.IsEmpty).IsTrue();
    }

    [Test]
    [Arguments(false, false, "square")]
    [Arguments(false, true, "square-flipped")]
    [Arguments(true, false, "round")]
    [Arguments(true, true, "round-flipped")]
    public async Task Should_match_pinned_corner_cuts_for_both_joint_directions(bool round, bool flip, string name)
    {
        var flat = Develop(Corner(round, flip));
        var cut = PlanarProfileConverter.ToKernel(flat.Cuts.Single());
        var actual = new List<double> { flat.Cuts.Length };
        AppendRegion(actual, cut);
        await AssertParity(name, actual, 2e-8);

        var halfAllowance = Math.PI * .75;
        var center = new Point2d(96 + halfAllowance, 4 - halfAllowance);
        await Assert.That(cut.Outer.GetSignedArea().Value).IsEqualTo(round ? 16 * Math.PI : 64).Within(1e-9);
        if (round)
        {
            foreach (var arc in cut.Outer.Segments.Cast<ProfileArc>())
            {
                await Assert.That(arc.Center.DistanceTo(center)).IsLessThan(1e-10);
                await Assert.That(arc.Radius).IsEqualTo(4).Within(1e-10);
            }
        }
        else
        {
            foreach (var side in cut.Outer.Segments)
                await Assert.That(side.Start.DistanceTo(center)).IsEqualTo(4 * Math.Sqrt(2)).Within(1e-10);
        }
    }

    [Test]
    public async Task Should_match_pinned_torn_end_and_maintain_clearance_through_the_folded_thickness()
    {
        var sheet = Corner(round: true, flip: false);
        var joint = sheet.Joints[0];
        const double s = .7071067811865475244;
        var bend = (SheetConnectionRecord.Bend)joint.Connection with
        {
            Far = new(0, 98 - .5 * s),
            EndRelief = new SheetBendReliefRecord.Tear(new(-s, 0, s), -100 * s),
        };
        sheet = sheet with { Joints = sheet.Joints.SetItem(0, joint with { Connection = bend }), Corners = [] };
        var flat = Develop(sheet);
        var zone = PlanarProfileConverter.ToKernel(flat.Bends.Single(b => b.Joint == 0).Region);
        var actual = new List<double>();
        AppendRegion(actual, zone);
        await AssertParity("tear", actual, 2e-7);

        var folded = SheetDevelopmentOperations.Fold(sheet, flat, [FrameConverter.ToRecord(Frame3d.Identity)]);
        var shape = folded.Bends[0] ?? throw new InvalidOperationException("The folded bend is missing.");
        var torn = zone.Outer.Segments.OfType<ProfileBezier>().ToArray();
        await Assert.That(torn.Length is >= 1 and <= 3).IsTrue();
        var widest = double.NegativeInfinity;
        foreach (var segment in torn)
        {
            for (var i = 0; i <= 8; i++)
            {
                var p = segment.Evaluate(i / 8d);
                var angle = shape.GetParameters(p).AngleRadians;
                var least = Math.Min(Clearance(shape.Evaluate(p, 0)), Clearance(shape.Evaluate(p, 2)));
                await Assert.That(least).IsEqualTo(.25 * angle / shape.AngleRadians).Within(1e-3);
                widest = Math.Max(widest, least);
            }
        }
        await Assert.That(widest).IsEqualTo(.25).Within(1e-9);

        static double Clearance(Point3d p) => (100 - p.X - p.Y) * s;
    }

    [Test]
    public async Task Should_match_pinned_refusals_when_the_torn_end_cannot_be_fitted()
    {
        var actual = new List<double>();
        foreach (var offset in new[] { 0d, double.NaN })
        {
            var sheet = Bracket(Bend(0, 100) with { EndRelief = new SheetBendReliefRecord.Tear(new(1e-6, 0, 1), offset) });
            var error = await Assert.That(() => SheetDevelopmentOperations.Develop(sheet, Root)).Throws<SheetTornEndException>();
            actual.Add(error?.Joint == 0 && !error.AtStart ? 1 : 0);
        }
        await AssertParity("refusal", actual, 0);
    }

    private static SheetDefinitionRecord Bracket(SheetConnectionRecord.Bend bend)
    {
        var chart = RigidTransform2d.Create(1.1, new(7, -3));
        var flange = chart.Transform(PlanarProfileConverter.ToKernel(SheetLayoutTests.Rectangle(0, -20, 100, 20)));
        return new(2, .5, [Panel("base", 100, 60, 0), new("flange", new SheetPanelSurfaceRecord.Plane(), PlanarProfileConverter.ToRecord(flange))],
            [new(new(0, default, new(1, 0)), new(1, new(7, -3), new(chart.Cosine, chart.Sine)), bend)]);
    }

    private static SheetDefinitionRecord Corner(bool round, bool flip)
    {
        var notch = new SheetBendReliefRecord.Notch();
        var north = new SheetJointRecord(new(0, default, new(1, 0)), new(1, default, new(1, 0)),
            Bend(0, 96) with { EndRelief = notch });
        var east = flip
            ? new SheetJointRecord(new(2, new(60, 0), new(-1, 0)), new(0, new(100, 60), new(0, -1)), Bend(0, 56) with { EndRelief = notch })
            : new SheetJointRecord(new(0, new(100, 0), new(0, 1)), new(2, default, new(1, 0)), Bend(4, 60) with { StartRelief = notch });
        return new(2, .5, [Panel("floor", 100, 60, 0), Panel("wall a", 100, 30, -30), Panel("wall b", 60, 30, -30)], [north, east])
        {
            Corners = [new(0, 1, round ? SheetCornerReliefKindRecord.Round : SheetCornerReliefKindRecord.Square, 8)],
        };
    }

    private static SheetConnectionRecord.Bend Bend(double start, double end) =>
        new(Math.PI / 2, 2, true, SheetBendDatumRecord.Sharp, new(start, end), new(start, end)) { TrimSecondTail = true };

    private static SheetPanelRecord Panel(string name, double width, double height, double y) =>
        new(name, new SheetPanelSurfaceRecord.Plane(), SheetLayoutTests.Rectangle(0, y, width, height));

    private static SheetDevelopmentRecord Develop(SheetDefinitionRecord sheet) =>
        RoundTrip(SheetDevelopmentOperations.Develop(RoundTrip(sheet), Root));

    internal static T RoundTrip<T>(T record) =>
        JsonSerializer.Deserialize<T>(JsonSerializer.Serialize(record)) ?? throw new InvalidOperationException("The sheet record did not round trip.");

    internal static void AppendRegion(List<double> row, PlanarProfileRegion region)
    {
        row.AddRange([region.Outer.GetSignedArea().Value, region.Outer.Segments.Length]);
        foreach (var segment in region.Outer.Segments)
        {
            row.Add(segment switch { ProfileLine => 0, ProfileArc => 1, ProfileBezier => 2, _ => -1 });
            foreach (var t in new[] { 0d, .5, 1 })
            {
                var p = segment.Evaluate(t);
                row.AddRange([p.X, p.Y]);
            }
        }
    }

    private static async Task AssertParity(string name, List<double> actual, double tolerance)
    {
        var expected = (await SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE"))[$"sheet-relief-{name}"];
        await Assert.That(actual.Count).IsEqualTo(expected.Length);
        for (var i = 0; i < actual.Count; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(tolerance).Because($"{name} value {i}");
    }
}
