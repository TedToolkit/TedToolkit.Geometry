using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class SheetLayoutTests
{
    /// <summary>Applies the native panel and joint limits before inspecting the sheet geometry.</summary>
    [Test]
    [Arguments(10_000, 0)]
    [Arguments(0, 20_000)]
    public async Task Should_apply_the_inclusive_native_development_limits(int panels, int joints)
    {
        // develop.rs::MAX_PANELS/MAX_JOINTS and develop/layout.rs::develop.
        var atLimit = new SheetDefinition(0, .5, ImmutableArray.Create<SheetPanel>(new SheetPanel[panels]),
            ImmutableArray.Create<SheetJoint>(new SheetJoint[joints]));
        var overLimit = panels > 0
            ? atLimit with { Panels = ImmutableArray.Create<SheetPanel>(new SheetPanel[panels + 1]) }
            : atLimit with { Joints = ImmutableArray.Create<SheetJoint>(new SheetJoint[joints + 1]) };

        await Assert.That(() => SheetLayout.Develop(atLimit)).Throws<ArgumentOutOfRangeException>()
            .WithMessageMatching("*thickness must be positive and finite*");
        await Assert.That(() => SheetLayout.Develop(overLimit)).Throws<ArgumentException>()
            .WithMessageMatching("*at most 10,000 panels and 20,000 joints*");
    }

    [Test]
    [Arguments("roll")]
    [Arguments("sharp")]
    [Arguments("hem")]
    [Arguments("ring")]
    public async Task Should_match_pinned_placements_zones_trims_and_loop_residuals(string name)
    {
        var expected = (await Native())[$"sheet-layout-{name}"];
        var (sheet, anchors) = Create(name);
        var input = JsonSerializer.Deserialize<SheetDefinitionRecord>(JsonSerializer.Serialize(sheet))
            ?? throw new InvalidOperationException("The sheet record did not round trip.");
        var layout = SheetDevelopmentOperations.Develop(input, anchors);
        var result = JsonSerializer.Deserialize<SheetDevelopmentRecord>(JsonSerializer.Serialize(layout))
            ?? throw new InvalidOperationException("The developed sheet record did not round trip.");
        var actual = Read(result);
        await Assert.That(actual.Count).IsEqualTo(expected.Length);
        for (var i = 0; i < actual.Count; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(2e-8).Because($"{name} value {i}");

        if (name is "sharp" or "hem")
        {
            var zone = result.Bends.Single();
            var allowance = (name == "sharp" ? Math.PI / 2 : Math.PI) * 4.6;
            var near = PlanarProfileConverter.ToKernel(zone.Near);
            var far = PlanarProfileConverter.ToKernel(zone.Far);
            var direction = near.End.OffsetFrom(near.Start);
            await Assert.That(Math.Abs(direction.Cross(far.Start.OffsetFrom(near.Start))) / direction.Length)
                .IsEqualTo(allowance).Within(1e-10);
            await Assert.That(result.Trims.All(trim => Area(trim.Region) > 0)).IsTrue();
        }
        if (name == "roll")
        {
            await Assert.That(result.Panels[4]).IsNull();
            await Assert.That(result.Pieces[0].SequenceEqual([0, 1, 2])).IsTrue();
            await Assert.That(result.Cuts.Length).IsEqualTo(1);
        }
    }

    [Test]
    public async Task Should_preserve_the_rigid_rotation_inverse_and_arc_representation()
    {
        var expected = (await Native())["sheet-layout-rigid"];
        await Assert.That(RigidTransform2d.TryAlign(new(3, -1), new(1, 2), new(12, 8), new(-3, 1), out var motion)).IsTrue();
        var composed = motion.Then(RigidTransform2d.Create(-.7, new(2, -4)));
        var test = new Point2d(-1, 7);
        var moved = composed.Transform(test);
        var recovered = composed.Inverse().Transform(moved);
        var arc = (ProfileArc)composed.Transform(new ProfileArc(new(2, -1), 3, .7, -1.8));
        var actual = new[] { motion.Cosine, motion.Sine, motion.Translation.X, motion.Translation.Y, composed.AngleRadians,
            moved.X, moved.Y, recovered.X, recovered.Y, arc.Center.X, arc.Center.Y, arc.Radius, arc.StartAngleRadians,
            arc.SweepRadians, RigidTransform2d.TryAlign(new(3, -1), new(1e-10, 0), new(12, 8), new(1, 0), out _) ? 0 : 1 };
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-12);
        await Assert.That(recovered.DistanceTo(test)).IsLessThan(1e-12);
        await Assert.That(SheetLayoutConverter.ToKernel(SheetLayoutConverter.ToRecord(composed))).IsEqualTo(composed);
    }

    [Test]
    public async Task Should_refuse_invalid_sharp_bends_joint_directions_and_anchor_indices()
    {
        var expected = (await Native())["sheet-layout-refusals"];
        await Assert.That(expected.All(value => value == 1)).IsTrue();
        var (sheet, _) = Create("sharp");
        var joint = sheet.Joints[0];
        var invalid = sheet with { Joints = [joint with { Connection = ((SheetConnectionRecord.Bend)joint.Connection) with { AngleRadians = Math.PI } }] };
        await Assert.That(() => SheetDevelopmentOperations.Develop(invalid)).Throws<ArgumentException>();
        await Assert.That(() => SheetDevelopmentOperations.Develop(sheet with
        {
            Joints = [joint with { First = joint.First with { Direction = new(2, 0) } }],
        })).Throws<ArgumentException>();
        await Assert.That(() => SheetDevelopmentOperations.Develop(sheet, [new(50, RigidTransform2dRecord.Identity)]))
            .Throws<ArgumentException>();
        await Assert.That(() => SheetDevelopmentOperations.Develop(sheet, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    internal static (SheetDefinitionRecord Sheet, SheetPanelPlacementRecord[] Anchors) Create(string name)
    {
        var plane = new SheetPanelSurfaceRecord.Plane();
        if (name == "roll")
        {
            var roll = new SheetPanelSurfaceRecord.Cylinder(30, true);
            return (new(2, .3, [Panel("floor", 100, 40), new("roll", roll, Rectangle(0, 0, 100, Math.PI / 2)),
                    Panel("wall", 100, 30), Panel("loose", 12, 6), new("empty", plane, new(new([]), []))],
                [Seam(0, 40, 1, 0, 100), Seam(1, Math.PI / 2, 2, 0, 100)], [new(3, Rectangle(1, 2, 2, 3))]),
                [new(0, Pose(.3, 4, -7)), new(2, Pose(1, 1000, 40))]);
        }
        if (name == "ring")
            return (new(2, .3, [Panel("a", 10, 5), Panel("b", 10, 5), Panel("c", 10, 5)],
                [Seam(0, 5, 1, 0, 10), Seam(1, 5, 2, 0, 10), Seam(2, 5, 0, 0, 10)]),
                [new(0, RigidTransform2dRecord.Identity)]);
        var sharp = name == "sharp";
        var bend = new SheetConnectionRecord.Bend(sharp ? Math.PI / 2 : Math.PI, 4, sharp,
            sharp ? SheetBendDatumRecord.Sharp : SheetBendDatumRecord.Tangent, new(2, 17), new(1, 15))
        {
            TrimFirstTail = true,
        };
        return (new(2, .3, [Panel("base", 20, 12), Panel("flange", 20, 8)],
                [Seam(0, 12, 1, 0, 20) with { Connection = bend }]),
            sharp ? [new(0, RigidTransform2dRecord.Identity)] : [new(1, Pose(-.4, -3, 8))]);

        SheetPanelRecord Panel(string label, double width, double height) => new(label, plane, Rectangle(0, 0, width, height));
    }

    private static List<double> Read(SheetDevelopmentRecord layout)
    {
        var row = new List<double> { layout.Placements.Length };
        for (var i = 0; i < layout.Placements.Length; i++)
        {
            var p = layout.Placements[i];
            var panel = layout.Panels[i];
            row.AddRange([p.Cosine, p.Sine, p.Translation.X, p.Translation.Y, panel is null ? 0 : 1]);
            if (panel is { } material)
            {
                row.Add(Area(material.Region));
                Add(First(material.Region));
            }
        }
        row.Add(layout.Pieces.Length);
        foreach (var piece in layout.Pieces)
        {
            row.Add(piece.Length);
            row.AddRange(piece.Select(index => (double)index));
        }
        row.Add(layout.LoopMismatches.Length);
        foreach (var loop in layout.LoopMismatches)
            row.AddRange([loop.Joint, loop.Distance, loop.AngleRadians]);
        row.Add(layout.Bends.Length);
        foreach (var bend in layout.Bends)
        {
            row.AddRange([bend.Joint, bend.FirstPanel, bend.SecondPanel, Area(bend.Region)]);
            Add(bend.Near.Start);
            Add(bend.Near.End);
            Add(bend.Far.Start);
            Add(bend.Far.End);
        }
        row.Add(layout.Trims.Length);
        foreach (var trim in layout.Trims)
        {
            row.AddRange([trim.Panel, trim.Joint, Area(trim.Region)]);
            Add(trim.Tangent.Start);
            Add(trim.Tangent.End);
        }
        row.Add(layout.Cuts.Length);
        foreach (var cut in layout.Cuts)
        {
            row.Add(Area(cut));
            Add(First(cut));
        }
        return row;

        void Add(Coordinate2 p) => row.AddRange([p.X, p.Y]);
    }

    private static double Area(PlanarProfileRegionRecord region) => PlanarProfileConverter.ToKernel(region.Outer).GetSignedArea().Value;

    private static Coordinate2 First(PlanarProfileRegionRecord region) => ((ProfileLineRecord)region.Outer.Segments[0]).Start;

    private static RigidTransform2dRecord Pose(double radians, double x, double y) =>
        SheetLayoutConverter.ToRecord(RigidTransform2d.Create(radians, new(x, y)));

    private static SheetJointRecord Seam(int a, double ya, int b, double yb, double x) =>
        new(new(a, new(x, ya), new(-1, 0)), new(b, new(x, yb), new(-1, 0)), new SheetConnectionRecord.Seam());

    internal static PlanarProfileRegionRecord Rectangle(double x, double y, double width, double height)
    {
        Coordinate2[] p = [new(x, y), new(x + width, y), new(x + width, y + height), new(x, y + height)];
        return new(new([.. p.Select((point, i) => new ProfileLineRecord(point, p[(i + 1) % p.Length]))]), []);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
