namespace TedToolkit.Geometry.Tests;

internal sealed class DogboneReliefsTests
{
    private const double Radius = 1.5;
    private static readonly Point3d Start = new(0, 0, 4);
    private static readonly Point3d End = new(0, 0, 10);
    private static readonly Vector3d Up = new(0, 0, 1);
    private static readonly DogboneWall AlongX = new(new(0, 1, 0), true, 20);
    private static readonly DogboneWall AlongY = new(new(1, 0, 0), false, 14);

    [Test]
    public async Task Should_place_bisector_and_t_bone_cylinders_and_only_extend_the_open_end()
    {
        var basic = DogboneReliefs.Plan(Start, End, AlongX, AlongY, new(Radius, new DogboneStyle.Normal()), [Up], [Up]);
        var offset = Radius / Math.Sqrt(2);
        await CheckCylinder(basic, new(offset, offset, 4), Up, 6 + Radius);
        var curved = DogboneReliefs.Plan(Start, End, AlongX, AlongY, new(Radius, new DogboneStyle.Normal()), [Up], [Up, null]);
        await CheckCylinder(curved, new(offset, offset, 4), Up, 6);

        var longer = DogboneReliefs.Plan(Start, End, AlongX, AlongY, new(Radius, new DogboneStyle.TBone()), [Up], [Up]);
        await CheckCylinder(longer, new(Radius, 0, 4), Up, 6 + Radius);
        var shorter = DogboneReliefs.Plan(Start, End, AlongX, AlongY, new(Radius, new DogboneStyle.TBone(true)), [Up], [Up]);
        await CheckCylinder(shorter, new(0, Radius, 4), Up, 6 + Radius);
    }

    [Test]
    public async Task Should_keep_the_equal_wall_choice_when_walls_and_edge_direction_are_reversed()
    {
        var options = new DogboneOptions(Radius, new DogboneStyle.TBone());
        var y = AlongY with { Length = AlongX.Length };
        var forward = DogboneReliefs.Plan(Start, End, AlongX, y, options, [Up], [Up]);
        var reverse = DogboneReliefs.Plan(End, Start, y with { IsLeft = true }, AlongX with { IsLeft = false }, options, [Up], [Up]);
        await CheckCylinder(forward, new(Radius, 0, 4), Up, 6 + Radius);
        await CheckCylinder(reverse, new(Radius, 0, 10 + Radius), new(0, 0, -1), 6 + Radius);
    }

    [Test]
    [Arguments(.1)]
    [Arguments(.4)]
    [Arguments(.9)]
    public async Task Should_pull_the_blind_cap_above_a_tilted_floor(double beta)
    {
        var lean = new Vector3d(-1 / Math.Sqrt(2), -1 / Math.Sqrt(2), 0);
        var floor = Up.Scale(Math.Cos(beta)).Add(lean.Scale(Math.Sin(beta)));
        var relief = DogboneReliefs.Plan(Start, End, AlongX, AlongY, new(Radius, new DogboneStyle.Normal()), [floor], [Up]);
        var offset = Radius / Math.Sqrt(2);
        var pullBack = 2 * Radius * Math.Tan(beta);
        await CheckCylinder(relief, new(offset, offset, 4 + pullBack), Up, 6 + Radius - pullBack);
        for (var i = 0; i < 64; i++)
        {
            var angle = i * Math.Tau / 64;
            var cylinderBase = relief.Cylinder!.Value.Base;
            var rim = new Point3d(cylinderBase.X + Radius * Math.Cos(angle),
                cylinderBase.Y + Radius * Math.Sin(angle), cylinderBase.Z);
            await Assert.That(floor.Dot(rim.OffsetFrom(Start))).IsGreaterThanOrEqualTo(-1e-9);
        }
    }

    [Test]
    public async Task Should_report_distinct_refusals_for_convex_smooth_wide_and_blocked_corners()
    {
        var normal = new DogboneOptions(Radius, new DogboneStyle.Normal());
        var convex = DogboneReliefs.Plan(Start, End, AlongX with { IsLeft = false }, AlongY with { IsLeft = true }, normal);
        var smooth = DogboneReliefs.Plan(Start, End, AlongX, AlongX with { IsLeft = false }, normal);
        var wide = DogboneReliefs.Plan(Start, End, AlongX, AlongY, normal with { MaximumAngleRadians = 1 });
        var unreachable = DogboneReliefs.Plan(Start, End, AlongX, AlongY, normal with { Style = new DogboneStyle.Minimal(Radius) });
        var tooLong = DogboneReliefs.Plan(Start, End, AlongX, AlongY, normal, [Up], [new Vector3d(1, 0, 1e-8)]);
        var blocked = DogboneReliefs.Plan(Start, End, AlongX, AlongY, normal, [new Vector3d(-1, -1, .05)], [Up]);
        await Assert.That(convex.Kind).IsEqualTo(DogboneReliefKind.Convex);
        await Assert.That(smooth.Kind).IsEqualTo(DogboneReliefKind.Smooth);
        await Assert.That(wide.Kind).IsEqualTo(DogboneReliefKind.TooOpen);
        await Assert.That(unreachable.Kind).IsEqualTo(DogboneReliefKind.Unreached);
        await Assert.That(tooLong.Kind).IsEqualTo(DogboneReliefKind.TooLong);
        await Assert.That(blocked.Kind).IsEqualTo(DogboneReliefKind.Overhang);
    }

    private static async Task CheckCylinder(DogboneReliefResult result, Point3d start, Vector3d axis, double length)
    {
        await Assert.That(result.Kind).IsEqualTo(DogboneReliefKind.Relief);
        var cylinder = result.Cylinder!.Value;
        await Assert.That(cylinder.Base.OffsetFrom(start).Length).IsLessThanOrEqualTo(1e-10);
        await Assert.That(cylinder.Axis).IsEqualTo(axis);
        await Assert.That(cylinder.Height).IsEqualTo(length).Within(1e-10);
        await Assert.That(cylinder.Radius).IsEqualTo(Radius);
    }
}
