using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class MachinabilityTests
{
    private static readonly Vector3d Up = new(0, 0, 1);

    [Test]
    public async Task Should_clear_a_sharp_inside_corner_only_from_a_proved_side_setup()
    {
        var blank = BrepPrimitives.CreateBox(default, 20, 20, 6);
        var cutter = BrepPrimitives.CreateBox(default, 12, 12, 8).Translate(new(10, 10, -1));
        var notched = Brep.Boolean(blank, cutter, BrepBooleanOperation.Difference);
        var axial = notched.AnalyzeMachinability([Up], 0);
        var twoSetups = notched.AnalyzeMachinability([Up, new(1, 1, 0)], 0);

        await Assert.That(axial.Corners.Length).IsEqualTo(1);
        await Assert.That(twoSetups.ShadowsChecked).IsTrue();
        await Assert.That(twoSetups.Corners.IsEmpty).IsTrue();
    }

    [Test]
    public async Task Should_measure_an_open_concave_cylinder_in_a_blind_pocket()
    {
        var blank = BrepPrimitives.CreateBox(default, 20, 20, 8);
        await Assert.That(Frame3d.TryCreateOrthonormal(new(10, 10, 3), new(-1, 0, 0), new(0, -1, 0), out var frame)).IsTrue();
        var cylinder = BrepPrimitives.CreateCylinder(frame, 3, 6);
        var quadrant = BrepPrimitives.CreateBox(default, 5, 5, 8).Translate(new(10, 10, 2));
        var wedge = Brep.Boolean(cylinder, quadrant, BrepBooleanOperation.Intersection);
        var pocket = Brep.Boolean(blank, wedge, BrepBooleanOperation.Difference);

        var round = pocket.AnalyzeMachinability([Up], 0).Rounds.Single();
        await Assert.That(round.Radius).IsEqualTo(3).Within(1e-9);
        await Assert.That(round.Depth).IsEqualTo(5).Within(1e-9);
        await Assert.That(Math.Abs(round.Axis.Dot(Up))).IsEqualTo(1).Within(1e-10);
        await Assert.That(round.Setup).IsEqualTo(0);
    }


    [Test]
    public async Task Should_treat_the_stock_underside_as_reached_and_report_only_the_thin_wall()
    {
        var stock = BrepPrimitives.CreateBox(default, 12, 10, 2);
        var result = BrepOperations.AnalyzeMachinability(BrepConverter.ToRecord(stock), [new(0, 0, 5)], 3);
        await Assert.That(result.Setups.Single()).IsEqualTo(Up);
        await Assert.That(result.ShadowsChecked).IsTrue();
        await Assert.That(result.ThinWallsChecked).IsTrue();
        await Assert.That(result.Undercuts.IsEmpty && result.Corners.IsEmpty && result.Rounds.IsEmpty).IsTrue();
        var wall = result.ThinWalls.Single();
        await Assert.That(wall.Thickness).IsEqualTo(2).Within(1e-10);
        await Assert.That(wall.At.Z).IsEqualTo(1).Within(1e-10);
        await Assert.That(stock.AnalyzeMachinability([Up], 2).ThinWalls.IsEmpty).IsTrue();
    }

    [Test]
    public async Task Should_find_the_four_inside_corners_of_a_square_blind_pocket()
    {
        var blank = BrepPrimitives.CreateBox(default, 40, 30, 10);
        var cutter = BrepPrimitives.CreateBox(default, 20, 14, 7).Translate(new(10, 8, 4));
        var pocket = Brep.Boolean(blank, cutter, BrepBooleanOperation.Difference);
        var result = pocket.AnalyzeMachinability([Up], 0);
        await Assert.That(result.Corners.Length).IsEqualTo(4);
        foreach (var corner in result.Corners)
        {
            await Assert.That(corner.Length).IsEqualTo(6).Within(1e-9);
            await Assert.That(corner.At.Z).IsEqualTo(7).Within(1e-9);
            await Assert.That(corner.Setup).IsEqualTo(0);
        }
    }

    [Test]
    public async Task Should_report_the_underside_of_an_overhang_but_spare_the_stock_base()
    {
        var bottom = BrepPrimitives.CreateBox(default, 10, 10, 2);
        var web = BrepPrimitives.CreateBox(default, 3, 10, 8).Translate(new(0, 0, 2));
        var roof = BrepPrimitives.CreateBox(default, 10, 10, 2).Translate(new(0, 0, 10));
        var overhang = Brep.Boolean(Brep.Boolean(bottom, web, BrepBooleanOperation.Union), roof, BrepBooleanOperation.Union);
        var result = overhang.AnalyzeMachinability([Up], 0);
        await Assert.That(result.Undercuts.Any(finding => Math.Abs(finding.At.Z - 10) < 1e-8)).IsTrue();
        await Assert.That(result.Undercuts.Any(finding => Math.Abs(finding.At.Z) < 1e-8)).IsFalse();
    }

    [Test]
    public async Task Should_not_classify_a_closed_bore_as_an_inside_round()
    {
        var blank = BrepPrimitives.CreateBox(default, 20, 20, 6);
        var cutter = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(10, 10, -1)), 3, 8);
        var drilled = Brep.Boolean(blank, cutter, BrepBooleanOperation.Difference);
        var result = drilled.AnalyzeMachinability([Up], 0);
        await Assert.That(result.Rounds.IsEmpty).IsTrue();
        await Assert.That(result.Corners.IsEmpty).IsTrue();
    }
}
