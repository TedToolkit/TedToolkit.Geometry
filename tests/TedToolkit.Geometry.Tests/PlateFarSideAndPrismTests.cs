namespace TedToolkit.Geometry.Tests;

internal sealed class PlateFarSideAndPrismTests
{
    [Test]
    public async Task Should_measure_thickness_under_each_slot_on_the_pinned_stepped_plate()
    {
        Point2d[] corners = [new(0, 0), new(12, 0), new(12, 160), new(6, 160), new(6, 80), new(0, 80)];
        var section = new PlanarProfileRegion(new PlanarProfileLoop(
            [.. Enumerable.Range(0, corners.Length).Select(i => new ProfileLine(corners[i], corners[(i + 1) % corners.Length]))]));
        await Assert.That(Frame3d.TryCreate(default, new(0, 0, 1), new(1, 0, 0), out var side)).IsTrue();
        var body = BrepPrimitives.CreateProfilePrism(section, side, 0, 100);
        var plane = new Plane3d(new(0, 0, 12), new(0, 0, 1));

        var deep = Read(20, 60);
        var shallow = Read(100, 140);
        await Assert.That(deep.Kind).IsEqualTo(PlateFarSideKind.Flat);
        await Assert.That(deep.Thickness!.Value).IsEqualTo(12).Within(1e-9);
        await Assert.That(shallow.Kind).IsEqualTo(PlateFarSideKind.Flat);
        await Assert.That(shallow.Thickness!.Value).IsEqualTo(6).Within(1e-9);
        await Assert.That(Read(60, 100).Kind).IsEqualTo(PlateFarSideKind.Uneven);
        await Assert.That(Read(170, 190).Kind).IsEqualTo(PlateFarSideKind.Missing);

        PlateFarSideResult Read(double start, double end) =>
            body.GetSlotFarSide(plane, TabSlotPlanner.CreateSlotOutline(new(start, end - start), new(30, 36), 0).Outer, .001);
    }

    [Test]
    public async Task Should_extrude_the_slot_past_both_faces_and_the_tab_across_its_plate()
    {
        var plane = new Plane3d(new(0, 0, 6), new(0, 0, 1));
        var tab = new TabPlacement(30, 20);
        var slot = TabSlotPlanner.CreateSlotOutline(tab, new(30, 36), .1);
        var cutter = TabSlotPlanner.CreateSlotCutter(slot, plane, 6, .2);
        await Assert.That(cutter.IsManifoldSolid).IsTrue();
        var cutterVertices = cutter.Vertices.ToArray();
        await Assert.That(cutterVertices.Min(vertex => vertex.Point.Z)).IsEqualTo(-.2).Within(1e-12);
        await Assert.That(cutterVertices.Max(vertex => vertex.Point.Z)).IsEqualTo(6.2).Within(1e-12);
        await Assert.That(cutter.GetVolume()).IsEqualTo(125.24 * 6.4).Within(1e-8);

        await Assert.That(TabSlotPlanner.TryCreateTabOutline(tab, 6, 0, out var outline, tipChamfer: 2)).IsTrue();
        var solid = TabSlotPlanner.CreateTabSolid(outline!, plane, new(1, 0), new(30, 36));
        await Assert.That(solid.IsManifoldSolid).IsTrue();
        var tabVertices = solid.Vertices.ToArray();
        await Assert.That(tabVertices.Min(vertex => vertex.Point.Y)).IsEqualTo(30).Within(1e-12);
        await Assert.That(tabVertices.Max(vertex => vertex.Point.Y)).IsEqualTo(36).Within(1e-12);
        await Assert.That(tabVertices.Min(vertex => vertex.Point.Z)).IsEqualTo(0).Within(1e-12);
        await Assert.That(tabVertices.Max(vertex => vertex.Point.Z)).IsEqualTo(6).Within(1e-12);
        await Assert.That(solid.GetVolume()).IsEqualTo(696).Within(1e-8);
    }
}
