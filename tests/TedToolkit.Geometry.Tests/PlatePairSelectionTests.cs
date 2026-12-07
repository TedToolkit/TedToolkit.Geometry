using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class PlatePairSelectionTests
{
    private const double Tolerance = .001;
    private static readonly Plane3d Top = new(new(0, 0, 6), new(0, 0, 1));
    private static readonly Plane3d End = new(new(160, 0, 0), new(1, 0, 0));
    private static readonly Plane3d Foot = new(new(0, 0, 6), new(0, 0, -1));

    [Test]
    public async Task Should_distinguish_touch_clearance_and_swapped_roles()
    {
        var shelf = BrepPrimitives.CreateBox(default, 160, 100, 6);
        var wall = BrepPrimitives.CreateBox(default, 120, 6, 60).Translate(new(20, 30, 6));
        var touch = wall.GetPlatePair(shelf, Top, Tolerance);
        await Assert.That(touch.Status).IsEqualTo(PlatePairStatus.Touch);
        await Assert.That(touch.Contact!.Thickness.Faces!.Value.Thickness).IsEqualTo(6).Within(1e-9);
        var lifted = wall.Translate(new(0, 0, 4)).GetPlatePair(shelf, Top, Tolerance);
        await Assert.That(lifted.Status).IsEqualTo(PlatePairStatus.NoContact);
        await Assert.That(lifted.BoundaryDistance!.Value.UpperBound).IsEqualTo(4).Within(.01);
        await Assert.That(shelf.GetPlatePair(wall, Foot, Tolerance).Status).IsEqualTo(PlatePairStatus.NotSquare);
        await Assert.That(shelf.GetPlatePairWithSwap(wall, Foot, Top, Tolerance).Status).IsEqualTo(PlatePairStatus.Swapped);
    }

    [Test]
    public async Task Should_refuse_a_pass_through_and_accept_the_same_body_flush_with_the_far_side()
    {
        var shelf = BrepPrimitives.CreateBox(default, 160, 100, 6);
        var wall = BrepPrimitives.CreateBox(default, 120, 6, 68).Translate(new(20, 30, -2));
        await Assert.That(wall.GetPlatePair(shelf, Top, Tolerance).Status).IsEqualTo(PlatePairStatus.PassesThrough);
        await Assert.That(wall.Translate(new(0, 0, 2)).GetPlatePair(shelf, Top, Tolerance).Status)
            .IsEqualTo(PlatePairStatus.Overlap);
    }

    [Test]
    public async Task Should_choose_one_of_two_contacts_only_when_the_pick_clearly_favors_it()
    {
        var shelf = BrepPrimitives.CreateBox(default, 160, 100, 6);
        var wall = BrepPrimitives.CreateBox(default, 120, 6, 60).Translate(new(20, 30, 6));
        var bridge = BrepPrimitives.CreateBox(default, 20, 6, 40).Translate(new(140, 30, 26));
        var outer = BrepPrimitives.CreateBox(default, 60, 6, 86).Translate(new(160, 30, -20));
        var connected = Brep.Boolean(Brep.Boolean(wall, bridge, BrepBooleanOperation.Union), outer, BrepBooleanOperation.Union);
        var portable = BrepConverter.ToRecord(connected);
        var receiver = BrepConverter.ToRecord(shelf);

        var ambiguous = connected.SelectPlatePair(shelf, [Top, End], Tolerance);
        await Assert.That(ambiguous.Result.Status).IsEqualTo(PlatePairStatus.SeveralContacts);
        var overTop = BrepOperations.SelectPlatePair(portable, receiver, [Top, End], Tolerance, new Point3d(80, 33, 6));
        await Assert.That(overTop.Plane).IsEqualTo(Top);
        await Assert.That(connected.SelectPlatePair(shelf, [Top, End], Tolerance, new Point3d(160, 33, 3)).Plane)
            .IsEqualTo(End);
        await Assert.That(connected.SelectPlatePair(shelf, [Top, End], Tolerance, new Point3d(150, 33, 6)).Result.Status)
            .IsEqualTo(PlatePairStatus.SeveralContacts);
    }

    [Test]
    public async Task Should_keep_the_first_equal_oriented_plane_and_require_a_distance_lead()
    {
        var translatedInPlane = Top with { Origin = new Point3d(300, 1, 6.0001) };
        var selected = PlateContactQueries.GetDistinctPlanes([Top, Foot, translatedInPlane, End], Tolerance);
        await Assert.That(selected.SequenceEqual([Top, Foot, End])).IsTrue();
        await Assert.That(PlateContactQueries.ChooseContact([], 1)).IsNull();
        await Assert.That(PlateContactQueries.ChooseContact([double.PositiveInfinity], 1)).IsEqualTo(0);
        await Assert.That(PlateContactQueries.ChooseContact([2, 1], 1)).IsNull();
        await Assert.That(PlateContactQueries.ChooseContact([2.01, 1], 1)).IsEqualTo(1);
    }
}
