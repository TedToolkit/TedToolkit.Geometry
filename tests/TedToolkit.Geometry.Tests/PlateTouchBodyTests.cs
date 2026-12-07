using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class PlateTouchBodyTests
{
    private const double Tolerance = .001;
    private static readonly Plane3d Plane = new(new(0, 0, 6), new(0, 0, 1));

    [Test]
    [Arguments(6d)]
    [Arguments(6.0005)]
    [Arguments(5.9995)]
    public async Task Should_read_touch_thickness_and_strip_area_from_the_pinned_fixture_bodies(double level)
    {
        var receiver = BrepPrimitives.CreateBox(default, 160, 100, 6);
        var wall = BrepPrimitives.CreateBox(default, 120, 6, 60).Translate(new(20, 30, level));
        var found = BrepOperations.TryGetPlateTouch(BrepConverter.ToRecord(wall), BrepConverter.ToRecord(receiver),
            Plane, Tolerance, out var contact);
        await Assert.That(found).IsTrue();
        await Assert.That(contact!.SignedOffset).IsEqualTo(level - 6).Within(1e-12);
        await Assert.That(contact.Thickness.Status).IsEqualTo(PlateThicknessStatus.Found);
        await Assert.That(contact.Thickness.Faces!.Value.Thickness).IsEqualTo(6).Within(1e-10);
        await Assert.That(contact.Strip.Outer.GetSignedArea().Value).IsEqualTo(720).Within(1e-7);
        await Assert.That(contact.ReceivingRegions.Single().Outer.GetSignedArea().Value).IsEqualTo(16000).Within(1e-7);
    }

    [Test]
    public async Task Should_refuse_an_edge_only_contact_a_separated_face_and_the_wrong_receiving_side()
    {
        var receiver = BrepPrimitives.CreateBox(default, 160, 100, 6);
        var wallShape = BrepPrimitives.CreateBox(default, 120, 6, 60);
        var edgeOnly = wallShape.Translate(new(160, 30, 6));
        var separated = wallShape.Translate(new(20, 30, 6.002));
        var seated = wallShape.Translate(new(20, 30, 6));
        await Assert.That(edgeOnly.TryGetPlateTouch(receiver, Plane, Tolerance, out _)).IsFalse();
        await Assert.That(separated.TryGetPlateTouch(receiver, Plane, Tolerance, out _)).IsFalse();
        await Assert.That(seated.TryGetPlateTouch(receiver, new(Plane.Origin, new(0, 0, -1)), Tolerance, out _)).IsFalse();
    }
}
