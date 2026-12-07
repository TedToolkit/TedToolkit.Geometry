using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class TryGetCylinderWallFrameTests
{
    /// <summary>Checks the contact decisions and profile directions for exterior walls and bores.</summary>
    [Test]
    [Arguments("exterior", 10d, true, 1e-8)]
    [Arguments("bore", 8d, false, 1e-8)]
    [Arguments("bore-flipped", 8d, false, 1e-8)]
    [Arguments("wrong-side", 10d, true, 1e-8)]
    [Arguments("clear", 10d, true, 1e-8)]
    [Arguments("across", 10d, false, 1e-8)]
    [Arguments("limit", 10d, true, .05)]
    [Arguments("past-limit", 10d, true, .05)]
    [Arguments("oblique", 4.242640687119286, true, 1e-8)]
    public async Task Should_match_native_contact_frame(string name, double radius, bool exterior, double tolerance)
    {
        var diagonal = Math.Sqrt(.5);
        var axis = name == "oblique" ? new Coordinate3(0, 0, -1) : new(0, 0, 1);
        var normal = name switch
        {
            "bore-flipped" => new Coordinate3(0, -1, 0),
            "across" => axis,
            "oblique" => new Coordinate3(diagonal, diagonal, 0),
            _ => new Coordinate3(0, 1, 0),
        };
        var offset = name switch
        {
            "wrong-side" => new Coordinate3(0, -10, 0),
            "clear" => new Coordinate3(0, 9, 0),
            "across" => new Coordinate3(0, 0, 10),
            "limit" => new Coordinate3(0, 9.5, 2),
            "past-limit" => new Coordinate3(0, 9.499, 2),
            "oblique" => new Coordinate3(3, 3, 7),
            _ => new Coordinate3(0, radius, 0),
        };
        var native = await SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
        var expected = native[$"wall-{name}"];
        var matched = SurfaceOperations.TryGetCylinderWallFrame(normal, offset, axis, radius, exterior, tolerance, out var frame);

        await Assert.That(matched).IsEqualTo(expected[0] == 1);
        if (!matched)
            return;
        await Assert.That(frame.Radial.X).IsEqualTo(expected[1]).Within(1e-14);
        await Assert.That(frame.Radial.Y).IsEqualTo(expected[2]).Within(1e-14);
        await Assert.That(frame.Radial.Z).IsEqualTo(expected[3]).Within(1e-14);
        await Assert.That(frame.Tangent.X).IsEqualTo(expected[4]).Within(1e-14);
        await Assert.That(frame.Tangent.Y).IsEqualTo(expected[5]).Within(1e-14);
        await Assert.That(frame.Tangent.Z).IsEqualTo(expected[6]).Within(1e-14);
        await Assert.That(frame.Tangent.Cross(new(axis.X, axis.Y, axis.Z)).Dot(frame.Radial))
            .IsEqualTo(exterior ? 1d : -1d).Within(1e-14);
    }
}
