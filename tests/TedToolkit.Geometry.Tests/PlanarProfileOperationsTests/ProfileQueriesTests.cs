using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.PlanarProfileOperationsTests;

internal sealed class ProfileQueriesTests
{
    /// <summary>Compares portable curved and straight profiles, exact span controls, signed area, winding and containment.</summary>
    [Test]
    [Arguments("polygon")]
    [Arguments("circle")]
    [Arguments("ellipse")]
    [Arguments("parabola")]
    [Arguments("hyperbola")]
    [Arguments("degree-nine")]
    public async Task Should_match_native_profile_geometry(string name)
    {
        var original = Fixture(name);
        var portable = JsonSerializer.Deserialize<PlanarProfileLoopRecord>(JsonSerializer.Serialize(original))!;
        var expected = (await CurvatureSampleReference.Read())[$"profile-{name}"];
        var loop = PlanarProfileConverter.ToKernel(portable);
        await Assert.That(JsonSerializer.Serialize(PlanarProfileConverter.ToRecord(loop)))
            .IsEqualTo(JsonSerializer.Serialize(portable));
        var signed = PlanarProfileOperations.GetSignedArea(new(portable, []));
        var reverse = loop.Reverse().GetSignedArea();
        await Near(signed.Value, expected[0]);
        await Near(reverse.Value, expected[2]);
        await Assert.That(Math.Abs(signed.ErrorBound - expected[1])).IsLessThan(1e-22);
        await Assert.That(Math.Abs(reverse.ErrorBound - expected[3])).IsLessThan(1e-22);
        await Assert.That(Math.Abs(signed.Value + reverse.Value)).IsLessThan(signed.ErrorBound + reverse.ErrorBound);
        await Assert.That(loop.IsClosed(1e-12)).IsEqualTo(expected[4] != 0);
        if (name == "circle")
            await Assert.That(Math.Abs(signed.Value - Math.PI * 9)).IsLessThan(signed.ErrorBound);
        Coordinate2[] samples = [new(1, 1), new(3, 1), new(5, 4), new(0, 2), new(10, 10)];
        for (var i = 0; i < samples.Length; i++)
        {
            var membership = PlanarProfileOperations.Contains(portable, samples[i]);
            await Assert.That(membership is { } inside ? inside ? 1d : 0d : -1d).IsEqualTo(expected[i + 5]);
        }
        await Assert.That(loop.Segments.Length).IsEqualTo((int)expected[10]);
        var offset = 11;
        foreach (var segment in loop.Segments)
        {
            var atFraction = segment.Evaluate(.3);
            var coordinates = new[] { segment.Start.X, segment.Start.Y, segment.End.X, segment.End.Y, atFraction.X, atFraction.Y };
            foreach (var coordinate in coordinates)
                await Near(coordinate, expected[offset++]);
            var spans = segment.GetBezierSpans();
            await Assert.That(spans.Length).IsEqualTo((int)expected[offset++]);
            foreach (var span in spans)
            {
                await Assert.That(span.Length).IsEqualTo((int)expected[offset++]);
                foreach (var control in span)
                {
                    await Near(control.Numerator.X, expected[offset++]);
                    await Near(control.Numerator.Y, expected[offset++]);
                    await Near(control.Weight, expected[offset++]);
                }
            }
        }
        await Assert.That(offset).IsEqualTo(expected.Length);
    }

    /// <summary>Compares hole ownership when two possible outers contain the probe and when no outer contains it.</summary>
    [Test]
    public async Task Should_give_each_clockwise_boundary_to_the_smallest_owner()
    {
        var native = await CurvatureSampleReference.Read();
        var expected = native["profile-grouping"];
        var largeHole = Circle(default, 6, clockwise: true);
        var island = Circle(default, 3);
        var smallHole = Circle(default, 1, clockwise: true);
        var outer = Circle(default, 10);
        var groups = PlanarProfileOperations.GroupOrientedLoops([largeHole, island, smallHole, outer]);
        await Assert.That(groups.Length).IsEqualTo(2);
        for (var i = 0; i < groups.Length; i++)
        {
            await Assert.That(groups[i].Holes.Length).IsEqualTo((int)expected[i * 2]);
            await Near(PlanarProfileOperations.GetSignedArea(groups[i]).Value, expected[i * 2 + 1]);
        }
        await Assert.That(((ProfileArcRecord)groups[0].Holes.Single().Segments[0]).Radius).IsEqualTo(1);
        await Assert.That(((ProfileArcRecord)groups[1].Holes.Single().Segments[0]).Radius).IsEqualTo(6);
        await Assert.That(native["profile-refusals"].All(value => value == 1)).IsTrue();
        await Assert.That(() => PlanarProfileOperations.GroupOrientedLoops([largeHole])).Throws<ArgumentException>();
        await Assert.That(() => PlanarProfileOperations.GroupOrientedLoops([new([])])).Throws<ArgumentException>();
        var badConic = new PlanarProfileLoopRecord([new ProfileConicRecord(default, new(1, 2), new(2, 0), 0)]);
        await Assert.That(() => PlanarProfileOperations.GetSignedArea(new(badConic, []))).Throws<ArgumentException>();
    }

    private static PlanarProfileLoopRecord Fixture(string name)
    {
        if (name == "circle")
            return Circle(new(2, 1), 3);
        if (name == "polygon")
            return new([new ProfileLineRecord(default, new(5, 0)), new ProfileLineRecord(new(5, 0), new(5, 4)),
                new ProfileLineRecord(new(5, 4), new(0, 4)), new ProfileLineRecord(new(0, 4), default)]);
        if (name == "degree-nine")
        {
            var controls = new ProfileBezierRecord([.. Enumerable.Range(0, 10).Select(i => new Coordinate2(9 - i, 2 + i % 3))]);
            return new([new ProfileLineRecord(default, new(9, 0)), new ProfileLineRecord(new(9, 0), controls.Controls[0]),
                controls, new ProfileLineRecord(controls.Controls[^1], default)]);
        }
        var weight = name switch { "ellipse" => .25, "parabola" => 1, "hyperbola" => 2.5, _ => throw new ArgumentOutOfRangeException(nameof(name)) };
        return new([new ProfileLineRecord(default, new(5, 0)), new ProfileBezierRecord([new(5, 0), new(6, 1), new(6, 2), new(5, 3)]),
            new ProfileConicRecord(new(5, 3), new(2.5, 4.5), new(0, 3), weight), new ProfileLineRecord(new(0, 3), default)]);
    }

    private static PlanarProfileLoopRecord Circle(Coordinate2 center, double radius, bool clockwise = false) =>
        new([new ProfileArcRecord(center, radius, clockwise ? Math.Tau : 0, clockwise ? -Math.Tau : Math.Tau)]);

    private static async Task Near(double actual, double expected) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThan(3e-13 * (1 + Math.Abs(expected)));
}
