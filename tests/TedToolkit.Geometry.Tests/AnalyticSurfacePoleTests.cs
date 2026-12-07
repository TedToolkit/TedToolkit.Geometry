using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class AnalyticSurfacePoleTests
{
    [Test]
    [Arguments("plane")]
    [Arguments("cylinder")]
    [Arguments("cone")]
    [Arguments("tiny-cone")]
    [Arguments("sphere")]
    [Arguments("small-sphere")]
    [Arguments("ring")]
    public async Task Should_match_native_poles_after_analytic_surface_record_round_trip(string name)
    {
        var frame = Frame3d.Identity.Translate(new(3, -5, 7));
        ISurface3d source = name switch
        {
            "plane" => new PlanarSurface3d(default, new(2, 0, 0), new(1, 3, 0)),
            "cylinder" => new CylinderSurface3d(frame, .05),
            "cone" => new ConeSurface3d(frame, 1, Math.PI / 4),
            "tiny-cone" => new ConeSurface3d(frame, 0, Math.PI / 4),
            "sphere" => new SphereSurface3d(frame, 2),
            "small-sphere" => new SphereSurface3d(frame, .05),
            "ring" => new TorusSurface3d(frame, 4, 3, .4),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        var record = SurfaceConverter.ToRecord(source);
        var reloaded = SurfaceConverter.ToKernel(JsonSerializer.Deserialize<SurfaceRecord>(JsonSerializer.Serialize(record))!);
        var observations = (await ReadNative())[name];
        foreach (var surface in new[] { source, reloaded })
            foreach (var sample in observations.Chunk(4))
            {
                var accepted = surface.TryClassifyAnalyticPoles(new(sample[0], sample[1]), out var flags, sample[2]);
                await Assert.That(accepted).IsTrue();
                await Assert.That(flags).IsEqualTo((SurfaceSingularDirections)(int)sample[3]);
            }
    }

    [Test]
    [Arguments("horn", 2, 2, .4)]
    [Arguments("spindle", 1, 2, -1.0471975511965979)]
    [Arguments("collapsed-tube", 2, 0, 0)]
    [Arguments("collapsed-sphere", 0, 0, 0)]
    public async Task Should_match_native_singularities_in_analytic_face_labels(string name, double major, double minor, double phase)
    {
        IBrepFaceLabel label = name == "collapsed-sphere"
            ? new SphereFaceLabel(Frame3d.Identity, 0)
            : new TorusFaceLabel(Frame3d.Identity, major, minor, phase);
        var observations = (await ReadNative())[name];
        foreach (var sample in observations.Chunk(4))
        {
            var accepted = label.TryClassifyAnalyticPoles(new(sample[0], sample[1]), out var flags, sample[2]);
            await Assert.That(accepted).IsTrue();
            await Assert.That(flags).IsEqualTo((SurfaceSingularDirections)(int)sample[3]);
        }
    }

    [Test]
    public async Task Should_match_native_refusals_for_nonfinite_queries_or_nonfinite_radii()
    {
        var surface = new ConeSurface3d(Frame3d.Identity, 1, 1.4);
        var expected = (await ReadNative())["refusals"];
        (Point2d Point, double Reach)[] cases =
            [(new(0, double.NaN), 0), (default, -1), (default, double.PositiveInfinity), (new(0, double.MaxValue), 0)];
        for (var i = 0; i < cases.Length; i++)
        {
            var (point, reach) = cases[i];
            await Assert.That(surface.TryClassifyAnalyticPoles(point, out var directions, reach)).IsEqualTo(expected[i] == 0);
            await Assert.That(directions).IsEqualTo(SurfaceSingularDirections.None);
        }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("analytic_surface_poles", "TEDTOOLKIT_ANALYTIC_SURFACE_POLES_REFERENCE");
}

