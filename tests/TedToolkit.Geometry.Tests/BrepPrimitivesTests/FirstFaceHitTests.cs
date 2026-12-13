using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class FirstFaceHitTests
{
    [Test]
    [Arguments("box")]
    [Arguments("disk")]
    [Arguments("bored")]
    [Arguments("sphere")]
    public async Task Should_match_the_first_trimmed_face_and_witness_from_solidcore(string shape)
    {
        var (source, native) = await SolidCoreReference.ReadRecord("first_face_hit", "TEDTOOLKIT_FIRST_FACE_HIT_REFERENCE", shape);
        // Rust reopens the same canonical record before the ray query, so tied faces
        // are selected using the order of the body both implementations receive.
        var record = SolidCoreBrepReference.Read(source);
        var body = BrepConverter.ToKernel(record);
        var prepared = body.PrepareRayQueries();
        foreach (var (key, origin, direction) in Rays(shape))
        {
            var expected = native[key];
            var actual = body.FindFirstFaceHit(origin, direction);
            await Assert.That(actual).IsEqualTo(prepared.FindFirstFaceHit(origin, direction)).Because(key);
            await Assert.That(actual).IsEqualTo(BrepOperations.FindFirstFaceHit(record, origin, direction)).Because(key);
            await Assert.That(actual.HasValue).IsEqualTo(expected.Length > 0).Because(key);
            if (actual is not { } hit)
                continue;

            await Assert.That(hit.Face.Index).IsEqualTo((int)expected[0]).Because(key);
            await Assert.That(hit.Distance).IsEqualTo(expected[1]).Within(1e-8).Because(key);
            var point = new Point3d(expected[2], expected[3], expected[4]);
            await Assert.That(hit.Point.OffsetFrom(point).Length).IsLessThanOrEqualTo(1e-8).Because(key);
            var surface = body.GetFace(hit.Face).Surface;
            var uv = hit.SurfaceParameters;
            await Assert.That(surface.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length).IsLessThanOrEqualTo(1e-8).Because(key);
            await Assert.That(surface.Evaluate(expected[5], expected[6]).OffsetFrom(point).Length)
                .IsLessThanOrEqualTo(1e-8).Because(key);
            if (key == "disk-coplanar")
                await Assert.That(prepared.FindFaceHits(origin, direction)).IsEmpty();
        }
    }

    [Test]
    public async Task Should_refuse_invalid_rays_and_miss_a_body_with_only_a_vertex()
    {
        var point = new Brep([new(new Point3d(0, 0, 0))], [], [], [],
            [new(new(0), [], [], new(0))], [new(true, [new(0)])]);
        await Assert.That(point.FindFirstFaceHit(new(-1, 0, 0), new(1, 0, 0))).IsNull();
        await Assert.That(() => point.FindFirstFaceHit(default, default)).Throws<ArgumentException>();
        await Assert.That(() => point.FindFirstFaceHit(new(double.NaN, 0, 0), new(1, 0, 0))).Throws<ArgumentException>();
    }

    private static (string Key, Point3d Origin, Vector3d Direction)[] Rays(string shape) => shape switch
    {
        "box" =>
        [
            ("box-entry", new(-5, 4, 6), new(2, 0, 0)),
            ("box-exit", new(5, 4, 6), new(1, 0, 0)),
            ("box-away", new(15, 4, 6), new(1, 0, 0)),
            ("box-edge", new(-5, -5, 4), new(1, 1, 0)),
            ("box-corner", new(-5, -5, -5), new(1, 1, 1)),
            ("box-on-face", new(0, 4, 6), new(1, 0, 0)),
            ("box-behind-zero", new(.5e-12, 4, 6), new(1, 0, 0)),
            ("box-behind", new(.01, 4, 6), new(1, 0, 0)),
        ],
        "disk" =>
        [
            ("disk-top", new(.5, .5, 3), new(0, 0, -2)),
            ("disk-bottom", new(.5, .5, -3), new(0, 0, 1)),
            ("disk-miss", new(2.01, 0, -3), new(0, 0, 1)),
            ("disk-coplanar", new(-3, .5, 0), new(1, 0, 0)),
            ("disk-rim", new(0, 2, -3), new(0, 0, 1)),
        ],
        "bored" =>
        [
            ("bore-through", new(5, 5, -3), new(0, 0, 1)),
            ("bore-wall", new(5, 5.5, 4), new(1, 0, 0)),
        ],
        "sphere" =>
        [
            ("sphere-transverse", new(-3, .5, .2), new(1, 0, 0)),
            ("sphere-pole", new(0, 0, -3), new(0, 0, 1)),
            ("sphere-tangent", new(-3, 2, 0), new(1, 0, 0)),
        ],
        _ => throw new ArgumentOutOfRangeException(nameof(shape)),
    };
}
