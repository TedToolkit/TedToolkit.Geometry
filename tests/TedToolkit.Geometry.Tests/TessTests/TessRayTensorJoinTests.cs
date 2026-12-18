using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

// Synthetic charts. The limits and work counts follow face.rs::{side_lift, corner_lift}
// and ray_tensor.rs::curve_value, with no saved native observations for these inputs.
internal sealed class TessRayTensorJoinTests
{
    private static readonly double CornerWidth = Math.ScaleB(1d, -48); // 16 * f64::EPSILON
    private static readonly BrepRaySceneResult<int> Hit = new(BrepRaySceneOutcome.Hit, 37, new(2, 2));
    private static readonly BrepRaySceneResult<int> Unresolved = new(BrepRaySceneOutcome.Unresolved);

    [Test]
    [Arguments(0, true, .015625, 0d)]
    [Arguments(0, false, 0d, .015625)]
    [Arguments(2, true, .984375, 1d)]
    [Arguments(2, false, 1d, .984375)]
    public async Task Should_lift_along_each_side_and_preserve_the_vertex_band(int corner, bool outgoing, double u, double v)
    {
        // The stored vertex tolerance is half the source radius. With edge zones zero,
        // a gap of 1/64 fits a restored radius of .02 but exceeds .01.
        var scene = await Prepare(Square(corner, outgoing, new(u, v, 0), .01));
        await Check(scene, .25, .625, Hit);
        var near = corner == 0 ? .008 : .992;
        await Check(scene, near, near, Unresolved);
        var outside = await Prepare(Square(corner, outgoing, new(u, v, 0), .005));
        await Check(outside, .25, .625, Unresolved);
    }

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_limit_both_corner_coordinates_even_inside_the_vertex_ball(bool outgoing)
    {
        var step = CornerWidth;
        var scene = await Prepare(Square(0, outgoing, new(step, step, 0), 1e-12));
        await Check(scene, .25, .625, Hit);
        var over = Math.BitIncrement(step);
        await Check(await Prepare(Square(0, outgoing, new(over, step, 0), 1e-12)), .25, .625, Unresolved);
        await Check(await Prepare(Square(0, outgoing, new(step, over, 0), 1e-12)), .25, .625, Unresolved);
    }

    [Test]
    public async Task Should_require_a_single_retained_span_for_a_side_join()
    {
        var square = Square(0, true, new(.625, 0, 0), .35);
        await Check(await Prepare(square), .875, .875, Hit);
        var split = new SplineSurfaceRecord(1, 1,
            [new(0, 0, 0), new(0, 1, 0), new(.5, 0, 0), new(.5, 1, 0), new(1, 0, 0), new(1, 1, 0)],
            [0, 0, .5, 1, 1], [0, 0, 1, 1], []);
        var face = square.Faces[0] with { Surface = split };
        await Check(await Prepare(square with { Faces = [face] }), .875, .875, Unresolved);
    }

    [Test]
    public async Task Should_fall_back_to_the_corner_without_retrying_another_side_after_weight_overflow()
    {
        // Different homogeneous endpoints both project to the origin. Both sides match,
        // but the outward product of MaxValue and 1 has an infinite upper bound.
        var square = Square(0, true, default, .01);
        var surface = square.Faces[0].Surface! with { Weights = [double.MaxValue, 1, 1, 1] };
        var raw = new HomogeneousSplineSurfaceRecord(1, 1,
            [new(default, double.MaxValue), new(new(0, 1, 0), 1), new(new(1, 0, 0), 1), new(new(1, 1, 0), 1)],
            surface.KnotsU, surface.KnotsV);
        var loop = square.Loops[0];
        var curve = new HomogeneousSplineCurve2dRecord(1, [new(default, 2), new(new(1, 0), 1)], [0, 0, 1, 1]);
        var trim = loop.Trims[0] with { ParameterCurve = curve };
        var scene = await Prepare(square with
        {
            Faces = [square.Faces[0] with { Surface = surface, NativeRationalForm = raw }],
            Loops = [loop with { Trims = loop.Trims.SetItem(0, trim) }],
        });

        // Point parameters halve the blend charge. Pay one side, one corner and final arbitration.
        var work = 239UL + (1 + 2 + 32) + (4 + 3 * 32) + 1;
        var ok = scene.TryFront(new(.25, .625, 2), new(0, 0, -1), 0, 4, ref work, out var result, out var error);
        await Assert.That(ok).IsTrue();
        await Assert.That(error).IsEqualTo(BrepRaySceneError.None);
        await Assert.That(result).IsEqualTo(Unresolved);
        await Assert.That(work).IsEqualTo(0UL);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_charge_each_curve_evaluation_before_blending_and_retry(bool corner)
    {
        var body = corner
            ? Square(0, true, new(CornerWidth, CornerWidth, 0), 1e-12)
            : Square(0, true, new(.015625, 0, 0), .01);
        var scene = await Prepare(body);
        // 11 candidate + 40 tensor + four 23-unit trims + 96 closing join.
        // A side scans one span and copies two controls. A corner copies four
        // and evaluates the first row. Leave the next 64-unit blend one short.
        for (var pass = 0; pass < 2; pass++)
        {
            var work = 239UL + (corner ? 4UL + 64 : 1UL + 2) + 63;
            var ok = scene.TryFront(new(.25, .625, 2), new(0, 0, -1), 0, 4, ref work, out _, out var error);
            await Assert.That(ok).IsFalse();
            await Assert.That(error).IsEqualTo(BrepRaySceneError.ProofWorkExhausted);
            await Assert.That(work).IsEqualTo(63UL);
            await Check(scene, .25, .625, Hit);
        }
    }

    private static BrepRecord Square(int corner, bool outgoing, Coordinate3 endpoint, double tolerance)
    {
        var square = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1));
        var surface = new SplineSurfaceRecord(1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1], []);
        var face = square.Faces[0] with { Plane = null, Surface = surface, ModeledDomain = new(0, 0, 1, 1) };
        var loop = square.Loops[0];
        var index = outgoing ? corner : (corner + 3) % 4;
        var segment = outgoing
            ? new SegmentRecord(endpoint, square.Vertices[(index + 1) % 4].Point)
            : new SegmentRecord(square.Vertices[index].Point, endpoint);
        var trim = loop.Trims[index] with { ParameterCurve = segment };
        return square with
        {
            Faces = [face],
            Loops = [loop with { Trims = loop.Trims.SetItem(index, trim) }],
            Vertices = square.Vertices.SetItem(corner, square.Vertices[corner] with { Tolerance = tolerance }),
            Edges = [.. square.Edges.Select(edge => edge with { Tolerance = 0 })],
        };
    }

    private static async Task<BrepRayScene<int>> Prepare(BrepRecord body)
    {
        var work = 8_000_000UL;
        var ok = BrepRayScene<int>.TryPrepare(body, [37], [], ref work, out var scene, out var error);
        await Assert.That(ok).IsTrue();
        await Assert.That(error).IsEqualTo(BrepRaySceneError.None);
        return scene!;
    }

    private static async Task Check(BrepRayScene<int> scene, double x, double y, BrepRaySceneResult<int> expected)
    {
        var work = 8_000_000UL;
        var ok = scene.TryFront(new(x, y, 2), new(0, 0, -1), 0, 4, ref work, out var result, out var error);
        await Assert.That(ok).IsTrue();
        await Assert.That(error).IsEqualTo(BrepRaySceneError.None);
        await Assert.That(result).IsEqualTo(expected);
    }
}
