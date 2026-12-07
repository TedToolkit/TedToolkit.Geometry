using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Tests.MixedCornerReference;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class SetbackCornerTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_build_and_certify_the_mixed_convexity_step_like_solidcore(bool move)
    {
        const double tolerance = 1e-9;
        var native = await ReadKeptFacesFixture();
        var placement = ReadStepPlacement(move);
        var faces = ReadStepFaces(native, placement);
        var rounds = Enumerable.Range(0, 3).Select(i => new SetbackRound(
            ReadRound(native[$"round-{i}"]).Transform(placement), SurfaceParameterAxis.U,
            native[$"station-{i}"][0], CornerAbove: false)).ToArray();
        var boundary = SetbackHahnBoundary.Create(faces, rounds, faceOrder: 2, tolerance);
        var cycle = native["cycle"];
        for (var i = 0; i < boundary.Cycle.Length; i++)
        {
            await Assert.That(boundary.Cycle[i].RoundIndex).IsEqualTo((int)cycle[1 + 3 * i]);
            await Assert.That(boundary.Cycle[i].FaceIndex).IsEqualTo((int)cycle[2 + 3 * i]);
            await Assert.That(boundary.Cycle[i].Reversed).IsEqualTo(cycle[3 + 3 * i] != 0);
        }
        var fill = SetbackHahnFill.Create(boundary, tolerance);
        await Assert.That(fill).IsNotNull();
        await Assert.That(fill!.Degree).IsEqualTo((int)cycle[0]);
        for (var i = 0; i < fill.Patches.Length; i++)
        {
            var expected = ReadRound(native[$"patch-{i}"]).Transform(placement);
            await Assert.That(fill.Patches[i].CertifyCornerNet(expected, tolerance)).IsTrue();
        }
        var bound = SetbackPlanarContainment.ReadKeptBound(fill.Patches, boundary.Planes, tolerance);
        await Assert.That(bound).IsEqualTo(native["accepted"][0]).Within(3e-12);

        var plane = boundary.Planes.First(plane => plane.Normal.Dot(placement.Transform(Axes[2])) > .99);
        await Assert.That(SetbackPlanarContainment.ReadBound(fill.Patches, [plane], true, tolerance)).IsGreaterThan(tolerance);
        await Assert.That(SetbackPlanarContainment.ReadBound(fill.Patches, [plane], false, tolerance)).IsGreaterThan(tolerance);
        var edge = boundary.Planes[0].Normal.Cross(boundary.Planes[1].Normal);
        await Assert.That(SetbackPatchConvexity.CertifyNormalSide(SetbackBezierNet.FromSurface(fill.Patches[0]), edge)).IsEqualTo(0);
    }

    [Test]
    [Arguments("past-z-plane-rails", false)]
    [Arguments("past-x-plane-rails", false)]
    [Arguments("past-y-plane", false)]
    [Arguments("past-z-plane-rails", true)]
    public async Task Should_refuse_intrusion_into_the_retained_step_like_solidcore(string name, bool move)
    {
        const double tolerance = 1e-9;
        var native = await ReadKeptFacesFixture();
        var placement = ReadStepPlacement(move);
        var ordered = ReadStepFaces(native, placement);
        var cycle = native["cycle"];
        var planes = Enumerable.Range(0, 3).Select(i =>
        {
            var face = ordered[(int)cycle[2 + 3 * i]];
            return new SetbackSupportPlane(((PlanarSurface3d)face.Surface).Origin, face.OutwardNormal);
        }).ToArray();
        var patches = Enumerable.Range(0, 6).Select(i => ReadRound(native[$"patch-{i}"]).Transform(placement)).ToArray();
        var result = native[name];
        var changed = (int)result[0];
        patches[changed] = patches[changed].Transform(Transform3d.Identity.Translate(placement.Transform(Vector(result, 1))));

        var bound = SetbackPlanarContainment.ReadKeptBound(patches, planes, tolerance);
        await Assert.That(bound).IsGreaterThan(tolerance);
        await Assert.That(double.IsFinite(bound)).IsEqualTo(result[4] != 0);
        if (result[4] != 0)
            await Assert.That(bound).IsEqualTo(result[5]).Within(3e-12);
    }

    [Test]
    [Arguments(0, false)]
    [Arguments(4, true)]
    public async Task Should_rebuild_a_mixed_convexity_g2_record_like_solidcore(int patch, bool rechart)
    {
        var native = await ReadKeptFacesFixture();
        await Assert.That(native["accepted"][patch == 0 ? 1 : 2]).IsEqualTo(1d);
        var form = ReadRound(native[$"patch-{patch}"]);
        var authored = rechart ? form.SwapUV().ReverseV() : form;
        var fill = ReadStepRecord(native);
        var record = new SetbackCornerSurfaceRecord(new(fill, patch), (SplineSurfaceRecord)SurfaceConverter.ToRecord(authored));
        var json = JsonSerializer.Serialize<SurfaceRecord>(record);
        var read = SurfaceConverter.ToKernel(JsonSerializer.Deserialize<SurfaceRecord>(json)!);
        await Assert.That(JsonSerializer.Serialize(SurfaceConverter.ToRecord(read))).IsEqualTo(json);
        await Assert.That(read.EvaluateWithDerivatives(.43, .36)).IsEqualTo(authored.EvaluateWithDerivatives(.43, .36));
    }

    [Test]
    public async Task Should_refuse_an_altered_mixed_convexity_g2_record_like_solidcore()
    {
        var native = await ReadKeptFacesFixture();
        await Assert.That(native["accepted"][3]).IsEqualTo(0d);
        var form = ReadSplineRecord(native["patch-4"]);
        var control = form.Controls[11];
        var altered = form with { Controls = form.Controls.SetItem(11, control with { X = control.X + .125 }) };
        var record = new SetbackCornerSurfaceRecord(new(ReadStepRecord(native), 4), altered);
        await Assert.That(() => SurfaceConverter.ToKernel(record)).Throws<ArgumentException>();
    }

    private static SetbackFace[] ReadStepFaces(IReadOnlyDictionary<string, double[]> native, Transform3d placement) =>
        [.. Enumerable.Range(0, 3).Select(i => Face(placement.Transform(default(Point3d)),
            placement.Transform(Vector(native["planes"], 3 * i))))];

    private static SetbackFillRecord ReadStepRecord(IReadOnlyDictionary<string, double[]> native)
    {
        var planes = native["planes"];
        return new([.. Enumerable.Range(0, 3).Select(i => new SetbackPlaneRecord(default,
                new(planes[3 * i], planes[3 * i + 1], planes[3 * i + 2])))],
            [.. Enumerable.Range(0, 3).Select(i => new SetbackRoundRecord(ReadSplineRecord(native[$"round-{i}"]),
                AlongU: true, End: native[$"station-{i}"][0], CornerAbove: false))],
            2, 1e-9, true, native["accepted"][0]);
    }

    private static Transform3d ReadStepPlacement(bool move) => move
        ? Transform3d.Identity.Rotate(new(1, 2, -1), .37).Scale(new(-1, 1, 1)).Translate(new(1, -2, 3))
        : Transform3d.Identity;

    private static Task<IReadOnlyDictionary<string, double[]>> ReadKeptFacesFixture() =>
        SolidCoreReference.ReadObservations("setback_kept_faces", "TEDTOOLKIT_SETBACK_KEPT_FACES_REFERENCE");
}
