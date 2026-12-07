using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class SetbackCornerTests
{
    [Test]
    [Arguments(0, false)]
    [Arguments(3, false)]
    [Arguments(0, true)]
    public async Task Should_rebuild_the_pinned_setback_record_in_its_authored_chart(int patch, bool rechart)
    {
        var native = await ReadDefinitionFixture();
        await Assert.That(native["rebuild"][rechart ? 1 : 0]).IsEqualTo(1d);
        var definition = new SetbackCornerDefinitionRecord(ReadFill(native), patch);
        var form = ReadSplineRecord(native[$"patch-{patch}"]);
        var authored = (BSplineSurface)SurfaceConverter.ToKernel(form);
        if (rechart)
        {
            authored = authored.SwapUV().ReverseV();
            form = (SplineSurfaceRecord)SurfaceConverter.ToRecord(authored);
        }
        var record = new SetbackCornerSurfaceRecord(definition, form);
        var json = JsonSerializer.Serialize<SurfaceRecord>(record);
        var read = SurfaceConverter.ToKernel(JsonSerializer.Deserialize<SurfaceRecord>(json)!);
        await Assert.That(JsonSerializer.Serialize(SurfaceConverter.ToRecord(read))).IsEqualTo(json);
        var regenerated = (SetbackCornerSurface3d)SurfaceConverter.ToKernel(definition);
        await Assert.That(authored.CertifyCornerNet(regenerated.Surface, definition.Fill.Tolerance)).IsTrue();
        await Assert.That(read.EvaluateWithDerivatives(.37, .61)).IsEqualTo(authored.EvaluateWithDerivatives(.37, .61));
    }

    [Test]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    [Arguments(5)]
    [Arguments(6)]
    [Arguments(7)]
    [Arguments(8)]
    public async Task Should_refuse_an_inconsistent_setback_record_like_solidcore(int defect)
    {
        var native = await ReadDefinitionFixture();
        await Assert.That(native["rebuild"][defect]).IsEqualTo(0d);
        var fill = ReadFill(native);
        var definition = new SetbackCornerDefinitionRecord(fill, 0);
        var original = new SetbackCornerSurfaceRecord(definition, ReadSplineRecord(native["patch-0"]));
        var i = original.Form.Controls.Length / 2;
        var control = original.Form.Controls[i];
        var round = fill.Rounds[0];
        var plane = fill.Planes[0];
        var point = new Coordinate3(plane.Point.X + .25 * plane.Normal.X, plane.Point.Y + .25 * plane.Normal.Y,
            plane.Point.Z + .25 * plane.Normal.Z);
        var invalid = defect switch
        {
            2 => original with { Form = original.Form with { Controls = original.Form.Controls.SetItem(i, control with { X = control.X + .25 }) } },
            3 => original with { Definition = definition with { Fill = fill with
                { Rounds = fill.Rounds.SetItem(0, round with { End = round.End + (round.CornerAbove ? -.25 : .25) }) } } },
            4 => original with { Definition = definition with { Fill = fill with { Planes = fill.Planes.SetItem(0, plane with { Point = point }) } } },
            5 => original with { Definition = definition with { PatchIndex = 1 } },
            6 => original with { Definition = definition with { PatchIndex = 6 } },
            7 => original with { Definition = definition with { Fill = fill with { Order = 3 } } },
            _ => original with { Definition = definition with { Fill = fill with { Tolerance = 0 } } },
        };
        await Assert.That(() => SurfaceConverter.ToKernel(invalid)).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_keep_and_recertify_the_fill_through_solid_json_and_a_reflected_similarity()
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 16, 16, 16);
        var selected = SelectBoxCornerEdges(source, [1.25, 2, 1.75], out var corner);
        const double tolerance = 1e-8;
        await Assert.That(ExactRoundBuilder.TryInsertPlanarSetback(source, corner, selected, 6, out var solid, tolerance)).IsTrue();
        var record = BrepConverter.ToRecordWithRadialUses(solid!);
        var json = JsonSerializer.Serialize(record);
        var read = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(read))).IsEqualTo(json);
        var labels = read.Faces.ToArray().Select(face => face.SurfaceLabel).OfType<SetbackCornerFaceLabel>().ToArray();
        await Assert.That(labels.Length).IsEqualTo(6);
        await Assert.That(labels.Select(label => label.PatchIndex).SequenceEqual(Enumerable.Range(0, 6))).IsTrue();
        await Assert.That(labels.All(label => ReferenceEquals(label.Fill, labels[0].Fill))).IsTrue();

        var transform = Transform3d.Identity.Rotate(new(1, 2, -1), .68).Scale(new(-2, 2, 2)).Translate(new(90, -116, 82));
        var movedRecord = BrepConverter.ToRecordWithRadialUses(read.Transform(transform));
        var moved = BrepConverter.ToKernel(movedRecord, validateTopology: true);
        await Assert.That(moved.IsManifoldSolid).IsTrue();
        var id = new BrepFaceId(source.Faces.Length);
        var definition = (SetbackCornerDefinitionRecord)movedRecord.Faces[id.Index].SurfaceLabel!;
        await Assert.That(definition.Fill.Tolerance).IsEqualTo(2 * tolerance).Within(1e-18);
        await Assert.That(definition.Fill.Rounds[0].End).IsEqualTo(labels[0].Fill.Rounds[0].End);
        var expected = transform.Transform(read.GetFace(id).Surface.Evaluate(.37, .61));
        await Assert.That(moved.GetFace(id).Surface.Evaluate(.37, .61).OffsetFrom(expected).Length).IsLessThan(1e-10);

        var face = movedRecord.Faces[id.Index];
        var badIndex = face with { SurfaceLabel = definition with { PatchIndex = 4 } };
        var invalid = movedRecord with { Faces = movedRecord.Faces.SetItem(id.Index, badIndex) };
        await Assert.That(() => BrepConverter.ToKernel(invalid, validateTopology: true)).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_refine_the_planar_containment_bound_on_the_rational_patch_like_solidcore()
    {
        var native = await ReadDefinitionFixture();
        var w = Math.Sqrt(.5);
        var patch = new BSplineSurface(2, 1, [new(1, 0, 0), new(1, 0, 1), new(1, 1, 0), new(1, 1, 1), new(0, 1, 0), new(0, 1, 1)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], [1, 1, w, w, 1, 1]);
        SetbackSupportPlane[] planes = [new(default, new(w, w, 0))];
        var bounds = native["containment"];
        await Assert.That(SetbackPlanarContainment.ReadBound([patch], planes, true, 2)).IsEqualTo(bounds[0]).Within(2e-14);
        var refined = SetbackPlanarContainment.ReadBound([patch], planes, true, 1.001);
        await Assert.That(refined).IsEqualTo(bounds[1]).Within(2e-14);
        await Assert.That(refined >= 1 && refined <= 1.001).IsTrue();
        await Assert.That(SetbackPlanarContainment.ReadBound([patch], planes, true, .9)).IsEqualTo(bounds[2]).Within(2e-14);
        await Assert.That(SetbackPlanarContainment.ReadBound([patch], planes, false, 1e-6)).IsEqualTo(bounds[3]).Within(2e-14);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadDefinitionFixture() =>
        SolidCoreReference.ReadObservations("setback_definition", "TEDTOOLKIT_SETBACK_DEFINITION_REFERENCE");

    private static SetbackFillRecord ReadFill(IReadOnlyDictionary<string, double[]> native)
    {
        var head = native["fill"];
        var planes = native["planes"];
        var count = (int)head[4];
        return new([.. Enumerable.Range(0, count).Select(i => new SetbackPlaneRecord(
                new(planes[6 * i], planes[6 * i + 1], planes[6 * i + 2]), new(planes[6 * i + 3], planes[6 * i + 4], planes[6 * i + 5])))],
            [.. Enumerable.Range(0, count).Select(i =>
            {
                var settings = native[$"round-{i}-settings"];
                return new SetbackRoundRecord(ReadSplineRecord(native[$"round-{i}"]), settings[0] == 1, settings[1], settings[2] == 1);
            })], (int)head[0], head[1], head[2] == 1, head[3]);
    }

    private static SplineSurfaceRecord ReadSplineRecord(double[] row)
    {
        var (u, v, countU, countV) = ((int)row[0], (int)row[1], (int)row[2], (int)row[3]);
        var nU = countU + u + 1;
        var nV = countV + v + 1;
        var index = 4 + nU + nV;
        var controls = ImmutableArray.CreateBuilder<Coordinate3>(countU * countV);
        var weights = ImmutableArray.CreateBuilder<double>(countU * countV);
        for (var i = 0; i < countU * countV; i++)
        {
            var w = row[index + 3];
            controls.Add(new(row[index] / w, row[index + 1] / w, row[index + 2] / w));
            weights.Add(w);
            index += 4;
        }
        return new(u, v, controls.MoveToImmutable(), [.. row.AsSpan(4, nU)], [.. row.AsSpan(4 + nU, nV)],
            weights.All(w => w == 1) ? [] : weights.MoveToImmutable());
    }
}
