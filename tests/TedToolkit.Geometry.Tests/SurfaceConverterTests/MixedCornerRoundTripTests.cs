using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Tests.MixedCornerReference;

namespace TedToolkit.Geometry.Tests.SurfaceConverterTests;

internal sealed class MixedCornerRoundTripTests
{
    /// <summary>Verifies that the two original native corner nets rebuild and retain their authored chart through JSON.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    public async Task Should_rebuild_a_native_mixed_corner_from_its_record(int patch)
    {
        var rows = await ReadNative();
        var record = ReadRecord(rows, patch);
        await Assert.That(rows[$"patch-{patch}-rebuild"][0]).IsEqualTo(1d);
        var json = JsonSerializer.Serialize<SurfaceRecord>(record);
        var corner = SurfaceConverter.ToKernel(JsonSerializer.Deserialize<SurfaceRecord>(json)!);
        await Assert.That(JsonSerializer.Serialize(SurfaceConverter.ToRecord(corner))).IsEqualTo(json);
        var regenerated = SurfaceConverter.ToKernel(record.Definition);
        await Assert.That(regenerated.Evaluate(.37, .63).OffsetFrom(corner.Evaluate(.37, .63)).Length).IsLessThan(2e-10);

        var native = rows[$"patch-{patch}-samples"];
        for (var i = 0; i < native.Length; i += 11)
        {
            var u = native[i];
            var v = native[i + 1];
            var (point, du, dv) = record.Definition.Transposed ? corner.EvaluateWithDerivatives(v, u) : corner.EvaluateWithDerivatives(u, v);
            if (record.Definition.Transposed)
                (du, dv) = (dv, du);
            await Assert.That(point.OffsetFrom(new(native[i + 2], native[i + 3], native[i + 4])).Length).IsLessThan(2e-10);
            await Assert.That(du.Subtract(new(native[i + 5], native[i + 6], native[i + 7])).Length).IsLessThan(5e-8);
            await Assert.That(dv.Subtract(new(native[i + 8], native[i + 9], native[i + 10])).Length).IsLessThan(5e-8);
        }
    }

    /// <summary>Verifies rejection of incorrect control data, trim endpoints, common planes, and side indices.</summary>
    [Test]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    public async Task Should_refuse_an_inconsistent_mixed_corner_like_solidcore(int defect)
    {
        var rows = await ReadNative();
        var record = ReadRecord(rows, 0);
        await Assert.That(rows["patch-0-rebuild"][defect]).IsEqualTo(0d);
        var definition = record.Definition;
        var plane = (PlaneSurfaceRecord)definition.CommonPlane;
        var controls = record.Form.Controls;
        var countV = record.Form.KnotsV.Length - record.Form.DegreeV - 1;
        var middle = (controls.Length / countV / 2) * countV + countV / 2;
        var uv = definition.RoundParameters.Controls[0];
        var invalid = defect switch
        {
            1 => record with { Form = record.Form with { Controls = controls.SetItem(middle, controls[middle] with { Z = controls[middle].Z + .5 }) } },
            2 => record with { Definition = definition with { RoundParameters = definition.RoundParameters with
                { Controls = definition.RoundParameters.Controls.SetItem(0, uv with { Numerator = uv.Numerator with { X = uv.Numerator.X + .02 * uv.Weight } }) } } },
            3 => record with { Definition = definition with { CommonPlane = plane with { Origin = plane.Origin with { Z = plane.Origin.Z + .5 } } } },
            _ => record with { Definition = definition with { TrimSide = 4 } },
        };
        await Assert.That(() => SurfaceConverter.ToKernel(invalid)).Throws<ArgumentException>();
    }

    /// <summary>Verifies that a square chart symmetry preserves the rule and the returned evaluator uses the stored chart.</summary>
    [Test]
    public async Task Should_recertify_a_reversed_and_swapped_net()
    {
        var rows = await ReadNative();
        var record = ReadRecord(rows, 1);
        var form = ReadRound(rows["patch-1-form"]).SwapUV().ReverseV();
        var restored = SurfaceConverter.ToKernel(record with { Form = (SplineSurfaceRecord)SurfaceConverter.ToRecord(form) });
        await Assert.That(restored.EvaluateWithDerivatives(.37, .61)).IsEqualTo(form.EvaluateWithDerivatives(.37, .61));
    }

    /// <summary>Verifies that a mixed corner on a B-rep face retains its rule through exchange and a similarity transform.</summary>
    [Test]
    public async Task Should_preserve_the_certified_face_definition_through_brep_exchange()
    {
        var rows = await ReadNative();
        var record = ReadRecord(rows, 0);
        var form = ReadRound(rows["patch-0-form"]);
        var source = BrepConverter.ToRecord(BrepPrimitives.CreateRectangularSplineSheet(form, label: null));
        var labeled = source with { Faces = source.Faces.SetItem(0, source.Faces[0] with { SurfaceLabel = record.Definition }) };
        var json = JsonSerializer.Serialize(labeled);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);

        var transform = Transform3d.Identity.Rotate(new(1, 2, -1), .68).Scale(new(2, 2, 2)).Translate(new(90, -116, 82));
        var moved = BrepConverter.ToRecord(body.Transform(transform));
        var definition = (MixedCornerDefinitionRecord)moved.Faces[0].SurfaceLabel!;
        await Assert.That(definition.Tolerance).IsEqualTo(2 * record.Definition.Tolerance).Within(1e-15);
        var restored = BrepConverter.ToKernel(moved, validateTopology: true);
        var point = restored.GetFace(new(0)).Surface.Evaluate(.37, .61);
        await Assert.That(point.OffsetFrom(transform.Transform(form.Evaluate(.37, .61))).Length).IsLessThan(2e-10);

        var displaced = (PlaneSurfaceRecord)definition.CommonPlane;
        var invalid = moved with { Faces = moved.Faces.SetItem(0, moved.Faces[0] with
        {
            SurfaceLabel = definition with { CommonPlane = displaced with { Origin = displaced.Origin with { Z = displaced.Origin.Z + 1 } } },
        }) };
        await Assert.That(() => BrepConverter.ToKernel(invalid, validateTopology: true)).Throws<ArgumentException>();
    }

    [Test]
    [Arguments(0)]
    [Arguments(1)]
    public async Task Should_rebuild_the_native_chamfer_from_four_position_curves(int patch)
    {
        var rows = await ReadNative();
        var convex = ReadRound(rows["chamfer-0-support"]);
        var concave = ReadRound(rows["chamfer-1-support"]);
        var name = $"chamfer-{patch}";
        var info = rows[$"{name}-definition"];
        var normal = new Vector3d(info[7], info[8], info[9]);
        var u = new Vector3d(1, 0, 0);
        var v = normal.Cross(u);
        var sides = Enumerable.Range(0, 4).Select(index => ReadCurve(rows[$"{name}-side-{index}"])).ToArray();
        var definition = new MixedCornerDefinitionRecord(
            (SplineSurfaceRecord)SurfaceConverter.ToRecord(convex), (SplineSurfaceRecord)SurfaceConverter.ToRecord(concave),
            new PlaneSurfaceRecord(new(info[4], info[5], info[6]), new(u.X, u.Y, u.Z), new(v.X, v.Y, v.Z)),
            [.. sides.Select(side => new MixedCornerRibbonRecord(ToRecord(side), null, null, default, default))],
            ToRecord(ReadCurve(rows[$"{name}-trim"])), patch, (int)info[0], (int)info[1], info[2] != 0, info[3])
            { IsChamfer = true };
        var reference = ReadRound(rows[$"{name}-form"]);
        var form = (SplineSurfaceRecord)SurfaceConverter.ToRecord(reference);
        var record = new MixedCornerSurfaceRecord(definition, form);
        var json = JsonSerializer.Serialize<SurfaceRecord>(record);
        var restored = SurfaceConverter.ToKernel(JsonSerializer.Deserialize<SurfaceRecord>(json)!);
        await Assert.That(JsonSerializer.Serialize(SurfaceConverter.ToRecord(restored))).IsEqualTo(json);
        await Assert.That(() => SurfaceConverter.ToKernel(record with { Definition = definition with { IsChamfer = false } }))
            .Throws<ArgumentException>();
        var actual = ((MixedCornerSurface3d)SurfaceConverter.ToKernel(definition)).Surface;
        var raw = definition.Transposed ? actual.SwapUV() : actual;

        for (var i = 0; i <= 12; i++)
        {
            var t = i / 12d;
            await Assert.That(raw.Evaluate(t, 0).OffsetFrom(sides[0].Evaluate(t)).Length).IsLessThan(2e-10);
            await Assert.That(raw.Evaluate(t, 1).OffsetFrom(sides[1].Evaluate(t)).Length).IsLessThan(2e-10);
            await Assert.That(raw.Evaluate(0, t).OffsetFrom(sides[2].Evaluate(t)).Length).IsLessThan(2e-10);
            await Assert.That(raw.Evaluate(1, t).OffsetFrom(sides[3].Evaluate(t)).Length).IsLessThan(2e-10);
            for (var j = 0; j <= 12; j++)
            {
                var (point, du, dv) = actual.EvaluateWithDerivatives(t, j / 12d);
                var (expected, nativeDu, nativeDv) = reference.EvaluateWithDerivatives(t, j / 12d);
                await Assert.That(point.OffsetFrom(expected).Length).IsLessThan(2e-10);
                await Assert.That(du.Subtract(nativeDu).Length).IsLessThan(5e-8);
                await Assert.That(dv.Subtract(nativeDv).Length).IsLessThan(5e-8);
            }
        }

        // The lower face has two adjacent sides in the front wall y = 0.
        if (patch == 0)
        {
            await Assert.That(raw.Evaluate(1, 0).OffsetFrom(new(34, 0, 8)).Length).IsLessThan(1e-9);
            await Assert.That(raw.Evaluate(1, 1).OffsetFrom(new(40, 0, 8)).Length).IsLessThan(1e-9);
            await Assert.That(actual.Weights.ToArray().Min()).IsGreaterThan(0);
            await Assert.That(actual.ControlPoints.ToArray().Min(point => point.Y)).IsGreaterThanOrEqualTo(-1e-10);
        }
    }

    private static MixedCornerSurfaceRecord ReadRecord(IReadOnlyDictionary<string, double[]> rows, int patch)
    {
        var name = $"patch-{patch}";
        var info = rows[$"{name}-definition"];
        var normal = new Vector3d(info[7], info[8], info[9]);
        var u = new Vector3d(1, 0, 0);
        var v = normal.Cross(u);
        var ribbons = Enumerable.Range(0, 4).Select(ReadRibbon);
        var definition = new MixedCornerDefinitionRecord((SplineSurfaceRecord)SurfaceConverter.ToRecord(ReadRound(rows["round-0-net"])),
            (SplineSurfaceRecord)SurfaceConverter.ToRecord(ReadRound(rows["round-1-net"])),
            new PlaneSurfaceRecord(new(info[4], info[5], info[6]), new(u.X, u.Y, u.Z), new(v.X, v.Y, v.Z)),
            [.. ribbons], ToRecord(ReadCurve(rows[$"round-{patch}-trim"])), (int)info[0], (int)info[1], (int)info[2],
            info[3] != 0, rows[$"round-{patch}-corner-tolerance"][0]);
        return new(definition, (SplineSurfaceRecord)SurfaceConverter.ToRecord(ReadRound(rows[$"{name}-form"])));

        MixedCornerRibbonRecord ReadRibbon(int index)
        {
            var tangent = rows[$"{name}-tangent-{index}"];
            var ends = rows[$"{name}-frame-{index}"];
            return new(ToRecord(ReadCurve(rows[$"{name}-side-{index}"])), ToRecord(ReadCurve(rows[$"{name}-direction-{index}"])),
                tangent.Length == 1 ? null : ToRecord(ReadCurve(tangent)),
                new(new(ends[0], ends[1], ends[2]), new(ends[3], ends[4], ends[5])),
                new(new(ends[6], ends[7], ends[8]), new(ends[9], ends[10], ends[11])));
        }
    }

    private static HomogeneousSplineCurveRecord ToRecord(HomogeneousBSplineCurve curve) =>
        new(curve.Degree, [.. curve.ControlPoints.ToArray().Select(point =>
            new HomogeneousCoordinate3(new(point.Numerator.X, point.Numerator.Y, point.Numerator.Z), point.Weight))], [.. curve.Knots]);
}
