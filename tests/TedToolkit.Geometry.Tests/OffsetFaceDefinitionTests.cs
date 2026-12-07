// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class OffsetFaceDefinitionTests
{
    private const string Fixture = "offset_face_definitions";
    private const string Override = "TEDTOOLKIT_OFFSET_FACE_DEFINITIONS_REFERENCE";
    private static readonly BrepFaceId Id = new(0);

    [Test]
    [Arguments("identity")]
    [Arguments("mapped")]
    [Arguments("rational-basis")]
    public async Task Should_import_and_round_trip_the_offset_definition_in_its_native_chart(string key)
    {
        var (source, observations) = await SolidCoreReference.ReadRecord(Fixture, Override, key);
        var record = BrepConverter.FromSolidCoreRecord(source);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var portable = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(BrepConverter.ToRecord(body)))!;
        var support = BrepOperations.GetFaceSurface(portable, Id);
        var definition = support.OffsetDefinition!;
        await Assert.That(support.OffsetDefinition).IsNotNull();
        var info = observations[key + "-definition"];
        await Assert.That(definition.Distance).IsEqualTo(info[0]);
        await Assert.That(definition.FormDeviationBound).IsEqualTo(info[1]);
        await Assert.That(definition.ParameterMap).IsEqualTo(new OffsetFaceParameterMap(new(info[2], info[3]),
            new(info[4], info[5]), info[6] == 1));
        await Assert.That(definition.CertifyForm(body.GetFace(Id).NurbsForm)).IsTrue();

        for (var sample = 0; sample < 3; sample++)
        {
            var row = observations[$"{key}-{sample}"];
            var uv = new Point2d(row[0], row[1]);
            var partials = new Vector3d[15];
            var point = definition.EvaluateDerivatives(uv.X, uv.Y, 3, 3, partials);
            await Match(point, Read(row, 2), "definition point");
            for (var i = 0; i < partials.Length; i++)
            {
                var native = Read(row, 5 + 3 * i).OffsetFrom(default);
                await Assert.That(partials[i].Subtract(native).Length)
                    .IsLessThan(5e-10 * Math.Max(1, native.Length)).Because($"partial {i}");
            }
            var spline = support.Evaluate(uv);
            await Match(spline, Read(row, 50), "spline witness");
            await Assert.That(support.TryGetNormal(uv, out var normal)).IsTrue();
            await Assert.That(normal.Subtract(Read(row, 53).OffsetFrom(default)).Length).IsLessThan(1e-10);
            await Assert.That(spline.OffsetFrom(point).Length).IsLessThanOrEqualTo(definition.FormDeviationBound);
            var basis = definition.ParameterMap.ToBasis(uv);
            await Assert.That(point.OffsetFrom(definition.Basis.Evaluate(basis.X, basis.Y)).Length)
                .IsEqualTo(Math.Abs(definition.Distance)).Within(1e-12);
        }
    }

    [Test]
    public async Task Should_accept_unit_weights_and_refuse_an_adopted_rational_form()
    {
        var (source, rows) = await SolidCoreReference.ReadRecord(Fixture, Override, "identity");
        var record = BrepConverter.FromSolidCoreRecord(source);
        var face = record.Faces[0];
        var form = face.Surface!;
        foreach (var (key, weight) in new[] { ("unit-weights", 1d), ("nonunit-weights", 2d) })
        {
            var weighted = form with { Weights = [.. Enumerable.Repeat(weight, form.Controls.Length)] };
            var candidate = record with { Faces = [face with { Surface = weighted }] };
            if (rows[key][0] == 1)
                await Assert.That(BrepConverter.ToKernel(candidate).GetFace(Id).OffsetDefinition).IsNotNull();
            else
                await Assert.That(() => BrepConverter.ToKernel(candidate)).Throws<ArgumentException>();
        }
    }

    [Test]
    public async Task Should_refuse_an_inconsistent_definition_form_or_map()
    {
        var (source, _) = await SolidCoreReference.ReadRecord(Fixture, Override, "identity");
        foreach (var change in new[] { "distance", "map", "form", "version" })
        {
            var raw = JsonNode.Parse(source.GetRawText())!;
            var face = raw["faces"]![0]!;
            var offset = face["surface"]!["definition"]!["offset"]!;
            switch (change)
            {
                case "distance":
                    offset["distance"] = 2.001;
                    break;
                case "map":
                    offset["map"]!["a"]![0] = .1;
                    break;
                case "form":
                    var point = face["nurbs"]!["points"]![0]![0]!;
                    point[0] = point[0]!.GetValue<double>() + .001;
                    break;
                default:
                    raw["version"] = 4;
                    break;
            }
            await Assert.That(() => BrepConverter.FromSolidCoreRecord(JsonSerializer.SerializeToElement(raw)))
                .Throws<InvalidDataException>().Because(change);
        }
    }

    [Test]
    public async Task Should_retain_a_generated_offset_under_proper_similarity_and_discard_it_under_nonuniform_scale()
    {
        var (source, _) = await SolidCoreReference.ReadRecord(Fixture, Override, "identity");
        var imported = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(source));
        var definition = imported.GetFace(Id).OffsetDefinition!;
        var basis = BrepPrimitives.CreateRectangularSplineSheet(definition.Basis, null);
        var (generated, _) = basis.OffsetSurfaces([Id], 2, 1e-4);
        var offset = generated.GetFace(Id).OffsetDefinition;
        await Assert.That(offset).IsNotNull();
        var restored = BrepConverter.ToKernel(BrepConverter.ToRecord(generated));
        var position = offset!.Evaluate(.42, .61);
        await Match(restored.GetFace(Id).OffsetDefinition!.Evaluate(.42, .61), position, "generated definition round trip");

        var transformed = restored.Transform(new Transform3d(new(3, -4, 5), new(0, 2, 0), new(-2, 0, 0), new(0, 0, 2)));
        var moved = transformed.GetFace(Id).OffsetDefinition;
        await Assert.That(moved).IsNotNull();
        await Assert.That(moved!.Distance).IsEqualTo(4);
        await Match(moved.Evaluate(.42, .61), new(3 - 2 * position.Y, -4 + 2 * position.X, 5 + 2 * position.Z), "moved definition");
        var swapped = transformed.GetFace(Id).SwapParameterAxes().OffsetDefinition!;
        await Match(swapped.Evaluate(.61, .42), moved.Evaluate(.42, .61), "swapped definition");
        await Assert.That(restored.Scale(new Vector3d(1, 2, 1)).GetFace(Id).OffsetDefinition).IsNull();
    }

    private static Point3d Read(double[] row, int index) => new(row[index], row[index + 1], row[index + 2]);

    private static async Task Match(Point3d actual, Point3d expected, string check) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(3e-10).Because(check);
}
