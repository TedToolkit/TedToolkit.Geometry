// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Follows the sheet writer in solidcore-convert/src/brep/record.rs and the authored screw in solidcore-record/src/brep/tests.rs.

using System.Collections.Immutable;
using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeSheetWriterTests
{
    /// <summary>Writes independently built sheets with matching native carriers, trim clocks and canonical indices.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_export_an_independently_built_spline_sheet(bool screw)
    {
        var record = CreateSheet(screw);
        record = record with
        {
            Tolerance = 4e-5,
            Faces = [record.Faces[0] with { Tolerance = 6e-5 }],
            Edges = record.Edges.SetItem(2, record.Edges[2] with { Tolerance = 7e-5 }),
            Vertices = record.Vertices.SetItem(0, record.Vertices[0] with { Tolerance = 8e-5 }),
        };
        var file = BrepConverter.ToSolidCoreNative(record);
        var bytes = file.Encode();
        await Assert.That(bytes.SequenceEqual(BrepConverter.ToSolidCoreNative(Shuffle(record)).Encode())).IsTrue();
        var decoded = SolidCoreNativeBrepFile.Decode(bytes);
        await Assert.That(decoded.Encode().SequenceEqual(bytes)).IsTrue();
        var solid = decoded.Solid;
        var face = solid.GetProperty("faces")[0];
        var surface = face.GetProperty("surface");
        await Assert.That(surface.GetProperty("kind").GetString()).IsEqualTo(screw ? "sweep" : "rational_spline");
        await Assert.That(face.TryGetProperty("nurbs", out _)).IsEqualTo(screw);
        if (screw)
        {
            var definition = surface.GetProperty("definition");
            await Assert.That(definition.GetProperty("stations").GetArrayLength()).IsEqualTo(9);
            await Assert.That(definition.GetProperty("half_angles").GetArrayLength()).IsEqualTo(8);
            await Assert.That(definition.GetProperty("map").GetProperty("swapped").GetBoolean()).IsFalse();
        }
        await Assert.That(decoded.MeasuredSize).IsEqualTo(0);
        await Assert.That(decoded.Metadata.GetProperty("history").ValueKind).IsEqualTo(JsonValueKind.Null);
        await Assert.That(solid.GetProperty("shells")[0].GetProperty("faces").GetArrayLength()).IsEqualTo(1);
        await Assert.That(solid.GetProperty("shells")[0].GetProperty("faces")[0].GetProperty("forward").GetBoolean()).IsTrue();

        var edges = solid.GetProperty("edges");
        var vertices = solid.GetProperty("vertices");
        var trims = face.GetProperty("loops")[0].GetProperty("edges");
        await Assert.That(solid.GetProperty("tolerance").GetDouble()).IsEqualTo(2 * 4e-5);
        await Assert.That(edges[0].GetProperty("tolerance").GetDouble()).IsEqualTo(2 * 6e-5);
        await Assert.That(edges[2].GetProperty("tolerance").GetDouble()).IsEqualTo(2 * 7e-5);
        await Assert.That(vertices[0].GetProperty("tolerance").GetDouble()).IsEqualTo(2 * 8e-5);
        for (var position = 0; position < 4; position++)
        {
            var radial = edges[position].GetProperty("uses");
            await Assert.That(radial.GetArrayLength()).IsEqualTo(1);
            await Assert.That(radial[0].GetProperty("position").GetInt32()).IsEqualTo(position);
            await Assert.That(radial[0].GetProperty("upper").GetBoolean()).IsEqualTo(!trims[position].GetProperty("forward").GetBoolean());
            await Assert.That(trims[position].GetProperty("edge").GetInt32()).IsEqualTo(position);
        }

        var imported = BrepConverter.FromSolidCoreNative(decoded);
        imported.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(imported, validateTopology: true);
        var support = body.GetFace(new(0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((1, 4, 4));
        await Assert.That(support.ScrewSweepDefinition is not null).IsEqualTo(screw);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetSurfaceArea(1e-7)).IsEqualTo(36.921331776415386).Within(1e-6);
        foreach (var use in body.GetLoop(support.Loops[0]).Edges.ToArray())
            foreach (var station in new[] { .1, .37, .8 })
            {
                var uv = body.EvaluateParameterCurve(use, station);
                var a = support.Surface.Evaluate(uv.X, uv.Y);
                var b = body.EvaluateEdgeUse(use, station);
                await Assert.That(double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z)).IsLessThan(1e-11);
            }
    }

    /// <summary>Re-exports an imported exchange label with explicit or compact natural sheet ownership.</summary>
    [Test]
    public async Task Should_keep_an_admitted_exchange_label_on_its_unchanged_spline()
    {
        var generated = BrepConverter.ToSolidCoreNative(CreateRawLabelCache());
        var source = JsonNode.Parse(generated.Payload.GetRawText())!;
        var face = source["solid"]!["faces"]![0]!;
        face["nurbs"] = face["surface"]!.DeepClone();
        face["surface"] = WideNativeLabel();
        using var json = JsonDocument.Parse(source.ToJsonString());
        var native = SolidCoreNativeBrepFile.FromPayload(json.RootElement);
        var portable = BrepConverter.FromSolidCoreNative(native);
        await Assert.That(portable.Faces[0].ScrewSweep is null).IsTrue();
        await Assert.That(portable.Faces[0].NativeScrewSweepProvenance is not null).IsTrue();
        var output = BrepConverter.ToSolidCoreNative(portable);
        var shell = portable.Shells[0];
        var natural = shell.Faces.Single(side => !side.IsReversed);
        var compact = portable with { Shells = [shell with { Faces = [natural] }] };
        compact.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(compact.Shells[0].Faces.Length).IsEqualTo(1);
        await Assert.That(BrepConverter.ToKernel(compact, validateTopology: true).CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(BrepConverter.ToSolidCoreNative(compact).Encode().SequenceEqual(output.Encode())).IsTrue();
        var reversed = compact with { Shells = [shell with { Faces = [natural with { IsReversed = true }] }] };
        await Assert.That(BrepConverter.ToKernel(reversed, validateTopology: true).CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(() => BrepConverter.ToSolidCoreNative(reversed)).Throws<NotSupportedException>();

        var raw = native.Solid.GetProperty("faces")[0].GetProperty("surface");
        var written = output.Solid.GetProperty("faces")[0].GetProperty("surface");
        await Assert.That(SolidCoreTaggedBinary.Encode(written).SequenceEqual(SolidCoreTaggedBinary.Encode(raw))).IsTrue();
        var restored = BrepConverter.FromSolidCoreNative(SolidCoreNativeBrepFile.Decode(output.Encode()));
        await Assert.That(restored.Faces[0].NativeScrewSweepProvenance is not null).IsTrue();
        await Assert.That(restored.Faces[0].ScrewSweep is null).IsTrue();
    }

    /// <summary>Preserves native bytes when exact geometry and local intersection bands are read and written again.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_reexport_exact_polynomial_sheet_bytes(bool zeroBody)
    {
        var surface = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 2, 0), new(3, 0, 0), new(3, 2, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var record = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateSurfaceSheet(surface));
        var faceZone = Math.ScaleB(1, -16);
        var edgeZone = Math.ScaleB(1, -14);
        var vertexZone = Math.ScaleB(1, -13);
        record = record with
        {
            Tolerance = zeroBody ? 0 : Math.ScaleB(1, -17),
            Faces = [record.Faces[0] with { Tolerance = faceZone }],
            Edges = record.Edges.SetItem(2, record.Edges[2] with { Tolerance = edgeZone }),
            Vertices = record.Vertices.SetItem(0, record.Vertices[0] with { Tolerance = vertexZone }),
        };
        var file = BrepConverter.ToSolidCoreNative(record);
        var bytes = file.Encode();
        await Assert.That(file.Solid.GetProperty("tolerance").GetDouble()).IsEqualTo(zeroBody ? Math.ScaleB(1, -15) : Math.ScaleB(1, -16));
        var imported = BrepConverter.FromSolidCoreNative(SolidCoreNativeBrepFile.Decode(bytes));
        imported.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToSolidCoreNative(imported).Encode().SequenceEqual(bytes)).IsTrue();
    }

    /// <summary>Refuses an exact sheet without a positive body or boundary zone for the native file.</summary>
    [Test]
    public async Task Should_refuse_a_zero_body_without_a_positive_native_band()
    {
        var surface = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 2, 0), new(3, 0, 0), new(3, 2, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var exact = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateSurfaceSheet(surface, tolerance: 0));
        await Assert.That(() => BrepConverter.ToSolidCoreNative(exact)).Throws<NotSupportedException>()
            .WithMessageMatching("*native intersection-band range*");
    }

    /// <summary>Refuses raw screw exchange when conversion through native homogeneous controls changes the cache.</summary>
    [Test]
    public async Task Should_refuse_a_raw_label_when_its_rational_cache_changes_on_encode()
    {
        const double weight = .9;
        const double x = 5.999999999999993;
        var record = CreateRawLabelCache(x, [weight, weight, weight, weight]);
        using var label = JsonDocument.Parse(WideNativeLabel().ToJsonString());
        var face = NativeScrewSweepProvenanceConverter.Complete(record.Faces[0], label.RootElement);
        await Assert.That(face.NativeScrewSweepProvenance is not null).IsTrue();
        var net = face.Surface ?? throw new InvalidOperationException("The authored cache is missing.");
        var coordinate = net.Controls[2].X;
        await Assert.That(coordinate).IsEqualTo(x);
        await Assert.That(BitConverter.DoubleToInt64Bits(coordinate * weight / weight)).IsNotEqualTo(BitConverter.DoubleToInt64Bits(coordinate));
        var authored = record with { Faces = [face] };
        await Assert.That(() => BrepConverter.ToSolidCoreNative(authored)).Throws<NotSupportedException>()
            .WithMessageMatching("*changed the cache bound to the raw screw label*");
    }

    /// <summary>Refuses a certified screw label whose parameter map lacks native writer verification.</summary>
    [Test]
    public async Task Should_refuse_an_operational_screw_chart_outside_the_native_writer_scope()
    {
        var record = CreateSheet(screw: true, remapProfile: true);
        await Assert.That(record.Faces[0].ScrewSweep is not null).IsTrue();
        await Assert.That(() => BrepConverter.ToSolidCoreNative(record)).Throws<NotSupportedException>();
    }

    private static BrepRecord CreateRawLabelCache(double endX = 6, ReadOnlySpan<double> weights = default)
    {
        var domain = new Bounds2d(0, 0, 1, Math.Tau);
        var surface = new BSplineSurface(1, 1, [new(5, 0, 0), new(5, 0, 2), new(endX, 0, 0), new(endX, 0, 2)],
            [0, 0, 1, 1], [0, 0, Math.Tau, Math.Tau], weights);
        return BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateSurfaceSheet(surface, domain));
    }

    private static JsonNode WideNativeLabel()
    {
        var generated = BrepConverter.ToSolidCoreNative(CreateSheet(screw: true));
        var label = JsonNode.Parse(generated.Solid.GetProperty("faces")[0].GetProperty("surface").GetRawText())!;
        var definition = label["definition"]!;
        definition["stations"] = new JsonArray(JsonNode.Parse("0.0"), Math.Tau);
        definition["half_angles"] = new JsonArray(Math.Tau / 16);
        definition["bound"] = JsonNode.Parse("20.0");
        return label;
    }

    private static BrepRecord CreateSheet(bool screw, bool remapProfile = false)
    {
        const double pitch = 1.5;
        var profile = new BSplineCurve(1, [new(5, 0, 0), new(6, 0, .5)], [0, 0, 1, 1]);
        var law = new RadialSweepLaw(new(1, 0, 0), [(0, 0), (Math.Tau, -.5)]);
        var definition = new ScrewSweepSurface3d(profile, default, new(0, 0, 1), pitch, new(0, Math.Tau), law);
        var stations = ImmutableArray.CreateRange(Enumerable.Range(0, 9).Select(i => i * (Math.Tau / 8)));
        var halves = ImmutableArray.CreateRange(Enumerable.Repeat(Math.Tau / 16, 8));
        if (!definition.TryRebuildNurbsForm(stations.AsSpan(), halves.AsSpan(), out var form))
            throw new InvalidOperationException("The pinned eight-span screw form did not rebuild.");
        var net = form.NurbsForm.SwapUV();
        if (remapProfile)
            net = net.Reparameterize(new Bounds2d(0, 0, 2, Math.Tau));
        var plain = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateSurfaceSheet(net));
        if (!screw)
            return plain;
        var label = new ScrewSweepFaceDefinitionRecord((SplineCurveRecord)CurveConverter.ToRecord(profile), default,
            new(0, 0, 1), pitch, stations, new(0, remapProfile ? 2 : 1, 0, 1), new(0, Math.Tau, 0, Math.Tau), true, form.FormDeviationBound)
        {
            HalfAngles = halves,
            RadialDirection = new(1, 0, 0),
            RadialOffsets = [new(0, 0), new(Math.Tau, -.5)],
        };
        return BrepOperations.AdoptScrewSweepDefinitions(plain, [(new BrepFaceId(0), label)]);
    }

    private static BrepRecord Shuffle(BrepRecord record)
    {
        int[] edges = [2, 0, 3, 1];
        int[] vertices = [3, 1, 0, 2];
        return record with
        {
            Vertices = [.. vertices.Select(index => record.Vertices[index])],
            Edges = [.. edges.Select(index => record.Edges[index] with
            {
                StartVertex = Array.IndexOf(vertices, record.Edges[index].StartVertex!.Value),
                EndVertex = Array.IndexOf(vertices, record.Edges[index].EndVertex!.Value),
            })],
            Loops = [record.Loops[0] with { Trims = [.. record.Loops[0].Trims.Select(trim =>
                trim with { Edge = Array.IndexOf(edges, trim.Edge!.Value) })] }],
        };
    }
}
