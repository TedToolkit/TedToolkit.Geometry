// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the pinned primitive round trip and the archived native geometry's torus-body.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeClosedTorusWriterTests
{
    /// <summary>Round-trips the pinned translated torus without changing the clocks or supplying unauthored circle labels.</summary>
    [Test]
    public async Task Should_write_the_translated_ring_with_both_unlabeled_rational_seams()
    {
        var frame = Frame3d.Identity.Translate(new(1, 2, 3));
        var source = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateTorus(frame, 22, 4));

        var solid = await CheckRoundTrip(source, frame, 22, 4, preserveBoundaries: true);

        foreach (var edge in solid.GetProperty("edges").EnumerateArray())
        {
            await Assert.That(edge.GetProperty("curve").GetProperty("kind").GetString()).IsEqualTo("rational_spline");
            await Assert.That(edge.TryGetProperty("nurbs", out _)).IsFalse();
        }
    }

    /// <summary>Preserves the archived native circle labels and the clockwise and counterclockwise side uses of both seams.</summary>
    [Test]
    public async Task Should_rewrite_the_historical_meridian_and_parallel_without_retiming()
    {
        var (native, _) = await SolidCoreReference.ReadRecord("native_geometry_import", "TEDTOOLKIT_NATIVE_GEOMETRY_IMPORT_REFERENCE", "torus-body");
        var source = BrepConverter.FromSolidCoreRecord(native);

        var solid = await CheckRoundTrip(source, Frame3d.Identity, 4, 1, preserveBoundaries: false);

        var before = native.GetProperty("faces")[0];
        var after = solid.GetProperty("faces")[0];
        foreach (var property in new[] { "surface", "domain", "loops" })
            await Assert.That(JsonElement.DeepEquals(before.GetProperty(property), after.GetProperty(property))).IsTrue().Because(property);
        foreach (var knotName in new[] { "u_knots", "v_knots" })
            await Assert.That(JsonElement.DeepEquals(before.GetProperty("nurbs").GetProperty(knotName),
                after.GetProperty("nurbs").GetProperty(knotName))).IsTrue().Because(knotName);
        for (var i = 0; i < source.Edges.Length; i++)
        {
            var oldEdge = native.GetProperty("edges")[i];
            var newEdge = solid.GetProperty("edges")[i];
            foreach (var property in new[] { "curve", "nurbs", "interval", "vertices", "uses" })
                await Assert.That(JsonElement.DeepEquals(oldEdge.GetProperty(property), newEdge.GetProperty(property))).IsTrue().Because(property);
        }
    }

    /// <summary>Refuses an off-support radius, a horn torus label and a nonzero tube phase on the ordinary ring chart.</summary>
    [Test]
    [Arguments(3.75, 0d)]
    [Arguments(22d, 0d)]
    [Arguments(4d, .25)]
    public async Task Should_refuse_incompatible_or_unsupported_labels(double minor, double phase)
    {
        var source = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateTorus(Frame3d.Identity, 22, 4));
        var face = source.Faces[0];
        var label = (TorusSurfaceRecord)face.SurfaceLabel!;
        var edited = source with { Faces = [face with { SurfaceLabel = label with { MinorRadius = minor, TubeStartRadians = phase } }] };
        edited.ValidateTopology(requireMatchingTrimParameters: true);
        var snapshot = JsonSerializer.Serialize(edited);

        await Assert.That(() => BrepConverter.ToSolidCoreNative(edited)).Throws<NotSupportedException>();

        await Assert.That(JsonSerializer.Serialize(edited)).IsEqualTo(snapshot);
    }

    private static async Task<JsonElement> CheckRoundTrip(BrepRecord source, Frame3d frame, double major, double minor, bool preserveBoundaries)
    {
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var bytes = BrepConverter.ToSolidCoreNative(source, preserveBoundaries).Encode();
        var file = SolidCoreNativeBrepFile.Decode(bytes);
        var solid = file.Solid;
        var fields = solid.EnumerateObject().Select(property => property.Name).ToArray();
        await Assert.That(fields.SequenceEqual(fields.Order(StringComparer.Ordinal))).IsTrue();
        await Assert.That(file.Metadata.GetProperty("preserve_boundaries").GetBoolean()).IsEqualTo(preserveBoundaries);
        var rawFace = solid.GetProperty("faces")[0];
        await Assert.That(rawFace.GetProperty("surface").GetProperty("kind").GetString()).IsEqualTo("torus");
        await Assert.That(rawFace.GetProperty("nurbs").GetProperty("kind").GetString()).IsEqualTo("rational_spline");
        await Assert.That(rawFace.GetProperty("loops")[0].GetProperty("edges").GetArrayLength()).IsEqualTo(4);

        var record = BrepConverter.FromSolidCoreNative(file);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((1, 2, 1));
        var report = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(report.IsValid).IsTrue().Because(string.Join(" | ", report.Findings));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(body.TryCertifyOutwardPrimitive(new BrepPrimitiveTemplate.Torus(frame, major, minor), out var volume)).IsTrue();
        await Assert.That(volume.Lower).IsGreaterThan(0);
        var exactArea = 4 * Math.PI * Math.PI * major * minor;
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(exactArea).Within(1e-8 * exactArea);
        var exactVolume = exactArea * minor / 2;
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(exactVolume).Within(1e-8 * exactVolume);
        await Assert.That(record.Faces[0].SurfaceLabel).IsEqualTo(source.Faces[0].SurfaceLabel);
        await Assert.That(record.Edges.Select(edge => edge.CurveLabel).SequenceEqual(source.Edges.Select(edge => edge.CurveLabel))).IsTrue();

        var face = body.GetFace(new(0));
        var loop = body.GetLoop(face.Loops[0]);
        await Assert.That(loop.TrimCount).IsEqualTo(4);
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var edge = body.GetEdge(id);
            await Assert.That((edge.StartVertex, edge.EndVertex)).IsEqualTo(((BrepVertexId?)new BrepVertexId(0), (BrepVertexId?)new BrepVertexId(0)));
            await Assert.That(edge.Interval).IsEqualTo(new ParameterInterval(0, 1));
            var uses = body.GetRadialEdgeUses(id).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            await Assert.That(uses[0].IsUpper).IsNotEqualTo(uses[1].IsUpper);
            foreach (var use in uses)
            {
                await Assert.That((use.Face.Index, use.LoopIndex)).IsEqualTo((0, 0));
                var trim = loop.GetTrim(use.TrimIndex);
                foreach (var parameter in new[] { 0d, .1875, .5, .8125, 1d })
                {
                    var uv = trim.ParameterCurve.Evaluate(parameter);
                    var lift = face.Surface.Evaluate(uv.X, uv.Y);
                    await Assert.That(lift.OffsetFrom(edge.Curve.Evaluate(parameter)).Length).IsLessThan(1e-10);
                }
            }
        }
        await Assert.That(bytes.SequenceEqual(BrepConverter.ToSolidCoreNative(record, preserveBoundaries).Encode())).IsTrue();
        return solid;
    }
}
