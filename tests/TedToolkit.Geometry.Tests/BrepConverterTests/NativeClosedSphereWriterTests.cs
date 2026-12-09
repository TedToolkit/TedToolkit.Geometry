// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the pinned primitive round trip and the archived native geometry's sphere-body.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeClosedSphereWriterTests
{
    /// <summary>Writes the translated whole sphere with its authored chart and restores both polar sides.</summary>
    [Test]
    public async Task Should_round_trip_the_whole_translated_sphere_and_its_paired_meridian()
    {
        const double radius = 12;
        var frame = Frame3d.Identity.Translate(new(1, 2, 3));
        var source = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateSphere(frame, radius));

        var solid = await CheckRoundTrip(source, frame, radius, preserveBoundaries: true);

        var meridian = solid.GetProperty("edges")[0];
        await Assert.That(meridian.GetProperty("curve").GetProperty("kind").GetString()).IsEqualTo("rational_spline");
        await Assert.That(meridian.TryGetProperty("nurbs", out _)).IsFalse();
    }

    /// <summary>Rewrites the historical native sphere geometry while retaining its named circle and raw seam walks.</summary>
    [Test]
    public async Task Should_preserve_the_archived_native_sphere_circle_and_band_clocks()
    {
        var (native, _) = await SolidCoreReference.ReadRecord("native_geometry_import", "TEDTOOLKIT_NATIVE_GEOMETRY_IMPORT_REFERENCE", "sphere-body");
        var source = BrepConverter.FromSolidCoreRecord(native);

        var solid = await CheckRoundTrip(source, Frame3d.Identity, 2, preserveBoundaries: false);

        var before = native.GetProperty("faces")[0];
        var after = solid.GetProperty("faces")[0];
        foreach (var property in new[] { "domain", "surface", "loops" })
            await Assert.That(JsonElement.DeepEquals(before.GetProperty(property), after.GetProperty(property))).IsTrue();
        foreach (var knotName in new[] { "u_knots", "v_knots" })
            await Assert.That(JsonElement.DeepEquals(before.GetProperty("nurbs").GetProperty(knotName),
                after.GetProperty("nurbs").GetProperty(knotName))).IsTrue();
        var beforeEdge = native.GetProperty("edges")[0];
        var afterEdge = solid.GetProperty("edges")[0];
        foreach (var property in new[] { "curve", "interval", "nurbs", "uses", "vertices" })
            await Assert.That(JsonElement.DeepEquals(beforeEdge.GetProperty(property), afterEdge.GetProperty(property))).IsTrue();
    }

    /// <summary>Refuses an authored sphere label whose positive radius disagrees with the unchanged chart and meridian.</summary>
    [Test]
    public async Task Should_refuse_a_sphere_label_that_disagrees_with_its_held_boundary()
    {
        var source = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateSphere(Frame3d.Identity, 2));
        var face = source.Faces[0];
        var sphere = (SphereSurfaceRecord)face.SurfaceLabel!;
        var changed = source with { Faces = [face with { SurfaceLabel = sphere with { Radius = 1.5 } }] };
        changed.ValidateTopology(requireMatchingTrimParameters: true);

        await Assert.That(() => BrepConverter.ToSolidCoreNative(changed)).Throws<NotSupportedException>();
    }

    private static async Task<JsonElement> CheckRoundTrip(BrepRecord source, Frame3d frame, double radius, bool preserveBoundaries)
    {
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var original = BrepConverter.ToKernel(source, validateTopology: true);
        await Assert.That(original.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        var bytes = BrepConverter.ToSolidCoreNative(source, preserveBoundaries).Encode();
        var file = SolidCoreNativeBrepFile.Decode(bytes);
        var solid = file.Solid;
        var fields = solid.EnumerateObject().Select(property => property.Name).ToArray();
        await Assert.That(fields.SequenceEqual(fields.Order(StringComparer.Ordinal))).IsTrue();
        await Assert.That(file.Metadata.GetProperty("preserve_boundaries").GetBoolean()).IsEqualTo(preserveBoundaries);
        var face = solid.GetProperty("faces")[0];
        await Assert.That(face.GetProperty("surface").GetProperty("kind").GetString()).IsEqualTo("sphere");
        await Assert.That(face.GetProperty("nurbs").GetProperty("kind").GetString()).IsEqualTo("rational_spline");
        await Assert.That(face.GetProperty("loops")[0].GetProperty("edges").GetArrayLength()).IsEqualTo(2);
        var uses = solid.GetProperty("edges")[0].GetProperty("uses");
        await Assert.That(uses.EnumerateArray().Select(use => use.GetProperty("position").GetInt32()).SequenceEqual([0, 1])).IsTrue();
        await Assert.That(uses[0].GetProperty("upper").GetBoolean()).IsNotEqualTo(uses[1].GetProperty("upper").GetBoolean());

        var back = BrepConverter.FromSolidCoreNative(file);
        back.ValidateTopology(requireMatchingTrimParameters: true);
        var rebuilt = BrepConverter.ToKernel(back, validateTopology: true);
        var report = rebuilt.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(report.IsValid).IsTrue().Because(string.Join(" | ", report.Findings));
        await Assert.That(rebuilt.IsManifoldSolid).IsTrue();
        await Assert.That(rebuilt.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((rebuilt.Faces.Length, rebuilt.Edges.Length, rebuilt.Vertices.Length)).IsEqualTo((1, 1, 2));
        await Assert.That(rebuilt.TryCertifyOutwardPrimitive(new BrepPrimitiveTemplate.Sphere(frame, radius), out var enclosure)).IsTrue();
        await Assert.That(enclosure.Lower).IsGreaterThan(0);
        await Assert.That(rebuilt.GetSurfaceArea(1e-8)).IsEqualTo(4 * Math.PI * radius * radius).Within(1e-6);
        const double integrationTolerance = 1e-8;
        var analyticVolume = 4 * Math.PI * radius * radius * radius / 3;
        var originalVolume = original.GetVolume(integrationTolerance);
        var rebuiltVolume = rebuilt.GetVolume(integrationTolerance);
        await Assert.That(rebuiltVolume).IsEqualTo(originalVolume).Within(1e-10);
        await Assert.That(rebuiltVolume).IsEqualTo(analyticVolume).Within(analyticVolume * integrationTolerance);
        await Assert.That(back.Edges[0].CurveLabel).IsEqualTo(source.Edges[0].CurveLabel);
        await Assert.That(back.Faces[0].SurfaceLabel).IsEqualTo(source.Faces[0].SurfaceLabel);
        var surface = rebuilt.GetFace(new(0)).Surface;
        await Assert.That(surface.DomainU).IsEqualTo(original.GetFace(new(0)).Surface.DomainU);
        await Assert.That(surface.DomainV).IsEqualTo(original.GetFace(new(0)).Surface.DomainV);
        var edge = rebuilt.GetEdge(new(0));
        await Assert.That(edge.Interval).IsEqualTo(original.GetEdge(new(0)).Interval);
        var loop = rebuilt.GetLoop(rebuilt.GetFace(new(0)).Loops[0]);
        var poles = new HashSet<BrepVertexId>();
        var seamSenses = new HashSet<bool>();
        for (var i = 0; i < loop.TrimCount; i++)
        {
            var trim = loop.GetTrim(i);
            if (trim.SingularVertex is { } pole)
                poles.Add(pole);
            else
                seamSenses.Add(trim.IsReversed);
            foreach (var fraction in new[] { 0d, .23, .5, .81, 1d })
            {
                var parameter = trim.Edge.HasValue ? edge.Interval.Evaluate(fraction) : fraction;
                var uv = trim.ParameterCurve.Evaluate(parameter);
                var lift = surface.Evaluate(uv.X, uv.Y);
                var witness = trim.SingularVertex is { } vertex ? rebuilt.GetVertex(vertex).Point : edge.Curve.Evaluate(parameter);
                await Assert.That(lift.OffsetFrom(witness).Length).IsLessThan(1e-10);
            }
        }
        await Assert.That(loop.TrimCount).IsEqualTo(4);
        await Assert.That(poles.Count).IsEqualTo(2);
        await Assert.That(seamSenses.Count).IsEqualTo(2);
        await Assert.That(bytes.SequenceEqual(BrepConverter.ToSolidCoreNative(back, preserveBoundaries).Encode())).IsTrue();
        return solid;
    }
}
