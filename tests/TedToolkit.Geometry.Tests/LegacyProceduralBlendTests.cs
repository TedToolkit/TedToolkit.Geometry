// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Buffers.Binary;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class LegacyProceduralBlendTests
{
    private const string Fixture = "legacy_procedural_blends";
    private const string Override = "TEDTOOLKIT_LEGACY_PROCEDURAL_BLENDS_REFERENCE";

    [Test]
    [Arguments("archived-blend-ascii", LegacyDatabaseEncoding.Ascii)]
    [Arguments("archived-blend-little", LegacyDatabaseEncoding.BinaryLittleEndian)]
    [Arguments("archived-blend-big", LegacyDatabaseEncoding.BinaryBigEndian)]
    public async Task Should_read_native_supports_seeds_and_unequal_offsets_in_all_encodings(string key, LegacyDatabaseEncoding encoding)
    {
        var (raw, observations) = await SolidCoreReference.ReadRecord(Fixture, Override, key + "-data");
        var expected = observations[key];
        var bytes = System.Convert.FromHexString(raw.GetString()!);
        var (surface, domain, consumed) = LegacySurfaceReader.Read([.. bytes, 0, 0], 42, encoding);
        await Assert.That(consumed).IsEqualTo((int)expected[0]);
        await Assert.That(domain).IsEqualTo(new Bounds2d(expected[1], expected[2], expected[3], expected[4]));
        var blend = (ProceduralBlendSurface3d)surface;
        await Assert.That(blend.ParameterMap).IsEqualTo(new ProceduralBlendParameterMap(
            new(expected[5], expected[6]), new(expected[7], expected[8]), expected[9] == 1));
        await Assert.That(blend.Definition).IsTypeOf<HighOrderRoundSurface3d>();
        await Assert.That(Math.Abs(blend.Definition.First.SignedOffset) == Math.Abs(blend.Definition.Second.SignedOffset)).IsFalse();
        var restored = (ProceduralBlendSurface3d)SurfaceConverter.ToKernel(SurfaceConverter.ToRecord(blend));
        await Assert.That(restored.FormDeviationBound).IsEqualTo(blend.FormDeviationBound);
        await Assert.That(restored.Definition.First.SignedOffset).IsEqualTo(blend.Definition.First.SignedOffset);
        await Assert.That(restored.Definition.Second.SignedOffset).IsEqualTo(blend.Definition.Second.SignedOffset);
        for (var i = 10; i < expected.Length; i += 14)
        {
            var u = expected[i];
            var v = expected[i + 1];
            var (p, du, dv) = blend.EvaluateWithDerivatives(u, v);
            var (copy, copyU, copyV) = restored.EvaluateWithDerivatives(u, v);
            await Assert.That(p.OffsetFrom(new(expected[i + 2], expected[i + 3], expected[i + 4])).Length).IsLessThan(1e-8);
            await Assert.That(du.Subtract(new(expected[i + 5], expected[i + 6], expected[i + 7])).Length).IsLessThan(1e-8);
            await Assert.That(dv.Subtract(new(expected[i + 8], expected[i + 9], expected[i + 10])).Length).IsLessThan(1e-8);
            await Assert.That(blend.NurbsForm.Evaluate(u, v)
                .OffsetFrom(new(expected[i + 11], expected[i + 12], expected[i + 13])).Length).IsLessThan(1e-10);
            await Assert.That(copy.OffsetFrom(p).Length).IsLessThan(1e-10);
            await Assert.That(copyU.Subtract(du).Length).IsLessThan(1e-10);
            await Assert.That(copyV.Subtract(dv).Length).IsLessThan(1e-10);
        }
    }

    /// <summary>Writes the archived plane-cylinder definition without changing its spline clocks or native samples.</summary>
    [Test]
    [Arguments("archived-blend-ascii", LegacyDatabaseEncoding.Ascii)]
    [Arguments("archived-blend-little", LegacyDatabaseEncoding.BinaryLittleEndian)]
    [Arguments("archived-blend-big", LegacyDatabaseEncoding.BinaryBigEndian)]
    public async Task Should_write_the_archived_second_order_plane_cylinder_blend(string key, LegacyDatabaseEncoding encoding)
    {
        var (raw, observations) = await SolidCoreReference.ReadRecord(Fixture, Override, key + "-data");
        var native = System.Convert.FromHexString(raw.GetString()!);
        var (archived, domain, _) = LegacySurfaceReader.Read(native, 42, encoding);
        var source = (ProceduralBlendSurface3d)archived;
        var bytes = LegacySurfaceWriter.Write(source, 42, encoding);
        if (encoding != LegacyDatabaseEncoding.Ascii)
        {
            const int definitionBytes = 2 * sizeof(long) + 2 * sizeof(int) + 10 * sizeof(double);
            await Assert.That(bytes.AsSpan(0, definitionBytes).SequenceEqual(native.AsSpan(0, definitionBytes))).IsTrue();
            const int planeCacheFlags = definitionBytes + sizeof(long) + 15 * sizeof(double) + 2 * sizeof(long) + 3 * sizeof(short);
            await Assert.That(bytes.AsSpan(planeCacheFlags, 2 * sizeof(long))
                .SequenceEqual(native.AsSpan(planeCacheFlags, 2 * sizeof(long)))).IsTrue();
            // The archived plane's four controls and eight knots precede the cylinder's type header.
            const int cylinderType = planeCacheFlags + 2 * sizeof(long) + (4 * 3 + 8) * sizeof(double);
            await Assert.That(bytes.AsSpan(cylinderType, sizeof(long)).SequenceEqual(native.AsSpan(cylinderType, sizeof(long)))).IsTrue();
            const int planarGenerator = cylinderType + sizeof(long) + 2 * sizeof(double) + 2 * sizeof(int);
            await Assert.That(BinaryPrimitives.ReadInt32LittleEndian(native.AsSpan(planarGenerator, sizeof(int)))).IsEqualTo(1);
            await Assert.That(bytes.AsSpan(planarGenerator, sizeof(int)).SequenceEqual(native.AsSpan(planarGenerator, sizeof(int)))).IsTrue();
        }

        var (surface, restoredDomain, consumed) = LegacySurfaceReader.Read([.. bytes, 0x7e], 42, encoding);
        var restored = (ProceduralBlendSurface3d)surface;
        var definition = (HighOrderRoundSurface3d)source.Definition;
        var reopened = (HighOrderRoundSurface3d)restored.Definition;
        await Assert.That(consumed).IsEqualTo(bytes.Length);
        await Assert.That(restoredDomain).IsEqualTo(domain);
        await Assert.That(reopened.Order).IsEqualTo(definition.Order);
        await Assert.That(reopened.Thumbweight).IsEqualTo(definition.Thumbweight);
        await Assert.That(reopened.First.SignedOffset).IsEqualTo(definition.First.SignedOffset);
        await Assert.That(reopened.Second.SignedOffset).IsEqualTo(definition.Second.SignedOffset);
        await Assert.That(restored.ParameterMap).IsEqualTo(source.ParameterMap);
        await Assert.That(restored.FormDeviationBound).IsEqualTo(source.FormDeviationBound);
        await Assert.That(restored.NurbsForm.KnotsU.SequenceEqual(source.NurbsForm.KnotsU)).IsTrue();
        await Assert.That(restored.NurbsForm.KnotsV.SequenceEqual(source.NurbsForm.KnotsV)).IsTrue();
        await Assert.That(((BSplineCurve)reopened.Leader).Knots.SequenceEqual(((BSplineCurve)definition.Leader).Knots)).IsTrue();
        await Assert.That(((BSplineCurve2d)reopened.FirstSeed).Knots.SequenceEqual(((BSplineCurve2d)definition.FirstSeed).Knots)).IsTrue();
        await Assert.That(((BSplineCurve2d)reopened.SecondSeed).Knots.SequenceEqual(((BSplineCurve2d)definition.SecondSeed).Knots)).IsTrue();

        var expected = observations[key];
        for (var i = 10; i < expected.Length; i += 14)
        {
            var u = expected[i];
            var v = expected[i + 1];
            var (p, du, dv) = restored.EvaluateWithDerivatives(u, v);
            await Assert.That(p.OffsetFrom(new(expected[i + 2], expected[i + 3], expected[i + 4])).Length).IsLessThan(1e-8);
            await Assert.That(du.Subtract(new(expected[i + 5], expected[i + 6], expected[i + 7])).Length).IsLessThan(1e-8);
            await Assert.That(dv.Subtract(new(expected[i + 8], expected[i + 9], expected[i + 10])).Length).IsLessThan(1e-8);
            await Assert.That(restored.NurbsForm.Evaluate(u, v)
                .OffsetFrom(new(expected[i + 11], expected[i + 12], expected[i + 13])).Length).IsLessThan(1e-10);
        }
    }

    /// <summary>Refuses a blend that no longer carries the archived support wrappers.</summary>
    [Test]
    public async Task Should_refuse_a_reconstructed_definition_without_the_stored_support_charts()
    {
        var (raw, _) = await SolidCoreReference.ReadRecord(Fixture, Override, "archived-blend-little-data");
        const LegacyDatabaseEncoding encoding = LegacyDatabaseEncoding.BinaryLittleEndian;
        var (archived, _, _) = LegacySurfaceReader.Read(System.Convert.FromHexString(raw.GetString()!), 42, encoding);
        var blend = (ProceduralBlendSurface3d)archived;
        var reconstructed = new ProceduralBlendSurface3d(blend.Definition, blend.NurbsForm, blend.FormDeviationBound, blend.ParameterMap);
        await Assert.That(() => LegacySurfaceWriter.Write(reconstructed, 42, encoding)).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_reject_truncation_and_a_singular_chart_map()
    {
        var (raw, _) = await SolidCoreReference.ReadRecord(Fixture, Override, "archived-blend-little-data");
        var bytes = System.Convert.FromHexString(raw.GetString()!);
        const LegacyDatabaseEncoding encoding = LegacyDatabaseEncoding.BinaryLittleEndian;
        var truncated = bytes[..^1];
        await Assert.That(() => LegacySurfaceReader.Read(truncated, 42, encoding)).Throws<InvalidDataException>();
        const int flagOffset = 2 * sizeof(long) + 2 * sizeof(int);
        const int leaderScale = flagOffset + 7 * sizeof(double);
        BinaryPrimitives.WriteInt64LittleEndian(bytes.AsSpan(leaderScale), 0);
        await Assert.That(() => LegacySurfaceReader.Read(bytes, 42, encoding)).Throws<InvalidDataException>();
    }

    [Test]
    [Arguments("body")]
    [Arguments("kept")]
    public async Task Should_restore_the_pinned_join_operand_as_a_manifold_body(string name)
    {
        var observations = await SolidCoreReference.ReadObservations(Fixture, Override);
        var expected = observations["archived-" + name];
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", $"curved_strip_join_{name}.smb"));
        var body = LegacyBrepFileReader.Read(bytes, LegacyDatabaseEncoding.BinaryLittleEndian);
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That(body.Faces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)expected[2]);
        await Assert.That(body.IsManifoldSolid).IsEqualTo(expected[3] == 1);
        await Assert.That(body.Faces.ToArray().Count(face => face.ProceduralBlend is not null)).IsEqualTo((int)expected[4]);
    }
}
