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
