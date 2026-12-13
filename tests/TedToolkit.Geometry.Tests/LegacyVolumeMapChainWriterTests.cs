// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Globalization;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class LegacyVolumeMapChainWriterTests
{
    private const string Wrapper = "Object Type 15218\n SrfInVolume->BaseSurface \n";
    private const string MapLabel = " SrfInVolume->Volume \n";

    /// <summary>Writes the archived ASCII map roles and payloads and preserves the embedded chart and derivatives.</summary>
    [Test]
    [Arguments(0, "EF1D44A59EF77A5B809AD3CA98C185070453F4299AB97EC0716E08A4D47C1F25")]
    [Arguments(15, "F8DE9715F8877619077E187C834E75646CBC08B396416E97EE34BC093729BA36")]
    [Arguments(23, "5771E33D0A283996EA4F9282ADD8656CD0A92827AC04A67520FD0C46AC122690")]
    public async Task Should_round_trip_the_archived_ascii_oriented_map_chain(int id, string digest)
    {
        var (source, version) = await ReadRecord(id, digest);
        var (read, originalDomain, originalCount) = LegacySurfaceReader.Read(source, version, LegacyDatabaseEncoding.Ascii);
        var original = (SurfaceInVolume3d)read;
        await Assert.That(originalCount).IsEqualTo(source.Length);

        var written = LegacySurfaceWriter.Write(original, version, LegacyDatabaseEncoding.Ascii);
        var text = Encoding.ASCII.GetString(written);
        var basisType = id == 23 ? "Object Type 15011\n" : "Object Type 15002\n";
        await Assert.That(text.StartsWith(Wrapper + basisType, StringComparison.Ordinal)).IsTrue();
        await Assert.That(NormalizeMapRows(text).SequenceEqual(NormalizeMapRows(Encoding.ASCII.GetString(source)))).IsTrue();

        var (reopened, domain, consumed) = LegacySurfaceReader.Read([.. written, 0x7e], version, LegacyDatabaseEncoding.Ascii);
        var embedded = (SurfaceInVolume3d)reopened;
        await Assert.That(consumed).IsEqualTo(written.Length);
        await Assert.That(domain).IsEqualTo(originalDomain);
        await Assert.That(embedded.InputSpace).IsEqualTo(id == 0 ? VolumeInputSpace.Parameters : VolumeInputSpace.Model);
        await Assert.That(embedded.Source.GetType()).IsEqualTo(original.Source.GetType());
        if (id == 23)
        {
            var hadPlane = LegacySurfaceReader.TryGetStoredVolumePlane(original, out var oldPlane);
            var hasPlane = LegacySurfaceReader.TryGetStoredVolumePlane(embedded, out var plane);
            await Assert.That(hadPlane && hasPlane && plane!.StoredSpline is BSplineSurface).IsTrue();
            await Assert.That(domain).IsEqualTo(new Bounds2d(-1234567, -1234567, 1234567, 1234567));
            await CheckSpline((BSplineSurface)oldPlane!.StoredSpline, (BSplineSurface)plane!.StoredSpline);
        }
        else
            await CheckSpline((BSplineSurface)original.Source, (BSplineSurface)embedded.Source);

        Point2d[] samples = id == 23
            ? [new(.25, -.75), new(-.5, .3)]
            : [domain.Min, domain.Midpoint];
        foreach (var uv in samples)
        {
            var expected = new Vector3d[5];
            var actual = new Vector3d[5];
            var point = original.EvaluateDerivatives(uv.X, uv.Y, 2, expected);
            var mapped = embedded.EvaluateDerivatives(uv.X, uv.Y, 2, actual);
            await Assert.That(mapped.OffsetFrom(point).Length).IsLessThanOrEqualTo(2e-9);
            for (var index = 0; index < expected.Length; index++)
                await Assert.That(actual[index].Subtract(expected[index]).Length).IsLessThanOrEqualTo(2e-9);
        }
    }

    /// <summary>Writes managed maps with their placements in both root input spaces.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_round_trip_an_authored_ascii_composition(bool parameters)
    {
        var (source, version) = await ReadRecord(0, "EF1D44A59EF77A5B809AD3CA98C185070453F4299AB97EC0716E08A4D47C1F25");
        var held = (SurfaceInVolume3d)LegacySurfaceReader.Read(source, version, LegacyDatabaseEncoding.Ascii).Surface;
        await Assert.That(Frame3d.TryCreate(new(.25, .5, -.125), new(0, 1, 0), new(-1, 0, 0), out var placement)).IsTrue();
        var first = new TwistVolume(placement, 2.25);
        var second = new AffineVolume(new Transform3d(default, new(2, 0, 0), new(0, .5, 0), new(0, 0, 1)), placement);
        var original = new SurfaceInVolume3d(held.Source, held.Domain, first.Then(second),
            parameters ? VolumeInputSpace.Parameters : VolumeInputSpace.Model);
        var bytes = LegacySurfaceWriter.Write(original, version, LegacyDatabaseEncoding.Ascii);
        var (surface, chart, read) = LegacySurfaceReader.Read(bytes, version, LegacyDatabaseEncoding.Ascii);
        var restored = (SurfaceInVolume3d)surface;
        await Assert.That(chart).IsEqualTo(held.Domain);
        await Assert.That(read).IsEqualTo(bytes.Length);
        await Assert.That(restored.InputSpace).IsEqualTo(original.InputSpace);
        var stages = restored.Volume.StoredStages.ToArray();
        await Assert.That(stages.Length).IsEqualTo(2);
        await Assert.That(stages[0].Map is TwistVolume && stages[1].Map is AffineVolume).IsTrue();
        await Assert.That(stages.All(stage => stage.Orientation == Transform3d.FromFrame(placement))).IsTrue();
        var uv = chart.Midpoint;
        var expected = original.EvaluateWithDerivatives(uv.X, uv.Y);
        var actual = restored.EvaluateWithDerivatives(uv.X, uv.Y);
        await Assert.That(actual.Point.OffsetFrom(expected.Point).Length).IsLessThanOrEqualTo(2e-10);
        await Assert.That(actual.DerivativeU.Subtract(expected.DerivativeU).Length).IsLessThanOrEqualTo(2e-10);
        await Assert.That(actual.DerivativeV.Subtract(expected.DerivativeV).Length).IsLessThanOrEqualTo(2e-10);
    }

    private static async Task CheckSpline(BSplineSurface expected, BSplineSurface actual)
    {
        await Assert.That((actual.DegreeU, actual.DegreeV)).IsEqualTo((expected.DegreeU, expected.DegreeV));
        await Assert.That(actual.KnotsU.SequenceEqual(expected.KnotsU)).IsTrue();
        await Assert.That(actual.KnotsV.SequenceEqual(expected.KnotsV)).IsTrue();
        await Assert.That(actual.ControlPoints.SequenceEqual(expected.ControlPoints)).IsTrue();
        await Assert.That(actual.Weights.SequenceEqual(expected.Weights)).IsTrue();
    }

    private static IEnumerable<string> NormalizeMapRows(string text)
    {
        var offset = text.IndexOf(MapLabel, StringComparison.Ordinal);
        if (offset < 0)
            throw new InvalidDataException("A standalone ASCII volume has no map label.");
        foreach (var written in text[(offset + MapLabel.Length)..].Split('\n', StringSplitOptions.RemoveEmptyEntries))
        {
            var row = written.Trim();
            if (row.StartsWith("Object Type ", StringComparison.Ordinal) || row.Contains(" with NextMap, ", StringComparison.Ordinal) ||
                row.Contains(" with OrientMap, ", StringComparison.Ordinal))
            {
                yield return row;
                continue;
            }
            var separator = row.IndexOf(" Transform ", StringComparison.Ordinal);
            if (separator < 0)
                separator = row.IndexOfAny(['B', 'T', 'U']);
            if (separator <= 0)
                throw new InvalidDataException("An ASCII volume payload row has no native label.");
            // Compare parsed coefficients, allowing a different exponent spelling and either spelling of zero.
            var numbers = row[..separator].Split(' ', StringSplitOptions.RemoveEmptyEntries)
                .Select(token => double.Parse(token, CultureInfo.InvariantCulture))
                .Select(value => (value == 0 ? 0 : value).ToString("R", CultureInfo.InvariantCulture));
            yield return string.Join(' ', numbers) + " " + row[separator..].Trim();
        }
    }

    private static async Task<(byte[] Source, ulong Version)> ReadRecord(int id, string digest)
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "legacy_affine_volume_surfaces.json");
        using var archive = JsonDocument.Parse(await File.ReadAllBytesAsync(path));
        var row = archive.RootElement.EnumerateArray().Single(item => item.GetProperty("name").GetString() == $"seed2857/{id}");
        var bytes = System.Convert.FromHexString(row.GetProperty("hex").GetString()!);
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes))).IsEqualTo(digest);
        return ([.. "Object Type 15218\n"u8, .. bytes], row.GetProperty("version").GetUInt64());
    }
}
