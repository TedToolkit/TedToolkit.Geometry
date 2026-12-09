// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class LegacyVolumeMapChainTests
{
    private const string Header = "Object Type 15218\n";
    private const string NoNextMap = "0 : 1 = with NextMap, 0 = without \n";
    private const string HasNextMap = "1 : 1 = with NextMap, 0 = without \n";
    private const string NoOrientation = "0 : 1 = with OrientMap, 0 = without \n";
    private const string HasOrientation = "1 : 1 = with OrientMap, 0 = without \n";
    private const string UnitShift = "Object Type 22008\n1 0 0 0\n0 1 0 0\n0 0 1 0\n1 0 0 1\n";
    private const string Orientation = "Object Type 22008\n1 0 0 0\n0 1 0 0\n0 0 1 0\n2 0 0 1\n" +
        NoNextMap + NoOrientation;

    /// <summary>Consumes each original ASCII surface, preserving the authored input space and the chain's first jet.</summary>
    [Test]
    public async Task Should_read_the_archived_ascii_deformation_chains()
    {
        using var archive = await ReadArchive();
        await Assert.That(archive.RootElement.GetArrayLength()).IsEqualTo(24);
        foreach (var row in archive.RootElement.EnumerateArray())
        {
            await Assert.That(row.GetProperty("upstream").GetBoolean()).IsTrue();
            await Assert.That(row.GetProperty("binary").GetBoolean()).IsFalse();
            var name = row.GetProperty("name").GetString();
            var version = row.GetProperty("version").GetUInt64();
            var source = ReadRecord(row);
            if (name == "seed2857/20")
            {
                // Its first Bend has zero neutral radius, so its angular argument is undefined.
                await Assert.That(() => LegacySurfaceReader.Read(source, version, LegacyDatabaseEncoding.Ascii))
                    .Throws<InvalidDataException>();
                continue;
            }

            var (surface, domain, read) = LegacySurfaceReader.Read([.. source, 0x7e], version, LegacyDatabaseEncoding.Ascii);
            var embedded = (SurfaceInVolume3d)surface;
            await Assert.That(read).IsEqualTo(source.Length);
            await Assert.That(embedded.Domain).IsEqualTo(domain);
            var expectedInputSpace = Encoding.ASCII.GetString(source).Contains("\n1 InParamSpace:", StringComparison.Ordinal)
                ? VolumeInputSpace.Parameters : VolumeInputSpace.Model;
            await Assert.That(embedded.InputSpace).IsEqualTo(expectedInputSpace);
            var sample = name == "seed2857/23" ? new Point2d(.25, -.75) : domain.Min;
            var (point, du, dv) = surface.EvaluateWithDerivatives(sample.X, sample.Y);
            await Assert.That(point.IsFinite && du.IsFinite && dv.IsFinite).IsTrue();
            await CheckReferenceJet(name, point, du, dv);
            if (name == "seed2857/23")
            {
                await Assert.That(embedded.Source is PlanarSurface3d).IsTrue();
                await Assert.That(domain).IsEqualTo(new Bounds2d(-1234567, -1234567, 1234567, 1234567));
            }
        }
    }

    /// <summary>Counts native map records and orientation records at their serialized depths.</summary>
    [Test]
    [Arguments(12, true, true)]
    [Arguments(30, true, true)]
    [Arguments(31, false, true)]
    [Arguments(31, true, false)]
    [Arguments(32, false, false)]
    public async Task Should_enforce_the_stored_map_nesting_limit(int count, bool oriented, bool accepted)
    {
        using var archive = await ReadArchive();
        var row = archive.RootElement.EnumerateArray().First(record => record.GetProperty("name").GetString() == "seed2857/18");
        var version = row.GetProperty("version").GetUInt64();
        var record = Encoding.ASCII.GetString(ReadRecord(row));
        var start = record.IndexOf("Object Type 22008", StringComparison.Ordinal);
        var orientation = oriented ? HasOrientation + Orientation : NoOrientation;
        var input = Encoding.ASCII.GetBytes(record[..start] + string.Concat(Enumerable.Repeat(UnitShift + HasNextMap, count - 1)) +
            UnitShift + NoNextMap + string.Concat(Enumerable.Repeat(orientation, count)));

        if (!accepted)
        {
            await Assert.That(() => LegacySurfaceReader.Read(input, version, LegacyDatabaseEncoding.Ascii))
                .Throws<InvalidDataException>();
            return;
        }

        var (surface, domain, read) = LegacySurfaceReader.Read(input, version, LegacyDatabaseEncoding.Ascii);
        var embedded = (SurfaceInVolume3d)surface;
        var original = embedded.Source.Evaluate(domain.Min.X, domain.Min.Y);
        var mapped = surface.Evaluate(domain.Min.X, domain.Min.Y);
        await Assert.That(read).IsEqualTo(input.Length);
        await Assert.That(mapped.OffsetFrom(original).Subtract(new Vector3d(count, 0, 0)).Length).IsLessThanOrEqualTo(2e-12);

        var identity = new AffineVolume(Transform3d.Identity);
        var appended = embedded.Volume.Then(identity);
        await Assert.That(appended.Map(original).OffsetFrom(mapped).Length).IsLessThanOrEqualTo(2e-12);
    }

    private static async Task CheckReferenceJet(string? name, Point3d point, Vector3d du, Vector3d dv)
    {
        // These jets use the archived homogeneous corner differences or analytic plane tangents, then the native
        // Jacobians in authored map order. Cases cover the root's two input spaces and three types of nonlinear successor.
        (Point3d Point, Vector3d Du, Vector3d Dv)? reference = name switch
        {
            "seed2857/0" => (new(3.0047881662348557, -10.881158488105468, -5.2873779119588145),
                new(4.002308807990592, 4.296186409410713, -.4210492222264919),
                new(17.44479564140456, 13.70937455999501, -2.272557893725528)),
            "seed2857/1" => (new(-2.3832999075028365, .3180185696900324, -.035378977113422305),
                new(-.5613059272149383, .3962567213406853, -.13418273316834936), default),
            "seed2857/6" => (new(1.3911826960706175, -1.1179191145047822, .7704702912481123),
                new(2.933145936319342, 1.4913628638717376, -2.4333887607444242), default),
            "seed2857/8" => (new(-17.868770193059795, 9.196448828758164, -13.026023211003768),
                new(7.7120657434729205, -4.779369939849852, 8.961666373682043),
                new(139.18272493851686, -212.45351069280085, 325.59012348827844)),
            "seed2857/17" => (new(5.512517529491368, -2.174685191305443, -6.741197745783868),
                new(142.47064990480192, 725.5451747268983, 131.69857689409406),
                new(198.19676223041017, 789.8555636344653, 163.592397369886)),
            "seed2857/21" => (new(6.234990427924734, .4006280799501405, -1.730264887553805),
                new(-46.66843861648082, -38.119025846005854, -.24034279564268973),
                new(47.93516491113522, 37.12996018914957, -.017334414152140987)),
            "seed2857/23" => (new(11.040362995515359, -.2791703533440768, 5.086982165982004),
                new(-.9754127963396413, 1.2446403967501938, -1.5316341921970094),
                new(-.7596186718399403, 3.7494262549733284, -.9338883115322806)),
            _ => null,
        };
        if (reference is not { } jet)
            return;
        await Assert.That(point.OffsetFrom(jet.Point).Length).IsLessThanOrEqualTo(2e-9);
        await Assert.That(du.Subtract(jet.Du).Length).IsLessThanOrEqualTo(2e-9);
        await Assert.That(dv.Subtract(jet.Dv).Length).IsLessThanOrEqualTo(2e-9);
    }

    private static async Task<JsonDocument> ReadArchive()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "legacy_affine_volume_surfaces.json");
        var input = await File.ReadAllBytesAsync(path);
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(input)))
            .IsEqualTo("0AF026817605E0DE0FD1839EE34EAA08A64094F40D0F610CDF8817FCF69C53DD");
        return JsonDocument.Parse(input);
    }

    private static byte[] ReadRecord(JsonElement row) =>
        [.. Encoding.ASCII.GetBytes(Header), .. System.Convert.FromHexString(row.GetProperty("hex").GetString()!)];
}
