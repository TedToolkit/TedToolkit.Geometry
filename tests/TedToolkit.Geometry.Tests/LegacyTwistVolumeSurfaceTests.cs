// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/twist_volume.rs and replays the pinned #2857 writer record.

using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class LegacyTwistVolumeSurfaceTests
{
    /// <summary>Preserves the chart and corner jet of a translated twist in each input space.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_preserve_the_input_space_and_corner_jet_of_an_ascii_twist(bool parameters)
    {
        var (file, version) = await ReadArchive("seed2857/2",
            "47992820F48FABC2DEDE87E05AB9FF94657C5ADE785BAE632511EA4254CBDE94");
        if (parameters)
        {
            // The archive uses model space. Change only this flag for the parameter-space control.
            var flag = file.IndexOf("0 InParamSpace:", StringComparison.Ordinal);
            file = file[..flag] + "1" + file[(flag + 1)..];
        }
        var bytes = Encoding.ASCII.GetBytes(file);
        var (surface, domain, count) = LegacySurfaceReader.Read([.. bytes, 0x7e], version, LegacyDatabaseEncoding.Ascii);
        var embedded = (SurfaceInVolume3d)surface;
        await Assert.That(count).IsEqualTo(bytes.Length);
        await Assert.That(domain).IsEqualTo(new Bounds2d(0, .38948510828642346, 1, 1.9093349257311871));
        await Assert.That(embedded.Domain).IsEqualTo(domain);
        await Assert.That(embedded.InputSpace).IsEqualTo(parameters ? VolumeInputSpace.Parameters : VolumeInputSpace.Model);

        // The first homogeneous control differences give the held base jet. The archived model-space flag
        // rotates that jet by -1.6553330643866886 times the twist rate, after inverting the placement.
        var (expectedPoint, expectedU, expectedV) = parameters
            ? (new Point3d(-2.4960434099351994, -.8268471442290646, 1.6553330643866886),
                new Vector3d(1.9708588513221135, -.11907159886071186, 0),
                new Vector3d(-.24775748640676218, 2.411922197723899, 0))
            : (new Point3d(-4.815406029241842, -2.406643810147334, 0),
                new Vector3d(-1.8542020615603172, -.6785258818906149, 0),
                new Vector3d(1.1910602157792436, -2.1119015181423073, 0));
        var (point, du, dv) = embedded.EvaluateWithDerivatives(domain.Min.X, domain.Min.Y);
        await Assert.That(point.OffsetFrom(expectedPoint).Length).IsLessThanOrEqualTo(2e-11);
        await Assert.That(du.Subtract(expectedU).Length).IsLessThanOrEqualTo(2e-11);
        await Assert.That(dv.Subtract(expectedV).Length).IsLessThanOrEqualTo(2e-11);
    }

    /// <summary>Reads the original model-space twist and its terminal affine successor.</summary>
    [Test]
    public async Task Should_preserve_the_archived_ascii_twist_and_affine_successor()
    {
        var (file, version) = await ReadTwistAffineArchive();
        var bytes = Encoding.ASCII.GetBytes(file);
        var (surface, domain, count) = LegacySurfaceReader.Read([.. bytes, 0x7e], version, LegacyDatabaseEncoding.Ascii);
        var embedded = (SurfaceInVolume3d)surface;
        await Assert.That(count).IsEqualTo(bytes.Length);
        await Assert.That(domain).IsEqualTo(new Bounds2d(-1.3911014575825869, 0, 1.5730180987436673, 1));
        await Assert.That(embedded.Domain).IsEqualTo(domain);
        await Assert.That(embedded.InputSpace).IsEqualTo(VolumeInputSpace.Model);

        // Lift the two corner control differences by the inverse placement, the twist Jacobian,
        // the original placement, then the terminal affine rows in their authored order.
        var (point, du, dv) = embedded.EvaluateWithDerivatives(domain.Min.X, domain.Min.Y);
        await Assert.That(point.OffsetFrom(new(-5.2185062449343675, 6.328540708004132, 4.986695885304818)).Length)
            .IsLessThanOrEqualTo(2e-11);
        await Assert.That(du.Subtract(new(-5.855408884903789, .7352884919650599, 9.566724879752783)).Length)
            .IsLessThanOrEqualTo(2e-11);
        await Assert.That(dv.Subtract(new(12.072497432253051, -6.94810149422603, -16.25229681544794)).Length)
            .IsLessThanOrEqualTo(2e-11);
    }

    /// <summary>Refuses an unknown successor, nested access and a truncated map.</summary>
    [Test]
    public async Task Should_refuse_unsupported_ascii_twist_successors()
    {
        var (file, version) = await ReadTwistAffineArchive();
        const string affineHeader = "Object Type 22008";
        var twist = file.IndexOf("Object Type 22011", StringComparison.Ordinal);
        var affine = file.IndexOf(affineHeader, twist, StringComparison.Ordinal);
        var unknown = file[..affine] + "Object Type 22999" + file[(affine + affineHeader.Length)..];
        var nested = "Object Type 15410\n SmSTEPSurface->baseSurface\n" + file;

        foreach (var rejected in new[] { unknown, nested })
            await Assert.That(() => LegacySurfaceReader.Read(Encoding.ASCII.GetBytes(rejected), version,
                LegacyDatabaseEncoding.Ascii)).Throws<NotSupportedException>();
        await Assert.That(() => LegacySurfaceReader.Read(Encoding.ASCII.GetBytes(file[..(affine + affineHeader.Length)]), version,
            LegacyDatabaseEncoding.Ascii)).Throws<InvalidDataException>();
    }

    private static Task<(string File, ulong Version)> ReadTwistAffineArchive() =>
        ReadArchive("seed2857/15", "F8DE9715F8877619077E187C834E75646CBC08B396416E97EE34BC093729BA36");

    private static async Task<(string File, ulong Version)> ReadArchive(string name, string checksum)
    {
        var fixture = Path.Combine(AppContext.BaseDirectory, "Reference", "legacy_affine_volume_surfaces.json");
        using var document = JsonDocument.Parse(await File.ReadAllBytesAsync(fixture));
        var row = document.RootElement.EnumerateArray().Single(item => item.GetProperty("name").GetString() == name);
        await Assert.That(row.GetProperty("upstream").GetBoolean()).IsTrue();
        await Assert.That(row.GetProperty("binary").GetBoolean()).IsFalse();
        var body = System.Convert.FromHexString(row.GetProperty("hex").GetString()!);
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(body)))
            .IsEqualTo(checksum);
        return ("Object Type 15218\n" + Encoding.ASCII.GetString(body), row.GetProperty("version").GetUInt64());
    }
}
