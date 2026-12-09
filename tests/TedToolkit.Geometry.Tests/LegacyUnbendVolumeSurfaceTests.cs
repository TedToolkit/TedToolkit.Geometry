// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/unbend_volume.rs and replays the pinned #2857 writer record.

using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class LegacyUnbendVolumeSurfaceTests
{
    /// <summary>Preserves the original chart and signed unbend jets at both corners.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_preserve_the_signed_corner_jets_of_an_ascii_unbend(bool parameters)
    {
        var (file, version) = await ReadArchive();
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
        await Assert.That(domain).IsEqualTo(new Bounds2d(-1.9306094540775653, 0, -.39911974414260798, 1));
        await Assert.That(embedded.Domain).IsEqualTo(domain);
        await Assert.That(embedded.InputSpace).IsEqualTo(parameters ? VolumeInputSpace.Parameters : VolumeInputSpace.Model);

        // The held homogeneous endpoint controls give the boundary jets. In the model row the inverse placement
        // puts the first point below the positive X ray and the last point above the negative X ray.
        var (firstPoint, firstU, firstV, lastPoint, lastU, lastV) = parameters
            ? (new Point3d(3.1111584470534432, -1.6753109147228233, -.39481699191222397),
                new Vector3d(-21.363265730192065, -9.517091232965223, -4.621479863497719),
                new Vector3d(0, -.30765133152197555, .6335515628151815),
                new Point3d(1.913560986145152, -4.10788250075068, 1.5386774930216829),
                new Vector3d(6.647275263344777, -.9712426409653747, 1.18566724907892),
                new Vector3d(.8960152270758589, -.5805794065212952, -.9099597992508419))
            : (new Point3d(3.028449667058164, -.0829621730828598, .1039911909532577),
                new Vector3d(-10.178794821950863, 6.6245706521998375, 15.739158876562387),
                new Vector3d(.13960720893456313, 1.6606508344251094, .053030343369419364),
                new Point3d(3.053474652015794, -4.403779028052286, 2.1595797974920035),
                new Vector3d(-2.4100188285014834, -5.978022874594156, -1.4985821890500328),
                new Vector3d(1.7442936996869374, -.11302072800696328, .2677635844690529));
        await CheckJet(embedded.EvaluateWithDerivatives(domain.Min.X, domain.Min.Y), firstPoint, firstU, firstV);
        await CheckJet(embedded.EvaluateWithDerivatives(domain.Max.X, domain.Max.Y), lastPoint, lastU, lastV);
    }

    /// <summary>Refuses an unbend chain embedded under a STEP wrapper.</summary>
    [Test]
    public async Task Should_refuse_a_nested_ascii_unbend_with_a_next_map()
    {
        var (file, version) = await ReadArchive();
        var next = file.IndexOf("0 : 1 = with NextMap", StringComparison.Ordinal);
        var orient = file.IndexOf("1 : 1 = with OrientMap", StringComparison.Ordinal);
        var affine = file.IndexOf("Object Type 22008", orient, StringComparison.Ordinal);
        var chained = "Object Type 15410\n SmSTEPSurface->baseSurface\n" + file[..next] + "1" +
            file[(next + 1)..orient] + file[affine..] +
            "0 : 1 = with OrientMap, 0 = without \n";
        await Assert.That(() => LegacySurfaceReader.Read(Encoding.ASCII.GetBytes(chained), version,
            LegacyDatabaseEncoding.Ascii)).Throws<NotSupportedException>();
    }

    private static async Task CheckJet((Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) jet,
        Point3d expectedPoint, Vector3d expectedU, Vector3d expectedV)
    {
        await Assert.That(jet.Point.OffsetFrom(expectedPoint).Length).IsLessThanOrEqualTo(2e-11);
        await Assert.That(jet.DerivativeU.Subtract(expectedU).Length).IsLessThanOrEqualTo(2e-11);
        await Assert.That(jet.DerivativeV.Subtract(expectedV).Length).IsLessThanOrEqualTo(2e-11);
    }

    private static async Task<(string File, ulong Version)> ReadArchive()
    {
        var fixture = Path.Combine(AppContext.BaseDirectory, "Reference", "legacy_affine_volume_surfaces.json");
        using var document = JsonDocument.Parse(await File.ReadAllBytesAsync(fixture));
        var row = document.RootElement.EnumerateArray().Single(item => item.GetProperty("name").GetString() == "seed2857/12");
        await Assert.That(row.GetProperty("upstream").GetBoolean()).IsTrue();
        await Assert.That(row.GetProperty("binary").GetBoolean()).IsFalse();
        var body = System.Convert.FromHexString(row.GetProperty("hex").GetString()!);
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(body)))
            .IsEqualTo("1A44A2D031FE45E2171034B73BFB6D207658C21E38A1F0608CF152CBD9DF6E4B");
        return ("Object Type 15218\n" + Encoding.ASCII.GetString(body), row.GetProperty("version").GetUInt64());
    }
}
