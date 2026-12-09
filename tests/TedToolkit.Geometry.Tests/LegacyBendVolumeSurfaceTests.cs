using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class LegacyBendVolumeSurfaceTests
{
    /// <summary>Reads the pinned #2857 bend surface in both input spaces and preserves the nonlinear corner jet.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_read_an_ascii_spline_in_an_archived_bend_volume(bool parameters)
    {
        var (name, checksum, chart, expectedPoint, expectedU, expectedV) = parameters
            ? ("seed2857/3", "970AEC5FFD022E3A636B89B2F4FFBE105128D9F1E81F99A3D05A7FB0CE650F56",
                new Bounds2d(-1.543756175683896, -.20573808453639408, .43989984607765686, 1.004733737562407),
                new Point3d(.11599375530791267, 2.9244876951024263, -.2127348769092725),
                new Vector3d(-1.4862908543157143, 0, 3.358239334684961), new Vector3d(0, 5.121869266294906, 0))
            : ("seed2857/4", "D0657375D5EF1813131CA05A81F3F91956EAFE63106E1BB94F65FD768AF38DBB",
                new Bounds2d(-1.0712762068980894, 0, 1.8548467542799858, 1),
                new Point3d(-1.1348803304003778, .11883948360698504, 0),
                new Vector3d(-.3222799321641996, 1.589880449353943, 3.912083169366448),
                new Vector3d(-5.09105607959343, 1.102138184387885, 0));
        var (version, bytes) = await ReadArchive(name, checksum);

        // Use the stored first control differences and the bend Jacobian, in the input space named by the record.
        var (surface, held, count) = LegacySurfaceReader.Read([.. bytes, 0x7E], version, LegacyDatabaseEncoding.Ascii);
        var embedded = (SurfaceInVolume3d)surface;
        await Assert.That(embedded.InputSpace).IsEqualTo(parameters ? VolumeInputSpace.Parameters : VolumeInputSpace.Model);
        await Assert.That(embedded.Domain).IsEqualTo(chart);
        await Assert.That(held).IsEqualTo(chart);
        await Assert.That(count).IsEqualTo(bytes.Length);
        var (point, du, dv) = embedded.EvaluateWithDerivatives(chart.Min.X, chart.Min.Y);
        await Assert.That(point.OffsetFrom(expectedPoint).Length).IsLessThanOrEqualTo(2e-11);
        await Assert.That(du.Subtract(expectedU).Length).IsLessThanOrEqualTo(2e-11);
        await Assert.That(dv.Subtract(expectedV).Length).IsLessThanOrEqualTo(2e-11);
        if (parameters)
        {
            await Assert.That(embedded.Volume.ContainsParameters(new(.12, 0, 0))).IsFalse();
            await Assert.That(embedded.Volume.ContainsParameters(new(.25, 0, 0))).IsTrue();
        }

        var text = Encoding.ASCII.GetString(bytes);
        var next = text.IndexOf("0 : 1 = with NextMap", StringComparison.Ordinal);
        var chained = Encoding.ASCII.GetBytes(text[..next] + "1" + text[(next + 1)..]);
        await Assert.That(() => LegacySurfaceReader.Read(chained, version, LegacyDatabaseEncoding.Ascii))
            .Throws<NotSupportedException>();
    }

    /// <summary>Applies the archived oriented affine NextMap to the bend's model-space output.</summary>
    [Test]
    public async Task Should_read_the_archived_ascii_bend_with_one_affine_next_map()
    {
        var (version, bytes) = await ReadArchive("seed2857/19",
            "D6608F0107D687A228054FA7074BC4E14E4D407AFBFD45589A11356386AE0539");
        var (surface, domain, count) = LegacySurfaceReader.Read([.. bytes, 0x7e], version, LegacyDatabaseEncoding.Ascii);
        var embedded = (SurfaceInVolume3d)surface;
        await Assert.That(embedded.InputSpace).IsEqualTo(VolumeInputSpace.Model);
        await Assert.That(domain).IsEqualTo(new Bounds2d(0, 0, 1, 1));
        await Assert.That(embedded.Domain).IsEqualTo(domain);
        await Assert.That(count).IsEqualTo(bytes.Length);

        // Both authored orientations are applied in model space. The first rational control maps
        // to a negative local bend radius, which the native point and its Jacobian retain.
        var (point, du, dv) = surface.EvaluateWithDerivatives(domain.Min.X, domain.Min.Y);
        await Assert.That(point.OffsetFrom(new(27.623656564941953, 33.80359509892448, 37.71423952355024)).Length)
            .IsLessThanOrEqualTo(2e-10);
        await Assert.That(du.Subtract(new(-80.81382805437325, -54.96655631581144, -77.26356628639418)).Length)
            .IsLessThanOrEqualTo(2e-10);
        await Assert.That(dv.Subtract(new(-29.31478242739406, -21.45098064444109, -29.89051930446717)).Length)
            .IsLessThanOrEqualTo(2e-10);

        var text = Encoding.ASCII.GetString(bytes);
        var next = text.IndexOf("1 : 1 = with NextMap", StringComparison.Ordinal);
        var nextType = text.IndexOf("Object Type 22008", next, StringComparison.Ordinal);
        var truncated = Encoding.ASCII.GetBytes(text[..nextType]);
        await Assert.That(() => LegacySurfaceReader.Read(truncated, version, LegacyDatabaseEncoding.Ascii))
            .Throws<InvalidDataException>();

        var childNext = text.IndexOf("0 : 1 = with NextMap", nextType, StringComparison.Ordinal);
        var childOrientation = text.IndexOf("1 : 1 = with OrientMap", childNext, StringComparison.Ordinal);
        var simpleAffine = text[nextType..childNext] + "0 : 1 = with NextMap, 0 = without \n0 : 1 = with OrientMap, 0 = without \n";
        var third = Encoding.ASCII.GetBytes(text[..childNext] + "1" + text[(childNext + 1)..childOrientation] +
            simpleAffine + text[childOrientation..]);
        await Assert.That(() => LegacySurfaceReader.Read(third, version, LegacyDatabaseEncoding.Ascii))
            .Throws<NotSupportedException>();

        byte[] nested = [.. "Object Type 15410\n SmSTEPSurface->baseSurface\n"u8, .. bytes];
        await Assert.That(() => LegacySurfaceReader.Read(nested, version, LegacyDatabaseEncoding.Ascii))
            .Throws<NotSupportedException>();
    }

    /// <summary>Preserves the oriented Bend, Bend and Twist stages of the archived three-map ASCII surface.</summary>
    [Test]
    public async Task Should_read_the_archived_ascii_bend_bend_twist_surface()
    {
        var (version, bytes) = await ReadArchive("seed2857/10",
            "76EFF54540162C55C95216357F16AC386B6E1EA0F8ABD7266D827833D0ED01BB");
        var (surface, domain, count) = LegacySurfaceReader.Read([.. bytes, 0x7e], version, LegacyDatabaseEncoding.Ascii);
        var embedded = (SurfaceInVolume3d)surface;
        await Assert.That(embedded.InputSpace).IsEqualTo(VolumeInputSpace.Parameters);
        await Assert.That(domain).IsEqualTo(new Bounds2d(-.16348719288176294, -1.5325250563905159,
            .74919081725960979, -.66975203617435652));
        await Assert.That(embedded.Domain).IsEqualTo(domain);
        await Assert.That(count).IsEqualTo(bytes.Length);

        // Apply the first spline control differences through the three analytic Jacobians.
        // The root accepts parameters and the two successors receive each preceding model-space point.
        var (point, du, dv) = surface.EvaluateWithDerivatives(domain.Min.X, domain.Min.Y);
        await Assert.That(point.OffsetFrom(new(-.5363409298670403, .13289526463398393, -5.597186304160301)).Length)
            .IsLessThanOrEqualTo(2e-11);
        await Assert.That(du.Subtract(new(-2.1841997465173657, -9.398864967584071, 10.660622388693117)).Length)
            .IsLessThanOrEqualTo(2e-11);
        await Assert.That(dv.Subtract(new(2.09859308114841, -6.549841830693996, 3.717367600588407)).Length)
            .IsLessThanOrEqualTo(2e-11);
    }

    /// <summary>Refuses a different terminal deformation and a truncated terminal Twist record.</summary>
    [Test]
    public async Task Should_refuse_an_alternate_or_truncated_bend_chain()
    {
        var (version, bytes) = await ReadArchive("seed2857/10",
            "76EFF54540162C55C95216357F16AC386B6E1EA0F8ABD7266D827833D0ED01BB");
        const string twistHeader = "Object Type 22011\n";
        var text = Encoding.ASCII.GetString(bytes);
        var terminal = text.IndexOf(twistHeader, StringComparison.Ordinal);
        var alternate = Encoding.ASCII.GetBytes(text.Replace(twistHeader, "Object Type 22006\n", StringComparison.Ordinal)
            .Replace("TwistVolume Twist NeutralDistance", "BendVolume Bend NeutralDistance", StringComparison.Ordinal)
            .Replace("TwistVolume SingularityTol", "BendVolume SingularityTol", StringComparison.Ordinal));
        var truncated = bytes[..(terminal + twistHeader.Length)];
        await Assert.That(() => LegacySurfaceReader.Read(alternate, version, LegacyDatabaseEncoding.Ascii))
            .Throws<NotSupportedException>();
        await Assert.That(() => LegacySurfaceReader.Read(truncated, version, LegacyDatabaseEncoding.Ascii))
            .Throws<InvalidDataException>();
    }

    private static async Task<(ulong Version, byte[] Bytes)> ReadArchive(string name, string checksum)
    {
        var fixture = Path.Combine(AppContext.BaseDirectory, "Reference", "legacy_affine_volume_surfaces.json");
        using var json = JsonDocument.Parse(await File.ReadAllBytesAsync(fixture));
        var row = json.RootElement.EnumerateArray().Single(item => item.GetProperty("name").GetString() == name);
        await Assert.That(row.GetProperty("upstream").GetBoolean()).IsTrue();
        await Assert.That(row.GetProperty("binary").GetBoolean()).IsFalse();
        var body = System.Convert.FromHexString(row.GetProperty("hex").GetString()!);
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(body))).IsEqualTo(checksum);
        return (row.GetProperty("version").GetUInt64(), [.. "Object Type 15218\n"u8, .. body]);
    }
}
