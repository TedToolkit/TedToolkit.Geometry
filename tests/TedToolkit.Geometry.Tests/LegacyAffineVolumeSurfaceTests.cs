using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class LegacyAffineVolumeSurfaceTests
{
    private const string Header = "Object Type 15218\n";

    /// <summary>Reads the pinned #2857 affine records and compares the retained chart, input space and mapped corner jet.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_read_a_legacy_surface_in_one_ascii_affine_volume(bool parameters)
    {
        var (name, checksum, domain, expectedPoint, expectedU, expectedV) = parameters
            ? ("seed2857/7", "FC1DD7F8E1258C6DE9D405DA00CBBA9AF28DB973810863E505B1286CDF8ED0B4",
                new Bounds2d(0, 1.802189113028339, 1, 4.060702368192958),
                new Point3d(1.3437008378587283, 3.3045109315938035, 1.919630271970271),
                new Vector3d(-3.477067127323494, -1.9442834758581358, -3.0539315943349474), default(Vector3d))
            : ("seed2857/18", "AF702C395124D2C758DE06977DF40C5F8930EDD3B5DABF07AB68450A7C957F72",
                new Bounds2d(0, 1.9872750386743236, 1, 3.16969967802991),
                new Point3d(-0.0927365323563953, 0.007273855853611788, 0),
                new Vector3d(4.424941191459319, -0.08090420807996779, 0), new Vector3d(0.7148444717170348, 2.252532634755025, 0));
        var fixture = Path.Combine(AppContext.BaseDirectory, "Reference", "legacy_affine_volume_surfaces.json");
        using var json = JsonDocument.Parse(await File.ReadAllBytesAsync(fixture));
        var row = json.RootElement.EnumerateArray().Single(item => item.GetProperty("name").GetString() == name);
        var version = row.GetProperty("version").GetUInt64();
        await Assert.That(row.GetProperty("upstream").GetBoolean()).IsTrue();
        await Assert.That(row.GetProperty("binary").GetBoolean()).IsFalse();
        var body = System.Convert.FromHexString(row.GetProperty("hex").GetString()!);
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(body))).IsEqualTo(checksum);
        var bytes = Encoding.ASCII.GetBytes(Header + Encoding.ASCII.GetString(body));

        // The corner jet uses the two first control differences times degree over the first nonzero span,
        // followed by the archived affine rows. The parameter case also retains a singular volume map.
        var (surface, held, count) = LegacySurfaceReader.Read([.. bytes, 0x7E], version, LegacyDatabaseEncoding.Ascii);
        var embedded = (SurfaceInVolume3d)surface;
        await Assert.That(embedded.Volume is AffineVolume).IsTrue();
        await Assert.That(embedded.InputSpace).IsEqualTo(parameters ? VolumeInputSpace.Parameters : VolumeInputSpace.Model);
        await Assert.That(embedded.Domain).IsEqualTo(domain);
        await Assert.That(held).IsEqualTo(domain);
        await Assert.That(count).IsEqualTo(bytes.Length);
        var (point, du, dv) = embedded.EvaluateWithDerivatives(domain.Min.X, domain.Min.Y);
        await Assert.That(point.OffsetFrom(expectedPoint).Length).IsLessThanOrEqualTo(2e-12);
        await Assert.That(du.Subtract(expectedU).Length).IsLessThanOrEqualTo(2e-12);
        await Assert.That(dv.Subtract(expectedV).Length).IsLessThanOrEqualTo(2e-12);
        await Assert.That(embedded.Evaluate(domain.Min.X - 1, domain.Min.Y - 1)).IsEqualTo(embedded.Evaluate(domain.Min.X, domain.Min.Y));

        var text = Encoding.ASCII.GetString(bytes);
        byte[] Replace(string from, string to) => Encoding.ASCII.GetBytes(text.Replace(from, to, StringComparison.Ordinal));
        var additionalMap = Replace("0 : 1 = with NextMap, 0 = without", "1 : 1 = with NextMap\nObject Type 22999");
        var oriented = Replace("0 : 1 = with OrientMap", "1 : 1 = with OrientMap\nObject Type 22011");
        var perspective = Replace(" 0 Transform X row", " 1 Transform X row");
        var truncated = Encoding.ASCII.GetBytes(text[..text.IndexOf("0 : 1 = with OrientMap", StringComparison.Ordinal)]);
        await Assert.That(() => LegacySurfaceReader.Read(additionalMap, version, LegacyDatabaseEncoding.Ascii)).Throws<NotSupportedException>();
        await Assert.That(() => LegacySurfaceReader.Read(oriented, version, LegacyDatabaseEncoding.Ascii)).Throws<NotSupportedException>();
        await Assert.That(() => LegacySurfaceReader.Read(perspective, version, LegacyDatabaseEncoding.Ascii)).Throws<NotSupportedException>();
        await Assert.That(() => LegacySurfaceReader.Read(truncated, version, LegacyDatabaseEncoding.Ascii)).Throws<InvalidDataException>();
    }

    /// <summary>Preserves the two native input-space rules of a plain affine volume orientation.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_read_a_simple_affine_orientation_on_an_archived_volume_surface(bool parameters)
    {
        var (name, checksum, chart, expectedPoint, expectedU, expectedV) = parameters
            ? ("gen0000", "AEBBC1999FB1FE6A19CCE886047979A32ED3A6D6ACE05C91375655414FE67756",
                new Bounds2d(-0.47621012038199906, 0.4551258627045405, 1.5859559107859282, 1.924852578623304),
                new Point3d(.21232493671016794, -2.2396350845565953, .04277178919700453),
                new Vector3d(2.179023437990251, -3.8248261174589975, 8.635829019964312),
                new Vector3d(-.5778138118041682, -2.6984334368150487, -4.905586089610134))
            : ("gen0543", "3C352C88900F85F6ED1C8F7CCAFCA942EE1EEC7E129B844FFF9F03D9604EC537",
                new Bounds2d(0, 0, 1, 1), new Point3d(-2.218266676392222, 9.123097166109924, -6.1387235212986715),
                new Vector3d(12.207616310954327, 2.394412804327253, 13.236881132961825), default(Vector3d));
        var (version, body) = await ReadOrientedSurface(name);
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(body))).IsEqualTo(checksum);
        byte[] bytes = [.. "Object Type 15218\n"u8, .. body];

        // The corner jet composes the authored row vectors and first spline control differences.
        // The model-space archive prepends the inverse orientation to this sequence.
        var (surface, domain, used) = LegacySurfaceReader.Read([.. bytes, 0x7E], version, LegacyDatabaseEncoding.Ascii);
        var embedded = (SurfaceInVolume3d)surface;
        await Assert.That(embedded.InputSpace).IsEqualTo(parameters ? VolumeInputSpace.Parameters : VolumeInputSpace.Model);
        await Assert.That(used).IsEqualTo(bytes.Length);
        await Assert.That(domain).IsEqualTo(chart);
        var (point, du, dv) = embedded.EvaluateWithDerivatives(chart.Min.X, chart.Min.Y);
        await Assert.That(point.OffsetFrom(expectedPoint).Length).IsLessThanOrEqualTo(2e-11);
        await Assert.That(du.Subtract(expectedU).Length).IsLessThanOrEqualTo(2e-11);
        await Assert.That(dv.Subtract(expectedV).Length).IsLessThanOrEqualTo(2e-11);
    }

    /// <summary>Uses the original orientation for a singular model-space inverse stage.</summary>
    [Test]
    public async Task Should_retain_the_native_singular_orientation_fallback()
    {
        var (version, body) = await ReadOrientedSurface("gen1804");
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(body)))
            .IsEqualTo("6B998A6F8812CB4E84A29372520973365B334A43BDBB8B9C0A3F2F0D9F677611");
        var text = Encoding.ASCII.GetString(body);
        var next = text.IndexOf("1 : 1 = with NextMap,", StringComparison.Ordinal);
        var orientation = text.LastIndexOf("1 : 1 = with OrientMap,", StringComparison.Ordinal);
        await Assert.That(next >= 0 && orientation > next).IsTrue();

        // Leave the authored base affine and its rank-two orientation. Remove the separate next-map chain.
        var bytes = Encoding.ASCII.GetBytes(Header + text[..next] + "0 : 1 = with NextMap, 0 = without \n" + text[orientation..]);
        var (surface, domain, used) = LegacySurfaceReader.Read(bytes, version, LegacyDatabaseEncoding.Ascii);
        await Assert.That(((SurfaceInVolume3d)surface).InputSpace).IsEqualTo(VolumeInputSpace.Model);
        await Assert.That(used).IsEqualTo(bytes.Length);
        await Assert.That(domain.Min).IsEqualTo(new Point2d(1.0191893005223118, .7995582648478488));

        var (point, du, dv) = surface.EvaluateWithDerivatives(domain.Min.X, domain.Min.Y);
        await Assert.That(point.OffsetFrom(new(-.05880884365929551, -1.9615834830625773, 1.0253581176386142)).Length)
            .IsLessThanOrEqualTo(2e-11);
        await Assert.That(du.Subtract(new(8.67282864234518, .41138548558961724, 8.463859791054572)).Length)
            .IsLessThanOrEqualTo(2e-11);
        await Assert.That(dv.Subtract(new(6.092168882418341, .2889749074195849, 5.945380148808231)).Length)
            .IsLessThanOrEqualTo(2e-11);
    }

    /// <summary>Reads the archived affine chain and applies the downstream orientation in model space.</summary>
    [Test]
    public async Task Should_read_the_archived_affine_next_map_in_model_space()
    {
        var (version, body) = await ReadOrientedSurface("gen1139");
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(body)))
            .IsEqualTo("D7E308A334555D65A4E99B1F9ADEBD8BE2E3482F954A960014707FF21BA8958D");
        byte[] bytes = [.. "Object Type 15218\n"u8, .. body];
        var (surface, bounds, used) = LegacySurfaceReader.Read([.. bytes, 0x7E], version, LegacyDatabaseEncoding.Ascii);
        var embedded = (SurfaceInVolume3d)surface;
        await Assert.That(embedded.InputSpace).IsEqualTo(VolumeInputSpace.Parameters);
        await Assert.That(bounds).IsEqualTo(new Bounds2d(-1.07976368834484, 0, 1.854509294057908, 1));
        await Assert.That(used).IsEqualTo(bytes.Length);

        // The root is supplied parameters. Its output enters the second map in model space, where the
        // second map's orientation is inverted on input and applied on output.
        var (point, du, dv) = embedded.EvaluateWithDerivatives(bounds.Min.X, bounds.Min.Y);
        await Assert.That(point.OffsetFrom(new(14.924534698576068, -12.32973894494313, 2.9088726796891833)).Length)
            .IsLessThanOrEqualTo(2e-11);
        await Assert.That(du.Subtract(new(1.6417482532334606, -2.5595793820282693, 6.3868850232729155)).Length)
            .IsLessThanOrEqualTo(2e-11);
        await Assert.That(dv.Length).IsLessThanOrEqualTo(2e-11);
    }

    /// <summary>Retains the authored analytic plane and its native outer-domain clamp through an affine volume map.</summary>
    [Test]
    public async Task Should_read_the_archived_ascii_affine_volume_plane()
    {
        var (version, body) = await ReadOrientedSurface("gen0904");
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(body)))
            .IsEqualTo("A711BFA0411F11186AF353C9D8C0FA4FBB2BCF82A491CD2E3BE4FCDC72E89851");
        byte[] bytes = [.. "Object Type 15218\n"u8, .. body];
        var (surface, domain, used) = LegacySurfaceReader.Read([.. bytes, 0x7e], version, LegacyDatabaseEncoding.Ascii);
        var embedded = (SurfaceInVolume3d)surface;
        await Assert.That(used).IsEqualTo(bytes.Length);
        await Assert.That(domain).IsEqualTo(new Bounds2d(-1234567, -1234567, 1234567, 1234567));
        await Assert.That(embedded.Domain).IsEqualTo(domain);
        await Assert.That(embedded.InputSpace).IsEqualTo(VolumeInputSpace.Model);
        await Assert.That(embedded.Source is PlanarSurface3d).IsTrue();

        // Apply the stored row-vector transform to the authored origin and the two analytic tangents.
        var (point, du, dv) = surface.EvaluateWithDerivatives(.375, -.25);
        await Assert.That(point.OffsetFrom(new(.5819825498231967, -3.118174723716245, 4.789276544349773)).Length)
            .IsLessThanOrEqualTo(2e-12);
        await Assert.That(du.Subtract(new(-1.7473565704170535, -.7348523014636577, -.4787765614126006)).Length)
            .IsLessThanOrEqualTo(2e-12);
        await Assert.That(dv.Subtract(new(-.5719485465957862, .07183977870306135, 1.185424978672862)).Length)
            .IsLessThanOrEqualTo(2e-12);
        await Assert.That(surface.Evaluate(.375, -.25)).IsEqualTo(point);

        var partials = new Vector3d[5];
        var secondPoint = embedded.EvaluateDerivatives(.375, -.25, 2, partials);
        await Assert.That(secondPoint).IsEqualTo(point);
        await Assert.That(partials.SequenceEqual(new[] { dv, default, du, default, default })).IsTrue();

        var boundary = surface.Evaluate(domain.Max.X, domain.Min.Y);
        await Assert.That(surface.Evaluate(2_000_000, -2_000_000)).IsEqualTo(boundary);
        var outside = surface.EvaluateWithDerivatives(2_000_000, -2_000_000);
        await Assert.That(outside).IsEqualTo((boundary, du, dv));

        var text = Encoding.ASCII.GetString(bytes);
        var changedCache = Encoding.ASCII.GetBytes(text.Replace("-803677.84260383458", "-803577.84260383458",
            StringComparison.Ordinal));
        var (restored, restoredDomain, _) = LegacySurfaceReader.Read(changedCache, version, LegacyDatabaseEncoding.Ascii);
        await Assert.That(restoredDomain).IsEqualTo(domain);
        await Assert.That(restored.EvaluateWithDerivatives(domain.Min.X, domain.Min.Y))
            .IsEqualTo(surface.EvaluateWithDerivatives(domain.Min.X, domain.Min.Y));

        var clipped = Encoding.ASCII.GetBytes(text.Replace("-1234567 -1234567 1234567 1234567 SmPlane AnalUVDomain",
            "-10 -10 10 10 SmPlane AnalUVDomain", StringComparison.Ordinal));
        var chained = Encoding.ASCII.GetBytes(text.Replace("0 : 1 = with NextMap", "1 : 1 = with NextMap\nObject Type 22999",
            StringComparison.Ordinal));
        await Assert.That(() => LegacySurfaceReader.Read(clipped, version, LegacyDatabaseEncoding.Ascii))
            .Throws<NotSupportedException>();
        await Assert.That(() => LegacySurfaceReader.Read(chained, version, LegacyDatabaseEncoding.Ascii))
            .Throws<NotSupportedException>();
    }

    private static async Task<(ulong Version, byte[] Body)> ReadOrientedSurface(string name)
    {
        var fixture = Path.Combine(AppContext.BaseDirectory, "Reference", "legacy_oriented_affine_volume_surfaces.json");
        using var json = JsonDocument.Parse(await File.ReadAllBytesAsync(fixture));
        var record = json.RootElement.GetProperty("cases").EnumerateArray()
            .Single(row => row.GetProperty("name").GetString() == name).GetProperty("inputs");
        return (record.GetProperty("version").GetUInt64(), record.GetProperty("bytes").EnumerateArray()
            .Select(value => value.GetByte()).ToArray());
    }
}
