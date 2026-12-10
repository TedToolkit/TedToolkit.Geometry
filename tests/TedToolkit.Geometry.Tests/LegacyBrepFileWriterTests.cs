using System.Globalization;
using System.Security.Cryptography;
using System.Text;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class LegacyBrepFileWriterTests
{
    [Test]
    [Arguments("box", LegacyDatabaseEncoding.Ascii)]
    [Arguments("box", LegacyDatabaseEncoding.BinaryLittleEndian)]
    [Arguments("box", LegacyDatabaseEncoding.BinaryBigEndian)]
    [Arguments("cylinder", LegacyDatabaseEncoding.Ascii)]
    [Arguments("cylinder", LegacyDatabaseEncoding.BinaryLittleEndian)]
    [Arguments("sheet", LegacyDatabaseEncoding.Ascii)]
    [Arguments("cavity", LegacyDatabaseEncoding.BinaryLittleEndian)]
    [Arguments("lower", LegacyDatabaseEncoding.Ascii)]
    [Arguments("lower", LegacyDatabaseEncoding.BinaryLittleEndian)]
    public async Task Should_write_geometry_and_oriented_topology_that_the_native_reader_reopens(string shape,
        LegacyDatabaseEncoding encoding)
    {
        var key = $"{shape}-{(encoding == LegacyDatabaseEncoding.Ascii ? "ascii" : "binary")}";
        var (raw, _) = await SolidCoreReference.ReadRecord("legacy_brep_file", "TEDTOOLKIT_LEGACY_BREP_FILE_REFERENCE", $"{key}-file");
        var inputEncoding = encoding == LegacyDatabaseEncoding.BinaryBigEndian ? LegacyDatabaseEncoding.BinaryLittleEndian : encoding;
        var input = LegacyBrepFileReader.Read(System.Convert.FromHexString(raw.GetString()!), inputEncoding);
        await CheckRoundTrip(input, encoding);
    }

    /// <summary>Preserves a connected wire shell's first edge, owner, directed endpoints and held clocks.</summary>
    [Test]
    [Arguments(LegacyDatabaseEncoding.Ascii, 4)]
    [Arguments(LegacyDatabaseEncoding.BinaryLittleEndian, 4)]
    [Arguments(LegacyDatabaseEncoding.BinaryBigEndian, 4)]
    [Arguments(LegacyDatabaseEncoding.Ascii, 6)]
    public async Task Should_write_all_members_of_an_archived_wire_shell(LegacyDatabaseEncoding encoding, int firstEdge)
    {
        const string archiveSha = "F6E9847163D08D0B6C82E95C48E41F5289EFCBE50BD05DD235CA80F90E8F550A";
        var archive = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", "wire_path.smb"));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(archive))).IsEqualTo(archiveSha);

        // The archive has an empty bounded region. Keep only its exterior and the original component rows.
        const string regions = "2 Regions In Brep\n0 - Start Region\n//Index, Number Of Shells, First Shell, Is void Region\n0 3 0 1\n1 0 3 0\n";
        const string exterior = "1 Regions In Brep\n0 - Start Region\n//Index, Number Of Shells, First Shell, Is void Region\n0 3 0 1\n";
        var normalized = Encoding.ASCII.GetString(archive).Replace("\r\n", "\n", StringComparison.Ordinal)
            .Replace(regions, exterior, StringComparison.Ordinal)
            .Replace("\n1 - Manifold\n", "\n0 - Manifold\n", StringComparison.Ordinal);
        if (firstEdge == 6)
            normalized = normalized.Replace("\n0 0 1 2 0\n1 1 4\n2 2 7\n", "\n0 0 1 2 0\n1 1 6\n2 2 7\n", StringComparison.Ordinal);
        var source = LegacyBrepFileReader.Read(Encoding.ASCII.GetBytes(normalized), LegacyDatabaseEncoding.Ascii);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        var bytes = LegacyBrepFileWriter.Write(source, encoding);
        var restored = LegacyBrepFileReader.Read(bytes, encoding);
        await Assert.That(restored.CheckTopology()).IsEmpty();
        await Assert.That(restored.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That((restored.Faces.Length, restored.Edges.Length, restored.Vertices.Length,
            restored.Shells.Length, restored.Regions.Length)).IsEqualTo((1, 7, 10, 3, 1));
        await Assert.That(restored.GetSurfaceArea()).IsEqualTo(1d).Within(1e-10);
        await Assert.That(restored.GetShell(new(0)).Faces.Length).IsEqualTo(2);
        await Assert.That(restored.GetShell(new(2)).Vertex?.Index).IsEqualTo(7);
        var wire = restored.GetShell(new(1));
        int[] memberOrder = firstEdge == 4 ? [4, 5, 6] : [6, 4, 5];
        await Assert.That(wire.Region).IsEqualTo(new BrepRegionId(0));
        await Assert.That(wire.WireEdges.ToArray().Select(edge => edge.Index).SequenceEqual(memberOrder)).IsTrue();

        int[] vertexOrder = [5, 6, 8, 9];
        for (var index = 0; index < 3; index++)
        {
            BrepEdgeId id = new(4 + index);
            var edge = restored.GetEdge(id);
            await Assert.That(edge.StartVertex?.Index).IsEqualTo(vertexOrder[index]);
            await Assert.That(edge.EndVertex?.Index).IsEqualTo(vertexOrder[index + 1]);
            await Assert.That(edge.Interval).IsEqualTo(new ParameterInterval(0, 1));
            await Assert.That(restored.GetRadialEdgeUses(id).IsEmpty).IsTrue();
            var start = restored.GetVertex(new(vertexOrder[index])).Point;
            var end = restored.GetVertex(new(vertexOrder[index + 1])).Point;
            await Assert.That(end.OffsetFrom(start).Length).IsEqualTo(Math.Sqrt(3)).Within(1e-12);
            foreach (var station in new[] { .25, .5, .75 })
            {
                var progress = index == 0 ? 1.8 * station * (1 - station) + station * station : station;
                var expected = new Point3d(start.X + progress, start.Y + progress, start.Z + progress);
                await Assert.That(edge.Curve.Evaluate(station).OffsetFrom(expected).Length).IsLessThanOrEqualTo(1e-12);
            }
        }
        await Assert.That(LegacyBrepFileWriter.Write(restored, encoding).SequenceEqual(bytes)).IsTrue();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_write_a_body_created_in_the_managed_kernel(bool round)
    {
        var frame = Frame3d.Identity.Translate(new(1, -2, 3));
        var body = round ? BrepPrimitives.CreateCylinder(frame, 3, 5) : BrepPrimitives.CreateBox(frame, 4, 6, 8);
        await CheckRoundTrip(body, LegacyDatabaseEncoding.BinaryLittleEndian);
    }

    [Test]
    public async Task Should_write_a_nonmanifold_radial_cycle_in_order()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var body = BrepPrimitives.CreateNonManifoldLinearSweep(box, new(box, faces: [new(0)]), new(0, 0, -1), 5);
        await Assert.That(Enumerable.Range(0, body.Edges.Length).Any(i => body.GetRadialEdgeUses(new(i)).Length > 2)).IsTrue();
        await CheckRoundTrip(body, LegacyDatabaseEncoding.Ascii);
    }

    [Test]
    public async Task Should_write_the_modeled_chart_at_a_conical_pole()
    {
        var body = BrepPrimitives.CreateCone(Frame3d.Identity, 3, 0, 5);
        var poleCount = CountPoleTrims(body);
        await Assert.That(poleCount).IsGreaterThan(0);
        var result = await CheckRoundTrip(body, LegacyDatabaseEncoding.BinaryLittleEndian);
        await Assert.That(CountPoleTrims(result)).IsEqualTo(poleCount);
    }

    [Test]
    public async Task Should_reject_an_invalid_encoding()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 2, 3);
        await Assert.That(() => LegacyBrepFileWriter.Write(body, (LegacyDatabaseEncoding)33)).Throws<ArgumentOutOfRangeException>();
    }

    private static async Task<Brep> CheckRoundTrip(Brep source, LegacyDatabaseEncoding encoding)
    {
        var bytes = LegacyBrepFileWriter.Write(source, encoding);
        var header = LegacyBrepFileHeader.Read(bytes, encoding);
        await Assert.That(header.Version).IsEqualTo(42ul);
        var restored = LegacyBrepFileReader.Read(bytes, encoding);
        await Assert.That(restored.CheckTopology()).IsEmpty();
        await Assert.That(restored.GetMaterialCensus()).IsEqualTo(source.GetMaterialCensus());
        await Assert.That(restored.IsManifoldSolid).IsEqualTo(source.IsManifoldSolid);

        var expected = Observe(source);
        await CheckObservations(Observe(restored), expected);
        for (var i = 0; i < source.Edges.Length; i++)
        {
            BrepEdgeId edge = new(i);
            await Assert.That(restored.GetRadialEdgeUses(edge).SequenceEqual(source.GetRadialEdgeUses(edge))).IsTrue();
            var a = source.GetEdge(edge);
            var b = restored.GetEdge(edge);
            await Assert.That(b.Interval).IsEqualTo(a.Interval);
            foreach (var fraction in new[] { 0d, .125, .5, .875, 1d })
            {
                var t = double.Lerp(a.Interval.Min, a.Interval.Max, fraction);
                await Assert.That(b.Curve.Evaluate(t).OffsetFrom(a.Curve.Evaluate(t)).Length).IsLessThanOrEqualTo(1e-10);
            }
        }

        for (var i = 0; i < source.Faces.Length; i++)
        {
            BrepFaceUse use = new(new(i), false);
            var a = source.GetFace(use.Face);
            var b = restored.GetFace(use.Face);
            await Assert.That(b.Surface.ActiveSurfaceBounds).IsEqualTo(a.Surface.ActiveSurfaceBounds);
            for (var loop = 0; loop < a.Loops.Length; loop++)
                for (var trim = 0; trim < source.GetLoop(a.Loops[loop]).TrimCount; trim++)
                {
                    var first = source.GetLoopTrim(use, a.Loops[loop], trim).ParameterCurve;
                    var second = restored.GetLoopTrim(use, b.Loops[loop], trim).ParameterCurve;
                    foreach (var fraction in new[] { 0d, .125, .5, .875, 1d })
                    {
                        var p = first.Evaluate(double.Lerp(first.DomainStart, first.DomainEnd, fraction));
                        var q = second.Evaluate(double.Lerp(second.DomainStart, second.DomainEnd, fraction));
                        await Assert.That(p.OffsetFrom(q).Length).IsLessThanOrEqualTo(1e-10);
                    }
                }
        }

        var native = await LegacyNativeProbe.Read("TEDTOOLKIT_LEGACY_BREP_PROBE", bytes, "legacy-brep-reopen",
            ((int)encoding).ToString(CultureInfo.InvariantCulture));
        if (native is not null)
            await CheckObservations(native, expected);
        return restored;
    }

    private static int CountPoleTrims(Brep body) => body.Loops.ToArray().Sum(loop =>
        Enumerable.Range(0, loop.TrimCount).Count(i => loop.GetTrim(i).SingularVertex.HasValue));

    private static async Task CheckObservations(double[] actual, double[] expected)
    {
        await Assert.That(actual.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-7).Because($"observation {i}");
    }

    private static double[] Observe(Brep body)
    {
        double[] counts = [body.GetVolume(relativeTolerance: 1e-9), body.GetSurfaceArea(relativeTolerance: 1e-9),
            body.Vertices.Length, body.Edges.Length, body.Faces.Length, body.Shells.Length, body.Regions.Length];
        if (body.Faces.IsEmpty && !body.Edges.IsEmpty)
        {
            var edge = body.Edges[0];
            var a = body.GetVertex(edge.StartVertex!.Value).Point;
            var b = body.GetVertex(edge.EndVertex!.Value).Point;
            return [.. counts, a.X, a.Y, a.Z, b.X, b.Y, b.Z];
        }
        return counts;
    }
}
