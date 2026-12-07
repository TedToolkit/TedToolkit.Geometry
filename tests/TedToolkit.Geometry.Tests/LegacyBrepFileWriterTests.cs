using System.Globalization;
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
        var body = BrepPrimitives.CreateNonManifoldLinearSweep(box, new(box, faces: [new(0)]), new(0, 0, 1), 5);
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
