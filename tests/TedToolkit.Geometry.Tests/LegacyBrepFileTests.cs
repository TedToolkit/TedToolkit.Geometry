using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class LegacyBrepFileTests
{
    private const string Fixture = "legacy_brep_file";
    private const string Override = "TEDTOOLKIT_LEGACY_BREP_FILE_REFERENCE";

    [Test]
    [Arguments("old-30-ascii", 30ul, LegacyDatabaseEncoding.Ascii)]
    [Arguments("old-31-binary", 31ul, LegacyDatabaseEncoding.BinaryLittleEndian)]
    [Arguments("old-32-big", 32ul, LegacyDatabaseEncoding.BinaryBigEndian)]
    public async Task Should_import_spline_faces_and_curves_from_a_pre_dimension_header(string key, ulong version,
        LegacyDatabaseEncoding encoding)
    {
        var (raw, observations) = await SolidCoreReference.ReadRecord(Fixture, Override, $"{key}-file");
        var bytes = System.Convert.FromHexString(raw.GetString()!);
        var header = LegacyBrepFileHeader.Read(bytes, encoding);
        await Assert.That(header.Version).IsEqualTo(version);
        var body = LegacyBrepFileReader.Read(bytes, encoding);
        var expected = observations[key];
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That(body.GetVolume(relativeTolerance: 1e-9)).IsEqualTo(expected[0]).Within(1e-8);
        await Assert.That(body.GetSurfaceArea(relativeTolerance: 1e-9)).IsEqualTo(expected[1]).Within(1e-8);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)expected[2]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)expected[3]);
        await Assert.That(body.Faces.Length).IsEqualTo((int)expected[4]);
        foreach (var face in body.Faces.ToArray())
            await CheckLift(body, face);
    }

    [Test]
    [Arguments("old-offset-30-ascii", LegacyDatabaseEncoding.Ascii)]
    [Arguments("old-offset-32-binary", LegacyDatabaseEncoding.BinaryLittleEndian)]
    public async Task Should_read_the_offset_distance_and_untagged_spline_basis(string key, LegacyDatabaseEncoding encoding)
    {
        var (raw, observations) = await SolidCoreReference.ReadRecord(Fixture, Override, $"{key}-file");
        var body = LegacyBrepFileReader.Read(System.Convert.FromHexString(raw.GetString()!), encoding);
        var expected = observations[key];
        await Assert.That(body.CheckTopology()).IsEmpty();
        var face = body.Faces.ToArray().Single();
        await Assert.That(face.Plane).IsNotNull();
        var sample = face.Surface.Evaluate(expected[0], expected[1]);
        await Assert.That(sample.OffsetFrom(new(expected[2], expected[3], expected[4])).Length).IsLessThanOrEqualTo(1e-10);
        var area = body.GetSurfaceArea(relativeTolerance: 1e-9);
        // The native offset-face integration is less accurate than the exact circular area.
        await Assert.That(area).IsEqualTo(expected[5]).Within(1e-5);
        await Assert.That(area).IsEqualTo(4 * Math.PI).Within(1e-9);
        await CheckLift(body, face);
    }

    [Test]
    public async Task Should_certify_a_curved_offset_face_in_the_archived_chart()
    {
        var (raw, observations) = await SolidCoreReference.ReadRecord(Fixture, Override, "old-curved-offset-file");
        var bytes = System.Convert.FromHexString(raw.GetString()!);
        var body = LegacyBrepFileReader.Read(bytes, LegacyDatabaseEncoding.BinaryLittleEndian);
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That(body.IsManifoldSolid).IsTrue();
        var expected = observations["old-curved-offset"];
        var face = body.GetFace(new((int)expected[0]));
        await Assert.That(face.Plane).IsNull();
        for (var i = 1; i < expected.Length; i += 5)
        {
            var actual = face.Surface.Evaluate(expected[i], expected[i + 1]);
            var reference = new Point3d(expected[i + 2], expected[i + 3], expected[i + 4]);
            await Assert.That(actual.OffsetFrom(reference).Length).IsLessThanOrEqualTo(body.Tolerance / 8);
        }
    }

    [Test]
    public async Task Should_recover_old_composite_segment_senses_and_gap_order()
    {
        var (raw, observations) = await SolidCoreReference.ReadRecord(Fixture, Override, "old-composite-file");
        var body = LegacyBrepFileReader.Read(System.Convert.FromHexString(raw.GetString()!), LegacyDatabaseEncoding.Ascii);
        await Assert.That(body.CheckTopology()).IsEmpty();
        var edge = body.Edges.ToArray().Single();
        await Assert.That(edge.Curve).IsTypeOf<CompositeCurve3d>();
        var composite = (CompositeCurve3d)edge.Curve;
        var expected = observations["old-composite"];
        await Assert.That(composite.Domain).IsEqualTo(new ParameterInterval(expected[0], expected[1]));
        await Assert.That(composite.Segments.Length).IsEqualTo(2);
        for (var i = 0; i < composite.Segments.Length; i++)
        {
            var offset = 2 + 8 * i;
            var segment = composite.Segments[i];
            await Assert.That(segment.Reversed).IsEqualTo(expected[offset] == 0);
            await Assert.That(segment.GapToNext).IsEqualTo(expected[offset + 1]);
            var domain = composite.GetSegmentDomain(i);
            await Assert.That(composite.Evaluate(domain.Min, SplineKnotSide.Right)).IsEqualTo(ReadPoint(expected, offset + 2));
            await Assert.That(composite.Evaluate(domain.Max, SplineKnotSide.Left)).IsEqualTo(ReadPoint(expected, offset + 5));
        }

        static Point3d ReadPoint(double[] values, int i) => new(values[i], values[i + 1], values[i + 2]);
    }

    [Test]
    [Arguments("box", LegacyDatabaseEncoding.Ascii)]
    [Arguments("box", LegacyDatabaseEncoding.BinaryLittleEndian)]
    [Arguments("box", LegacyDatabaseEncoding.BinaryBigEndian)]
    [Arguments("cylinder", LegacyDatabaseEncoding.Ascii)]
    [Arguments("cylinder", LegacyDatabaseEncoding.BinaryLittleEndian)]
    [Arguments("sheet", LegacyDatabaseEncoding.Ascii)]
    [Arguments("sheet", LegacyDatabaseEncoding.BinaryLittleEndian)]
    [Arguments("cavity", LegacyDatabaseEncoding.Ascii)]
    [Arguments("cavity", LegacyDatabaseEncoding.BinaryLittleEndian)]
    public async Task Should_import_native_file_geometry_and_topology(string shape, LegacyDatabaseEncoding encoding)
    {
        var key = shape + (encoding == LegacyDatabaseEncoding.Ascii ? "-ascii" : "-binary");
        var fileKey = encoding == LegacyDatabaseEncoding.BinaryBigEndian ? "box-big-file" : $"{key}-file";
        var (raw, observations) = await SolidCoreReference.ReadRecord(Fixture, Override, fileKey);
        var (reference, _) = await SolidCoreReference.ReadRecord(Fixture, Override, $"{key}-reference");
        var bytes = System.Convert.FromHexString(raw.GetString()!);
        var body = LegacyBrepFileReader.Read(bytes, encoding);
        await Assert.That(body.CheckTopology()).IsEmpty();

        var expected = observations[key];
        await Assert.That(body.GetVolume(relativeTolerance: 1e-9)).IsEqualTo(expected[0]).Within(1e-7);
        await Assert.That(body.GetSurfaceArea(relativeTolerance: 1e-9)).IsEqualTo(expected[1]).Within(1e-7);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)expected[2]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)expected[3]);
        await Assert.That(body.Faces.Length).IsEqualTo((int)expected[4]);

        var native = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(reference));
        await Assert.That(body.GetMaterialCensus()).IsEqualTo(native.GetMaterialCensus());
        await Assert.That(body.IsManifoldSolid).IsEqualTo(native.IsManifoldSolid);
        foreach (var face in body.Faces.ToArray())
            await CheckLift(body, face);

        var record = BrepConverter.ToRecordWithRadialUses(body);
        var restored = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        var mesh = BrepTessellator.TessellateAll(restored, new BrepTessellationOptions(.04));
        await Assert.That(mesh.Triangles.IsEmpty).IsFalse();
        var topology = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(topology.InvalidEdges).IsEqualTo(0);
        if (body.IsManifoldSolid)
            await Assert.That(topology.OpenEdges).IsEqualTo(0);
    }

    [Test]
    [Arguments("lower-ascii", LegacyDatabaseEncoding.Ascii)]
    [Arguments("lower-binary", LegacyDatabaseEncoding.BinaryLittleEndian)]
    public async Task Should_import_a_wire_and_isolated_point_in_the_same_exterior_region(string key, LegacyDatabaseEncoding encoding)
    {
        var (raw, native) = await SolidCoreReference.ReadRecord(Fixture, Override, $"{key}-file");
        var body = LegacyBrepFileReader.Read(System.Convert.FromHexString(raw.GetString()!), encoding);
        var expected = native[key];
        await Assert.That(body.Vertices.Length).IsEqualTo((int)expected[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(body.Shells.Length).IsEqualTo((int)expected[2]);
        await Assert.That(body.Regions.Length).IsEqualTo(1);
        var pointId = body.Shells.ToArray().Single(shell => shell.Vertex.HasValue).Vertex!.Value;
        await Assert.That(body.GetVertex(pointId).Point).IsEqualTo(new Point3d(9, -3, 8));
        var edgeId = body.Shells.ToArray().Single(shell => !shell.WireEdges.IsEmpty).WireEdges[0];
        var edge = body.GetEdge(edgeId);
        await Assert.That(body.GetVertex(edge.StartVertex!.Value).Point).IsEqualTo(new Point3d(expected[3], expected[4], expected[5]));
        await Assert.That(body.GetVertex(edge.EndVertex!.Value).Point).IsEqualTo(new Point3d(expected[6], expected[7], expected[8]));
        var mesh = BrepTessellator.TessellateAll(BrepConverter.ToRecord(body));
        await Assert.That(mesh.TopologicalVertices[pointId.Index].HasValue).IsTrue();
        await Assert.That(mesh.EdgeVertices[edgeId.Index].Length).IsGreaterThanOrEqualTo(2);
        await Assert.That(mesh.Triangles.IsEmpty).IsTrue();
    }

    [Test]
    public async Task Should_refuse_a_truncated_native_geometry_table()
    {
        var (raw, _) = await SolidCoreReference.ReadRecord(Fixture, Override, "box-binary-file");
        var bytes = System.Convert.FromHexString(raw.GetString()!);
        var truncated = bytes[..^1];
        await Assert.That(() => LegacyBrepFileReader.Read(truncated, LegacyDatabaseEncoding.BinaryLittleEndian))
            .Throws<InvalidDataException>();
    }

    [Test]
    [Arguments("shifted-end")]
    [Arguments("shifted-trim")]
    public async Task Should_recover_a_bad_trim_endpoint_and_cover_a_kept_interior_gap(string key)
    {
        var (raw, native) = await SolidCoreReference.ReadRecord(Fixture, Override, $"{key}-file");
        var body = LegacyBrepFileReader.Read(System.Convert.FromHexString(raw.GetString()!), LegacyDatabaseEncoding.Ascii);
        var expected = native[key];
        var maxGap = 0d;
        foreach (var face in body.Faces.ToArray())
            foreach (var loop in face.Loops.ToArray())
                foreach (var use in body.GetLoop(loop).Edges.ToArray())
                {
                    var uv = body.EvaluateParameterCurve(use, .5);
                    var point = face.Surface.Evaluate(uv.X, uv.Y);
                    maxGap = Math.Max(maxGap, point.OffsetFrom(body.EvaluateEdgeUse(use, .5)).Length);
                }

        var edges = body.Edges.ToArray();
        var vertices = body.Vertices.ToArray();
        await Assert.That(maxGap).IsEqualTo(expected[2]).Within(1e-12);
        await Assert.That(edges.Max(edge => edge.Tolerance)).IsGreaterThanOrEqualTo(maxGap);
        await Assert.That(edges.Max(edge => edge.Tolerance)).IsEqualTo(expected[0]).Within(6e-7);
        await Assert.That(vertices.Max(vertex => vertex.Tolerance)).IsEqualTo(expected[1]).Within(6e-7);
        await Assert.That(body.GetVolume()).IsGreaterThan(0);
    }

    private static async Task CheckLift(Brep body, BrepFace face)
    {
        foreach (var id in face.Loops.ToArray())
            foreach (var use in body.GetLoop(id).Edges.ToArray())
                foreach (var fraction in new[] { 0d, .125, .5, .875, 1d })
                {
                    var uv = body.EvaluateParameterCurve(use, fraction);
                    var point = face.Surface.Evaluate(uv.X, uv.Y);
                    var error = point.OffsetFrom(body.EvaluateEdgeUse(use, fraction)).Length;
                    await Assert.That(error).IsLessThanOrEqualTo(1e-8);
                }
    }
}
