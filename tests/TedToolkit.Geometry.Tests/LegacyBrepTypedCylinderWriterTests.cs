using System.Buffers.Binary;
using System.Security.Cryptography;
using System.Text;
using System.Text.RegularExpressions;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class LegacyBrepTypedSurfaceWriterTests
{
    /// <summary>Preserves the imported cylinder on its original face and keeps the authored trim clock.</summary>
    [Test]
    [Arguments(false, LegacyDatabaseEncoding.Ascii)]
    [Arguments(false, LegacyDatabaseEncoding.BinaryLittleEndian)]
    [Arguments(false, LegacyDatabaseEncoding.BinaryBigEndian)]
    [Arguments(true, LegacyDatabaseEncoding.Ascii)]
    public async Task Should_preserve_a_standalone_version_42_cylinder(bool plate, LegacyDatabaseEncoding encoding)
    {
        const LegacyDatabaseEncoding ascii = LegacyDatabaseEncoding.Ascii;
        var fixture = plate ? await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", "issue1528_plate.smb"))
            : await ReadCylinderCapture();
        var hash = plate ? "A0231D3154438AE20BC12D909EF0A79B4C4B065C1519EAB899D7E8F1FEA5B6B9"
            : "437855759A5BA944F1C771001F709A98953A43D021C168965E0CFA797C10AFD6";
        var fixtureHash = plate ? TextFixture.ComputeSha256(fixture) : System.Convert.ToHexString(SHA256.HashData(fixture));
        await Assert.That(fixtureHash).IsEqualTo(hash);
        var id = new BrepFaceId(plate ? 6 : 0);
        var original = ReadRevolution(fixture, FindAsciiSurface(fixture, id), ascii, LegacyRevolutionKind.Cylinder);

        var body = LegacyBrepFileReader.Read(fixture, ascii);
        var written = LegacyBrepFileWriter.Write(body, encoding);
        var index = encoding == ascii ? FindAsciiSurface(written, id) : FindPackedSurface(written, encoding, 15013, 0);
        var stored = ReadRevolution(written, index, encoding, LegacyRevolutionKind.Cylinder);
        await Assert.That(stored.Frame).IsEqualTo(original.Frame);
        await CheckRevolution(original, stored);
        await Assert.That(stored.SweepCurve is not null).IsTrue();

        if (encoding == LegacyDatabaseEncoding.BinaryBigEndian)
        {
            // Offsets relative to 15013 in the native cylinder-binary-file capture. Scalar flags use host order.
            // The exact-span array starts after the sweep converter's two five-double tables and uses target order.
            var hostOne = BitConverter.GetBytes(1);
            await Assert.That(written.AsSpan(index + 32, 4).SequenceEqual(hostOne)).IsTrue();
            await Assert.That(written.AsSpan(index + 346, 4).SequenceEqual(hostOne)).IsTrue();
            await Assert.That(written.AsSpan(index + 374, 4).SequenceEqual(hostOne)).IsTrue();
            await Assert.That(BinaryPrimitives.ReadInt32BigEndian(written.AsSpan(index + 458, 4))).IsEqualTo(1);
        }

        var restored = LegacyBrepFileReader.Read(written, encoding);
        await Assert.That(restored.CheckTopology()).IsEmpty();
        await Assert.That(restored.GetMaterialCensus()).IsEqualTo(body.GetMaterialCensus());
        await Assert.That(body.GetFace(id).SurfaceLabel is CylinderFaceLabel).IsTrue();
        await CheckRetainedFace(body, restored, id);
    }

    /// <summary>Retains the typed cone faces of the pinned vase and the original sphere chart of the pinned cap.</summary>
    [Test]
    [Arguments(false, LegacyDatabaseEncoding.Ascii)]
    [Arguments(false, LegacyDatabaseEncoding.BinaryLittleEndian)]
    [Arguments(false, LegacyDatabaseEncoding.BinaryBigEndian)]
    [Arguments(true, LegacyDatabaseEncoding.Ascii)]
    [Arguments(true, LegacyDatabaseEncoding.BinaryLittleEndian)]
    [Arguments(true, LegacyDatabaseEncoding.BinaryBigEndian)]
    public async Task Should_preserve_standalone_version_42_cones_and_spheres(bool sphere, LegacyDatabaseEncoding encoding)
    {
        const LegacyDatabaseEncoding ascii = LegacyDatabaseEncoding.Ascii;
        var name = sphere ? "issue2174_cap_two_rim_edges.smb" : "issue_2905_revolved_vase.smb";
        var hash = sphere ? "3E3AB4188CA4E41D11730A42AA6D1720B4C1BE2965BB40ABA2082795E0FBB428"
            : "1D0021FC94C41D1C39361C4B44A578C97875F03965C9B84DBA7EB944732CAF65";
        var fixture = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        await Assert.That(TextFixture.ComputeSha256(fixture)).IsEqualTo(hash);

        var kind = sphere ? LegacyRevolutionKind.Sphere : LegacyRevolutionKind.Cone;
        var type = sphere ? 15014L : 15012L;
        BrepFaceId[] faces = sphere ? [new(0)] : [new(0), new(2)];
        var body = LegacyBrepFileReader.Read(fixture, ascii);
        var written = LegacyBrepFileWriter.Write(body, encoding);
        var restored = LegacyBrepFileReader.Read(written, encoding);
        await Assert.That(restored.CheckTopology()).IsEmpty();
        await Assert.That(restored.GetMaterialCensus()).IsEqualTo(body.GetMaterialCensus());
        await Assert.That((restored.Faces.Length, restored.Edges.Length, restored.Vertices.Length))
            .IsEqualTo((body.Faces.Length, body.Edges.Length, body.Vertices.Length));
        for (var i = 0; i < body.Edges.Length; i++)
            await Assert.That(restored.GetRadialEdgeUses(new(i)).SequenceEqual(body.GetRadialEdgeUses(new(i)))).IsTrue();

        var nextPackedOffset = 0;
        foreach (var id in faces)
        {
            var source = ReadRevolution(fixture, FindAsciiSurface(fixture, id), ascii, kind);
            var offset = encoding == ascii ? FindAsciiSurface(written, id) : FindPackedSurface(written, encoding, type, nextPackedOffset);
            var stored = ReadRevolution(written, offset, encoding, kind);
            nextPackedOffset = offset + sizeof(long);
            await CheckRevolution(source, stored);
            if (encoding == LegacyDatabaseEncoding.BinaryBigEndian)
                await Assert.That(written.AsSpan(offset + (sphere ? 24 : 32), sizeof(int)).SequenceEqual(BitConverter.GetBytes(1))).IsTrue();
            var label = body.GetFace(id).SurfaceLabel;
            await Assert.That(sphere ? label is SphereFaceLabel : label is ConeFaceLabel).IsTrue();
            await CheckRetainedFace(body, restored, id);
        }
    }

    /// <summary>Preserves the pinned plate's extruded side with its generator, original charts, and directed trim clock.</summary>
    [Test]
    [Arguments(LegacyDatabaseEncoding.Ascii)]
    [Arguments(LegacyDatabaseEncoding.BinaryLittleEndian)]
    [Arguments(LegacyDatabaseEncoding.BinaryBigEndian)]
    public async Task Should_preserve_a_standalone_version_42_extrusion(LegacyDatabaseEncoding encoding)
    {
        const LegacyDatabaseEncoding ascii = LegacyDatabaseEncoding.Ascii;
        const string hash = "A0231D3154438AE20BC12D909EF0A79B4C4B065C1519EAB899D7E8F1FEA5B6B9";
        var fixture = await ReadPlate();
        await Assert.That(TextFixture.ComputeSha256(fixture)).IsEqualTo(hash);
        var id = new BrepFaceId(3);
        var original = ReadExtrusion(fixture, FindAsciiSurface(fixture, id), ascii);
        var body = LegacyBrepFileReader.Read(fixture, ascii);
        var written = LegacyBrepFileWriter.Write(body, encoding);
        var offset = encoding == ascii ? FindAsciiSurface(written, id) : FindPackedSurface(written, encoding, 15030, 0);
        var stored = ReadExtrusion(written, offset, encoding);
        await Assert.That(stored.Origin).IsEqualTo(original.Origin);
        await Assert.That(stored.TranslationPerUnit).IsEqualTo(new Vector3d(0, 0, 1));
        await Assert.That(stored.GeneratorOrientation).IsEqualTo(ExtrusionGeneratorOrientation.Perpendicular);
        await Assert.That(stored.SwapsSplineAxes).IsFalse();
        await Assert.That((stored.GeneratorPoint, stored.GeneratorDirection)).IsEqualTo((original.GeneratorPoint, original.GeneratorDirection));
        await Assert.That((stored.SplineKnotType, stored.SplineForm)).IsEqualTo((original.SplineKnotType, original.SplineForm));
        await Assert.That(original.GeneratorSplineMetadata).IsEqualTo(((long KnotType, long Form)?)(1L, 1L));
        await Assert.That(stored.GeneratorSplineMetadata).IsEqualTo(original.GeneratorSplineMetadata);
        var originalGenerator = (BSplineCurve)original.Generator;
        var storedGenerator = (BSplineCurve)stored.Generator;
        await Assert.That(storedGenerator.Knots.SequenceEqual(originalGenerator.Knots)).IsTrue();
        await Assert.That(stored.AnalyticDomain).IsEqualTo(original.AnalyticDomain);
        await Assert.That(stored.Domain).IsEqualTo(original.Domain);
        if (encoding != ascii)
            await Assert.That(ReadPackedGeneratorSplineMetadata(written, offset, encoding)).IsEqualTo((1L, 1L));

        foreach (var station in new[] { .125, .25, .5, .75, .875 })
        {
            var uv = new Point2d(station, 11);
            await Assert.That(stored.TryToStepParameters(uv, out var step)).IsTrue();
            await Assert.That(step.DistanceTo(uv)).IsLessThanOrEqualTo(1e-12);
            await Assert.That(stored.TryToSplineParameters(step, out var back)).IsTrue();
            await Assert.That(back.DistanceTo(uv)).IsLessThanOrEqualTo(1e-12);
            var expected = original.EvaluateStep(step.X, step.Y);
            var evaluated = stored.EvaluateStep(step.X, step.Y);
            await Assert.That(evaluated.Position.OffsetFrom(expected.Position).Length).IsLessThanOrEqualTo(1e-10);
            await Assert.That(evaluated.DerivativeU.Subtract(expected.DerivativeU).Length).IsLessThanOrEqualTo(1e-10);
            await Assert.That(evaluated.DerivativeV).IsEqualTo(expected.DerivativeV);
        }

        var restored = LegacyBrepFileReader.Read(written, encoding);
        await Assert.That(restored.CheckTopology()).IsEmpty();
        await Assert.That(restored.GetMaterialCensus()).IsEqualTo(body.GetMaterialCensus());
        await CheckRetainedFace(body, restored, id);
    }

    /// <summary>A reconstructed face with the plate's original spline chart returns to the spline writer.</summary>
    [Test]
    public async Task Should_write_a_reconstructed_extrusion_face_as_a_spline()
    {
        const LegacyDatabaseEncoding ascii = LegacyDatabaseEncoding.Ascii;
        var body = LegacyBrepFileReader.Read(await ReadPlate(), ascii);
        var copy = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(body), validateTopology: true);
        var written = LegacyBrepFileWriter.Write(copy, ascii);
        var offset = FindAsciiSurface(written, new(3));
        await Assert.That(written.AsSpan(offset).StartsWith("Object Type 15002"u8)).IsTrue();
    }

    /// <summary>Retains the teardrop's true extrusion swap flag as a host-order scalar in the big-endian body.</summary>
    [Test]
    public async Task Should_write_a_swapped_extrusion_flag_in_host_byte_order()
    {
        const LegacyDatabaseEncoding ascii = LegacyDatabaseEncoding.Ascii;
        const LegacyDatabaseEncoding bigEndian = LegacyDatabaseEncoding.BinaryBigEndian;
        const string hash = "98B7F7E9AC2B9427738630ABC757E6D2F4A6EEB8D42044AA925B48391F3792C8";
        var fixture = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", "issue_2349_teardrop.smb"));
        await Assert.That(TextFixture.ComputeSha256(fixture)).IsEqualTo(hash);
        var id = new BrepFaceId(0);
        var original = ReadExtrusion(fixture, FindAsciiSurface(fixture, id), ascii);
        await Assert.That(original.SwapsSplineAxes).IsTrue();
        var body = LegacyBrepFileReader.Read(fixture, ascii);
        var written = LegacyBrepFileWriter.Write(body, bigEndian);
        var offset = FindPackedSurface(written, bigEndian, 15030, 0);

        // The surface type, origin, translation, analytic bounds and orientation precede the swap flag.
        const int swapOffset = 2 * sizeof(long) + 10 * sizeof(double);
        await Assert.That(written.AsSpan(offset + swapOffset, sizeof(int)).SequenceEqual(BitConverter.GetBytes(1))).IsTrue();
        var stored = ReadExtrusion(written, offset, bigEndian);
        await Assert.That(stored.SwapsSplineAxes).IsTrue();
        await Assert.That(stored.Domain).IsEqualTo(original.Domain);
        var restored = LegacyBrepFileReader.Read(written, bigEndian);
        await Assert.That(restored.GetMaterialCensus()).IsEqualTo(body.GetMaterialCensus());
        await CheckRetainedFace(body, restored, id);
    }

    /// <summary>Retains the rounded cone's general revolution and its spatial generator on the original imported face.</summary>
    [Test]
    [Arguments(LegacyDatabaseEncoding.Ascii, false)]
    [Arguments(LegacyDatabaseEncoding.BinaryLittleEndian, false)]
    [Arguments(LegacyDatabaseEncoding.BinaryBigEndian, false)]
    [Arguments(LegacyDatabaseEncoding.BinaryBigEndian, true)]
    public async Task Should_preserve_a_standalone_version_42_general_revolution(LegacyDatabaseEncoding encoding, bool markBezierKnots)
    {
        const LegacyDatabaseEncoding sourceEncoding = LegacyDatabaseEncoding.BinaryLittleEndian;
        const int sourceSurfaceOffset = 8532;
        const int generatorOffset = 124;
        const int splineMetadataOffset = generatorOffset + 3 * sizeof(long) + 3 * sizeof(short);
        var fixture = await ReadRoundedCone();
        var id = new BrepFaceId(2);
        // The source generator is one clamped quadratic Bezier span, whose explicit knot type is 3.
        if (markBezierKnots)
            BinaryPrimitives.WriteInt64LittleEndian(fixture.AsSpan(sourceSurfaceOffset + splineMetadataOffset), 3);
        var expectedMetadata = (KnotType: markBezierKnots ? 3L : 1L, Form: 6L);
        var original = ReadRevolution(fixture, sourceSurfaceOffset, sourceEncoding, LegacyRevolutionKind.Revolution);

        var body = LegacyBrepFileReader.Read(fixture, sourceEncoding);
        var written = LegacyBrepFileWriter.Write(body, encoding);
        var offset = encoding == LegacyDatabaseEncoding.Ascii
            ? FindAsciiSurface(written, id) : FindPackedSurface(written, encoding, 15020, 0);
        var stored = ReadRevolution(written, offset, encoding, LegacyRevolutionKind.Revolution);
        await CheckRevolution(original, stored);
        await Assert.That(stored.Frame.Origin).IsEqualTo(original.Frame.Origin);
        await Assert.That(stored.Frame.XAxis.Subtract(original.Frame.XAxis).Length).IsLessThanOrEqualTo(1e-14);
        await Assert.That(stored.Frame.YAxis.Subtract(original.Frame.YAxis).Length).IsLessThanOrEqualTo(1e-14);
        await Assert.That((stored.SplineKnotType, stored.SplineForm)).IsEqualTo((original.SplineKnotType, original.SplineForm));
        await Assert.That(original.GeneratorSplineMetadata).IsEqualTo(((long KnotType, long Form)?)expectedMetadata);
        await Assert.That(stored.GeneratorSplineMetadata).IsEqualTo(original.GeneratorSplineMetadata);
        var originalGenerator = (BSplineCurve)original.Generator;
        var storedGenerator = (BSplineCurve)stored.Generator;
        await Assert.That(originalGenerator.Knots.SequenceEqual(new[] { 0d, 0d, 0d, 1d, 1d, 1d })).IsTrue();
        await Assert.That(storedGenerator.Knots.SequenceEqual(originalGenerator.Knots)).IsTrue();
        await Assert.That(storedGenerator.Weights.SequenceEqual(originalGenerator.Weights)).IsTrue();
        foreach (var station in new[] { 0d, .25, .5, .75, 1d })
            await Assert.That(storedGenerator.Evaluate(station).OffsetFrom(originalGenerator.Evaluate(station)).Length)
                .IsLessThanOrEqualTo(1e-10);

        if (encoding != LegacyDatabaseEncoding.Ascii)
        {
            // The true planar-generator scalar uses host order. The nested spline enums use the target order.
            await Assert.That(written.AsSpan(offset + 12, sizeof(int)).SequenceEqual(BitConverter.GetBytes(1))).IsTrue();
            var metadata = ReadPackedSplineMetadata(written, offset + splineMetadataOffset, encoding);
            await Assert.That(metadata).IsEqualTo(expectedMetadata);
        }
        var restored = LegacyBrepFileReader.Read(written, encoding);
        await Assert.That(restored.CheckTopology()).IsEmpty();
        await Assert.That(restored.GetMaterialCensus()).IsEqualTo(body.GetMaterialCensus());
        await Assert.That((restored.Faces.Length, restored.Edges.Length, restored.Vertices.Length))
            .IsEqualTo((body.Faces.Length, body.Edges.Length, body.Vertices.Length));
        for (var i = 0; i < body.Edges.Length; i++)
            await Assert.That(restored.GetRadialEdgeUses(new(i)).SequenceEqual(body.GetRadialEdgeUses(new(i)))).IsTrue();
        await CheckRetainedFace(body, restored, id);
    }

    /// <summary>Writes reconstructed faces through the ordinary spline path after portable exchange.</summary>
    [Test]
    public async Task Should_write_a_reconstructed_general_revolution_as_a_spline()
    {
        const LegacyDatabaseEncoding ascii = LegacyDatabaseEncoding.Ascii;
        var body = LegacyBrepFileReader.Read(await ReadRoundedCone(), LegacyDatabaseEncoding.BinaryLittleEndian);
        var copy = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(body), validateTopology: true);
        var written = LegacyBrepFileWriter.Write(copy, ascii);
        var offset = FindAsciiSurface(written, new(2));
        await Assert.That(written.AsSpan(offset).StartsWith("Object Type 15002"u8)).IsTrue();
    }

    private static async Task<byte[]> ReadRoundedCone()
    {
        var fixture = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", "issue_22814_rounded_cone.smb"));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(fixture)))
            .IsEqualTo("2EADFF3334715161B6DDE89A9DBD44D058829F0C46CB8528BCD9B5BE81E5A443");
        return fixture;
    }

    /// <summary>Retains the native hoop's torus records and exposes their original analytic data through the portable body.</summary>
    [Test]
    [Arguments(LegacyDatabaseEncoding.Ascii)]
    [Arguments(LegacyDatabaseEncoding.BinaryLittleEndian)]
    [Arguments(LegacyDatabaseEncoding.BinaryBigEndian)]
    public async Task Should_preserve_the_hoops_standalone_version_42_ring_tori(LegacyDatabaseEncoding encoding)
    {
        const LegacyDatabaseEncoding little = LegacyDatabaseEncoding.BinaryLittleEndian;
        var fixture = await ReadHoop();
        var body = LegacyBrepFileReader.Read(fixture, little);
        var portable = BrepConverter.ToRecordWithRadialUses(body);
        var written = LegacyBrepFileWriter.Write(body, encoding);
        var restored = LegacyBrepFileReader.Read(written, encoding);
        await Assert.That(restored.CheckTopology()).IsEmpty();
        await Assert.That(restored.GetMaterialCensus()).IsEqualTo(body.GetMaterialCensus());
        await Assert.That((restored.Faces.Length, restored.Edges.Length, restored.Vertices.Length))
            .IsEqualTo((body.Faces.Length, body.Edges.Length, body.Vertices.Length));
        for (var i = 0; i < body.Edges.Length; i++)
            await Assert.That(restored.GetRadialEdgeUses(new(i)).SequenceEqual(body.GetRadialEdgeUses(new(i)))).IsTrue();

        var next = 0;
        foreach (var (face, sourceOffset) in new[] { (5, 77290), (16, 95348) })
        {
            var id = new BrepFaceId(face);
            var original = ReadRevolution(fixture, sourceOffset, little, LegacyRevolutionKind.Torus);
            var offset = encoding == LegacyDatabaseEncoding.Ascii
                ? FindAsciiSurface(written, id) : FindPackedSurface(written, encoding, 15015, next);
            next = offset + sizeof(long);
            var stored = ReadRevolution(written, offset, encoding, LegacyRevolutionKind.Torus);
            await CheckRevolution(original, stored);
            await Assert.That(stored.MinorRadius).IsEqualTo(original.MinorRadius);
            await Assert.That((stored.SplineKnotType, stored.SplineForm)).IsEqualTo((original.SplineKnotType, original.SplineForm));
            await Assert.That(stored.Frame.Origin).IsEqualTo(original.Frame.Origin);
            await Assert.That(stored.Frame.ZAxis.Subtract(original.Frame.ZAxis).Length).IsLessThanOrEqualTo(1e-14);
            if (encoding != LegacyDatabaseEncoding.Ascii)
                await Assert.That(written.AsSpan(offset + 32, sizeof(int)).SequenceEqual(BitConverter.GetBytes(1))).IsTrue();

            await CheckCircle((LegacyConicCurve)original.Generator, (LegacyConicCurve)stored.Generator);
            await CheckCircle(original.SweepCurve!, stored.SweepCurve!);

            var datum = (AnalyticSurfaceDefinition.Torus)DatumOperations.GetFaceAnalytic(portable, id);
            await Assert.That(datum.Center).IsEqualTo(original.Frame.Origin);
            await Assert.That(datum.Axis.Subtract(original.Frame.ZAxis).Length).IsLessThanOrEqualTo(1e-14);
            await Assert.That(datum.MajorRadius).IsEqualTo(original.ReferenceRadius!.Value);
            await Assert.That(datum.MinorRadius).IsEqualTo(original.MinorRadius!.Value);
            var label = (TorusFaceLabel)body.GetFace(id).SurfaceLabel!;
            var analytic = new TorusSurface3d(label.Frame, label.MajorRadius, label.MinorRadius, label.TubeStartRadians);
            var u = original.StepDomain.U.Evaluate(.3);
            var v = original.StepDomain.V.Evaluate(.6);
            var point = analytic.Evaluate(double.DegreesToRadians(u), double.DegreesToRadians(v));
            await Assert.That(point.OffsetFrom(original.EvaluateStep(u, v).Position).Length).IsLessThanOrEqualTo(1e-10);
            await CheckRetainedFace(body, restored, id);
        }
    }

    /// <summary>Keeps the spline fallback for a reconstructed face and for a torus definition that disagrees with its spline.</summary>
    [Test]
    public async Task Should_write_unbound_or_mismatched_torus_definitions_as_splines()
    {
        const LegacyDatabaseEncoding little = LegacyDatabaseEncoding.BinaryLittleEndian;
        const LegacyDatabaseEncoding ascii = LegacyDatabaseEncoding.Ascii;
        var fixture = await ReadHoop();
        var id = new BrepFaceId(5);
        var body = LegacyBrepFileReader.Read(fixture, little);
        var rebuilt = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(body), validateTopology: true);
        await Assert.That(rebuilt.GetFace(id).SurfaceLabel is TorusFaceLabel).IsTrue();
        var copied = LegacyBrepFileWriter.Write(rebuilt, ascii);
        await Assert.That(copied.AsSpan(FindAsciiSurface(copied, id)).StartsWith("Object Type 15002"u8)).IsTrue();

        // Keep a positive ring declaration and change only the claimed major radius.
        BinaryPrimitives.WriteInt64LittleEndian(fixture.AsSpan(77290 + sizeof(long)), BitConverter.DoubleToInt64Bits(8));
        var mismatched = LegacyBrepFileReader.Read(fixture, little);
        await Assert.That(mismatched.GetFace(id).SurfaceLabel).IsNull();
        var fallback = LegacyBrepFileWriter.Write(mismatched, ascii);
        await Assert.That(fallback.AsSpan(FindAsciiSurface(fallback, id)).StartsWith("Object Type 15002"u8)).IsTrue();
        await Assert.That(fallback.AsSpan(FindAsciiSurface(fallback, new(16))).StartsWith("Object Type 15015"u8)).IsTrue();
    }

    private static async Task CheckCircle(LegacyConicCurve original, LegacyConicCurve stored)
    {
        await Assert.That((stored.Kind, stored.Dimension, stored.StepDomain, stored.IsSplineReversed))
            .IsEqualTo((original.Kind, original.Dimension, original.StepDomain, original.IsSplineReversed));
        await Assert.That((stored.XLength, stored.YLength)).IsEqualTo((original.XLength, original.YLength));
        var originalPolar = original.PolarConversion!;
        var storedPolar = stored.PolarConversion!;
        await Assert.That(storedPolar.IsInitialized).IsEqualTo(originalPolar.IsInitialized);
        await Assert.That(storedPolar.Knots.SequenceEqual(originalPolar.Knots)).IsTrue();
        await Assert.That(storedPolar.AnglesDegrees.SequenceEqual(originalPolar.AnglesDegrees)).IsTrue();
        await Assert.That(storedPolar.ExactSpans.SequenceEqual(originalPolar.ExactSpans)).IsTrue();
        await Assert.That(stored.Frame.Origin).IsEqualTo(original.Frame.Origin);
        foreach (var station in new[] { .125, .5, .875 })
        {
            var u = original.DomainStart + station * (original.DomainEnd - original.DomainStart);
            await Assert.That(stored.Evaluate(u).OffsetFrom(original.Evaluate(u)).Length).IsLessThanOrEqualTo(1e-10);
        }
    }

    private static async Task<byte[]> ReadHoop()
    {
        var fixture = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", "issue_20408_hoop.smb"));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(fixture)))
            .IsEqualTo("B789EDCF538B26ADAF6A2631B4D7B291157EBB2E59500A43100583FBBB1A8C74");
        return fixture;
    }

    private static async Task CheckRevolution(LegacyRevolutionSurface original, LegacyRevolutionSurface stored)
    {
        await Assert.That(stored.ReferenceRadius).IsEqualTo(original.ReferenceRadius);
        await Assert.That(stored.SemiAngleDegrees).IsEqualTo(original.SemiAngleDegrees);
        await Assert.That(stored.StepDomain).IsEqualTo(original.StepDomain);
        await Assert.That(stored.Domain).IsEqualTo(original.Domain);
        await Assert.That((stored.IsInsideOut, stored.MakesGeneratorSpline, stored.HasPlanarGenerator, stored.SwapsSplineAxes))
            .IsEqualTo((original.IsInsideOut, original.MakesGeneratorSpline, original.HasPlanarGenerator, original.SwapsSplineAxes));
        await Assert.That(stored.SweepConversion.Knots.SequenceEqual(original.SweepConversion.Knots)).IsTrue();
        await Assert.That(stored.SweepConversion.AnglesDegrees.SequenceEqual(original.SweepConversion.AnglesDegrees)).IsTrue();
        await Assert.That(stored.SweepConversion.ExactSpans.SequenceEqual(original.SweepConversion.ExactSpans)).IsTrue();
    }

    private static async Task CheckRetainedFace(Brep body, Brep restored, BrepFaceId id)
    {
        var before = body.GetFace(id);
        var after = restored.GetFace(id);
        await Assert.That(after.SurfaceLabel).IsEqualTo(before.SurfaceLabel);
        await Assert.That(after.ModeledDomain).IsEqualTo(before.ModeledDomain);
        var bounds = before.ModeledDomain!.Value;
        foreach (var fraction in new[] { 0d, .25, .5, .75, 1d })
        {
            var u = bounds.U.Evaluate(fraction);
            var v = bounds.V.Evaluate(1 - fraction);
            await Assert.That(after.Surface.Evaluate(u, v).OffsetFrom(before.Surface.Evaluate(u, v)).Length).IsLessThanOrEqualTo(1e-10);
        }

        var faceUse = new BrepFaceUse(id, false);
        await Assert.That(after.Loops.Length).IsEqualTo(before.Loops.Length);
        for (var loop = 0; loop < before.Loops.Length; loop++)
        {
            var start = before.Loops[loop];
            var end = after.Loops[loop];
            await Assert.That(restored.GetLoop(end).TrimCount).IsEqualTo(body.GetLoop(start).TrimCount);
            for (var trim = 0; trim < body.GetLoop(start).TrimCount; trim++)
            {
                var a = body.GetLoopTrim(faceUse, start, trim);
                var b = restored.GetLoopTrim(faceUse, end, trim);
                await Assert.That((b.Edge, b.IsReversed)).IsEqualTo((a.Edge, a.IsReversed));
                var t = new ParameterInterval(a.ParameterCurve.DomainStart, a.ParameterCurve.DomainEnd);
                await Assert.That((b.ParameterCurve.DomainStart, b.ParameterCurve.DomainEnd)).IsEqualTo((t.Min, t.Max));
                foreach (var fraction in new[] { 0d, .5, 1d })
                {
                    var parameter = t.Evaluate(fraction);
                    await Assert.That(b.ParameterCurve.Evaluate(parameter).OffsetFrom(a.ParameterCurve.Evaluate(parameter)).Length)
                        .IsLessThanOrEqualTo(1e-10);
                }
            }
        }
    }

    /// <summary>Uses the spline path for a separately constructed cylinder face, even when it keeps an analytic label.</summary>
    [Test]
    public async Task Should_write_a_reconstructed_cylinder_as_a_spline()
    {
        const LegacyDatabaseEncoding ascii = LegacyDatabaseEncoding.Ascii;
        var body = LegacyBrepFileReader.Read(await ReadCylinderCapture(), ascii);
        var copy = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(body), validateTopology: true);
        await Assert.That(copy.GetFace(new(0)).SurfaceLabel is CylinderFaceLabel).IsTrue();
        var written = LegacyBrepFileWriter.Write(copy, ascii);
        var offset = FindAsciiSurface(written, new(0));
        await Assert.That(written.AsSpan(offset).StartsWith("Object Type 15002"u8)).IsTrue();
    }

    private static async Task<byte[]> ReadCylinderCapture()
    {
        var (raw, _) = await SolidCoreReference.ReadRecord("legacy_brep_file", "TEDTOOLKIT_LEGACY_BREP_FILE_REFERENCE", "cylinder-ascii-file");
        return System.Convert.FromHexString(raw.GetString()!);
    }

    private static Task<byte[]> ReadPlate() => File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", "issue1528_plate.smb"));

    private static int FindAsciiSurface(byte[] file, BrepFaceId face)
    {
        var text = Encoding.ASCII.GetString(file);
        var start = Regex.Match(text, @"(?m)^//\s*Surface Data\s*$");
        if (!start.Success)
            throw new InvalidDataException("The surface table is absent.");
        var row = Regex.Match(text[start.Index..], $@"(?m)^{face.Index} - Surface:?\r?\n");
        return row.Success ? start.Index + row.Index + row.Length : throw new InvalidDataException("The surface row is absent.");
    }

    private static int FindPackedSurface(byte[] file, LegacyDatabaseEncoding encoding, long code, int start)
    {
        Span<byte> type = stackalloc byte[sizeof(long)];
        if (encoding == LegacyDatabaseEncoding.BinaryBigEndian)
            BinaryPrimitives.WriteInt64BigEndian(type, code);
        else
            BinaryPrimitives.WriteInt64LittleEndian(type, code);
        var index = file.AsSpan(start).IndexOf(type);
        return index >= 0 ? start + index : throw new InvalidDataException($"Packed surface type {code} is absent.");
    }

    private static LegacyRevolutionSurface ReadRevolution(byte[] file, int start, LegacyDatabaseEncoding encoding,
        LegacyRevolutionKind kind) => LegacySurfaceReader.Read(file.AsSpan(start), 42, encoding).Surface is LegacyRevolutionSurface surface &&
            surface.Kind == kind ? surface : throw new InvalidDataException($"The selected typed surface is not a {kind}.");

    private static LegacyExtrusionSurface ReadExtrusion(byte[] file, int start, LegacyDatabaseEncoding encoding) =>
        LegacySurfaceReader.Read(file.AsSpan(start), 42, encoding).Surface as LegacyExtrusionSurface ??
            throw new InvalidDataException("The selected surface is not a typed extrusion.");

    private static (long KnotType, long Form) ReadPackedGeneratorSplineMetadata(byte[] file, int start, LegacyDatabaseEncoding encoding)
    {
        // Skip the extrusion header and the generator's type, dimension and spline counts.
        const int generatorOffset = 2 * sizeof(long) + 16 * sizeof(double) + sizeof(int);
        const int splineMetadataOffset = generatorOffset + 3 * sizeof(long) + 3 * sizeof(short);
        return ReadPackedSplineMetadata(file, start + splineMetadataOffset, encoding);
    }

    private static (long KnotType, long Form) ReadPackedSplineMetadata(byte[] file, int offset, LegacyDatabaseEncoding encoding)
    {
        var reader = new LegacyDatabaseReader(file.AsSpan(offset), encoding);
        return (reader.ReadInt64(), reader.ReadInt64());
    }
}
