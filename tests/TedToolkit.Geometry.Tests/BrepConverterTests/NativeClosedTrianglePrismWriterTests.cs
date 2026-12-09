// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the saved right-wedge operand in cov-junction-wedge-090-round.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeClosedTrianglePrismWriterTests
{
    /// <summary>Writes the archived wedge with its exact plane, edge, trim and region records.</summary>
    [Test]
    public async Task Should_reexport_the_archived_prism_with_its_directed_boundary_records()
    {
        var raw = ReadWedge();
        var source = BrepConverter.FromSolidCoreRecord(raw);
        var file = await CheckRoundTrip(source, Transform3d.Identity, preserveBoundaries: false);

        // The v4 input and v5 file use the same complete shape records for this operand.
        foreach (var field in new[] { "tolerance", "regions", "shells", "vertices", "faces", "edges" })
            await Assert.That(JsonElement.DeepEquals(raw.GetProperty(field), file.Solid.GetProperty(field))).IsTrue().Because(field);
    }

    /// <summary>Materializes a directed edge in a rigidly placed prism while keeping both paired trim clocks.</summary>
    [Test]
    public async Task Should_reexport_a_placed_prism_with_a_reversed_ray()
    {
        var placement = new Transform3d(new(7, -11, 13), new(0, 1, 0), new(0, 0, 1));
        var archive = BrepConverter.FromSolidCoreRecord(ReadWedge());
        var source = BrepConverter.ToRecordWithRadialUses(BrepConverter.ToKernel(archive, validateTopology: true).Transform(placement));
        var edge = source.Edges[2];
        var segment = (SegmentRecord)edge.Curve;
        source = source with { Edges = source.Edges.SetItem(2, edge with { IsRayTraversalReversed = true }) };
        var file = await CheckRoundTrip(source, placement, preserveBoundaries: true);
        var restored = BrepConverter.FromSolidCoreNative(file);

        await Assert.That(restored.Edges.All(edge => !edge.IsRayTraversalReversed)).IsTrue();
        await Assert.That(restored.Edges.Count(edge => edge.Curve is SegmentRecord line && line.Start == segment.End && line.End == segment.Start))
            .IsEqualTo(1);
    }

    /// <summary>Refuses a non-perpendicular prism whose transported plane charts are not native square charts.</summary>
    [Test]
    public async Task Should_refuse_an_oblique_triangular_prism()
    {
        var source = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(ReadWedge()), validateTopology: true);
        var shear = new Transform3d(default, new(1, 0, 0), new(0, 1, 0), new(.25, 0, 1));
        var oblique = source.Transform(shear);
        await Assert.That(oblique.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(oblique.GetVolume(1e-8)).IsEqualTo(6000d).Within(1e-7);
        var record = BrepConverter.ToRecordWithRadialUses(oblique);
        await Assert.That(() => BrepConverter.ToSolidCoreNative(record)).Throws<NotSupportedException>()
            .WithMessageMatching("*orthogonal plane axes*");
    }

    /// <summary>Refuses a primary side that differs from the natural side of a closed planar face.</summary>
    [Test]
    public async Task Should_refuse_a_reversed_primary_side_independent_of_material_orientation()
    {
        var source = BrepConverter.FromSolidCoreRecord(ReadWedge());
        var previous = BrepConverter.ToKernel(source, validateTopology: true);
        var reversed = source with { Faces = source.Faces.SetItem(0, source.Faces[0] with { FirstSideIsReversed = true }) };
        var body = BrepConverter.ToKernel(reversed, validateTopology: true);
        var findings = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(findings.IsValid).IsTrue().Because(string.Join(" | ", findings.Findings));
        var inside = new Point3d(7, 1, 15);
        await Assert.That(body.ClassifyPoint(inside, includeBoundary: false).Region).IsEqualTo(new BrepRegionId(1));
        var above = new Point3d(7, 1, 31);
        await Assert.That(previous.GetFaceSide(new(0), above, 1e-8)).IsEqualTo((BrepFaceSide?)BrepFaceSide.Front);
        await Assert.That(body.GetFaceSide(new(0), above, 1e-8)).IsEqualTo((BrepFaceSide?)BrepFaceSide.Back);
        await Assert.That(() => BrepConverter.ToSolidCoreNative(reversed)).Throws<NotSupportedException>()
            .WithMessageMatching("*natural primary face sides*");
    }

    /// <summary>Refuses a cap whose straight held pcurves exceed the native writer's whole-clock reach.</summary>
    [Test]
    public async Task Should_refuse_a_cap_lift_that_moves_within_the_source_body_zone()
    {
        var archive = BrepConverter.FromSolidCoreRecord(ReadWedge());
        var index = archive.Faces[0].Loops[0];
        var loop = archive.Loops[index];
        var shifted = loop with
        {
            Trims = [.. loop.Trims.Select(trim =>
            {
                var curve = (SplineCurve2dRecord)trim.ParameterCurve;
                return trim with { ParameterCurve = curve with { Controls = [.. curve.Controls.Select(p => p with { X = p.X + 2e-8 })] } };
            })],
        };
        var source = archive with { Loops = archive.Loops.SetItem(index, shifted) };
        var body = BrepConverter.ToKernel(source, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var trim = body.GetLoopTrim(new(new(0), false), new(index), 0);
        var uv = body.EvaluateParameterTrim(trim, .37);
        var lift = body.GetFace(new(0)).Surface.Evaluate(uv.X, uv.Y);
        var edge = body.GetEdge(trim.Edge!.Value);
        var held = edge.Curve.Evaluate(edge.Interval.Evaluate(trim.IsReversed ? .63 : .37));
        await Assert.That(Distance(lift, held)).IsGreaterThan(1e-8);
        await Assert.That(() => BrepConverter.ToSolidCoreNative(source)).Throws<NotSupportedException>()
            .WithMessageMatching("*complete linear clocks*");
    }

    private static async Task<SolidCoreNativeBrepFile> CheckRoundTrip(BrepRecord source, Transform3d placement, bool preserveBoundaries)
    {
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var bytes = BrepConverter.ToSolidCoreNative(source, preserveBoundaries).Encode();
        var file = SolidCoreNativeBrepFile.Decode(bytes);
        var restored = BrepConverter.FromSolidCoreNative(file);
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(file.Solid.GetProperty("version").GetInt32()).IsEqualTo(5);
        await Assert.That(file.Metadata.GetProperty("preserve_boundaries").GetBoolean()).IsEqualTo(preserveBoundaries);
        var keys = file.Solid.EnumerateObject().Select(property => property.Name).ToArray();
        await Assert.That(keys.SequenceEqual(keys.Order(StringComparer.Ordinal))).IsTrue();
        await Assert.That(bytes.SequenceEqual(BrepConverter.ToSolidCoreNative(restored, preserveBoundaries).Encode())).IsTrue();
        var body = BrepConverter.ToKernel(restored, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((5, 9, 6));
        await Assert.That(restored.Faces.Select(face => restored.Loops[face.Loops.Single()].Trims.Length).Order()
            .SequenceEqual([3, 3, 4, 4, 4])).IsTrue();
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(6000d).Within(1e-7);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(400 + 600 * (2 + Math.Sqrt(2))).Within(1e-7);
        await Assert.That(body.ClassifyPoint(placement.Transform(new Point3d(7, 1, 15)), includeBoundary: false).Region)
            .IsEqualTo(new BrepRegionId(1));
        await Assert.That(body.ClassifyPoint(placement.Transform(new Point3d(17, 1, 15)), includeBoundary: false).Region)
            .IsEqualTo(new BrepRegionId(0));

        var exterior = restored.Regions[0].Shells.Single();
        var material = restored.Regions[1].Shells.Single();
        await Assert.That((exterior.Shell, material.Shell)).IsEqualTo((0, 0));
        await Assert.That(exterior.IsReversed != material.IsReversed).IsTrue();
        await Assert.That(restored.Faces.Select(face => face.FirstSideIsReversed)
            .SequenceEqual(source.Faces.Select(face => face.FirstSideIsReversed))).IsTrue();
        for (var region = 0; region < restored.Regions.Length; region++)
            await Assert.That(ReadBoundarySides(restored, region).SequenceEqual(ReadBoundarySides(source, region))).IsTrue();
        var original = BrepConverter.ToKernel(source, validateTopology: true);
        var above = placement.Transform(new Point3d(7, 1, 31));
        await Assert.That(body.GetFaceSide(new(0), above, 1e-8)).IsEqualTo(original.GetFaceSide(new(0), above, 1e-8));
        for (var index = 0; index < restored.Edges.Length; index++)
        {
            var edge = restored.Edges[index];
            var radial = edge.Uses!.Value;
            await Assert.That((edge.Start, edge.End, radial.Length)).IsEqualTo((0d, 1d, 2));
            await Assert.That(radial[0].Face != radial[1].Face && radial[0].IsUpper != radial[1].IsUpper).IsTrue();
            foreach (var use in radial)
            {
                var face = body.GetFace(new(use.Face));
                var trim = body.GetLoopTrim(new(new(use.Face), false), face.Loops[use.LoopIndex], use.TrimIndex);
                await Assert.That((trim.Edge, trim.IsReversed)).IsEqualTo(((BrepEdgeId?)new BrepEdgeId(index), use.IsUpper));
                var spatial = body.GetEdge(new(index));
                for (var sample = 0; sample <= 8; sample++)
                {
                    var fraction = sample / 8d;
                    var coordinate = body.EvaluateParameterTrim(trim, fraction);
                    var surface = face.Surface.Evaluate(coordinate.X, coordinate.Y);
                    var held = spatial.Curve.Evaluate(spatial.Interval.Evaluate(trim.IsReversed ? 1 - fraction : fraction));
                    await Assert.That(Distance(surface, held)).IsLessThanOrEqualTo(1e-10);
                }
            }
        }
        return file;
    }

    private static IEnumerable<(int Face, bool IsReversed)> ReadBoundarySides(BrepRecord body, int region)
    {
        var use = body.Regions[region].Shells.Single();
        return body.Shells[use.Shell].Faces.OrderBy(side => side.Face).Select(side => (side.Face, side.IsReversed ^ use.IsReversed));
    }

    private static double Distance(Point3d a, Point3d b) => double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z);

    private static JsonElement ReadWedge()
    {
        const string name = "cov-junction-wedge-090-round.bodies.json.gz";
        const string hash = "2D6E7F291773E791B89EE059AB400219165CB4BA6A66A80D76267D278BF5E390";
        using var input = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        if (System.Convert.ToHexString(SHA256.HashData(input)) != hash)
            throw new InvalidDataException($"The saved native wedge fixture '{name}' differs from the pin.");
        input.Position = 0;
        using var archive = new GZipStream(input, CompressionMode.Decompress);
        using var document = JsonDocument.Parse(archive);
        return document.RootElement.GetProperty("b2").Clone();
    }
}
