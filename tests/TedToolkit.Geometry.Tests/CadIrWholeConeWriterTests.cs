// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts solidcore-cadir/src/write/tests.rs::the_kernels_primitives_are_written_on_their_exact_surfaces.

using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrWholeConeWriterTests
{
    private const string Prefix = "toolkit:whole-cone";
    private const double Radius = 5;
    private const double Height = 8;

    /// <summary>Writes the complete cone with its original rim, both meridian occurrences and the apex.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_write_the_cone_without_changing_the_authored_spatial_topology(bool tipped)
    {
        var frame = Frame3d.Identity;
        if (tipped && !Frame3d.TryCreate(new(3, -7, 5), new(1, 2, 0), new(-2, 1, 4), out frame))
            throw new InvalidOperationException("The cone test frame is invalid.");
        var source = BrepConverter.ToRecord(BrepPrimitives.CreateCone(frame, Radius, 0, Height));
        var wall = FindWall(source);
        var bytes = CadIrGeometryWriter.WriteBody(source, Prefix);
        var model = ReadModel(bytes);
        var generic = ReadModel(CadIrGeometryWriter.WriteBody(WithoutLabel(source, wall), Prefix));
        var cone = Find(model, "surfaces", $"{Prefix}:surface#{wall}")["geometry"]!;
        await Assert.That(cone["kind"]!.GetValue<string>()).IsEqualTo("cone");
        await Assert.That(cone["radius"]!.GetValue<double>()).IsEqualTo(Radius);
        var slope = Math.Tan(cone["half_angle"]!.GetValue<double>());
        await Assert.That(slope).IsEqualTo(-Radius / Height).Within(1e-12);
        var origin = ReadPoint(cone["origin"]!);
        var axis = ReadVector(cone["axis"]!);
        await Assert.That(origin).IsEqualTo(frame.Origin);
        await Assert.That(axis).IsEqualTo(frame.ZAxis);
        var analyticApex = origin.Along(axis, -Radius / slope);
        await Assert.That(analyticApex.OffsetFrom(frame.Origin.Along(frame.ZAxis, Height)).Length).IsLessThan(1e-10);
        foreach (var table in new[] { "regions", "shells", "loops", "edges", "vertices", "curves" })
            await Assert.That(JsonNode.DeepEquals(model[table], generic[table])).IsTrue();

        var wallLoop = Find(model, "faces", $"{Prefix}:face#{wall}")["loops"]!["outer"]!.GetValue<string>();
        var anchor = Find(model, "loops", wallLoop)["boundary"]!["vertex_uses"]!.AsArray().Single()!;
        var apexWire = anchor["vertex"]!.GetValue<string>();
        var apexRow = Find(model, "vertices", apexWire);
        await Assert.That(ReadPoint(Find(model, "points", apexRow["point"]!.GetValue<string>())["position"]!)
            .OffsetFrom(analyticApex).Length).IsLessThan(1e-10);
        var angles = new List<double>();
        foreach (var node in model["coedges"]!.AsArray())
        {
            var use = node!;
            var prior = Find(generic, "coedges", use["id"]!.GetValue<string>());
            foreach (var field in new[] { "owner_loop", "edge", "sense", "radial_next" })
                await Assert.That(JsonNode.DeepEquals(use[field], prior[field])).IsTrue();

            var onWall = use["owner_loop"]!.GetValue<string>() == wallLoop;
            var edge = Find(model, "edges", use["edge"]!.GetValue<string>());
            if (JsonNode.DeepEquals(edge["start"], edge["end"]))
            {
                if (onWall)
                    await Assert.That(use["pcurves"] is null).IsTrue();
                else
                {
                    var id = use["pcurves"]!.AsArray().Single()!["pcurve"]!.GetValue<string>();
                    await Assert.That(JsonNode.DeepEquals(use["pcurves"], prior["pcurves"])).IsTrue();
                    await Assert.That(JsonNode.DeepEquals(Find(model, "pcurves", id), Find(generic, "pcurves", id))).IsTrue();
                }
                continue;
            }

            await Assert.That(onWall).IsTrue();
            await Assert.That(edge["end"]!.GetValue<string>()).IsEqualTo(apexWire);
            var link = use["pcurves"]!.AsArray().Single()!;
            var range = Numbers(edge["carrier"]!["param_range"]!).ToArray();
            var reversed = use["sense"]!.GetValue<string>() == "reversed";
            await Assert.That(Numbers(link["parameter_range"]!).SequenceEqual(reversed ? range.Reverse() : range)).IsTrue();
            var pcurve = Find(model, "pcurves", link["pcurve"]!.GetValue<string>())["geometry"]!;
            var points = pcurve["poles"]!["points"]!.AsArray();
            var u = points[0]!["u"]!.GetValue<double>();
            angles.Add(u);
            await Assert.That(points[1]!["u"]!.GetValue<double>()).IsEqualTo(u);
            await Assert.That(points[0]!["v"]!.GetValue<double>()).IsEqualTo(0);
            await Assert.That(points[1]!["v"]!.GetValue<double>()).IsEqualTo(Height);
        }
        await Assert.That(angles.Order().SequenceEqual(new[] { 0d, Math.Tau })).IsTrue();

        var read = CadIrGeometryReader.ReadBodies(bytes);
        await Assert.That(read.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var imported = read.Regions.Single();
        var record = imported.Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var coneFace = record.Faces[imported.FaceOrigins.IndexOf($"{Prefix}:face#{wall}")];
        await Assert.That(coneFace.SurfaceLabel is ConeSurfaceRecord).IsTrue();
        var trims = record.Loops[coneFace.Loops.Single()].Trims;
        var apex = trims.Single(trim => trim.SingularVertex.HasValue).SingularVertex!.Value;
        var apexVertex = record.Vertices[apex].Point;
        await Assert.That(new Point3d(apexVertex.X, apexVertex.Y, apexVertex.Z).OffsetFrom(analyticApex).Length).IsLessThan(1e-10);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((2, 2, 2));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        for (var edge = 0; edge < body.Edges.Length; edge++)
            await Assert.That(body.GetRadialEdgeUses(new(edge)).Length).IsEqualTo(2);
        await Assert.That(body.GetSurfaceArea(1e-7)).IsEqualTo(Math.PI * Radius * (Radius + double.Hypot(Radius, Height))).Within(1e-5);
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(Math.PI * Radius * Radius * Height / 3).Within(1e-5);
    }

    /// <summary>Retains the spline when the cone label, authored pole trim or placement fails the proof.</summary>
    [Test]
    [Arguments("label")]
    [Arguments("tip-trim")]
    [Arguments("placement")]
    public async Task Should_keep_the_generic_document_when_the_cone_is_not_proved(string changed)
    {
        var frame = Frame3d.Identity;
        var remote = changed == "placement";
        if (remote && !Frame3d.TryCreate(new(16_777_216, 0, 0), frame.XAxis, frame.YAxis, out frame))
            throw new InvalidOperationException("The cone test frame is invalid.");
        var radius = remote ? Radius + 3 * Math.ScaleB(1, -31) : Radius;
        var source = BrepConverter.ToRecord(BrepPrimitives.CreateCone(frame, radius, 0, Height));
        var wall = FindWall(source);
        var face = source.Faces[wall];
        if (changed == "label")
        {
            var label = (ConeSurfaceRecord)face.SurfaceLabel!;
            source = source with
            {
                Faces = source.Faces.SetItem(wall, face with { SurfaceLabel = label with { HalfAngleRadians = label.HalfAngleRadians + .01 } }),
            };
        }
        else if (changed == "tip-trim")
        {
            var loop = face.Loops.Single();
            var ring = source.Loops[loop];
            var apex = ring.Trims.Single(trim => trim.SingularVertex.HasValue);
            var line = (SegmentRecord)apex.ParameterCurve;
            var changedTrim = apex with { ParameterCurve = line with { End = new(line.End.X, line.End.Y - .001, 0) } };
            source = source with { Loops = source.Loops.SetItem(loop, ring with { Trims = ring.Trims.SetItem(ring.Trims.IndexOf(apex), changedTrim) }) };
        }

        var bytes = CadIrGeometryWriter.WriteBody(source, Prefix);
        var generic = CadIrGeometryWriter.WriteBody(WithoutLabel(source, wall), Prefix);
        await Assert.That(bytes.SequenceEqual(generic)).IsTrue();
        await Assert.That(Find(ReadModel(bytes), "surfaces", $"{Prefix}:surface#{wall}")["geometry"]!["kind"]!.GetValue<string>())
            .IsEqualTo("nurbs");
    }

    private static int FindWall(BrepRecord source) =>
        source.Faces.IndexOf(source.Faces.Single(face => face.SurfaceLabel is ConeSurfaceRecord));

    private static BrepRecord WithoutLabel(BrepRecord source, int wall) =>
        source with { Faces = source.Faces.SetItem(wall, source.Faces[wall] with { SurfaceLabel = null }) };

    private static JsonNode ReadModel(byte[] bytes) => JsonNode.Parse(bytes)!["model"]!;

    private static JsonNode Find(JsonNode model, string table, string id) =>
        model[table]!.AsArray().Single(row => row!["id"]!.GetValue<string>() == id)!;

    private static IEnumerable<double> Numbers(JsonNode array) => array.AsArray().Select(node => node!.GetValue<double>());

    private static Point3d ReadPoint(JsonNode point) =>
        new(point["x"]!.GetValue<double>(), point["y"]!.GetValue<double>(), point["z"]!.GetValue<double>());

    private static Vector3d ReadVector(JsonNode vector) =>
        new(vector["x"]!.GetValue<double>(), vector["y"]!.GetValue<double>(), vector["z"]!.GetValue<double>());
}
