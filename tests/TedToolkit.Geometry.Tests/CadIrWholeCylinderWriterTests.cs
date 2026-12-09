// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-cadir/src/write/tests.rs::the_kernels_primitives_are_written_on_their_exact_surfaces.

using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrWholeCylinderWriterTests
{
    private const string Prefix = "toolkit:whole-cylinder";
    private const double Radius = 4;
    private const double Height = 10;

    /// <summary>Writes the cylinder on its exact support with both rims and the original shared meridian.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_write_a_whole_cylinder_and_keep_its_original_spatial_topology(bool tipped)
    {
        var frame = MakeFrame(tipped);
        var source = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(frame, Radius, Height));
        var wall = FindWall(source);
        await Assert.That(source.Faces.Count(face => face.Plane is null && face.Surface is { DegreeU: 1, DegreeV: 1 })).IsEqualTo(2);
        var bytes = CadIrGeometryWriter.WriteBody(source, Prefix);
        var model = ReadModel(bytes);
        var generic = ReadModel(CadIrGeometryWriter.WriteBody(WithoutLabel(source, wall), Prefix));
        var surface = Find(model, "surfaces", $"{Prefix}:surface#{wall}")["geometry"]!;
        await Assert.That(surface["kind"]!.GetValue<string>()).IsEqualTo("cylinder");
        await Assert.That(surface["radius"]!.GetValue<double>()).IsEqualTo(Radius);
        await Assert.That(ReadPoint(surface["origin"]!)).IsEqualTo(frame.Origin);
        await Assert.That(ReadVector(surface["axis"]!)).IsEqualTo(frame.ZAxis);
        await Assert.That(ReadVector(surface["ref_direction"]!)).IsEqualTo(frame.XAxis);
        foreach (var table in new[] { "regions", "shells", "loops", "edges", "vertices", "curves" })
            await Assert.That(JsonNode.DeepEquals(model[table], generic[table])).IsTrue();

        var wallFace = Find(model, "faces", $"{Prefix}:face#{wall}");
        var wallLoop = wallFace["loops"]!["outer"]!.GetValue<string>();
        var seamAngles = new List<double>();
        var rimCount = 0;
        foreach (var item in model["coedges"]!.AsArray())
        {
            var coedge = item!;
            var id = coedge["id"]!.GetValue<string>();
            var previous = Find(generic, "coedges", id);
            foreach (var field in new[] { "owner_loop", "edge", "sense", "radial_next" })
                await Assert.That(JsonNode.DeepEquals(coedge[field], previous[field])).IsTrue();

            if (coedge["owner_loop"]!.GetValue<string>() != wallLoop)
            {
                var pcurve = coedge["pcurves"]!.AsArray().Single()!["pcurve"]!.GetValue<string>();
                await Assert.That(JsonNode.DeepEquals(coedge["pcurves"], previous["pcurves"])).IsTrue();
                await Assert.That(JsonNode.DeepEquals(Find(model, "pcurves", pcurve), Find(generic, "pcurves", pcurve))).IsTrue();
                continue;
            }

            var edge = Find(model, "edges", coedge["edge"]!.GetValue<string>());
            if (JsonNode.DeepEquals(edge["start"], edge["end"]))
            {
                rimCount++;
                await Assert.That(coedge["pcurves"] is null).IsTrue();
                continue;
            }

            var reverse = coedge["sense"]!.GetValue<string>() == "reversed";
            var link = coedge["pcurves"]!.AsArray().Single()!;
            var range = Numbers(edge["carrier"]!["param_range"]!).ToArray();
            await Assert.That(Numbers(link["parameter_range"]!).SequenceEqual(reverse ? range.Reverse() : range)).IsTrue();
            var pcurveId = link["pcurve"]!.GetValue<string>();
            var poles = Find(model, "pcurves", pcurveId)["geometry"]!["poles"]!["points"]!.AsArray();
            var angle = poles[0]!["u"]!.GetValue<double>();
            seamAngles.Add(angle);
            await Assert.That(poles[1]!["u"]!.GetValue<double>()).IsEqualTo(angle);
            await Assert.That(poles[0]!["v"]!.GetValue<double>()).IsEqualTo(0);
            await Assert.That(poles[1]!["v"]!.GetValue<double>()).IsEqualTo(Height);
        }
        await Assert.That(rimCount).IsEqualTo(2);
        await Assert.That(seamAngles.Order().SequenceEqual(new[] { 0d, Math.Tau })).IsTrue();

        var result = CadIrGeometryReader.ReadBodies(bytes);
        await Assert.That(result.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var record = result.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(record.Faces.Count(face => face.SurfaceLabel is CylinderSurfaceRecord)).IsEqualTo(1);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((3, 3, 2));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        for (var edge = 0; edge < body.Edges.Length; edge++)
            await Assert.That(body.GetRadialEdgeUses(new(edge)).Length).IsEqualTo(2);
        await Assert.That(body.GetSurfaceArea(1e-7)).IsEqualTo(Math.Tau * Radius * (Radius + Height)).Within(1e-5);
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(Math.PI * Radius * Radius * Height).Within(1e-5);
    }

    /// <summary>Keeps the generic carriers when the label, a cap, or placement disagrees with analytic output.</summary>
    [Test]
    [Arguments("label")]
    [Arguments("cap")]
    [Arguments("placement")]
    public async Task Should_keep_the_spline_when_the_exact_wall_cannot_be_proved(string changed)
    {
        var remote = changed == "placement";
        var frame = Frame3d.Identity;
        if (remote && !Frame3d.TryCreate(new(16_777_216, 0, 0), frame.XAxis, frame.YAxis, out frame))
            throw new InvalidOperationException("The cylinder test frame is invalid.");
        var radius = remote ? Radius + 3 * Math.ScaleB(1, -31) : Radius;
        var source = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(frame, radius, Height));
        var wall = FindWall(source);
        if (changed == "label")
        {
            var face = source.Faces[wall];
            var label = (CylinderSurfaceRecord)face.SurfaceLabel!;
            source = source with { Faces = source.Faces.SetItem(wall, face with { SurfaceLabel = label with { Radius = Radius + .01 } }) };
        }
        else if (changed == "cap")
        {
            var capId = Enumerable.Range(0, source.Faces.Length).First(index => index != wall);
            var cap = source.Faces[capId];
            var form = cap.Surface!;
            var displaced = form with { Controls = [.. form.Controls.Select(point => new Coordinate3(point.X, point.Y, point.Z + .001))] };
            source = source with { Faces = source.Faces.SetItem(capId, cap with { Surface = displaced }) };
        }

        var bytes = CadIrGeometryWriter.WriteBody(source, Prefix);
        var generic = CadIrGeometryWriter.WriteBody(WithoutLabel(source, wall), Prefix);
        await Assert.That(bytes.SequenceEqual(generic)).IsTrue();
        var support = Find(ReadModel(bytes), "surfaces", $"{Prefix}:surface#{wall}")["geometry"]!;
        await Assert.That(support["kind"]!.GetValue<string>()).IsEqualTo("nurbs");
    }

    private static Frame3d MakeFrame(bool tipped) => tipped
        ? Frame3d.TryCreate(new(3, -7, 5), new(1, 2, 0), new(-2, 1, 4), out var frame) ? frame :
            throw new InvalidOperationException("The cylinder test frame is invalid.")
        : Frame3d.Identity;

    private static int FindWall(BrepRecord source) =>
        source.Faces.IndexOf(source.Faces.Single(face => face.SurfaceLabel is CylinderSurfaceRecord));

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
