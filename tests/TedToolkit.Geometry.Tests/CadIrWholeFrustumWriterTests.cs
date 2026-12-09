// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the frustum in solidcore-cadir/src/write/tests.rs::the_kernels_primitives_read_back_as_written.

using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrWholeFrustumWriterTests
{
    private const string Prefix = "toolkit:whole-frustum";
    private const double Height = 8;

    /// <summary>Writes the frustum on its signed analytic cone with the original capped topology and seam.</summary>
    [Test]
    [Arguments(false, 5d, 2d)]
    [Arguments(true, 5d, 2d)]
    [Arguments(false, 2d, 5d)]
    public async Task Should_write_the_complete_frustum_on_its_analytic_cone(bool tipped, double radius, double topRadius)
    {
        var frame = Frame3d.Identity;
        if (tipped && !Frame3d.TryCreate(new(3, -7, 5), new(1, 2, 0), new(-2, 1, 4), out frame))
            throw new InvalidOperationException("The frustum test frame is invalid.");
        var source = BrepConverter.ToRecord(BrepPrimitives.CreateCone(frame, radius, topRadius, Height));
        var wall = FindWall(source);
        var seam = Enumerable.Range(0, source.Edges.Length).Single(index => source.Edges[index].Curve is SegmentRecord);
        var bytes = CadIrGeometryWriter.WriteBody(source, Prefix);
        var model = ReadModel(bytes);
        var generic = ReadModel(CadIrGeometryWriter.WriteBody(WithoutLabel(source, wall), Prefix));
        var cone = WallGeometry(model, wall);
        await Assert.That(cone["kind"]!.GetValue<string>()).IsEqualTo("cone");
        await Assert.That(cone["radius"]!.GetValue<double>()).IsEqualTo(radius);
        await Assert.That(cone["ratio"]!.GetValue<double>()).IsEqualTo(1);
        var halfAngle = cone["half_angle"]!.GetValue<double>();
        await Assert.That(halfAngle).IsEqualTo(Math.Atan2(topRadius - radius, Height));
        await Assert.That(radius + Height * Math.Tan(halfAngle)).IsEqualTo(topRadius).Within(1e-12);
        await Assert.That(Point(cone["origin"]!)).IsEqualTo(frame.Origin);
        await Assert.That(Vector(cone["axis"]!)).IsEqualTo(frame.ZAxis);
        await Assert.That(Vector(cone["ref_direction"]!)).IsEqualTo(frame.XAxis);
        foreach (var table in new[] { "regions", "shells", "loops", "vertices", "edges", "curves" })
            await Assert.That(JsonNode.DeepEquals(model[table], generic[table])).IsTrue();

        var wallLoop = Find(model, "faces", $"{Prefix}:face#{wall}")["loops"]!["outer"]!.GetValue<string>();
        var boundary = Find(model, "loops", wallLoop)["boundary"]!;
        await Assert.That(boundary["coedges"]!.AsArray().Count).IsEqualTo(4);
        await Assert.That(boundary["vertex_uses"] is null).IsTrue();
        var angles = new List<double>();
        var seamId = $"{Prefix}:edge#{seam}";
        foreach (var row in model["coedges"]!.AsArray())
        {
            var use = row!;
            var previous = Find(generic, "coedges", use["id"]!.GetValue<string>());
            foreach (var field in new[] { "owner_loop", "edge", "sense", "radial_next" })
                await Assert.That(JsonNode.DeepEquals(use[field], previous[field])).IsTrue();

            var edge = use["edge"]!.GetValue<string>();
            var carrier = Find(model, "edges", edge);
            var onWall = use["owner_loop"]!.GetValue<string>() == wallLoop;
            if (edge != seamId)
            {
                // Each closed rim keeps its spline clock and the corresponding cap use.
                await Assert.That(JsonNode.DeepEquals(carrier["start"], carrier["end"])).IsTrue();
                if (onWall)
                    await Assert.That(use["pcurves"] is null).IsTrue();
                else
                {
                    var capCurve = use["pcurves"]!.AsArray().Single()!["pcurve"]!.GetValue<string>();
                    await Assert.That(JsonNode.DeepEquals(use["pcurves"], previous["pcurves"])).IsTrue();
                    await Assert.That(JsonNode.DeepEquals(Find(model, "pcurves", capCurve), Find(generic, "pcurves", capCurve))).IsTrue();
                }
                continue;
            }

            await Assert.That(onWall).IsTrue();
            var link = use["pcurves"]!.AsArray().Single()!;
            var parameters = Numbers(carrier["carrier"]!["param_range"]!).ToArray();
            var reversed = use["sense"]!.GetValue<string>() == "reversed";
            await Assert.That(Numbers(link["parameter_range"]!).SequenceEqual(reversed ? parameters.Reverse() : parameters)).IsTrue();
            var chart = Find(model, "pcurves", link["pcurve"]!.GetValue<string>())["geometry"]!;
            var points = chart["poles"]!["points"]!.AsArray();
            var u = points[0]!["u"]!.GetValue<double>();
            angles.Add(u);
            await Assert.That(points[1]!["u"]!.GetValue<double>()).IsEqualTo(u);
            await Assert.That(points[0]!["v"]!.GetValue<double>()).IsEqualTo(0);
            await Assert.That(points[1]!["v"]!.GetValue<double>()).IsEqualTo(Height);
        }
        await Assert.That(angles.Order().SequenceEqual(new[] { 0d, Math.Tau })).IsTrue();

        var read = CadIrGeometryReader.ReadBodies(bytes);
        await Assert.That(read.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var region = read.Regions.Single();
        var restored = region.Record;
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        var restoredFace = restored.Faces[region.FaceOrigins.IndexOf($"{Prefix}:face#{wall}")];
        var label = restoredFace.SurfaceLabel as ConeSurfaceRecord ?? throw new InvalidOperationException("The restored wall has no cone label.");
        await Assert.That(label.RadiusAtOrigin).IsEqualTo(radius);
        await Assert.That(label.HalfAngleRadians).IsEqualTo(halfAngle);
        var trims = restored.Loops[restoredFace.Loops.Single()].Trims;
        await Assert.That(trims.Length).IsEqualTo(4);
        await Assert.That(trims.All(trim => !trim.SingularVertex.HasValue)).IsTrue();
        var body = BrepConverter.ToKernel(restored, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((3, 3, 2));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        for (var edge = 0; edge < body.Edges.Length; edge++)
            await Assert.That(body.GetRadialEdgeUses(new(edge)).Length).IsEqualTo(2);

        var area = Math.PI * (radius * radius + topRadius * topRadius + (radius + topRadius) * double.Hypot(Height, topRadius - radius));
        var volume = Math.PI * Height / 3 * (radius * radius + radius * topRadius + topRadius * topRadius);
        await Assert.That(body.GetSurfaceArea(1e-7)).IsEqualTo(area).Within(1e-7);
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(volume).Within(1e-7);
    }

    /// <summary>Retains the generic frustum wall when the label, a rim or the placement fails the analytic proof.</summary>
    [Test]
    [Arguments("wrong-angle")]
    [Arguments("different-rim")]
    [Arguments("far-origin")]
    public async Task Should_keep_the_generic_wall_when_the_frustum_proof_fails(string reason)
    {
        var frame = reason == "far-origin" ? Frame3d.Identity.Translate(new(1 << 24, 0, 0)) : Frame3d.Identity;
        var source = BrepConverter.ToRecord(BrepPrimitives.CreateCone(frame, 5, 2, Height));
        var wall = FindWall(source);
        var face = source.Faces[wall];
        if (reason == "wrong-angle")
        {
            var label = (ConeSurfaceRecord)face.SurfaceLabel!;
            source = source with { Faces = source.Faces.SetItem(wall, face with { SurfaceLabel = label with { HalfAngleRadians = -label.HalfAngleRadians } }) };
        }
        else if (reason == "different-rim")
        {
            var index = source.Loops[face.Loops.Single()].Trims[2].Edge!.Value;
            var edge = source.Edges[index];
            var spline = (SplineCurveRecord)edge.Curve;
            var point = spline.Controls[1] with { X = spline.Controls[1].X + Math.ScaleB(1, -34) };
            var changed = spline with { Controls = spline.Controls.SetItem(1, point) };
            source = source with { Edges = source.Edges.SetItem(index, edge with { Curve = changed }) };
        }

        var bytes = CadIrGeometryWriter.WriteBody(source, Prefix);
        await Assert.That(WallGeometry(ReadModel(bytes), wall)["kind"]!.GetValue<string>()).IsEqualTo("nurbs");
        await Assert.That(bytes.SequenceEqual(CadIrGeometryWriter.WriteBody(WithoutLabel(source, wall), Prefix))).IsTrue();
    }

    private static int FindWall(BrepRecord source) =>
        Enumerable.Range(0, source.Faces.Length).Single(index => source.Faces[index].SurfaceLabel is ConeSurfaceRecord);

    private static BrepRecord WithoutLabel(BrepRecord source, int wall) =>
        source with { Faces = source.Faces.SetItem(wall, source.Faces[wall] with { SurfaceLabel = null }) };

    private static JsonNode ReadModel(byte[] bytes) => JsonNode.Parse(bytes)!["model"]!;

    private static JsonNode WallGeometry(JsonNode model, int wall) => Find(model, "surfaces", $"{Prefix}:surface#{wall}")["geometry"]!;

    private static JsonNode Find(JsonNode model, string table, string id) =>
        model[table]!.AsArray().Single(row => row!["id"]!.GetValue<string>() == id)!;

    private static IEnumerable<double> Numbers(JsonNode array) => array.AsArray().Select(node => node!.GetValue<double>());

    private static Point3d Point(JsonNode point) => new(point["x"]!.GetValue<double>(), point["y"]!.GetValue<double>(), point["z"]!.GetValue<double>());

    private static Vector3d Vector(JsonNode vector) => new(vector["x"]!.GetValue<double>(), vector["y"]!.GetValue<double>(), vector["z"]!.GetValue<double>());
}
