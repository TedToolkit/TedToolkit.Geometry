// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-cadir/src/tests.rs::a_placed_spindle_torus_is_its_meridian_circle_revolved_and_placed.

using System.Text;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrPlacedSpindleTorusTests
{
    private const double FirstU = .2;
    private const double LastU = .7;
    private static readonly Point3d LocalCenter = new(1, 2, 3);
    private static readonly Point3d TurnedCenter = new(6, 2, 6);
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);

    /// <summary>Restores the exact placed meridian, axis, side, and trims from a bounded spindle torus.</summary>
    [Test]
    [Arguments(false, 5d, false)]
    [Arguments(false, -5d, false)]
    [Arguments(true, 5d, false)]
    [Arguments(true, -5d, false)]
    [Arguments(true, -5d, true)]
    public async Task Should_restore_the_placed_meridian_and_the_authored_side(bool turned, double signedTube, bool inward)
    {
        var fixture = Create(turned ? "turned" : "identity", signedTube, inward);
        var baked = Create(turned ? "baked" : "unplaced", signedTube, inward);
        var expected = CadIrGeometryReader.ReadBodies(Encode(baked.Document));
        await Assert.That(expected.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var bakedBody = BrepConverter.ToKernel(expected.Regions.Single().Record, validateTopology: true);
        var input = Encode(fixture.Document);

        foreach (var imported in new[] { CadIrGeometryReader.ReadBodies(input), CadIrGeometryReader.ReadBodiesRecoveringFaces(input) })
        {
            await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
            var record = imported.Regions.Single().Record;
            record.ValidateTopology(requireMatchingTrimParameters: true);
            var body = BrepConverter.ToKernel(record, validateTopology: true);
            await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo((1, 4, 4));
            await Assert.That(record.Faces[0].FirstSideIsReversed).IsFalse();
            await Assert.That(body.GetSurfaceArea(1e-7)).IsEqualTo(fixture.Area).Within(1e-6);

            var surface = record.Faces[0].SurfaceLabel as PlacedRevolutionSurfaceRecord
                ?? throw new InvalidOperationException("Expected the authored meridian revolution.");
            var circle = surface.Profile as CircleRecord
                ?? throw new InvalidOperationException("Expected an analytic meridian circle.");
            await Assert.That(surface.AxisOrigin).IsEqualTo(CoordinateRecord(fixture.Center));
            await Assert.That(surface.AxisDirection).IsEqualTo(new Coordinate3(0, 0, 1));
            await Assert.That(surface.ProfileParameterFirst).IsFalse();
            var center = turned ? new Coordinate3(6, 4, 6) : new Coordinate3(2, 2, 3);
            var reference = turned ? new Coordinate3(0, 1, 0) : new Coordinate3(1, 0, 0);
            await Assert.That(circle.Center).IsEqualTo(center);
            await Assert.That(circle.XAxis).IsEqualTo(reference);
            await Assert.That(circle.YAxis).IsEqualTo(new Coordinate3(0, 0, 1));
            await Assert.That(circle.Radius).IsEqualTo(turned ? 10d : 5d);

            var point = SurfaceConverter.ToKernel(surface).Evaluate((FirstU + LastU) / 2, fixture.WitnessV);
            await Assert.That(OffsetFrom(point, fixture.Witness).Length).IsLessThan(1e-12);

            var face = body.GetFace(new(0));
            var bakedFace = bakedBody.GetFace(new(0));
            var uses = body.GetLoop(face.Loops[0]).Edges.ToArray();
            var bakedUses = bakedBody.GetLoop(bakedFace.Loops[0]).Edges.ToArray();
            await Assert.That(uses.Length).IsEqualTo(4);
            for (var i = 0; i < uses.Length; i++)
            {
                var use = uses[i];
                await Assert.That(body.GetRadialEdgeUses(use.Edge).Length).IsEqualTo(1);
                await Assert.That(use.IsReversed).IsEqualTo(bakedUses[i].IsReversed);
                await Assert.That(body.GetEdge(use.Edge).Interval).IsEqualTo(bakedBody.GetEdge(bakedUses[i].Edge).Interval);
                foreach (var station in new[] { 0d, .5, 1d })
                {
                    var uv = body.EvaluateParameterCurve(use, station);
                    var bakedUv = bakedBody.EvaluateParameterCurve(bakedUses[i], station);
                    var lifted = face.Surface.Evaluate(uv.X, uv.Y);
                    var bakedLift = bakedFace.Surface.Evaluate(bakedUv.X, bakedUv.Y);
                    await Assert.That(OffsetFrom(lifted, bakedLift).Length).IsLessThan(1e-10);
                    var spatial = body.EvaluateEdgeUse(use, station);
                    await Assert.That(OffsetFrom(lifted, spatial).Length).IsLessThan(1e-10);
                }
            }

            var shell = record.Shells.Single();
            var front = shell.Faces.Single();
            var shellUse = record.Regions.Single().Shells.Single();
            var primary = new BrepFaceUse(new(front.Face), front.IsReversed ^ shellUse.IsReversed);
            await Assert.That(body.Shells.Length).IsEqualTo(1);
            await Assert.That(body.Shells[0].Faces.Length).IsEqualTo(2);
            await Assert.That(body.Shells[0].Faces[0]).IsEqualTo(primary);
            await Assert.That(body.Shells[0].Faces[1]).IsEqualTo(primary with { IsReversed = !primary.IsReversed });
            var validation = body.CheckBrep(BrepValidationLevel.Full);
            await Assert.That(validation.GeometryChecked).IsTrue();
            await Assert.That(validation.IsValid).IsTrue();
        }
    }

    /// <summary>Refuses placements that mirror the meridian frame or scale it unevenly.</summary>
    [Test]
    [Arguments(true, 2d, "mirrors")]
    [Arguments(false, 3d, "scales unevenly")]
    [Arguments(false, 2.0000000000001, "scales unevenly")]
    public async Task Should_refuse_a_non_similarity_placement(bool mirrored, double zScale, string reason)
    {
        var fixture = Create("turned", 5, inward: false);
        var transform = fixture.Document["model"]!["surfaces"]![0]!["geometry"]!["transform"]!;
        if (mirrored)
            transform[0]![1] = 2;
        else
            transform[2]![2] = zScale;
        var input = Encode(fixture.Document);

        foreach (var imported in new[] { CadIrGeometryReader.ReadBodies(input), CadIrGeometryReader.ReadBodiesRecoveringFaces(input) })
        {
            await Assert.That(imported.Regions.ToArray()).IsEmpty();
            await Assert.That(imported.Failures.Single().Message).Contains(reason);
        }
    }

    private static byte[] Encode(JsonObject document) => Encoding.UTF8.GetBytes(document.ToJsonString());
    private static Coordinate3 CoordinateRecord(Point3d point) => new(point.X, point.Y, point.Z);

    private static (JsonObject Document, double Area, Point3d Center, double WitnessV, Point3d Witness) Create(string mode, double signedTube,
        bool inward)
    {
        var turned = mode is "turned" or "baked";
        var center = turned ? TurnedCenter : LocalCenter;
        var reference = turned ? Y : X;
        var tangent = Z.Cross(reference);
        var major = turned ? 2 : 1;
        var minor = Math.Abs(turned ? 2 * signedTube : signedTube);
        var firstV = inward ? Math.PI - .2 : .15;
        var lastV = inward ? Math.PI + .2 : .55;
        var (sinFirst, sinLast) = (Math.Sin(firstV), Math.Sin(lastV));
        var area = minor * (LastU - FirstU) * Math.Abs(major * (lastV - firstV) + minor * (sinLast - sinFirst));

        var model = new JsonObject();
        foreach (var arena in new[] { "bodies", "regions", "shells", "faces", "loops", "coedges", "edges", "vertices",
                     "points", "surfaces", "curves", "subds" })
            model[arena] = new JsonArray();
        var document = new JsonObject
        {
            ["ir_version"] = "10", ["decode_depth"] = "geometry",
            ["units"] = new JsonObject { ["length"] = "millimeter" },
            ["tolerances"] = new JsonObject { ["linear"] = 1e-6, ["angular"] = 1e-10 },
            ["model"] = model, ["native"] = new JsonObject(),
        };

        Put("bodies", "body", new() { ["kind"] = "sheet", ["regions"] = new JsonArray(Id("region")) });
        Put("regions", "region", new() { ["body"] = Id("body"), ["shells"] = new JsonArray(Id("shell")) });
        Put("shells", "shell", new() { ["region"] = Id("region"),
            ["members"] = new JsonArray(new JsonObject { ["kind"] = "face", ["id"] = Id("face") }) });
        Put("faces", "face", new() { ["shell"] = Id("shell"), ["surface"] = Id("surface"), ["sense"] = "forward",
            ["loops"] = new JsonObject { ["classification"] = "classified", ["outer"] = Id("loop"), ["inner"] = new JsonArray() } });
        var ring = new JsonArray();
        Put("loops", "loop", new() { ["face"] = Id("face"),
            ["boundary"] = new JsonObject { ["kind"] = "ring", ["coedges"] = ring } });
        var geometry = mode == "baked" ? Torus(center, reference, major, 2 * signedTube) : Torus(LocalCenter, X, 1, signedTube);
        if (mode != "baked" && mode != "unplaced")
        {
            var transform = mode == "identity"
                ? new JsonArray(new JsonArray(1, 0, 0, 0), new JsonArray(0, 1, 0, 0), new JsonArray(0, 0, 1, 0))
                : new JsonArray(new JsonArray(0, -2, 0, 10), new JsonArray(2, 0, 0, 0), new JsonArray(0, 0, 2, 0));
            geometry = new JsonObject { ["kind"] = "transformed", ["basis"] = geometry, ["transform"] = transform };
        }
        Put("surfaces", "surface", new() { ["geometry"] = geometry });

        var points = new[] { At(FirstU, firstV), At(LastU, firstV), At(LastU, lastV), At(FirstU, lastV) };
        for (var i = 0; i < points.Length; i++)
        {
            Put("points", $"p{i}", new() { ["position"] = Coordinate(points[i]) });
            Put("vertices", $"v{i}", new() { ["point"] = Id($"p{i}"), ["tolerance"] = 1e-7 });
        }

        AddParallel(0, 0, 1, firstV, false);
        AddMeridian(1, 1, 2, LastU, false);
        AddParallel(2, 3, 2, lastV, true);
        AddMeridian(3, 0, 3, FirstU, true);
        var witnessV = (firstV + lastV) / 2;
        return (document, area, center, witnessV, At((FirstU + LastU) / 2, witnessV));

        Vector3d Radial(double u) => Add(Scale(reference, Math.Cos(u)), Scale(tangent, Math.Sin(u)));
        Point3d At(double u, double v) => Along(Along(center, Z, minor * Math.Sin(v)), Radial(u), major + minor * Math.Cos(v));

        void AddParallel(int i, int start, int end, double v, bool reversed)
        {
            var distance = major + minor * Math.Cos(v);
            AddEdge(i, start, end, reversed, Along(center, Z, minor * Math.Sin(v)), Z,
                Scale(reference, Math.Sign(distance)), Math.Abs(distance), FirstU, LastU);
        }

        void AddMeridian(int i, int start, int end, double u, bool reversed)
        {
            var radial = Radial(u);
            AddEdge(i, start, end, reversed, Along(center, radial, major), radial.Cross(Z), radial, minor, firstV, lastV);
        }

        void AddEdge(int i, int start, int end, bool reversed, Point3d origin, Vector3d axis, Vector3d xDirection, double radius,
            double min, double max)
        {
            var edge = $"e{i}";
            var curve = $"c{i}";
            var coedge = $"ce{i}";
            Put("curves", curve, new() { ["geometry"] = new JsonObject
            {
                ["kind"] = "circle", ["center"] = Coordinate(origin), ["axis"] = Coordinate(axis),
                ["ref_direction"] = Coordinate(xDirection), ["radius"] = radius,
            } });
            Put("edges", edge, new() { ["start"] = Id($"v{start}"), ["end"] = Id($"v{end}"), ["tolerance"] = 1e-7,
                ["carrier"] = new JsonObject { ["curve"] = Id(curve), ["param_range"] = new JsonArray(min, max) } });
            Put("coedges", coedge, new() { ["owner_loop"] = Id("loop"), ["edge"] = Id(edge),
                ["sense"] = reversed ? "reversed" : "forward", ["radial_next"] = Id(coedge) });
            ring.Add(Id(coedge));
        }

        void Put(string arena, string id, JsonObject entity)
        {
            entity["id"] = Id(id);
            model[arena]!.AsArray().Add(entity);
        }
    }

    private static JsonObject Torus(Point3d center, Vector3d reference, double major, double minor) => new()
    {
        ["kind"] = "torus", ["center"] = Coordinate(center), ["axis"] = Coordinate(Z),
        ["ref_direction"] = Coordinate(reference), ["major_radius"] = major, ["minor_radius"] = minor,
    };

    private static string Id(string name) => $"toolkit:placed-spindle-{name}";

    private static Point3d Along(Point3d point, Vector3d direction, double factor) =>
        new(point.X + factor * direction.X, point.Y + factor * direction.Y, point.Z + factor * direction.Z);

    private static Vector3d OffsetFrom(Point3d point, Point3d origin) =>
        new(point.X - origin.X, point.Y - origin.Y, point.Z - origin.Z);

    private static Vector3d Scale(Vector3d vector, double factor) =>
        new(vector.X * factor, vector.Y * factor, vector.Z * factor);

    private static Vector3d Add(Vector3d first, Vector3d second) =>
        new(first.X + second.X, first.Y + second.Y, first.Z + second.Z);

    private static JsonObject Coordinate(Point3d value) => Coordinate(value.X, value.Y, value.Z);
    private static JsonObject Coordinate(Vector3d value) => Coordinate(value.X, value.Y, value.Z);
    private static JsonObject Coordinate(double x, double y, double z) => new() { ["x"] = x, ["y"] = y, ["z"] = z };
}
