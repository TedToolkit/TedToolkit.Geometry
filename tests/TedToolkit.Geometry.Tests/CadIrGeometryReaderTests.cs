using System.Collections.Immutable;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrGeometryReaderTests
{
    [Test]
    public async Task Should_read_the_cube_as_a_closed_record_and_preserve_the_carrier_ranges()
    {
        var document = CreateDocument();
        AddCube(document["model"]!.AsObject(), "cube");
        var imported = CadIrGeometryReader.ReadBodies(Encode(document));

        await Assert.That(imported.Failures.IsEmpty).IsTrue();
        var result = imported.Regions.Single();
        var record = result.Record;
        await Assert.That(result.BodyId).IsEqualTo("cube-body");
        await Assert.That(result.RegionId).IsEqualTo("cube-region");
        await Assert.That(result.FaceOrigins).IsEquivalentTo(new[] { "cube-f0", "cube-f1", "cube-f2", "cube-f3", "cube-f4", "cube-f5" });
        await Assert.That(record.Shells.Length).IsEqualTo(1);
        await Assert.That(record.Faces.Length).IsEqualTo(6);
        await Assert.That(record.Edges.Length).IsEqualTo(12);
        await Assert.That(record.Vertices.Length).IsEqualTo(8);
        await Assert.That(record.Edges.All(edge => edge.Start == 3 && edge.End == 13)).IsTrue();
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepOperations.Measure(record).Volume).IsEqualTo(1000).Within(1e-7);
    }

    /// <summary>Checks the oriented limit plane of a near-flat cone and refusal when its apex is beyond tolerance.</summary>
    [Test]
    [Arguments(1d, 1d, true)]
    [Arguments(1d, -1d, true)]
    [Arguments(1e6, 1d, false)]
    public async Task Should_flatten_the_near_right_cone_on_the_cube_top_within_tolerance(double radius, double angleSign, bool accepted)
    {
        // Adapts solidcore-cadir/src/tests.rs::a_cone_of_nearly_a_right_angle_is_read_as_its_plane.
        // The flat-cone rows in step_solid.solidcore.json cover the corresponding STEP behavior.
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddCube(model, "cube");
        Find(model, "surfaces", "cube-s1")["geometry"] = new JsonObject
        {
            ["kind"] = "cone", ["origin"] = Coordinate(5, 5, 10),
            ["axis"] = Coordinate(0, 0, 1), ["ref_direction"] = Coordinate(1, 0, 0),
            ["radius"] = radius, ["ratio"] = 1, ["half_angle"] = angleSign * (Math.PI / 2 - 7e-12),
        };
        Find(model, "faces", "cube-f1")["sense"] = angleSign > 0 ? "reversed" : "forward";

        var imported = CadIrGeometryReader.ReadBodies(Encode(document));
        if (!accepted)
        {
            await Assert.That(imported.Regions.Length).IsEqualTo(0);
            await Assert.That(imported.Failures.Length).IsEqualTo(1);
            return;
        }

        await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var result = imported.Regions.Single();
        var record = result.Record;
        var top = record.Faces[result.FaceOrigins.IndexOf("cube-f1")];
        await Assert.That(top.Plane).IsEqualTo(new PlaneSurfaceRecord(new(5, 5, 10), new(1, 0, 0), new(0, 1, 0)));
        await Assert.That(top.FirstSideIsReversed).IsFalse();
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        var measure = BrepOperations.Measure(record);
        await Assert.That(measure.SurfaceArea).IsEqualTo(600d).Within(1e-7);
        await Assert.That(measure.Volume).IsEqualTo(1000d).Within(1e-7);
    }

    [Test]
    public async Task Should_keep_valid_regions_when_other_regions_reference_missing_or_unsupported_geometry()
    {
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddCube(model, "missing");
        AddCube(model, "valid");
        AddCube(model, "unsupported");
        var broken = model["faces"]!.AsArray().First(face => face!["id"]!.GetValue<string>() == "missing-f0")!;
        broken["surface"] = "absent-plane";
        var unsupported = model["curves"]!.AsArray().First(curve => curve!["id"]!.GetValue<string>()!.StartsWith("unsupported-", StringComparison.Ordinal))!;
        unsupported["geometry"]!["kind"] = "other";
        var imported = CadIrGeometryReader.ReadBodies(Encode(document));

        await Assert.That(imported.Regions.Single().RegionId).IsEqualTo("valid-region");
        await Assert.That(imported.Failures.Select(failure => failure.RegionId).ToArray())
            .IsEquivalentTo(new[] { "missing-region", "unsupported-region" });
        await Assert.That(imported.Failures.Single(failure => failure.RegionId == "missing-region").Message).Contains("absent-plane");
        await Assert.That(imported.Failures.Single(failure => failure.RegionId == "unsupported-region").Message).Contains("curve carrier");
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    public async Task Should_recover_only_named_faces_and_keep_the_rest_of_the_shell(bool secondFailure, bool invalidRadial)
    {
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddCube(model, "cube");
        var coedges = model["coedges"]!.AsArray();
        var missing = coedges[0]!["id"]!.GetValue<string>();
        coedges.RemoveAt(0);
        if (secondFailure)
            Find(model, "faces", "cube-f1")["surface"] = "missing-top-plane";
        if (invalidRadial)
            coedges.First(use => use!["radial_next"]!.GetValue<string>() == missing)!["radial_next"] = "unrelated-coedge";

        var wire = Encode(document);
        var strict = CadIrGeometryReader.ReadBodies(wire);
        await Assert.That(strict.Regions.IsEmpty).IsTrue();
        await Assert.That(strict.Failures.Single().Message).Contains(missing);

        var import = CadIrGeometryReader.ReadBodiesRecoveringFaces(wire);
        if (invalidRadial)
        {
            await Assert.That(import.Regions.IsEmpty).IsTrue();
            await Assert.That(import.Failures.Single().Message).Contains(missing);
            return;
        }

        await Assert.That(import.Failures.IsEmpty).IsTrue();
        var patch = import.Regions.Single();
        var omission = patch.OmittedFaces[0];
        await Assert.That(omission.FaceId).IsEqualTo("cube-f0");
        await Assert.That(omission.Message).Contains(missing);
        await Assert.That(patch.OmittedFaces.Length).IsEqualTo(secondFailure ? 2 : 1);
        if (secondFailure)
        {
            await Assert.That(patch.OmittedFaces[1].FaceId).IsEqualTo("cube-f1");
            await Assert.That(patch.OmittedFaces[1].Message).Contains("missing-top-plane");
        }
        await Assert.That(patch.FaceOrigins.ToArray()).IsEquivalentTo(secondFailure
            ? new[] { "cube-f2", "cube-f3", "cube-f4", "cube-f5" }
            : new[] { "cube-f1", "cube-f2", "cube-f3", "cube-f4", "cube-f5" });
        patch.Record.ValidateTopology(requireMatchingTrimParameters: true);
        var measure = BrepOperations.Measure(patch.Record);
        await Assert.That(measure.SolidCount).IsEqualTo(0);
        await Assert.That(measure.SurfaceArea).IsEqualTo(secondFailure ? 400 : 500).Within(1e-7);
    }

    [Test]
    public async Task Should_keep_a_closed_cavity_when_an_outer_face_is_omitted()
    {
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddCube(model, "outer");
        AddCube(model, "cavity", 2, new(1, 1, 1));
        model["bodies"]!.AsArray().RemoveAt(1);
        model["regions"]!.AsArray().RemoveAt(1);
        model["regions"]![0]!["shells"]!.AsArray().Add("cavity-shell");
        model["shells"]![1]!["region"] = "outer-region";
        Find(model, "faces", "outer-f0")["surface"] = "missing-plane";

        var import = CadIrGeometryReader.ReadBodiesRecoveringFaces(Encode(document));
        await Assert.That(import.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var part = import.Regions.Single();
        part.Record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(part.OmittedFaces.Single().FaceId).IsEqualTo("outer-f0");
        await Assert.That(part.Record.Shells.Length).IsEqualTo(2);
        await Assert.That(part.Record.Faces.Length).IsEqualTo(11);
        await Assert.That(part.Record.Regions.Count(region => region.IsVoid)).IsEqualTo(1);
    }

    /// <summary>Preserves a cavity on face recovery when the general region was authored closed.</summary>
    [Test]
    [Arguments("shared", false, true)]
    [Arguments("shared", true, false)]
    [Arguments("split", false, true)]
    [Arguments("split", true, false)]
    [Arguments("distinct-carriers", false, false)]
    [Arguments("malformed", false, false)]
    public async Task Should_recover_a_general_region_using_its_authored_shell_closure(string edgeForm, bool authoredOpen, bool expectedVoid)
    {
        // Replays solidcore-cadir/src/write/tests.rs::a_general_bodys_cavity_stays_a_void_when_its_outer_shell_writes_an_edge_twice.
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddCube(model, "outer");
        AddCube(model, "cavity", 4, new(3, 3, 3));
        AddCube(model, "sheet", 1, new(20, 0, 0));
        OpenShell("sheet", "sheet-f3");
        CombineShells(model, "outer", "cavity", "general");
        model["bodies"]![0]!["regions"]!.AsArray().Add("sheet-region");
        model["bodies"]!.AsArray().RemoveAt(1);
        Find(model, "regions", "sheet-region")["body"] = "outer-body";
        if (authoredOpen)
            OpenShell("outer", "outer-f3");
        if (edgeForm != "shared")
            AuthorTwinRings();

        var intact = CadIrGeometryReader.ReadBodies(Encode(document));
        var plane = Find(model, "surfaces", "outer-s0")["geometry"]!;
        plane["origin"]!["z"] = -5d;
        var bytes = Encode(document);
        if (edgeForm == "malformed")
        {
            await Assert.That(intact.Regions.Single().RegionId).IsEqualTo("sheet-region");
            await Assert.That(intact.Failures.Single().Message).Contains("radial coedge ring does not match");
            var refused = CadIrGeometryReader.ReadBodiesRecoveringFaces(bytes);
            await Assert.That(refused.Failures.Single().RegionId).IsEqualTo("outer-region");
            var sibling = refused.Regions.Single();
            await Assert.That(sibling.RegionId).IsEqualTo("sheet-region");
            await Assert.That(sibling.Record.Faces.Length).IsEqualTo(5);
            await Assert.That(sibling.OmittedFaces.Length).IsEqualTo(0);
            return;
        }

        await Assert.That(intact.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        await Assert.That(intact.Regions.Select(region => region.RegionId).ToArray())
            .IsEquivalentTo(new[] { "outer-region", "sheet-region" });
        var intactOuter = intact.Regions.Single(region => region.RegionId == "outer-region");
        await Assert.That(intactOuter.Record.Regions.Count(region => region.IsVoid)).IsEqualTo(authoredOpen ? 0 : 1);
        await Assert.That(intactOuter.Record.Edges.Length).IsEqualTo(24);

        var strict = CadIrGeometryReader.ReadBodies(bytes);
        await Assert.That(strict.Regions.Single().RegionId).IsEqualTo("sheet-region");
        await Assert.That(strict.Failures.Single().RegionId).IsEqualTo("outer-region");

        var recovered = CadIrGeometryReader.ReadBodiesRecoveringFaces(bytes);
        await Assert.That(recovered.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        await Assert.That(recovered.Regions.Length).IsEqualTo(2);
        var part = recovered.Regions.Single(region => region.RegionId == "outer-region");
        var sheet = recovered.Regions.Single(region => region.RegionId == "sheet-region");
        part.Record.ValidateTopology(requireMatchingTrimParameters: true);
        sheet.Record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(part.OmittedFaces.Single().FaceId).IsEqualTo("outer-f0");
        await Assert.That(part.Record.Faces.Length).IsEqualTo(authoredOpen ? 10 : 11);
        await Assert.That(part.Record.Edges.Length).IsEqualTo(authoredOpen ? 23 : 24);
        await Assert.That(part.Record.Shells.Length).IsEqualTo(2);
        await Assert.That(part.Record.Regions.Length).IsEqualTo(2);
        var inside = part.Record.Regions.Single(region => !region.IsExterior);
        await Assert.That(inside.Shells.Single().Shell).IsEqualTo(1);
        await Assert.That(inside.IsVoid).IsEqualTo(expectedVoid);
        await Assert.That(part.Record.Shells[1].Faces.All(face => face.IsReversed == expectedVoid)).IsTrue();
        await Assert.That(sheet.OmittedFaces.Length).IsEqualTo(0);
        await Assert.That(sheet.Record.Faces.Length).IsEqualTo(5);
        await Assert.That(sheet.Record.Shells.Length).IsEqualTo(1);
        await Assert.That(sheet.Record.Regions.Single().IsExterior).IsTrue();

        void OpenShell(string prefix, string faceId)
        {
            var members = Find(model, "shells", $"{prefix}-shell")["members"]!.AsArray();
            members.Remove(members.Single(member => member!["id"]!.GetValue<string>() == faceId));
            foreach (var removed in FaceCoedges(faceId))
            {
                var remaining = removed["radial_next"]!.GetValue<string>();
                Find(model, "coedges", remaining)["radial_next"] = remaining;
            }
        }

        void AuthorTwinRings()
        {
            var refusedEdges = FaceCoedges("outer-f0").Select(use => use["edge"]!.GetValue<string>()).ToHashSet();
            var moved = FaceCoedges("outer-f1").First(use => !refusedEdges.Contains(use["edge"]!.GetValue<string>()));
            var edge = moved["edge"]!.GetValue<string>();
            var other = Find(model, "coedges", moved["radial_next"]!.GetValue<string>());
            moved["radial_next"] = moved["id"]!.GetValue<string>();
            other["radial_next"] = other["id"]!.GetValue<string>();
            if (edgeForm == "malformed")
                return;

            const string twinId = "test:twin:edge#0";
            var twin = Find(model, "edges", edge).DeepClone().AsObject();
            twin["id"] = twinId;
            if (edgeForm == "distinct-carriers")
            {
                // Converted carriers compare equal, but the source declares two different curve IDs.
                const string curveId = "test:twin:curve#0";
                var carrier = twin["carrier"]!;
                var curve = Find(model, "curves", carrier["curve"]!.GetValue<string>()).DeepClone().AsObject();
                curve["id"] = curveId;
                model["curves"]!.AsArray().Add(curve);
                carrier["curve"] = curveId;
            }
            model["edges"]!.AsArray().Add(twin);
            moved["edge"] = twinId;
        }

        IEnumerable<JsonNode> FaceCoedges(string faceId)
        {
            var face = Find(model, "faces", faceId);
            var loop = Find(model, "loops", face["loops"]!["outer"]!.GetValue<string>());
            return loop["boundary"]!["coedges"]!.AsArray().Select(use => Find(model, "coedges", use!.GetValue<string>()));
        }
    }

    [Test]
    [Arguments("shared-chart")]
    [Arguments("opposite-endpoints")]
    [Arguments("different-chart")]
    public async Task Should_join_twin_edge_occurrences_with_the_same_bounded_carrier(string shape)
    {
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddCube(model, "cube", 1);
        var edges = model["edges"]!.AsArray();
        var pairs = model["coedges"]!.AsArray().Select(use => use!.AsObject())
            .GroupBy(use => use["edge"]!.GetValue<string>()).ToArray();
        var changed = false;
        foreach (var pair in pairs)
        {
            var a = pair.First();
            var b = pair.Last();
            a["radial_next"] = a["id"]!.GetValue<string>();
            b["radial_next"] = b["id"]!.GetValue<string>();
            var alias = Find(model, "edges", pair.Key).DeepClone().AsObject();
            alias["id"] = pair.Key + "-alias";
            alias["tolerance"] = 2e-7;
            if (shape == "opposite-endpoints")
            {
                var start = alias["start"]!.GetValue<string>();
                alias["start"] = alias["end"]!.GetValue<string>();
                alias["end"] = start;
            }
            if (shape == "different-chart" && !changed)
            {
                changed = true;
                var carrier = alias["carrier"]!;
                var curve = Find(model, "curves", carrier["curve"]!.GetValue<string>()).DeepClone().AsObject();
                var replacement = curve["id"]!.GetValue<string>() + "-new-chart";
                curve["id"] = replacement;
                var origin = curve["geometry"]!["origin"]!;
                var direction = curve["geometry"]!["direction"]!;
                foreach (var component in new[] { "x", "y", "z" })
                    origin[component] = origin[component]!.GetValue<double>() - direction[component]!.GetValue<double>();
                carrier["curve"] = replacement;
                carrier["param_range"] = new JsonArray(4, 5);
                model["curves"]!.AsArray().Add(curve);
            }
            edges.Add(alias);
            b["edge"] = alias["id"]!.GetValue<string>();
        }

        var imported = CadIrGeometryReader.ReadBodies(Encode(document));
        if (shape == "different-chart")
        {
            await Assert.That(imported.Failures.Single().Message).Contains("open boundary");
            await Assert.That(imported.Regions.IsEmpty).IsTrue();
            return;
        }

        await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var record = imported.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var native = (await SolidCoreReference.ReadObservations("step_solid", "TEDTOOLKIT_STEP_SOLID_SOLIDCORE_REFERENCE"))["twin-box"];
        double[] counts = [record.Vertices.Length, record.Edges.Length, record.Faces.Length, record.Shells.Length, record.Regions.Length];
        await Assert.That(counts.SequenceEqual(native[..5])).IsTrue();
        await Assert.That(record.Edges.All(edge => edge.Tolerance == 2e-7)).IsTrue();
        var measure = BrepOperations.Measure(record);
        await Assert.That(measure.SurfaceArea).IsEqualTo(native[5]).Within(1e-8);
        await Assert.That(measure.Volume).IsEqualTo(native[6]).Within(1e-8);
    }

    [Test]
    public async Task Should_require_the_wire_version_used_by_the_pinned_cadir_adapter()
    {
        var document = CreateDocument();
        document["ir_version"] = "4";
        await Assert.That(() => CadIrGeometryReader.ReadBodies(Encode(document))).Throws<NotSupportedException>();
    }

    [Test]
    [Arguments("classified")]
    [Arguments("hole-first")]
    [Arguments("ambiguous")]
    public async Task Should_admit_a_planar_sheet_with_a_hole_and_a_unique_outer_ring(string classification)
    {
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        int[] hole = classification == "ambiguous" ? [4, 5, 7, 6] : [4, 6, 7, 5];
        AddPlanarBody(model, "sheet", "sheet",
            [new(0, 0, 0), new(10, 0, 0), new(0, 10, 0), new(10, 10, 0),
                new(3, 3, 0), new(7, 3, 0), new(3, 7, 0), new(7, 7, 0)],
            [([[0, 1, 3, 2], hole], new(1, 0, 0), new(0, 0, 1))]);
        if (classification != "classified")
            Find(model, "faces", "sheet-f0")["loops"] = new JsonObject
            {
                ["classification"] = "unspecified", ["loops"] = new JsonArray("sheet-l0-1", "sheet-l0-0"),
            };
        var imported = CadIrGeometryReader.ReadBodies(Encode(document));
        if (classification == "ambiguous")
        {
            await Assert.That(imported.Regions.IsEmpty).IsTrue();
            await Assert.That(imported.Failures.Single().Message).Contains("multiple counterclockwise");
            return;
        }
        await Assert.That(imported.Failures.IsEmpty).IsTrue();
        var record = imported.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Regions.Length).IsEqualTo(1);
        await Assert.That(record.Faces.Single().Loops.Length).IsEqualTo(2);
        await Assert.That(record.Edges.Length).IsEqualTo(8);
        await Assert.That(record.Edges.Count(edge => edge.End == 7)).IsEqualTo(4);
        var measured = BrepOperations.Measure(record);
        await Assert.That(measured.SurfaceArea).IsEqualTo(84).Within(1e-8);
        await Assert.That(measured.SolidCount).IsEqualTo(0);
        var restored = await RoundTrip(record, "sheet");
        await Assert.That(restored.Faces.Single().Loops.Length).IsEqualTo(2);
        await Assert.That(BrepOperations.Measure(restored).SurfaceArea).IsEqualTo(84).Within(1e-8);
    }

    [Test]
    public async Task Should_preserve_a_cavity_inside_a_planar_solid_region()
    {
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddCube(model, "outer");
        AddCube(model, "cavity", 2, new(1, 1, 1));
        model["bodies"]!.AsArray().RemoveAt(1);
        model["regions"]!.AsArray().RemoveAt(1);
        model["regions"]![0]!["shells"]!.AsArray().Add("cavity-shell");
        model["shells"]![1]!["region"] = "outer-region";
        var imported = CadIrGeometryReader.ReadBodies(Encode(document));

        await Assert.That(imported.Failures.IsEmpty).IsTrue();
        var record = imported.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Shells.Length).IsEqualTo(2);
        await Assert.That(record.Faces.Length).IsEqualTo(12);
        var measured = BrepOperations.Measure(record);
        await Assert.That(measured.Volume).IsEqualTo(992).Within(1e-8);
        await Assert.That(measured.VoidCount).IsEqualTo(1);
        var restored = await RoundTrip(record, "cavity");
        var roundTripMeasurement = BrepOperations.Measure(restored);
        await Assert.That(roundTripMeasurement.Volume).IsEqualTo(992).Within(1e-8);
        await Assert.That(roundTripMeasurement.VoidCount).IsEqualTo(1);
    }

    [Test]
    [Arguments(1d, true)]
    [Arguments(2d, false)]
    [Arguments(-1d, false)]
    public async Task Should_return_only_a_proper_rigid_body_placement_alongside_local_geometry(double zScale, bool supported)
    {
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddCube(model, "cube");
        model["bodies"]![0]!["transform"] = new JsonArray(
            new JsonArray(0, -1, 0, 5), new JsonArray(1, 0, 0, 2), new JsonArray(0, 0, zScale, 3));
        var imported = CadIrGeometryReader.ReadBodies(Encode(document));
        if (!supported)
        {
            await Assert.That(imported.Regions.IsEmpty).IsTrue();
            await Assert.That(imported.Failures.Single().Message).Contains("proper rigid transform");
            return;
        }
        await Assert.That(imported.Failures.IsEmpty).IsTrue();
        var region = imported.Regions.Single();
        var world = region.Placement!.Value.ToWorld(new Point3d(1, 0, 0));
        await Assert.That(world).IsEqualTo(new Point3d(5, 3, 3));
        await Assert.That(BrepOperations.Measure(region.Record).Volume).IsEqualTo(1000).Within(1e-8);
    }

    [Test]
    [Arguments(false, 2d, true)]
    [Arguments(true, 3d, true)]
    [Arguments(false, 2d, false)]
    [Arguments(true, 3d, false)]
    public async Task Should_preserve_the_unwrapped_angle_of_a_closed_conic_edge(bool ellipse, double major, bool explicitRange)
    {
        const double start = .21;
        const double minor = 2;
        var end = start + Math.Tau;
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        Add("bodies", "body", new() { ["kind"] = "sheet", ["regions"] = new JsonArray("region") });
        Add("regions", "region", new() { ["body"] = "body", ["shells"] = new JsonArray("shell") });
        Add("shells", "shell", new() { ["region"] = "region",
            ["members"] = new JsonArray(new JsonObject { ["kind"] = "face", ["id"] = "face" }) });
        Add("faces", "face", new() { ["shell"] = "shell", ["surface"] = "plane", ["sense"] = "forward",
            ["loops"] = new JsonObject { ["classification"] = "classified", ["outer"] = "loop", ["inner"] = new JsonArray() } });
        Add("surfaces", "plane", new() { ["geometry"] = new JsonObject
            { ["kind"] = "plane", ["origin"] = Coordinate(0, 0, 0), ["normal"] = Coordinate(0, 0, 1), ["u_axis"] = Coordinate(1, 0, 0) } });
        Add("loops", "loop", new() { ["face"] = "face", ["boundary"] = new JsonObject { ["kind"] = "ring", ["coedges"] = new JsonArray("use") } });
        Add("coedges", "use", new() { ["owner_loop"] = "loop", ["edge"] = "edge", ["sense"] = "forward", ["radial_next"] = "use" });
        var carrier = new JsonObject { ["curve"] = "conic" };
        if (explicitRange)
            carrier["param_range"] = new JsonArray(start, end);
        Add("edges", "edge", new() { ["start"] = "vertex", ["end"] = "vertex", ["carrier"] = carrier });
        Add("vertices", "vertex", new() { ["point"] = "point" });
        Add("points", "point", new() { ["position"] = Coordinate(4 + major * Math.Cos(start), 2 + minor * Math.Sin(start), 0) });
        var geometry = new JsonObject { ["kind"] = ellipse ? "ellipse" : "circle", ["center"] = Coordinate(4, 2, 0), ["axis"] = Coordinate(0, 0, 1) };
        if (ellipse)
        {
            geometry["major_direction"] = Coordinate(1, 0, 0);
            geometry["major_radius"] = major;
            geometry["minor_radius"] = minor;
        }
        else
        {
            geometry["ref_direction"] = Coordinate(1, 0, 0);
            geometry["radius"] = minor;
        }
        Add("curves", "conic", new() { ["geometry"] = geometry });

        var imported = CadIrGeometryReader.ReadBodies(Encode(document));
        await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var record = imported.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var edge = record.Edges.Single();
        await Assert.That(edge.Start).IsEqualTo(start).Within(1e-12);
        await Assert.That(edge.End).IsEqualTo(end).Within(1e-12);
        await Assert.That(edge.StartVertex).IsEqualTo(edge.EndVertex);
        await Assert.That(edge.Curve.GetType()).IsEqualTo(ellipse ? typeof(EllipseRecord) : typeof(CircleRecord));
        await Assert.That(BrepOperations.Measure(record).SurfaceArea).IsEqualTo(Math.PI * major * minor).Within(2e-5);
        // Give the writer an equivalent conic two turns away, with its longer ellipse axis stored second.
        var phase = Math.Tau * 2 + (ellipse ? Math.PI / 2 : 0);
        CurveRecord writtenCurve = edge.Curve is EllipseRecord e
            ? new EllipseRecord(e.Center, new(0, -1, 0), new(1, 0, 0), minor, major)
            : edge.Curve;
        var shifted = record with { Edges = [edge with { Curve = writtenCurve, Start = start + phase, End = end + phase }] };
        var restored = await RoundTrip(shifted, "conic");
        await Assert.That(restored.Edges.Single().Start).IsEqualTo(start).Within(1e-12);
        await Assert.That(restored.Edges.Single().End).IsEqualTo(end).Within(1e-12);
        await Assert.That(BrepOperations.Measure(restored).SurfaceArea).IsEqualTo(Math.PI * major * minor).Within(2e-5);

        void Add(string arena, string id, JsonObject row)
        {
            row["id"] = id;
            model[arena]!.AsArray().Add(row);
        }
    }

    [Test]
    [Arguments(false, 3.5, true)]
    [Arguments(true, 4d, true)]
    [Arguments(true, 4d, false)]
    public async Task Should_preserve_the_original_pace_of_a_bounded_spline_edge(bool rational, double middleX, bool explicitRange)
    {
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddCube(model, "spline");
        var curve = Find(model, "curves", "spline-c0-1");
        JsonNode[] points = [Coordinate(0, 0, 0), Coordinate(2, 0, 0), Coordinate(10, 0, 0)];
        var poles = rational
            ? new JsonArray(points.Select((point, i) => new JsonObject
                { ["point"] = point, ["weight"] = i == 1 ? .5 : 1 }).ToArray())
            : new JsonArray(points);
        curve["geometry"] = SplineGeometry(new JsonArray(3, 3, 3, 13, 13, 13), poles, rational);
        if (!explicitRange)
            Find(model, "edges", "spline-e0-1")["carrier"]!.AsObject().Remove("param_range");

        var imported = CadIrGeometryReader.ReadBodies(Encode(document));
        await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var record = imported.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var number = Enumerable.Range(0, record.Edges.Length).Single(index => record.Edges[index].Curve is SplineCurveRecord { Degree: 2 });
        var kernel = BrepConverter.ToKernel(record);
        var edge = kernel.GetEdge(new(number));
        await Assert.That(edge.Interval).IsEqualTo(new ParameterInterval(3, 13));
        await Assert.That(edge.Curve.Evaluate(8).X).IsEqualTo(middleX).Within(1e-12);
        await Assert.That(BrepOperations.Measure(record).Volume).IsEqualTo(1000).Within(1e-7);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_restore_the_open_chart_of_a_bounded_spline_or_procedural_sweep(bool procedural)
    {
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddPlanarBody(model, "roof", "sheet",
            [new(0, 0, 0), new(1, 0, 1), new(0, 1, 0), new(1, 1, 1)],
            [([[0, 1, 3, 2]], new(1, 0, 0), new(0, 0, 1))]);
        Find(model, "faces", "roof-f0")["sense"] = "reversed";
        Find(model, "surfaces", "roof-s0")["geometry"] = new JsonObject
        {
            ["kind"] = "nurbs",
            ["u_degree"] = 2,
            ["v_degree"] = 1,
            ["u_knots"] = new JsonArray(-1, 0, 0, 1, 1, 2),
            ["v_knots"] = new JsonArray(0, 0, 1, 1),
            ["u_periodic"] = false,
            ["v_periodic"] = false,
            ["normal_reversed"] = true,
            ["poles"] = new JsonObject { ["form"] = "polynomial", ["rows"] = new JsonArray(
                new JsonArray(Coordinate(0, 0, 0), Coordinate(0, 1, 0)),
                new JsonArray(Coordinate(.5, 0, 0), Coordinate(.5, 1, 0)),
                new JsonArray(Coordinate(1, 0, 1), Coordinate(1, 1, 1))) },
        };
        ReplaceBoundary("0-1", 0);
        ReplaceBoundary("2-3", 1);
        if (procedural)
        {
            model["procedural_surfaces"] = new JsonArray(new JsonObject
            {
                ["id"] = "roof-construction", ["record_bounds"] = null,
                ["definition"] = new JsonObject
                {
                    ["kind"] = "linear_sweep", ["directrix"] = "roof-c0-1", ["direction"] = Coordinate(0, 2, 0),
                },
            });
            Find(model, "faces", "roof-f0")["sense"] = "forward";
            Find(model, "surfaces", "roof-s0")["geometry"] = new JsonObject
            {
                ["kind"] = "procedural", ["construction"] = "roof-construction",
            };
        }

        var imported = CadIrGeometryReader.ReadBodies(Encode(document));
        await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var record = imported.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var face = record.Faces.Single();
        await Assert.That(face.FirstSideIsReversed).IsFalse();
        var surface = SurfaceConverter.ToKernel(face.Surface!);
        var middle = surface.Evaluate(.5, procedural ? .25 : .5);
        await Assert.That(middle.X).IsEqualTo(.5).Within(1e-12);
        await Assert.That(middle.Y).IsEqualTo(.5).Within(1e-12);
        await Assert.That(middle.Z).IsEqualTo(.25).Within(1e-12);
        if (procedural)
        {
            var extrusion = (LinearExtrusionSurfaceRecord)face.SurfaceLabel!;
            await Assert.That(extrusion.TranslationPerUnit).IsEqualTo(new Coordinate3(0, 2, 0));
            await Assert.That(face.ModeledDomain!.Value.VEnd).IsEqualTo(.5).Within(1e-12);
        }
        var area = .5 * Math.Sqrt(5) + .25 * Math.Asinh(2);
        await Assert.That(BrepOperations.Measure(record).SurfaceArea).IsEqualTo(area).Within(1e-5);
        var restored = await RoundTrip(record, "spline");
        await Assert.That(restored.Faces.Single().Surface!.DegreeU).IsEqualTo(2);
        await Assert.That(BrepOperations.Measure(restored).SurfaceArea).IsEqualTo(area).Within(1e-5);

        void ReplaceBoundary(string suffix, double y)
        {
            Find(model, "edges", $"roof-e{suffix}")["carrier"]!["param_range"] = new JsonArray(0, 1);
            Find(model, "curves", $"roof-c{suffix}")["geometry"] = SplineGeometry(new JsonArray(0, 0, 0, 1, 1, 1),
                new JsonArray(Coordinate(0, y, 0), Coordinate(.5, y, 0), Coordinate(1, y, 1)), rational: false);
        }
    }

    [Test]
    public async Task Should_write_shared_topology_and_use_distance_parameters_for_segments()
    {
        var document = CreateDocument();
        AddCube(document["model"]!.AsObject(), "cube");
        var source = CadIrGeometryReader.ReadBodies(Encode(document)).Regions.Single().Record;
        var converted = source with
        {
            Edges = source.Edges.Select(edge => edge with
            {
                Curve = new SegmentRecord(source.Vertices[edge.StartVertex!.Value].Point, source.Vertices[edge.EndVertex!.Value].Point),
                Start = 0,
                End = 1,
            }).ToImmutableArray(),
        };
        var json = CadIrGeometryWriter.WriteBody(converted, "toolkit:solid", "Cube");
        var wire = JsonNode.Parse(json)!;
        var model = wire["model"]!;
        await Assert.That(model["bodies"]![0]!["id"]!.GetValue<string>()).IsEqualTo("toolkit:solid:body#0");
        await Assert.That(model["bodies"]![0]!["name"]!.GetValue<string>()).IsEqualTo("Cube");
        await Assert.That(model["edges"]!.AsArray().Count).IsEqualTo(12);
        await Assert.That(model["coedges"]!.AsArray().Count).IsEqualTo(24);
        await Assert.That(model["curves"]!.AsArray().All(curve => curve!["geometry"]!["kind"]!.GetValue<string>() == "line")).IsTrue();
        await Assert.That(model["pcurves"]!.AsArray().Count).IsEqualTo(24);
        foreach (var row in model["coedges"]!.AsArray())
        {
            var reverse = row!["sense"]!.GetValue<string>() == "reversed";
            var pcurve = row["pcurves"]![0]!;
            var range = pcurve["parameter_range"]!.AsArray().Select(knot => knot!.GetValue<double>()).ToArray();
            await Assert.That(range.SequenceEqual(reverse ? new[] { 10d, 0d } : new[] { 0d, 10d })).IsTrue();
            var definition = Find(model.AsObject(), "pcurves", pcurve["pcurve"]!.GetValue<string>())["geometry"]!;
            var knots = definition["knots"]!.AsArray();
            await Assert.That(knots[0]!.GetValue<double>()).IsEqualTo(0);
            await Assert.That(knots[^1]!.GetValue<double>()).IsEqualTo(10);
        }
        var restored = CadIrGeometryReader.ReadBodies(json).Regions.Single().Record;
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(restored.Edges.All(edge => edge.Start == 0 && edge.End == 10)).IsTrue();
        await Assert.That(BrepOperations.Measure(restored).Volume).IsEqualTo(1000).Within(1e-8);
        await Assert.That(() => CadIrGeometryWriter.WriteBody(source, "bad:prefix:scope")).Throws<ArgumentException>();
    }

    /// <summary>Writes two disjoint boxes in one CADIR document and restores each body's own tolerance.</summary>
    [Test]
    public async Task Should_write_multiple_bodies_with_independent_tolerances()
    {
        // solidcore-cadir/src/write/tests.rs::bodies_keep_their_own_tolerances_in_one_cadir_document.
        const double documentTolerance = 1e-6;
        double[] tolerances = [2e-5, 4.327768888028687e-5];
        var bodies = tolerances.Select((tolerance, i) =>
        {
            var frame = Frame3d.Identity.Translate(new(30 * i, 0, 0));
            var stock = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateBox(frame, 10, 20, 5));
            var record = stock with
            {
                Tolerance = tolerance,
                Edges = [.. stock.Edges.Select(edge => edge with { Tolerance = Math.Max(edge.Tolerance, tolerance) })],
                Vertices = [.. stock.Vertices.Select(vertex => vertex with { Tolerance = Math.Max(vertex.Tolerance, tolerance) })],
            };
            return new CadIrExportBody(record, $"test:body-{i}", $"Box {i}");
        }).ToArray();

        var bytes = CadIrGeometryWriter.WriteBodies(bodies, documentTolerance);
        var document = JsonNode.Parse(bytes)!;
        var model = document["model"]!.AsObject();
        await Assert.That(document["tolerances"]!["linear"]!.GetValue<double>()).IsEqualTo(documentTolerance);
        var bodyRows = model["bodies"]!.AsArray();
        await Assert.That(bodyRows.Count).IsEqualTo(2);
        await Assert.That(model["regions"]!.AsArray().Count).IsEqualTo(2);
        await Assert.That(model["faces"]!.AsArray().Count).IsEqualTo(12);
        await Assert.That(model["edges"]!.AsArray().Count).IsEqualTo(24);
        await Assert.That(model["vertices"]!.AsArray().Count).IsEqualTo(16);

        var imported = CadIrGeometryReader.ReadBodies(bytes);
        await Assert.That(imported.Failures.IsEmpty).IsTrue();
        await Assert.That(imported.Regions.Length).IsEqualTo(2);
        for (var i = 0; i < bodies.Length; i++)
        {
            var prefix = bodies[i].IdPrefix;
            var bodyId = prefix + ":body#0";
            var regionId = prefix + ":region#0";
            var body = bodyRows[i]!;
            await Assert.That(body["id"]!.GetValue<string>()).IsEqualTo(bodyId);
            await Assert.That(body["name"]!.GetValue<string>()).IsEqualTo(bodies[i].Name);
            await Assert.That(body["regions"]!.AsArray().Single()!.GetValue<string>()).IsEqualTo(regionId);
            var region = Find(model, "regions", regionId);
            await Assert.That(region["body"]!.GetValue<string>()).IsEqualTo(bodyId);
            var shellId = region["shells"]!.AsArray().Single()!.GetValue<string>();
            var shell = Find(model, "shells", shellId);
            await Assert.That(shell["region"]!.GetValue<string>()).IsEqualTo(regionId);
            var members = shell["members"]!.AsArray();
            await Assert.That(members.Count).IsEqualTo(6);
            foreach (var member in members)
            {
                var faceId = member!["id"]!.GetValue<string>();
                var face = Find(model, "faces", faceId);
                await Assert.That(faceId.StartsWith(prefix + ":", StringComparison.Ordinal)).IsTrue();
                await Assert.That(face["shell"]!.GetValue<string>()).IsEqualTo(shellId);
                await Assert.That(face["tolerance"]!.GetValue<double>()).IsEqualTo(tolerances[i]);
            }

            var restored = imported.Regions[i];
            await Assert.That(restored.BodyId).IsEqualTo(bodyId);
            await Assert.That(restored.RegionId).IsEqualTo(regionId);
            await Assert.That(restored.Record.Tolerance!.Value).IsEqualTo(tolerances[i]);
            await Assert.That(restored.Record.Edges.All(edge => edge.Tolerance == tolerances[i])).IsTrue();
            await Assert.That(restored.Record.Vertices.All(vertex => vertex.Tolerance == tolerances[i])).IsTrue();
            await Assert.That(restored.Record.Vertices.Min(vertex => vertex.Point.X)).IsEqualTo(30d * i);
            await Assert.That(BrepOperations.Measure(restored.Record).Volume).IsEqualTo(1000).Within(1e-8);
            restored.Record.ValidateTopology(requireMatchingTrimParameters: true);
        }

        var first = bodies[0];
        var single = CadIrGeometryWriter.WriteBody(first.Record, first.IdPrefix, first.Name);
        var sameHeader = CadIrGeometryWriter.WriteBodies([first], tolerances[0]);
        await Assert.That(single.SequenceEqual(sameHeader)).IsTrue();
    }

    /// <summary>Rejects empty or malformed inputs and distinguishes identity prefixes by ordinal case.</summary>
    [Test]
    public async Task Should_validate_multiple_cadir_body_inputs()
    {
        var stock = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 5));
        var first = new CadIrExportBody(stock, "test:part");

        await Assert.That(() => CadIrGeometryWriter.WriteBodies([])).Throws<ArgumentException>();
        await Assert.That(() => CadIrGeometryWriter.WriteBodies([null!])).Throws<ArgumentException>();
        await Assert.That(() => CadIrGeometryWriter.WriteBodies([new(null!, "test:other")])).Throws<ArgumentException>();
        await Assert.That(() => CadIrGeometryWriter.WriteBodies([new(stock, null!)])).Throws<ArgumentNullException>();
        await Assert.That(() => CadIrGeometryWriter.WriteBodies([first, new(stock, "test:part")])).Throws<ArgumentException>();
        await Assert.That(() => CadIrGeometryWriter.WriteBodies([first, new(stock, "bad:prefix:scope")])).Throws<ArgumentException>();
        foreach (var invalid in new[] { 0d, -1d, double.NaN, double.PositiveInfinity })
            await Assert.That(() => CadIrGeometryWriter.WriteBodies([first], invalid)).Throws<ArgumentOutOfRangeException>();

        var bytes = CadIrGeometryWriter.WriteBodies([first, new(stock, "test:Part")]);
        var imported = CadIrGeometryReader.ReadBodies(bytes);
        await Assert.That(imported.Failures.IsEmpty).IsTrue();
        await Assert.That(imported.Regions.Select(region => region.BodyId)
            .SequenceEqual(["test:part:body#0", "test:Part:body#0"])).IsTrue();
    }

    /// <summary>Checks that both named-line directions write the trimmed edge forward and an off-axis label keeps the exact spline.</summary>
    [Test]
    [Arguments(false, 0d)]
    [Arguments(true, 0d)]
    [Arguments(false, .001)]
    public async Task Should_write_a_proved_affine_line_label_in_the_edge_direction(bool reversed, double labelOffset)
    {
        // Adapts solidcore-cadir/src/write/tests.rs::a_line_named_against_its_edge_is_written_turned.
        var document = CreateDocument();
        AddCube(document["model"]!.AsObject(), "cube");
        var source = CadIrGeometryReader.ReadBodies(Encode(document)).Regions.Single().Record;
        var first = new Coordinate3(0, 0, 0);
        var last = new Coordinate3(10, 0, 0);
        var index = Enumerable.Range(0, source.Edges.Length).Single(i =>
            source.Vertices[source.Edges[i].StartVertex!.Value].Point == first &&
            source.Vertices[source.Edges[i].EndVertex!.Value].Point == last);
        var labelStart = first with { Y = labelOffset };
        var labelEnd = last with { Y = labelOffset };
        var changed = source.Edges[index] with
        {
            // The edge stays on [3, 13], inside the affine spline's natural interval [1, 17].
            Curve = new SplineCurveRecord(1, [new(-2, 0, 0), new(14, 0, 0)], [1, 1, 17, 17], []),
            CurveLabel = reversed ? new SegmentRecord(labelEnd, labelStart) : new SegmentRecord(labelStart, labelEnd),
        };
        var record = source with { Edges = source.Edges.SetItem(index, changed) };

        const string prefix = "toolkit:affine";
        var json = CadIrGeometryWriter.WriteBody(record, prefix);
        var model = JsonNode.Parse(json)!["model"]!.AsObject();
        var edgeId = $"{prefix}:edge#{index}";
        var carrier = Find(model, "edges", edgeId)["carrier"]!;
        var geometry = Find(model, "curves", carrier["curve"]!.GetValue<string>())["geometry"]!;
        var line = labelOffset == 0;
        await Assert.That(geometry["kind"]!.GetValue<string>()).IsEqualTo(line ? "line" : "nurbs");
        if (line)
        {
            await Assert.That(geometry["origin"]!["x"]!.GetValue<double>()).IsEqualTo(0d);
            await Assert.That(geometry["direction"]!["x"]!.GetValue<double>()).IsEqualTo(1d);
        }
        double[] range = line ? [0, 10] : [3, 13];
        await Assert.That(Numbers(carrier["param_range"]!).SequenceEqual(range)).IsTrue();
        var uses = model["coedges"]!.AsArray().Where(row => row!["edge"]!.GetValue<string>() == edgeId).ToArray();
        await Assert.That(uses.Length).IsEqualTo(2);
        foreach (var use in uses)
        {
            var pcurve = use!["pcurves"]![0]!;
            var reversedUse = use["sense"]!.GetValue<string>() == "reversed";
            var directedRange = Numbers(pcurve["parameter_range"]!);
            await Assert.That(directedRange.SequenceEqual(reversedUse ? range.Reverse() : range)).IsTrue();
            var definition = Find(model, "pcurves", pcurve["pcurve"]!.GetValue<string>())["geometry"]!;
            var knots = Numbers(definition["knots"]!);
            await Assert.That(knots[0]).IsEqualTo(range[0]);
            await Assert.That(knots[^1]).IsEqualTo(range[1]);
        }

        var reopened = CadIrGeometryReader.ReadBodies(json);
        await Assert.That(reopened.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var restored = reopened.Regions.Single().Record;
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(restored.Faces.Length).IsEqualTo(6);
        await Assert.That(restored.Edges.Length).IsEqualTo(12);
        await Assert.That(restored.Vertices.Length).IsEqualTo(8);
        await Assert.That(BrepOperations.Measure(restored).Volume).IsEqualTo(1000d).Within(1e-7);

        static double[] Numbers(JsonNode values) => [.. values.AsArray().Select(value => value!.GetValue<double>())];
    }

    [Test]
    [Arguments(3.25d, 0d)]
    [Arguments(6d, 4d)]
    public async Task Should_keep_both_authored_pcurves_when_a_remote_line_origin_changes_a_knot(double interior, double roundedOffset)
    {
        const double distance = 9_007_199_254_740_992d;
        const string prefix = "toolkit:remote-line";
        var document = CreateDocument();
        AddCube(document["model"]!.AsObject(), "cube");
        var source = CadIrGeometryReader.ReadBodies(Encode(document)).Regions.Single().Record;
        var start = new Coordinate3(0, 0, 0);
        var end = new Coordinate3(10, 0, 0);
        var index = Enumerable.Range(0, source.Edges.Length).Single(i =>
            source.Vertices[source.Edges[i].StartVertex!.Value].Point == start &&
            source.Vertices[source.Edges[i].EndVertex!.Value].Point == end);
        var edge = source.Edges[index];
        await Assert.That(edge.Start).IsEqualTo(3d);
        await Assert.That(edge.End).IsEqualTo(13d);
        var lineOrigin = new Point3d(-distance, 0, 0);
        var lineDirection = new Vector3d(1, 0, 0);
        await Assert.That(lineOrigin.Along(lineDirection, distance)).IsEqualTo(new Point3d(0, 0, 0));
        await Assert.That(lineOrigin.Along(lineDirection, distance + 10)).IsEqualTo(new Point3d(10, 0, 0));
        await Assert.That(Math.FusedMultiplyAdd(interior - edge.Start, 1, distance) - distance).IsEqualTo(roundedOffset);
        var incidentLoops = source.Shells.Single().Faces.SelectMany(use => source.Faces[use.Face].Loops)
            .Where(loop => source.Loops[loop].Trims.Any(trim => trim.Edge == index)).ToArray();
        await Assert.That(incidentLoops.Length).IsEqualTo(2);
        var baseline = source with
        {
            // The first coedge can remap its knot exactly. The later coedge must retain the original shared chart.
            Loops = [.. source.Loops.Select((loop, i) => incidentLoops.Contains(i)
                ? loop with { Trims = [.. loop.Trims.Select(trim => trim.Edge == index
                    ? InsertKnot(trim, i == incidentLoops[0] ? 7d : interior) : trim)] }
                : loop)],
        };
        var labelled = baseline with
        {
            Edges = baseline.Edges.SetItem(index, edge with { CurveLabel = new SegmentRecord(new(-distance, 0, 0), start) }),
        };
        var expected = JsonNode.Parse(CadIrGeometryWriter.WriteBody(baseline, prefix))!["model"]!.AsObject();
        var json = CadIrGeometryWriter.WriteBody(labelled, prefix);
        var written = JsonNode.Parse(json)!["model"]!.AsObject();
        var edgeId = $"{prefix}:edge#{index}";
        var carrier = Find(written, "edges", edgeId)["carrier"]!;
        var curve = Find(written, "curves", carrier["curve"]!.GetValue<string>());
        await Assert.That(curve["geometry"]!["kind"]!.GetValue<string>()).IsEqualTo("nurbs");
        await Assert.That(carrier["param_range"]![0]!.GetValue<double>()).IsEqualTo(3d);
        await Assert.That(carrier["param_range"]![1]!.GetValue<double>()).IsEqualTo(13d);

        var uses = written["coedges"]!.AsArray().Where(row => row!["edge"]!.GetValue<string>() == edgeId).ToArray();
        await Assert.That(uses.Length).IsEqualTo(2);
        for (var i = 0; i < uses.Length; i++)
        {
            var use = uses[i]!;
            var expectedUse = Find(expected, "coedges", use["id"]!.GetValue<string>());
            var sense = use["sense"]!.GetValue<string>();
            await Assert.That(sense).IsEqualTo(expectedUse["sense"]!.GetValue<string>());
            var reversed = sense == "reversed";
            var link = use["pcurves"]![0]!;
            await Assert.That(JsonNode.DeepEquals(use["pcurves"], expectedUse["pcurves"])).IsTrue();
            await Assert.That(link["parameter_range"]![0]!.GetValue<double>()).IsEqualTo(reversed ? 13d : 3d);
            await Assert.That(link["parameter_range"]![1]!.GetValue<double>()).IsEqualTo(reversed ? 3d : 13d);
            var pcurveId = link["pcurve"]!.GetValue<string>();
            var geometry = Find(written, "pcurves", pcurveId)["geometry"]!;
            await Assert.That(JsonNode.DeepEquals(geometry, Find(expected, "pcurves", pcurveId)["geometry"])).IsTrue();
            await Assert.That(geometry["knots"]![2]!.GetValue<double>()).IsEqualTo(i == 0 ? 7d : interior);
            await Assert.That(geometry["poles"]!["points"]!.AsArray().Count).IsEqualTo(3);
        }

        var reopened = CadIrGeometryReader.ReadBodies(json);
        await Assert.That(reopened.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var restored = reopened.Regions.Single().Record;
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepOperations.Measure(restored).Volume).IsEqualTo(1000d).Within(1e-7);

        TrimRecord InsertKnot(TrimRecord trim, double knot)
        {
            var controls = ((SplineCurve2dRecord)trim.ParameterCurve).Controls;
            var first = controls[0];
            var last = controls[^1];
            var along = (knot - edge.Start) / (edge.End - edge.Start);
            var middle = new Coordinate2(Math.FusedMultiplyAdd(last.X - first.X, along, first.X),
                Math.FusedMultiplyAdd(last.Y - first.Y, along, first.Y));
            return trim with
            {
                ParameterCurve = new SplineCurve2dRecord(1, [first, middle, last], [edge.Start, edge.Start, knot, edge.End, edge.End]),
                ParameterInterval = null,
            };
        }
    }

    [Test]
    public async Task Should_keep_the_affine_spline_when_its_line_label_would_exceed_an_incident_face_tolerance()
    {
        const double edgeY = 4e-7;
        const double labelY = 1.3e-6;
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddCube(model, "cube", start: new(0, edgeY, 0));
        Find(model, "surfaces", "cube-s2")["geometry"]!["origin"] = Coordinate(0, 0, 0);
        var imported = CadIrGeometryReader.ReadBodies(Encode(document));
        await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var source = imported.Regions.Single().Record;
        var first = new Coordinate3(0, edgeY, 0);
        var last = new Coordinate3(10, edgeY, 0);
        var index = Enumerable.Range(0, source.Edges.Length).Single(i =>
            source.Vertices[source.Edges[i].StartVertex!.Value].Point == first &&
            source.Vertices[source.Edges[i].EndVertex!.Value].Point == last);
        var edge = source.Edges[index] with
        {
            CurveLabel = new SegmentRecord(first with { Y = labelY }, last with { Y = labelY }),
        };
        var record = source with { Edges = source.Edges.SetItem(index, edge) };
        var json = CadIrGeometryWriter.WriteBody(record, "toolkit:face-budget");
        var written = JsonNode.Parse(json)!["model"]!.AsObject();
        var carrier = Find(written, "edges", $"toolkit:face-budget:edge#{index}")["carrier"]!;
        var curve = Find(written, "curves", carrier["curve"]!.GetValue<string>());
        await Assert.That(curve["geometry"]!["kind"]!.GetValue<string>()).IsEqualTo("nurbs");
        await Assert.That(carrier["param_range"]![0]!.GetValue<double>()).IsEqualTo(edge.Start);
        await Assert.That(carrier["param_range"]![1]!.GetValue<double>()).IsEqualTo(edge.End);

        var reopened = CadIrGeometryReader.ReadBodies(json);
        await Assert.That(reopened.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var restored = reopened.Regions.Single().Record;
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(restored.Faces.Length).IsEqualTo(6);
        await Assert.That(restored.Edges.Length).IsEqualTo(12);
    }

    [Test]
    public async Task Should_keep_the_affine_spline_when_a_positive_line_range_decodes_to_one_point()
    {
        const double origin = 9_007_199_254_740_992d;
        var document = CreateDocument();
        AddPlanarBody(document["model"]!.AsObject(), "sheet", "sheet",
            [new(0, 0, 0), new(2, 0, 0), new(0, 2, 0), new(2, 2, 0)],
            [([[0, 1, 3, 2]], new(1, 0, 0), new(0, 0, 1))]);
        var source = CadIrGeometryReader.ReadBodies(Encode(document)).Regions.Single().Record;
        var index = Enumerable.Range(0, source.Edges.Length).Single(i =>
            source.Vertices[source.Edges[i].StartVertex!.Value].Point == new Coordinate3(0, 0, 0) &&
            source.Vertices[source.Edges[i].EndVertex!.Value].Point == new Coordinate3(2, 0, 0));
        var lineOrigin = new Point3d(origin, origin, 0);
        var labelEnd = new Point3d(origin + 2, origin + 4, 0);
        var endVertex = new Point3d(origin + 2, origin, 0);
        await Assert.That(labelEnd.OffsetFrom(lineOrigin).TryNormalizeDirection(out var direction)).IsTrue();
        var last = endVertex.GetSignedProjection(lineOrigin, direction);
        await Assert.That(last > 0).IsTrue();
        await Assert.That(lineOrigin.Along(direction, last)).IsEqualTo(lineOrigin);

        var plane = (PlaneSurfaceRecord)source.Faces.Single().Plane!;
        var record = source with
        {
            Vertices = [.. source.Vertices.Select(vertex => vertex with { Point = Shift(vertex.Point) })],
            Edges = [.. source.Edges.Select((edge, i) => edge with
            {
                Curve = ShiftSpline((SplineCurveRecord)edge.Curve),
                CurveLabel = i == index ? new SegmentRecord(new(origin, origin, 0), new(origin + 2, origin + 4, 0)) : null,
                Tolerance = i == index ? 32 : edge.Tolerance,
            })],
            Faces = [source.Faces[0] with { Plane = plane with { Origin = Shift(plane.Origin) } }],
        };
        var json = CadIrGeometryWriter.WriteBody(record, "toolkit:line-collapse");
        var written = JsonNode.Parse(json)!["model"]!.AsObject();
        var carrier = Find(written, "edges", $"toolkit:line-collapse:edge#{index}")["carrier"]!;
        var curve = Find(written, "curves", carrier["curve"]!.GetValue<string>());
        await Assert.That(curve["geometry"]!["kind"]!.GetValue<string>()).IsEqualTo("nurbs");
        await Assert.That(carrier["param_range"]![0]!.GetValue<double>()).IsEqualTo(record.Edges[index].Start);
        await Assert.That(carrier["param_range"]![1]!.GetValue<double>()).IsEqualTo(record.Edges[index].End);

        static Coordinate3 Shift(Coordinate3 point) => point with { X = point.X + origin, Y = point.Y + origin };
        static SplineCurveRecord ShiftSpline(SplineCurveRecord spline) =>
            spline with { Controls = [.. spline.Controls.Select(Shift)] };
    }

    [Test]
    public async Task Should_map_the_authored_affine_plane_trims_to_the_orthonormal_wire_chart()
    {
        var document = CreateDocument();
        AddPlanarBody(document["model"]!.AsObject(), "sheet", "sheet",
            [new(0, 0, 0), new(10, 0, 0), new(0, 10, 0), new(10, 10, 0)],
            [([[0, 1, 3, 2]], new(1, 0, 0), new(0, 0, 1))]);
        var original = CadIrGeometryReader.ReadBodies(Encode(document)).Regions.Single().Record;
        var face = original.Faces.Single();
        var loop = original.Loops.Single();
        var skewed = original with
        {
            Faces = [face with { Plane = new PlaneSurfaceRecord(new(0, 0, 0), new(2, 0, 0), new(1, 3, 0)),
                ModeledDomain = new(-2, 0, 5, 4) }],
            Loops = [loop with { Trims = [.. loop.Trims.Select(trim => trim with
            {
                ParameterCurve = Rechart((SplineCurve2dRecord)trim.ParameterCurve),
            })] }],
        };

        var wire = JsonNode.Parse(CadIrGeometryWriter.WriteBody(skewed, "toolkit:skew"))!["model"]!.AsObject();
        foreach (var coedge in wire["coedges"]!.AsArray())
        {
            var link = coedge!["pcurves"]![0]!["pcurve"]!.GetValue<string>();
            var curve = Find(wire, "pcurves", link);
            var points = curve["geometry"]!["poles"]!["points"]!.AsArray();
            var edgeId = coedge["edge"]!.GetValue<string>();
            var edge = Find(wire, "edges", edgeId);
            await CheckPoint("start", points[0]!);
            await CheckPoint("end", points[^1]!);

            async Task CheckPoint(string endpoint, JsonNode uv)
            {
                var vertex = Find(wire, "vertices", edge[endpoint]!.GetValue<string>());
                var position = Find(wire, "points", vertex["point"]!.GetValue<string>())["position"]!;
                await Assert.That(uv["u"]!.GetValue<double>()).IsEqualTo(position["x"]!.GetValue<double>()).Within(1e-12);
                await Assert.That(uv["v"]!.GetValue<double>()).IsEqualTo(position["y"]!.GetValue<double>()).Within(1e-12);
            }
        }
        var restored = await RoundTrip(skewed, "skew");
        await Assert.That(BrepOperations.Measure(restored).SurfaceArea).IsEqualTo(100).Within(1e-8);

        static SplineCurve2dRecord Rechart(SplineCurve2dRecord curve) => curve with
        {
            Controls = [.. curve.Controls.Select(point => new Coordinate2((point.X - point.Y / 3) / 2, point.Y / 3))],
        };
    }

    /// <summary>Verifies bounded round surfaces retain their measure and the modeled parameters of placed line directrices.</summary>
    [Test]
    [Arguments("cylinder")]
    [Arguments("cone")]
    [Arguments("sphere")]
    [Arguments("torus")]
    [Arguments("horn")]
    [Arguments("spindle")]
    [Arguments("spindle-inner")]
    [Arguments("axis_revolution")]
    [Arguments("revolution")]
    [Arguments("line_revolution")]
    [Arguments("placed_line_revolution")]
    [Arguments("circle_revolution")]
    [Arguments("ellipse_revolution")]
    [Arguments("polyline_revolution")]
    [Arguments("placed_spline_revolution")]
    [Arguments("transverse_line_revolution")]
    [Arguments("offset_transverse_line_revolution")]
    public async Task Should_restore_a_bounded_round_surface_and_its_measure(string kind)
    {
        const double radius = 3;
        const double tubeRadius = 1;
        const double ellipticalHeight = .6;
        const double halfAngle = -.25;
        const double uStart = .2;
        const double uEnd = .7;
        var innerSpindle = kind == "spindle-inner";
        var vStart = innerSpindle ? Math.PI - .2 : .15;
        var vEnd = innerSpindle ? Math.PI + .2 : .55;
        var angleSpan = uEnd - uStart;
        var axialSpan = vEnd - vStart;
        var sineSpan = Math.Sin(vEnd) - Math.Sin(vStart);
        var transverse = kind is "transverse_line_revolution" or "offset_transverse_line_revolution";
        var lineOffset = kind == "offset_transverse_line_revolution" ? 1d : 0d;
        var torusMajor = kind == "horn" ? tubeRadius : kind is "spindle" or "spindle-inner" ? .75 : radius;
        var frame = Frame3d.Identity;
        (ISurface3d Source, Type Label, double Area) specimen = kind switch
        {
            "cylinder" => (new CylinderSurface3d(frame, radius), typeof(CylinderSurfaceRecord), radius * angleSpan * axialSpan),
            "axis_revolution" or "revolution" or "line_revolution" or "placed_line_revolution" or
                "polyline_revolution" or "placed_spline_revolution" =>
                (new CylinderSurface3d(frame, radius), typeof(PlacedRevolutionSurfaceRecord),
                radius * angleSpan * axialSpan),
            "transverse_line_revolution" or "offset_transverse_line_revolution" => (new PlacedRevolutionSurface3d(
                new LineSegment3d(new(0, lineOffset, 1), new(1, lineOffset, 1)), default, new(0, 0, 1), Transform3d.Identity),
                typeof(PlacedRevolutionSurfaceRecord), .5 * angleSpan * (vEnd * vEnd - vStart * vStart)),
            "circle_revolution" => (new TorusSurface3d(frame, radius, tubeRadius), typeof(PlacedRevolutionSurfaceRecord),
                tubeRadius * angleSpan * (radius * axialSpan + tubeRadius * sineSpan)),
            "ellipse_revolution" => (new PlacedRevolutionSurface3d(
                new Ellipse3d(MeridianFrame(), tubeRadius, ellipticalHeight), default, new(0, 0, 1), Transform3d.Identity),
                typeof(PlacedRevolutionSurfaceRecord), EllipticalArea()),
            "cone" => (new ConeSurface3d(frame, radius, halfAngle), typeof(ConeSurfaceRecord),
                angleSpan * axialSpan * (radius + Math.Tan(halfAngle) * (vEnd + vStart) / 2) / Math.Cos(halfAngle)),
            "sphere" => (new SphereSurface3d(frame, radius), typeof(SphereSurfaceRecord), radius * radius * angleSpan * sineSpan),
            "torus" => (new TorusSurface3d(frame, radius, tubeRadius), typeof(TorusSurfaceRecord),
                tubeRadius * angleSpan * (radius * axialSpan + tubeRadius * sineSpan)),
            "horn" or "spindle" or "spindle-inner" => (MakeIntersectingTorus(), typeof(PlacedRevolutionSurfaceRecord),
                tubeRadius * angleSpan * Math.Abs(torusMajor * axialSpan + tubeRadius * sineSpan)),
            _ => throw new ArgumentOutOfRangeException(nameof(kind)),
        };
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddPlanarBody(model, "patch", "sheet",
            [specimen.Source.Evaluate(uStart, vStart), specimen.Source.Evaluate(uEnd, vStart),
                specimen.Source.Evaluate(uStart, vEnd), specimen.Source.Evaluate(uEnd, vEnd)],
            [([[0, 1, 3, 2]], new(1, 0, 0), new(0, 0, 1))]);
        var torus = kind is "torus" or "horn" or "spindle" or "spindle-inner" or "circle_revolution" or "ellipse_revolution";
        var geometry = new JsonObject { ["kind"] = torus ? "torus" : kind,
            ["axis"] = Coordinate(0, 0, 1), ["ref_direction"] = Coordinate(1, 0, 0) };
        geometry[kind == "sphere" || torus ? "center" : "origin"] = Coordinate(0, 0, 0);
        if (torus)
        {
            geometry["major_radius"] = torusMajor;
            geometry["minor_radius"] = -tubeRadius;
        }
        else
            geometry["radius"] = kind == "sphere" ? -radius : radius;
        if (kind == "cone")
        {
            geometry["ratio"] = 1;
            geometry["half_angle"] = halfAngle;
        }
        if (kind is "sphere" or "revolution")
            Find(model, "faces", "patch-f0")["sense"] = "reversed";
        if (kind.EndsWith("revolution", StringComparison.Ordinal))
        {
            model["curves"]!.AsArray().Add(new JsonObject
            {
                ["id"] = "patch-profile", ["geometry"] = Profile(),
            });
            var definition = new JsonObject
            {
                ["kind"] = kind == "revolution" ? "revolution" : "axis_revolution", ["directrix"] = "patch-profile",
                ["axis_origin"] = Coordinate(0, 0, 0), ["axis_direction"] = Coordinate(0, 0, 1),
            };
            if (kind == "revolution")
            {
                definition["transposed"] = false;
                definition["angular_interval"] = new JsonArray(uStart, uEnd);
            }
            model["procedural_surfaces"] = new JsonArray(new JsonObject
            {
                ["id"] = "patch-revolution", ["definition"] = definition, ["record_bounds"] = null,
            });
            geometry = new JsonObject { ["kind"] = "procedural", ["construction"] = "patch-revolution" };
        }
        Find(model, "surfaces", "patch-s0")["geometry"] = geometry;

        ReplaceParallel("0-1", vStart);
        ReplaceParallel("2-3", vEnd);
        if (kind == "sphere" || torus)
        {
            ReplaceMeridian("0-2", uStart);
            ReplaceMeridian("1-3", uEnd);
        }

        var imported = CadIrGeometryReader.ReadBodies(Encode(document));
        await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var record = imported.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var face = record.Faces.Single();
        await Assert.That(face.FirstSideIsReversed).IsFalse();
        await Assert.That(face.SurfaceLabel!.GetType()).IsEqualTo(specimen.Label);
        await Assert.That(BrepOperations.Measure(record).SurfaceArea).IsEqualTo(specimen.Area).Within(2e-5);
        if (kind == "line_revolution" || kind == "placed_line_revolution" || transverse)
        {
            var parameterOrigin = transverse ? 2 : 5;
            var speed = kind == "placed_line_revolution" ? 2 : 1;
            await Assert.That(face.ModeledDomain!.Value.VStart).IsEqualTo((vStart + parameterOrigin) / speed).Within(1e-7);
            await Assert.That(face.ModeledDomain!.Value.VEnd).IsEqualTo((vEnd + parameterOrigin) / speed).Within(1e-7);
        }

        JsonObject Profile() => kind switch
        {
            "line_revolution" => new()
            {
                ["kind"] = "line", ["origin"] = Coordinate(radius, 0, -5), ["direction"] = Coordinate(0, 0, 1),
            },
            "placed_line_revolution" => new()
            {
                ["kind"] = "transformed",
                ["basis"] = new JsonObject
                {
                    ["kind"] = "line", ["origin"] = Coordinate(1, -2, 1), ["direction"] = Coordinate(-1, 0, 0),
                },
                ["transform"] = new JsonArray(new JsonArray(0, 0, 2, 1), new JsonArray(0, 2, 0, 4), new JsonArray(-2, 0, 0, -3)),
            },
            "transverse_line_revolution" or "offset_transverse_line_revolution" => new()
            {
                ["kind"] = "line", ["origin"] = Coordinate(-2, lineOffset, 1), ["direction"] = Coordinate(1, 0, 0),
            },
            "circle_revolution" or "ellipse_revolution" => MeridianGeometry(Coordinate(radius, 0, 0), Coordinate(0, -1, 0),
                Coordinate(1, 0, 0)),
            "polyline_revolution" => new()
            {
                ["kind"] = "polyline", ["chordal_deflection"] = 0, ["samples"] = new JsonObject
                {
                    ["kind"] = "unparameterized", ["points"] = new JsonArray(Coordinate(radius, 0, 0), Coordinate(radius, 0, 1)),
                },
            },
            "placed_spline_revolution" => new()
            {
                ["kind"] = "transformed", ["basis"] = SplineProfile(.5),
                ["transform"] = new JsonArray(new JsonArray(2, 0, 0, 0), new JsonArray(0, 2, 0, 0), new JsonArray(0, 0, 2, 0)),
            },
            _ => SplineProfile(1),
        };

        static JsonObject SplineProfile(double scale) => new()
        {
            ["kind"] = "nurbs", ["degree"] = 1, ["knots"] = new JsonArray(0, 0, 1, 1), ["periodic"] = false,
            ["poles"] = new JsonObject { ["form"] = "polynomial", ["points"] = new JsonArray(
                Coordinate(radius * scale, 0, 0), Coordinate(radius * scale, 0, scale)) },
        };

        PlacedRevolutionSurface3d MakeIntersectingTorus()
            => new(new Circle3d(MeridianFrame(), tubeRadius), default, new(0, 0, 1), Transform3d.Identity);

        Frame3d MeridianFrame()
        {
            if (!Frame3d.TryCreate(new(torusMajor, 0, 0), new(1, 0, 0), new(0, 0, 1), out var meridian))
                throw new InvalidOperationException("The test meridian must have a regular frame.");
            return meridian;
        }

        double EllipticalArea()
        {
            const int samples = 128;
            var integral = 0d;
            for (var i = 0; i < samples; i++)
            {
                var (sin, cos) = Math.SinCos(vStart + axialSpan * (i + .5) / samples);
                integral += (radius + tubeRadius * cos) * double.Hypot(tubeRadius * sin, ellipticalHeight * cos);
            }
            return integral * axialSpan * angleSpan / samples;
        }

        void ReplaceParallel(string key, double v)
        {
            var point = specimen.Source.Evaluate(0, v);
            var orbit = double.Hypot(point.X, point.Y);
            ReplaceCircle(key, new(0, 0, point.Z), new(0, 0, 1), new(point.X / orbit, point.Y / orbit, 0), orbit, uStart, uEnd);
        }

        void ReplaceMeridian(string key, double u)
        {
            var meridianRadius = torus ? tubeRadius : radius;
            var offset = torus ? torusMajor : 0;
            var x = Math.Cos(u);
            var y = Math.Sin(u);
            if (kind == "ellipse_revolution")
            {
                Find(model, "edges", $"patch-e{key}")["carrier"]!["param_range"] = new JsonArray(vStart, vEnd);
                Find(model, "curves", $"patch-c{key}")["geometry"] = MeridianGeometry(
                    Coordinate(offset * x, offset * y, 0), Coordinate(y, -x, 0), Coordinate(x, y, 0));
                return;
            }
            ReplaceCircle(key, new(offset * x, offset * y, 0), new(y, -x, 0), new(x, y, 0), meridianRadius, vStart, vEnd);
        }

        JsonObject MeridianGeometry(JsonObject center, JsonObject axis, JsonObject reference) => kind == "ellipse_revolution"
            ? new() { ["kind"] = "ellipse", ["center"] = center, ["axis"] = axis, ["major_direction"] = reference,
                ["major_radius"] = tubeRadius, ["minor_radius"] = ellipticalHeight }
            : new() { ["kind"] = "circle", ["center"] = center, ["axis"] = axis, ["ref_direction"] = reference, ["radius"] = tubeRadius };

        void ReplaceCircle(string key, Point3d center, Vector3d axis, Vector3d direction, double r, double min, double max)
        {
            Find(model, "edges", $"patch-e{key}")["carrier"]!["param_range"] = new JsonArray(min, max);
            Find(model, "curves", $"patch-c{key}")["geometry"] = new JsonObject
            {
                ["kind"] = "circle", ["center"] = Coordinate(center.X, center.Y, center.Z),
                ["axis"] = Coordinate(axis.X, axis.Y, axis.Z), ["ref_direction"] = Coordinate(direction.X, direction.Y, direction.Z),
                ["radius"] = r,
            };
        }
    }

    [Test]
    public async Task Should_write_a_general_body_with_distinct_material_and_sheet_regions()
    {
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddCube(model, "solid");
        AddPlanarBody(model, "sheet", "sheet",
            [new(13, 0, 0), new(15, 0, 0), new(13, 3, 0), new(15, 3, 0)],
            [([[0, 1, 3, 2]], new(1, 0, 0), new(0, 0, 1))]);
        CombineShells(model, "solid", "sheet", "general");

        var imported = CadIrGeometryReader.ReadBodies(Encode(document));
        await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var source = imported.Regions.Single().Record;
        source.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(source.Shells.Length).IsEqualTo(2);
        await Assert.That(source.Regions.Count(region => !region.IsExterior && !region.IsVoid)).IsEqualTo(1);
        var exported = CadIrGeometryWriter.WriteBody(source, "toolkit:mixed");
        var wire = JsonNode.Parse(exported)!["model"]!;
        await Assert.That(wire["bodies"]![0]!["kind"]!.GetValue<string>()).IsEqualTo("general");
        await Assert.That(wire["regions"]!.AsArray().Count).IsEqualTo(2);
        var restored = CadIrGeometryReader.ReadBodies(exported);
        await Assert.That(restored.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        await Assert.That(restored.Regions.Length).IsEqualTo(2);
        var measured = restored.Regions.Select(region => BrepOperations.Measure(region.Record)).ToArray();
        await Assert.That(measured[0].Volume).IsEqualTo(1000).Within(1e-8);
        await Assert.That(measured[1].SurfaceArea).IsEqualTo(6).Within(1e-8);
        await Assert.That(measured[1].SolidCount).IsEqualTo(0);
    }

    [Test]
    [Arguments(true, 1)]
    [Arguments(false, 2)]
    public async Task Should_group_sheet_shells_by_shared_vertex_identity(bool shared, int expectedRegions)
    {
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddPlanarBody(model, "first", "sheet",
            [new(0, 0, 0), new(1, 0, 0), new(0, 1, 0), new(1, 1, 0)],
            [([[0, 1, 3, 2]], new(1, 0, 0), new(0, 0, 1))]);
        AddPlanarBody(model, "second", "sheet",
            [new(1, 1, 0), new(2, 1, 0), new(1, 2, 0), new(2, 2, 0)],
            [([[0, 1, 3, 2]], new(1, 0, 0), new(0, 0, 1))]);
        CombineShells(model, "first", "second", "sheet");
        if (shared)
            foreach (var row in model["edges"]!.AsArray().Where(row => row!["start"]!.GetValue<string>() == "second-v0"))
                row!["start"] = "first-v3";

        var imported = CadIrGeometryReader.ReadBodies(Encode(document));
        await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var source = imported.Regions.Single().Record;
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var exported = CadIrGeometryWriter.WriteBody(source, "toolkit:sheets");
        var restored = CadIrGeometryReader.ReadBodies(exported);
        await Assert.That(restored.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        await Assert.That(restored.Regions.Length).IsEqualTo(expectedRegions);
        await Assert.That(restored.Regions.Sum(region => region.Record.Shells.Length)).IsEqualTo(2);
        await Assert.That(restored.Regions.Sum(region => BrepOperations.Measure(region.Record).SurfaceArea)).IsEqualTo(2).Within(1e-8);
    }

    [Test]
    [Arguments(0d, true)]
    [Arguments(1d, false)]
    public async Task Should_keep_a_point_bound_on_its_support_and_infer_straight_edge_ranges(double z, bool valid)
    {
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddPlanarBody(model, "face", "sheet",
            [new(0, 0, 0), new(2, 0, 0), new(0, 2, 0), new(2, 2, 0), new(1, 1, z)],
            [([[0, 1, 3, 2]], new(1, 0, 0), new(0, 0, 1))]);
        var bounds = Find(model, "faces", "face-f0")["loops"]!;
        bounds["inner"]!.AsArray().Add("point-bound");
        model["loops"]!.AsArray().Add(new JsonObject
        {
            ["id"] = "point-bound", ["face"] = "face-f0",
            ["boundary"] = new JsonObject { ["kind"] = "vertex", ["vertex"] = "face-v4" },
        });
        foreach (var edge in model["edges"]!.AsArray())
            edge!["carrier"]!.AsObject().Remove("param_range");

        var imported = CadIrGeometryReader.ReadBodies(Encode(document));
        if (!valid)
        {
            await Assert.That(imported.Regions.IsEmpty).IsTrue();
            await Assert.That(imported.Failures.Single().Message).Contains("off its support");
            return;
        }
        await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var record = imported.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Edges.All(edge => edge.Start == 3 && edge.End == 5)).IsTrue();
        var restored = await RoundTrip(record, "point-bound");
        var loop = restored.Loops.Single(loop => loop.Vertex.HasValue);
        await Assert.That(restored.Vertices[loop.Vertex!.Value].Point).IsEqualTo(new Coordinate3(1, 1, 0));
    }

    [Test]
    [Arguments("anchored")]
    [Arguments("wrong-anchor")]
    [Arguments("curve-less")]
    [Arguments("degenerate")]
    [Arguments("separate")]
    public async Task Should_reconstruct_a_collapsed_chart_edge_at_an_anchored_vertex(string topology)
    {
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddPlanarBody(model, "tri", "sheet",
            [new(0, 0, 0), new(1, 0, 0), new(1, 2, 0)],
            [([[0, 1, 2]], new(1, 0, 0), new(0, 0, 1))]);
        Find(model, "surfaces", "tri-s0")["geometry"] = new JsonObject
        {
            ["kind"] = "nurbs", ["u_degree"] = 1, ["v_degree"] = 1,
            ["u_knots"] = new JsonArray(0, 0, 1, 1), ["v_knots"] = new JsonArray(0, 0, 1, 1),
            ["u_periodic"] = false, ["v_periodic"] = false,
            ["poles"] = new JsonObject
            {
                ["form"] = "polynomial", ["rows"] = new JsonArray(
                    new JsonArray(Coordinate(0, 0, 0), Coordinate(0, 0, 0)),
                    new JsonArray(Coordinate(1, 0, 0), Coordinate(1, 2, 0))),
            },
        };
        var boundary = Find(model, "loops", "tri-l0-0")["boundary"]!;
        if (topology is "anchored" or "wrong-anchor")
        {
            boundary["vertex_uses"] = new JsonArray(new JsonObject
            {
                ["vertex"] = "tri-v0", ["after"] = topology == "anchored" ? "tri-l0-0-ce2" : "tri-l0-0-ce1",
            });
        }
        else
        {
            var vertexZ = topology == "separate" ? .1 : 0;
            model["points"]!.AsArray().Add(new JsonObject { ["id"] = "tri-p3", ["position"] = Coordinate(0, 0, vertexZ) });
            model["vertices"]!.AsArray().Add(new JsonObject { ["id"] = "tri-v3", ["point"] = "tri-p3" });
            var prior = Find(model, "edges", "tri-e0-2");
            prior["start"] = "tri-v3";
            if (topology == "separate")
            {
                var delta = new Vector3d(1, 2, -vertexZ);
                var unit = delta.Divide(delta.Length);
                Find(model, "curves", "tri-c0-2")["geometry"] = new JsonObject
                {
                    ["kind"] = "line", ["origin"] = Coordinate(0, 0, vertexZ), ["direction"] = Coordinate(unit.X, unit.Y, unit.Z),
                };
                prior["carrier"]!["param_range"] = new JsonArray(0, delta.Length);
            }
            var carrier = new JsonObject();
            if (topology == "degenerate")
            {
                carrier["curve"] = "tri-degenerate-curve";
                model["curves"]!.AsArray().Add(new JsonObject
                {
                    ["id"] = "tri-degenerate-curve", ["geometry"] = new JsonObject { ["kind"] = "degenerate", ["point"] = Coordinate(0, 0, 0) },
                });
            }
            model["edges"]!.AsArray().Add(new JsonObject
            {
                ["id"] = "tri-collapse", ["start"] = "tri-v3", ["end"] = "tri-v0", ["carrier"] = carrier,
            });
            model["coedges"]!.AsArray().Add(new JsonObject
            {
                ["id"] = "tri-collapse-use", ["owner_loop"] = "tri-l0-0", ["edge"] = "tri-collapse",
                ["sense"] = "forward", ["radial_next"] = "tri-collapse-use",
            });
            boundary["coedges"]!.AsArray().Add("tri-collapse-use");
        }
        var imported = CadIrGeometryReader.ReadBodies(Encode(document));
        if (topology is "wrong-anchor" or "separate")
        {
            await Assert.That(imported.Regions.IsEmpty).IsTrue();
            await Assert.That(imported.Failures.Single().Message).Contains(topology == "separate" ? "distinct endpoint positions" : "coedge junction");
            return;
        }
        await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var record = imported.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var pole = record.Loops.Single().Trims.Single(trim => trim.SingularVertex.HasValue);
        await Assert.That(record.Vertices[pole.SingularVertex!.Value].Point).IsEqualTo(new Coordinate3(0, 0, 0));
        await Assert.That(record.Vertices.Length).IsEqualTo(3);
        await Assert.That(record.Edges.Length).IsEqualTo(3);
        var restored = await RoundTrip(record, "pole");
        await Assert.That(restored.Loops.Single().Trims.Count(trim => trim.SingularVertex.HasValue)).IsEqualTo(1);
        await Assert.That(BrepOperations.Measure(restored).SurfaceArea).IsEqualTo(1).Within(1e-8);
    }

    [Test]
    [Arguments(false, false, 0d)]
    [Arguments(true, true, 0d)]
    [Arguments(true, true, .05)]
    public async Task Should_construct_a_whole_sphere_from_no_edges_and_an_optional_pole(bool signed, bool includePole, double fit)
    {
        const double radius = 2;
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        model["bodies"]!.AsArray().Add(new JsonObject { ["id"] = "body", ["kind"] = "solid", ["regions"] = new JsonArray("region") });
        model["regions"]!.AsArray().Add(new JsonObject { ["id"] = "region", ["body"] = "body", ["shells"] = new JsonArray("shell") });
        model["shells"]!.AsArray().Add(new JsonObject { ["id"] = "shell", ["region"] = "region",
            ["members"] = new JsonArray(new JsonObject { ["kind"] = "face", ["id"] = "sphere" }) });
        model["faces"]!.AsArray().Add(new JsonObject
        {
            ["id"] = "sphere", ["surface"] = "support", ["shell"] = "shell", ["sense"] = signed ? "reversed" : "forward",
            ["loops"] = new JsonObject { ["classification"] = "unspecified", ["loops"] = includePole ? new JsonArray("pole") : new JsonArray() },
        });
        model["surfaces"]!.AsArray().Add(new JsonObject
        {
            ["id"] = "support", ["geometry"] = new JsonObject { ["kind"] = "sphere", ["center"] = Coordinate(0, 0, 0),
                ["axis"] = Coordinate(0, 0, 1), ["ref_direction"] = Coordinate(1, 0, 0), ["radius"] = signed ? -radius : radius },
        });
        if (includePole)
        {
            model["loops"]!.AsArray().Add(new JsonObject { ["id"] = "pole", ["face"] = "sphere",
                ["boundary"] = new JsonObject { ["kind"] = "vertex", ["vertex"] = "north" } });
            model["vertices"]!.AsArray().Add(new JsonObject { ["id"] = "north", ["point"] = "north-point" });
            model["points"]!.AsArray().Add(new JsonObject { ["id"] = "north-point", ["position"] = Coordinate(0, 0, radius) });
        }
        if (fit > 0)
        {
            model["curves"]!.AsArray().Add(new JsonObject
            {
                ["id"] = "pole-directrix", ["geometry"] = new JsonObject
                {
                    ["kind"] = "line", ["origin"] = Coordinate(0, 0, 0), ["direction"] = Coordinate(1, 0, 0),
                },
            });
            WrapSolvedFace(model, "support", "pole-directrix", fit);
        }

        var imported = CadIrGeometryReader.ReadBodies(Encode(document));
        await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var record = imported.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Vertices.Length).IsEqualTo(2);
        await Assert.That(record.Edges.Length).IsEqualTo(1);
        if (fit > 0)
        {
            await Assert.That(record.Vertices.Single(vertex => vertex.Point.Z > 0).Tolerance).IsEqualTo(fit);
            await Assert.That(record.Vertices.Single(vertex => vertex.Point.Z < 0).Tolerance).IsLessThan(fit);
            await Assert.That(record.Edges.Single().Tolerance).IsLessThan(fit);
        }
        await Assert.That(record.Loops.Single().Trims.Count(trim => trim.SingularVertex.HasValue)).IsEqualTo(2);
        var measures = BrepOperations.Measure(record);
        await Assert.That(measures.SurfaceArea).IsEqualTo(16 * Math.PI).Within(1e-6);
        await Assert.That(measures.Volume).IsEqualTo(32 * Math.PI / 3).Within(1e-6);
        var export = JsonNode.Parse(CadIrGeometryWriter.WriteBody(record, "toolkit:sphere"))!["model"]!;
        await Assert.That(export["edges"]!.AsArray().Count).IsEqualTo(0);
        await Assert.That(export["surfaces"]![0]!["geometry"]!["kind"]!.GetValue<string>()).IsEqualTo("sphere");
        await Assert.That(export["loops"]!.AsArray().All(loop => loop!["boundary"]!["kind"]!.GetValue<string>() == "vertex")).IsTrue();
        var restored = await RoundTrip(record, "sphere");
        await Assert.That(BrepOperations.Measure(restored).Volume).IsEqualTo(32 * Math.PI / 3).Within(1e-6);

        if (includePole)
        {
            model["points"]![0]!["position"] = Coordinate(radius, 0, 0);
            var invalid = CadIrGeometryReader.ReadBodies(Encode(document));
            await Assert.That(invalid.Regions.IsEmpty).IsTrue();
            await Assert.That(invalid.Failures.Single().Message).Contains("distinct pole bounds");
        }
    }

    [Test]
    public async Task Should_restore_two_wound_strips_and_their_shared_rational_edge()
    {
        var sourcePath = Path.Combine(AppContext.BaseDirectory, "Reference", "step_wound_bands.stp");
        var source = new StepGeometryReader(StepPart21.Parse(File.ReadAllText(sourcePath)), 12).ReadSurfaceModel(474).Single();
        var document = JsonNode.Parse(CadIrGeometryWriter.WriteBody(source, "toolkit:wound"))!.AsObject();
        var model = document["model"]!.AsObject();
        for (var face = 0; face < source.Faces.Length; face++)
        {
            var cylinder = (CylinderSurfaceRecord)source.Faces[face].SurfaceLabel!;
            var frame = cylinder.Frame;
            var x = new Vector3d(frame.XAxis.X, frame.XAxis.Y, frame.XAxis.Z);
            var z = x.Cross(new(frame.YAxis.X, frame.YAxis.Y, frame.YAxis.Z));
            Find(model, "surfaces", $"toolkit:wound:surface#{face}")["geometry"] = new JsonObject
            {
                ["kind"] = "cylinder", ["origin"] = Coordinate(frame.Origin.X, frame.Origin.Y, frame.Origin.Z),
                ["ref_direction"] = Coordinate(x.X, x.Y, x.Z), ["axis"] = Coordinate(z.X, z.Y, z.Z),
                ["radius"] = cylinder.Radius,
            };
        }

        var imported = CadIrGeometryReader.ReadBodies(Encode(document));
        await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var result = imported.Regions.Single().Record;
        result.ValidateTopology(requireMatchingTrimParameters: true);
        var observations = await SolidCoreReference.ReadObservations("step_bands", "TEDTOOLKIT_STEP_BANDS_SOLIDCORE_REFERENCE");
        var expected = observations["wound-strips"];
        await Assert.That(result.Vertices.Length).IsEqualTo((int)expected[0]);
        await Assert.That(result.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(result.Faces.Length).IsEqualTo((int)expected[2]);
        await Assert.That(result.Shells.Length).IsEqualTo((int)expected[3]);
        foreach (var face in result.Faces)
        {
            var domain = face.ModeledDomain!.Value;
            await Assert.That(domain.UEnd - domain.UStart).IsEqualTo(8d).Within(1e-7);
        }
        var shared = result.Loops.SelectMany(loop => loop.Trims).GroupBy(trim => trim.Edge).Single(group => group.Count() == 2);
        await Assert.That(shared.Count(trim => trim.IsReversed)).IsEqualTo(1);
        await Assert.That(BrepOperations.Measure(result).SurfaceArea).IsEqualTo(40 * Math.PI).Within(.01);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_convert_a_bounded_open_conic_to_an_exact_spline(bool hyperbola)
    {
        const double first = -.5;
        const double last = .75;
        var interval = new ParameterInterval(first, last);
        ICurve3d authored = hyperbola ? new Hyperbola3d(Frame3d.Identity, 2, 3, interval) :
            new Parabola3d(Frame3d.Identity, 1, interval);
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddPlanarBody(model, "branch", "sheet", [authored.Evaluate(first), authored.Evaluate(last), new(-1, 0, 0)],
            [([[0, 1, 2]], new(1, 0, 0), new(0, 0, 1))]);
        var geometry = new JsonObject
        {
            ["kind"] = hyperbola ? "hyperbola" : "parabola",
            ["axis"] = Coordinate(0, 0, 1), ["major_direction"] = Coordinate(1, 0, 0),
        };
        if (hyperbola)
        {
            geometry["center"] = Coordinate(0, 0, 0);
            geometry["major_radius"] = 2;
            geometry["minor_radius"] = 3;
        }
        else
        {
            geometry["vertex"] = Coordinate(0, 0, 0);
            geometry["focal_distance"] = 1;
        }
        Find(model, "curves", "branch-c0-1")["geometry"] = geometry;
        Find(model, "edges", "branch-e0-1")["carrier"]!["param_range"] = new JsonArray(first, last);

        var imported = CadIrGeometryReader.ReadBodies(Encode(document));
        await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var record = imported.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = await RoundTrip(record, "open-conic");
        var index = Enumerable.Range(0, restored.Edges.Length).Single(i => restored.Edges[i].Curve is SplineCurveRecord { Degree: 2 });
        var edge = BrepConverter.ToKernel(restored).GetEdge(new(index));
        await Assert.That(edge.Interval).IsEqualTo(interval);
        foreach (var t in new[] { -.23, .08, .51 })
        {
            var p = edge.Curve.Evaluate(t);
            if (hyperbola)
                await Assert.That(p.X * p.X / 4 - p.Y * p.Y / 9).IsEqualTo(1).Within(1e-12);
            else
            {
                await Assert.That(p.X).IsEqualTo(t * t).Within(1e-12);
                await Assert.That(p.Y).IsEqualTo(2 * t).Within(1e-12);
            }
        }
    }

    [Test]
    public async Task Should_preserve_descending_polyline_samples_and_their_chordal_deflection()
    {
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddPlanarBody(model, "samples", "sheet",
            [new(0, 0, 0), new(2, 0, 0), new(0, 2, 0), new(2, 2, 0)],
            [([[0, 1, 3, 2]], new(1, 0, 0), new(0, 0, 1))]);
        var samples = new JsonArray(Sample(9, 2), Sample(6, .4), Sample(1, 0));
        Find(model, "curves", "samples-c0-1")["geometry"] = new JsonObject
        {
            ["kind"] = "polyline", ["chordal_deflection"] = 1e-4,
            ["samples"] = new JsonObject { ["kind"] = "parameterized", ["vertices"] = samples },
        };
        Find(model, "edges", "samples-e0-1")["carrier"]!["param_range"] = new JsonArray(1, 9);

        var imported = CadIrGeometryReader.ReadBodies(Encode(document));
        await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var record = imported.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var index = Enumerable.Range(0, record.Edges.Length).Single(i => record.Edges[i].Start == 1);
        await Assert.That(record.Edges[index].Tolerance).IsEqualTo(1e-4);
        var edge = BrepConverter.ToKernel(record).GetEdge(new(index));
        await Assert.That(edge.Curve.Evaluate(6)).IsEqualTo(new Point3d(.4, 0, 0));

        samples[1]!["parameter"] = 11;
        var invalid = CadIrGeometryReader.ReadBodies(Encode(document));
        await Assert.That(invalid.Failures.Single().Message).Contains("monotonic");

        static JsonObject Sample(double parameter, double x) => new() { ["parameter"] = parameter, ["point"] = Coordinate(x, 0, 0) };
    }

    [Test]
    [Arguments("valid")]
    [Arguments("valid-no-range")]
    [Arguments("mirror")]
    [Arguments("uneven")]
    [Arguments("roundoff")]
    public async Task Should_validate_a_placed_carrier_without_changing_its_edge_parameters(string placement)
    {
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddCube(model, "placement");
        var edge = Find(model, "curves", "placement-c0-1");
        var halfEdge = new JsonObject
        {
            ["kind"] = "nurbs", ["degree"] = 1, ["knots"] = new JsonArray(3, 3, 13, 13), ["periodic"] = false,
            ["poles"] = new JsonObject { ["form"] = "polynomial", ["points"] = new JsonArray(Coordinate(0, 0, 0), Coordinate(5, 0, 0)) },
        };
        var move = placement == "roundoff" ? 1e12 : 1;
        var moved = new JsonObject { ["kind"] = "transformed", ["basis"] = halfEdge, ["transform"] = Map(1, 1, move) };
        edge["geometry"] = new JsonObject
        {
            ["kind"] = "transformed", ["basis"] = moved,
            ["transform"] = Map(2, placement == "mirror" ? -2 : placement == "uneven" ? 2.01 : 2, -2 * move),
        };
        if (placement == "valid-no-range")
            Find(model, "edges", "placement-e0-1")["carrier"]!.AsObject().Remove("param_range");
        var face = Find(model, "surfaces", "placement-s0");
        face["geometry"] = new JsonObject { ["kind"] = "transformed", ["basis"] = face["geometry"]!.DeepClone(), ["transform"] = Map(2, 2, 0) };

        var imported = CadIrGeometryReader.ReadBodies(Encode(document));
        if (placement is not ("valid" or "valid-no-range"))
        {
            await Assert.That(imported.Regions.IsEmpty).IsTrue();
            var expected = placement switch { "mirror" => "mirrors", "uneven" => "unevenly", _ => "roundoff" };
            await Assert.That(imported.Failures.Single().Message).Contains(expected);
            return;
        }
        await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var record = imported.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Edges.All(item => item.Start == 3 && item.End == 13)).IsTrue();
        var line = BrepConverter.ToKernel(record).GetEdge(new(Enumerable.Range(0, record.Edges.Length)
            .Single(i => record.Vertices[record.Edges[i].EndVertex!.Value].Point == new Coordinate3(10, 0, 0) &&
                record.Vertices[record.Edges[i].StartVertex!.Value].Point == new Coordinate3(0, 0, 0))));
        await Assert.That(line.Curve.Evaluate(8)).IsEqualTo(new Point3d(5, 0, 0));
        await Assert.That(BrepOperations.Measure(record).Volume).IsEqualTo(1000).Within(1e-8);

        static JsonArray Map(double xy, double z, double move) =>
            new(new JsonArray(xy, 0, 0, move), new JsonArray(0, xy, 0, 0), new JsonArray(0, 0, z, 0));
    }

    [Test]
    [Arguments("legacy")]
    [Arguments("revision")]
    [Arguments("invalid")]
    public async Task Should_use_a_solved_cache_with_its_declared_fit_tolerance(string layout)
    {
        const double deviation = .0002;
        const double curveDeviation = .0003;
        const double vertexTolerance = .0004;
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddPlanarBody(model, "fit", "sheet",
            [new(0, 0, 0), new(2, 0, 0), new(0, 2, 0), new(2, 2, 0)],
            [([[0, 1, 3, 2]], new(1, 0, 0), new(0, 0, 1))]);
        Find(model, "vertices", "fit-v0")["tolerance"] = vertexTolerance;
        var roundoff = new JsonObject { ["fit_tolerance"] = layout == "invalid" ? -deviation : deviation };
        var definition = layout == "revision" ? new JsonObject
        {
            ["kind"] = "extrusion", ["directrix"] = "fit-c0-1", ["direction"] = Coordinate(0, 1, 0),
            ["cache"] = new JsonObject { ["layout"] = "revision", ["form"] = new JsonObject
            {
                ["revision"] = 2, ["tail_flag"] = false,
                ["cache"] = new JsonObject { ["kind"] = "solved_cache", ["fit_tolerance"] = deviation },
            } },
        } : new JsonObject
        {
            ["kind"] = "ruled", ["first"] = "fit-c0-1", ["second"] = "fit-c2-3", ["cache"] = roundoff,
        };
        model["procedural_surfaces"] = new JsonArray(new JsonObject
        {
            ["id"] = "fit-surface", ["definition"] = definition, ["record_bounds"] = null,
        });
        var surface = Find(model, "surfaces", "fit-s0");
        surface["geometry"] = new JsonObject
        {
            ["kind"] = "procedural", ["construction"] = "fit-surface",
            ["cache"] = new JsonObject { ["kind"] = "plane", ["origin"] = Coordinate(0, 0, .0001),
                ["normal"] = Coordinate(0, 0, 1), ["u_axis"] = Coordinate(1, 0, 0) },
        };
        var curve = Find(model, "curves", "fit-c0-1");
        curve["geometry"] = new JsonObject
        {
            ["kind"] = "procedural", ["construction"] = "fit-curve", ["cache"] = curve["geometry"]!.DeepClone(),
        };
        model["procedural_curves"] = new JsonArray(new JsonObject
        {
            ["id"] = "fit-curve", ["definition"] = new JsonObject { ["kind"] = "exact",
                ["cache"] = new JsonObject { ["fit_tolerance"] = curveDeviation } },
        });

        var imported = CadIrGeometryReader.ReadBodies(Encode(document));
        if (layout == "invalid")
        {
            await Assert.That(imported.Regions.IsEmpty).IsTrue();
            await Assert.That(imported.Failures.Single().Message).Contains("nonnegative");
            return;
        }
        await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var record = imported.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var face = record.Faces.Single();
        await Assert.That(face.Tolerance).IsEqualTo(deviation);
        await Assert.That(((PlaneSurfaceRecord)face.Plane!).Origin.Z).IsEqualTo(.0001);
        await Assert.That(record.Edges.Count(edge => edge.Tolerance == curveDeviation)).IsEqualTo(1);
        await Assert.That(record.Edges.Count(edge => edge.Tolerance == deviation)).IsEqualTo(3);
        await Assert.That(record.Vertices.Single(vertex => vertex.Point == new Coordinate3(0, 0, 0)).Tolerance).IsEqualTo(vertexTolerance);
        await Assert.That(record.Vertices.Single(vertex => vertex.Point == new Coordinate3(2, 0, 0)).Tolerance).IsEqualTo(curveDeviation);
        await Assert.That(record.Vertices.Count(vertex => vertex.Tolerance == deviation)).IsEqualTo(2);
        await Assert.That(BrepOperations.Measure(record).SurfaceArea).IsEqualTo(4).Within(1e-8);
    }

    /// <summary>Retains a solved face fit on its authored bounds and reports a fit above the CADIR edge limit.</summary>
    [Test]
    [Arguments(0d)]
    [Arguments(.05)]
    [Arguments(1d)]
    [Arguments(1.0000000000000002)]
    [Arguments(2d)]
    public async Task Should_hold_the_solved_face_fit_on_the_cube_boundary(double fit)
    {
        // Replays solidcore-cadir/src/tests.rs::a_fitted_procedural_cache_is_held_to_its_fit_not_taken_as_exact.
        const string sourceFace = "cache-f0";
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddCube(model, "cache");
        WrapSolvedFace(model, "cache-s0", "cache-c0-1", fit);
        var bytes = Encode(document);
        var imported = CadIrGeometryReader.ReadBodies(bytes);
        if (fit > 1)
        {
            await Assert.That(imported.Regions.IsEmpty).IsTrue();
            var failure = imported.Failures.Single();
            await Assert.That(failure.Message).Contains(sourceFace);
            await Assert.That(failure.Message).Contains("its solved cache");
            var recovered = CadIrGeometryReader.ReadBodiesRecoveringFaces(bytes);
            await Assert.That(recovered.Failures.IsEmpty).IsTrue();
            var sheet = recovered.Regions.Single();
            await Assert.That(sheet.OmittedFaces.Single().FaceId).IsEqualTo(sourceFace);
            await Assert.That((sheet.Record.Faces.Length, sheet.Record.Edges.Length, sheet.Record.Vertices.Length)).IsEqualTo((5, 12, 8));
            await Assert.That(sheet.Record.Edges.All(edge => edge.Tolerance == 0)).IsTrue();
            await Assert.That(sheet.Record.Vertices.All(vertex => vertex.Tolerance == 0)).IsTrue();
            sheet.Record.ValidateTopology(requireMatchingTrimParameters: true);
            return;
        }

        await Assert.That(imported.Failures.IsEmpty).IsTrue();
        var region = imported.Regions.Single();
        var record = region.Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That(BrepOperations.Measure(record).Volume).IsEqualTo(1000d).Within(1e-6);
        var faceId = region.FaceOrigins.IndexOf(sourceFace);
        var face = record.Faces[faceId];
        await Assert.That(face.Tolerance).IsEqualTo(fit);
        var edges = face.Loops.SelectMany(loop => record.Loops[loop].Trims).Select(trim => trim.Edge!.Value).ToHashSet();
        var vertices = edges.SelectMany(edge => new[] { record.Edges[edge].StartVertex!.Value, record.Edges[edge].EndVertex!.Value }).ToHashSet();
        await Assert.That((edges.Count, vertices.Count)).IsEqualTo((4, 4));
        for (var i = 0; i < record.Edges.Length; i++)
            await Assert.That(record.Edges[i].Tolerance).IsEqualTo(edges.Contains(i) ? fit : 0d);
        for (var i = 0; i < record.Vertices.Length; i++)
            await Assert.That(record.Vertices[i].Tolerance).IsEqualTo(vertices.Contains(i) ? fit : 0d);
        if (fit == .05)
        {
            var body = BrepConverter.ToKernel(record, validateTopology: true);
            var support = body.GetFace(new(faceId));
            var loop = support.Loops[0];
            for (var i = 0; i < edges.Count; i++)
            {
                var trim = body.GetLoopTrim(new(new(faceId), false), loop, i);
                var guide = trim.UvCurve!;
                var edge = body.GetEdge(trim.Edge!.Value);
                foreach (var fraction in new[] { 0d, .5, 1d })
                {
                    var point = edge.Curve.Evaluate(edge.Interval.Evaluate(fraction));
                    var uv = guide.Evaluate(double.Lerp(guide.DomainStart, guide.DomainEnd, fraction));
                    await Assert.That(support.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length).IsLessThan(1e-10);
                    await Assert.That(point.Z).IsEqualTo(0d);
                }
            }
            var restored = await RoundTrip(record, "face-fit");
            await Assert.That(restored.Edges.Count(edge => edge.Tolerance == fit)).IsEqualTo(4);
            await Assert.That(restored.Vertices.Count(vertex => vertex.Tolerance == fit)).IsEqualTo(4);
            await Assert.That(BrepOperations.Measure(restored).Volume).IsEqualTo(1000d).Within(1e-6);
        }
    }

    private static void WrapSolvedFace(JsonObject model, string surface, string directrix, double fit)
    {
        const string construction = "solved-fit-surface";
        var definition = new JsonObject
        {
            ["kind"] = "extrusion", ["directrix"] = directrix, ["direction"] = Coordinate(0, 0, 1),
        };
        if (fit > 0)
            definition["cache"] = new JsonObject
            {
                ["layout"] = "legacy", ["cache"] = new JsonObject { ["fit_tolerance"] = fit },
            };
        model["procedural_surfaces"] = new JsonArray(new JsonObject { ["id"] = construction, ["definition"] = definition });
        var row = Find(model, "surfaces", surface);
        row["geometry"] = new JsonObject
        {
            ["kind"] = "procedural", ["construction"] = construction, ["cache"] = row["geometry"]!.DeepClone(),
        };
    }

    /// <summary>Persists an explicit solved curve fit on the used edge and both endpoints.</summary>
    [Test]
    [Arguments(0d)]
    [Arguments(.05)]
    [Arguments(1d)]
    [Arguments(1.0000000000000002)]
    public async Task Should_hold_the_solved_curve_fit_on_both_endpoints(double fit)
    {
        // The explicit curve-cache branch shares hold_deviation with the pinned cube polyline test.
        const string edgeId = "curve-fit-e0-1";
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddCube(model, "curve-fit");
        var curve = Find(model, "curves", "curve-fit-c0-1");
        WrapSolvedCurve(curve, "curve-fit-procedural", fit);

        // An unused edge has the same two points and a declaration outside the limit.
        var unusedCurve = (JsonObject)curve.DeepClone();
        unusedCurve["id"] = "curve-fit-unused-curve";
        unusedCurve["geometry"] = curve["geometry"]!["cache"]!.DeepClone();
        WrapSolvedCurve(unusedCurve, "curve-fit-unused-procedural", 2);
        model["curves"]!.AsArray().Add(unusedCurve);
        var unusedEdge = (JsonObject)Find(model, "edges", edgeId).DeepClone();
        unusedEdge["id"] = "curve-fit-unused-edge";
        unusedEdge["carrier"]!["curve"] = "curve-fit-unused-curve";
        model["edges"]!.AsArray().Add(unusedEdge);

        var bytes = Encode(document);
        var imported = CadIrGeometryReader.ReadBodies(bytes);
        if (fit > 1)
        {
            await Assert.That(imported.Regions.IsEmpty).IsTrue();
            var failure = imported.Failures.Single();
            await Assert.That(failure.Message).Contains(edgeId);
            await Assert.That(failure.Message).Contains("its solved cache");
            var recovered = CadIrGeometryReader.ReadBodiesRecoveringFaces(bytes);
            await Assert.That(recovered.Failures.IsEmpty).IsTrue();
            var sheet = recovered.Regions.Single();
            await Assert.That(sheet.OmittedFaces.Select(face => face.FaceId).ToArray()).IsEquivalentTo(new[] { "curve-fit-f0", "curve-fit-f2" });
            await Assert.That((sheet.Record.Faces.Length, sheet.Record.Edges.Length, sheet.Record.Vertices.Length)).IsEqualTo((4, 11, 8));
            await Assert.That(sheet.Record.Edges.All(edge => edge.Tolerance == 0)).IsTrue();
            await Assert.That(sheet.Record.Vertices.All(vertex => vertex.Tolerance == 0)).IsTrue();
            sheet.Record.ValidateTopology(requireMatchingTrimParameters: true);
            return;
        }

        await Assert.That(imported.Failures.IsEmpty).IsTrue();
        var record = imported.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That(BrepOperations.Measure(record).Volume).IsEqualTo(1000d).Within(1e-6);
        var index = Enumerable.Range(0, record.Edges.Length).Single(i =>
            OnSelectedEdge(record.Vertices[record.Edges[i].StartVertex!.Value].Point) &&
            OnSelectedEdge(record.Vertices[record.Edges[i].EndVertex!.Value].Point));
        for (var i = 0; i < record.Edges.Length; i++)
            await Assert.That(record.Edges[i].Tolerance).IsEqualTo(i == index ? fit : 0d);
        foreach (var vertex in record.Vertices)
            await Assert.That(vertex.Tolerance).IsEqualTo(OnSelectedEdge(vertex.Point) ? fit : 0d);
        var kernelEdge = BrepConverter.ToKernel(record, validateTopology: true).GetEdge(new(index));
        await Assert.That((kernelEdge.Interval.Min, kernelEdge.Interval.Max)).IsEqualTo((3d, 13d));
        await Assert.That(kernelEdge.Curve.Evaluate(8)).IsEqualTo(new Point3d(5, 0, 0));

        void WrapSolvedCurve(JsonNode row, string construction, double allowance)
        {
            model["procedural_curves"] ??= new JsonArray();
            model["procedural_curves"]!.AsArray().Add(new JsonObject
            {
                ["id"] = construction, ["definition"] = new JsonObject
                {
                    ["kind"] = "exact", ["cache"] = new JsonObject { ["fit_tolerance"] = allowance },
                },
            });
            row["geometry"] = new JsonObject
            {
                ["kind"] = "procedural", ["construction"] = construction, ["cache"] = row["geometry"]!.DeepClone(),
            };
        }

        static bool OnSelectedEdge(Coordinate3 point) => point.Y == 0 && point.Z == 0;
    }

    [Test]
    public async Task Should_rotate_an_unclamped_periodic_spline_edge_at_its_seam()
    {
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddPlanarBody(model, "periodic", "sheet",
            [new(.5, -.5, 0), new(.5, .5, 0), new(0, 0, 0)],
            [([[0, 1, 2]], new(1, 0, 0), new(0, 0, 1))]);
        Find(model, "curves", "periodic-c0-1")["geometry"] = new JsonObject
        {
            ["kind"] = "nurbs", ["degree"] = 1, ["knots"] = new JsonArray(-1, 0, 1, 2, 3, 4, 5), ["periodic"] = true,
            ["poles"] = new JsonObject { ["form"] = "polynomial", ["points"] = new JsonArray(
                Coordinate(1, 0, 0), Coordinate(0, 1, 0), Coordinate(-1, 0, 0), Coordinate(0, -1, 0), Coordinate(1, 0, 0)) },
        };
        var carrier = Find(model, "edges", "periodic-e0-1")["carrier"]!;
        carrier["param_range"] = new JsonArray(7.5, 8.5);
        var imported = CadIrGeometryReader.ReadBodies(Encode(document));
        await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var record = imported.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var edge = BrepConverter.ToKernel(record).GetEdge(new(0));
        await Assert.That(edge.Interval).IsEqualTo(new ParameterInterval(3.5, 4.5));
        await Assert.That(edge.Curve.Evaluate(4)).IsEqualTo(new Point3d(1, 0, 0));
        await Assert.That(BrepOperations.Measure(record).SurfaceArea).IsEqualTo(.5).Within(1e-8);
        var restored = await RoundTrip(record, "periodic");
        await Assert.That(BrepOperations.Measure(restored).SurfaceArea).IsEqualTo(.5).Within(1e-8);

        carrier["param_range"] = new JsonArray(7.5, 12);
        var invalid = CadIrGeometryReader.ReadBodies(Encode(document));
        await Assert.That(invalid.Failures.Single().Message).Contains("longer than");
    }

    [Test]
    [Arguments("solved")]
    [Arguments("procedural")]
    [Arguments("open-directrix")]
    public async Task Should_place_a_closed_spline_chart_seam_outside_a_crossing_face(string geometry)
    {
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddPlanarBody(model, "wrap", "sheet",
            [new(.5, -.5, .2), new(.5, .5, .2), new(.5, -.5, .8), new(.5, .5, .8)],
            [([[0, 1, 3, 2]], new(0, 1, 0), new(1, 0, 0))]);
        Find(model, "surfaces", "wrap-s0")["geometry"] = new JsonObject
        {
            ["kind"] = "nurbs", ["u_degree"] = 1, ["v_degree"] = 1,
            ["u_knots"] = PeriodicKnots(), ["v_knots"] = new JsonArray(0, 0, 1, 1),
            ["u_periodic"] = true, ["v_periodic"] = false,
            ["poles"] = new JsonObject { ["form"] = "polynomial", ["rows"] = new JsonArray(
                Row(1, 0), Row(0, 1), Row(-1, 0), Row(0, -1), Row(1, 0)) },
        };
        if (geometry != "solved")
        {
            model["curves"]!.AsArray().Add(new JsonObject
            {
                ["id"] = "wrap-directrix", ["geometry"] = PeriodicProfile(0, geometry == "open-directrix"),
            });
            model["procedural_surfaces"] = new JsonArray(new JsonObject
            {
                ["id"] = "wrap-extrusion", ["definition"] = new JsonObject
                {
                    ["kind"] = "linear_sweep", ["directrix"] = "wrap-directrix", ["direction"] = Coordinate(0, 0, 1),
                },
            });
            Find(model, "surfaces", "wrap-s0")["geometry"] = new JsonObject
            {
                ["kind"] = "procedural", ["construction"] = "wrap-extrusion",
            };
        }
        WrapEdge("0-1", .2);
        WrapEdge("2-3", .8);

        var imported = CadIrGeometryReader.ReadBodies(Encode(document));
        if (geometry == "open-directrix")
        {
            await Assert.That(imported.Regions.IsEmpty).IsTrue();
            await Assert.That(imported.Failures.Single().Message).Contains("open periodic directrix");
            return;
        }
        await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var record = imported.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var face = record.Faces.Single();
        var domain = face.ModeledDomain!.Value;
        await Assert.That(domain.UStart).IsEqualTo(3.5).Within(1e-7);
        await Assert.That(domain.UEnd).IsEqualTo(4.5).Within(1e-7);
        await Assert.That(BrepOperations.Measure(record).SurfaceArea).IsEqualTo(.6 * Math.Sqrt(2)).Within(1e-7);
        if (geometry == "procedural")
        {
            var label = (LinearExtrusionSurfaceRecord)face.SurfaceLabel!;
            var profile = CurveConverter.ToKernel(label.Profile);
            await Assert.That(profile.DomainStart).IsLessThan(domain.UStart);
            await Assert.That(profile.DomainEnd).IsGreaterThan(domain.UEnd);
            var surface = SurfaceConverter.ToKernel(face.Surface!);
            var u = 4.25;
            var point = profile.Evaluate(u).Along(new Vector3d(0, 0, 1), .45);
            await Assert.That(surface.Evaluate(u, .45).OffsetFrom(point).Length).IsLessThan(1e-12);
        }
        var restored = await RoundTrip(record, "periodic-surface");
        await Assert.That(BrepOperations.Measure(restored).SurfaceArea).IsEqualTo(.6 * Math.Sqrt(2)).Within(1e-7);

        void WrapEdge(string edge, double z)
        {
            Find(model, "edges", $"wrap-e{edge}")["carrier"]!["param_range"] = new JsonArray(7.5, 8.5);
            Find(model, "curves", $"wrap-c{edge}")["geometry"] = PeriodicProfile(z);
        }

        static JsonObject PeriodicProfile(double z, bool open = false) => new()
            {
                ["kind"] = "nurbs", ["degree"] = 1, ["knots"] = PeriodicKnots(), ["periodic"] = true,
                ["poles"] = new JsonObject { ["form"] = "polynomial", ["points"] = new JsonArray(
                    Coordinate(1, 0, z), Coordinate(0, 1, z), Coordinate(-1, 0, z), Coordinate(0, -1, z),
                    Coordinate(open ? 2 : 1, 0, z)) },
            };

        static JsonArray PeriodicKnots() => new(-1, 0, 1, 2, 3, 4, 5);
        static JsonArray Row(double x, double y) => new(Coordinate(x, y, 0), Coordinate(x, y, 1));
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_exchange_a_circular_cap_using_its_authored_pole(bool spherical, bool reverse)
    {
        const double radius = 2;
        var rimZ = spherical ? 0 : 2;
        var poleZ = spherical ? 2 : 0;
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        Add("bodies", "body", new() { ["kind"] = "sheet", ["regions"] = new JsonArray("region") });
        Add("regions", "region", new() { ["body"] = "body", ["shells"] = new JsonArray("shell") });
        Add("shells", "shell", new() { ["region"] = "region", ["members"] = new JsonArray(new JsonObject { ["kind"] = "face", ["id"] = "face" }) });
        Add("faces", "face", new()
        {
            ["shell"] = "shell", ["surface"] = "surface", ["sense"] = reverse ? "reversed" : "forward",
            ["loops"] = new JsonObject { ["classification"] = "classified", ["outer"] = "rim", ["inner"] = new JsonArray("pole") },
        });
        var geometry = new JsonObject
        {
            ["kind"] = spherical ? "sphere" : "cone", ["axis"] = Coordinate(0, 0, 1), ["ref_direction"] = Coordinate(1, 0, 0),
            ["radius"] = spherical ? radius : 0,
        };
        geometry[spherical ? "center" : "origin"] = Coordinate(0, 0, 0);
        if (!spherical)
        {
            geometry["ratio"] = 1;
            geometry["half_angle"] = Math.PI / 4;
        }
        Add("surfaces", "surface", new() { ["geometry"] = geometry });
        Add("loops", "rim", new() { ["face"] = "face",
            ["boundary"] = new JsonObject { ["kind"] = "ring", ["coedges"] = new JsonArray("rim-use") } });
        Add("loops", "pole", new() { ["face"] = "face",
            ["boundary"] = new JsonObject { ["kind"] = "vertex", ["vertex"] = "pole-vertex" } });
        Add("coedges", "rim-use", new() { ["owner_loop"] = "rim", ["edge"] = "rim-edge", ["radial_next"] = "rim-use",
            ["sense"] = spherical ^ reverse ? "forward" : "reversed" });
        Add("edges", "rim-edge", new() { ["start"] = "rim-vertex", ["end"] = "rim-vertex",
            ["carrier"] = new JsonObject { ["curve"] = "rim-curve", ["param_range"] = new JsonArray(0, Math.Tau) } });
        Add("curves", "rim-curve", new() { ["geometry"] = new JsonObject
        {
            ["kind"] = "circle", ["center"] = Coordinate(0, 0, rimZ), ["axis"] = Coordinate(0, 0, 1),
            ["ref_direction"] = Coordinate(1, 0, 0), ["radius"] = radius,
        } });
        Add("vertices", "rim-vertex", new() { ["point"] = "rim-point" });
        Add("vertices", "pole-vertex", new() { ["point"] = "pole-point" });
        Add("points", "rim-point", new() { ["position"] = Coordinate(radius, 0, rimZ) });
        Add("points", "pole-point", new() { ["position"] = Coordinate(0, 0, poleZ) });

        var imported = CadIrGeometryReader.ReadBodies(Encode(document));
        await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var record = imported.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Edges.Length).IsEqualTo(2);
        var trims = record.Loops.Single().Trims;
        await Assert.That(trims.Count(trim => trim.Edge == 1)).IsEqualTo(2);
        var pole = trims.Single(trim => trim.SingularVertex.HasValue).SingularVertex!.Value;
        await Assert.That(record.Vertices[pole].Point).IsEqualTo(new Coordinate3(0, 0, poleZ));
        var expected = spherical ? 8 * Math.PI : 4 * Math.Sqrt(2) * Math.PI;
        await Assert.That(BrepOperations.Measure(record).SurfaceArea).IsEqualTo(expected).Within(2e-6);
        var wire = CadIrGeometryWriter.WriteBody(record, "test:round-cap");
        var encoded = JsonNode.Parse(wire)!["model"]!;
        await Assert.That(encoded["surfaces"]!.AsArray().Single()!["geometry"]!["kind"]!.GetValue<string>())
            .IsEqualTo(spherical ? "sphere" : "cone");
        await Assert.That(encoded["edges"]!.AsArray().Count).IsEqualTo(1);
        await Assert.That(encoded["faces"]!.AsArray().Single()!["sense"]!.GetValue<string>())
            .IsEqualTo(reverse ? "reversed" : "forward");
        await Assert.That(encoded["loops"]!.AsArray().Count).IsEqualTo(2);

        var importedAgain = CadIrGeometryReader.ReadBodies(wire);
        await Assert.That(importedAgain.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var restored = importedAgain.Regions.Single().Record;
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(restored.Edges.Length).IsEqualTo(2);
        await Assert.That(BrepOperations.Measure(restored).SurfaceArea).IsEqualTo(expected).Within(2e-6);

        if (spherical && !reverse)
        {
            var face = record.Faces.Single();
            var incorrect = (SphereSurfaceRecord)face.SurfaceLabel! with { Radius = radius * 1.1 };
            var fallback = record with { Faces = [face with { SurfaceLabel = incorrect }] };
            var fallbackWire = JsonNode.Parse(CadIrGeometryWriter.WriteBody(fallback, "test:rounded-fallback"))!["model"]!;
            await Assert.That(fallbackWire["surfaces"]!.AsArray().Single()!["geometry"]!["kind"]!.GetValue<string>())
                .IsEqualTo("nurbs");
            await Assert.That(fallbackWire["edges"]!.AsArray().Count).IsEqualTo(2);
        }

        void Add(string arena, string id, JsonObject value)
        {
            value["id"] = id;
            model[arena]!.AsArray().Add(value);
        }
    }

    [Test]
    [Arguments("circle")]
    [Arguments("ellipse")]
    [Arguments("in-plane")]
    [Arguments("placed-ellipse")]
    [Arguments("placement-roundoff")]
    [Arguments("cached-placed-ellipse")]
    [Arguments("fitted-placed-ellipse")]
    [Arguments("missing-directrix-cache")]
    [Arguments("loose-directrix-cache")]
    public async Task Should_bound_an_oblique_conic_sweep_across_the_angular_seam(string kind)
    {
        const double start = 5.9;
        const double end = 6.6;
        const double low = .2;
        const double high = .8;
        const double major = 3;
        const double faceBudget = 1e-6;
        var cacheFit = kind switch
        {
            "fitted-placed-ellipse" => .5 * faceBudget,
            "loose-directrix-cache" => .01,
            _ => 0,
        };
        var proceduralDirectrix = kind is "cached-placed-ellipse" or "fitted-placed-ellipse" or "missing-directrix-cache" or "loose-directrix-cache";
        var elliptical = proceduralDirectrix || kind is "ellipse" or "placed-ellipse" or "placement-roundoff";
        var minor = elliptical ? 1.7 : major;
        var translation = new Vector3d(.4, -.2, 2.0);
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddPlanarBody(model, "oblique", "sheet",
            [Point(start, low), Point(end, low), Point(start, high), Point(end, high)],
            [([[0, 1, 3, 2]], new(1, 0, 0), new(0, 0, 1))]);
        ReplaceParallel("0-1", low);
        ReplaceParallel("2-3", high);
        var directrix = Conic(default);
        if (proceduralDirectrix || kind is "placed-ellipse" or "placement-roundoff")
        {
            var offset = kind == "placement-roundoff" ? 1e12 : 0;
            directrix = new JsonObject
            {
                ["kind"] = "transformed", ["basis"] = Conic(new(-offset / 2, 0, 0), .5),
                ["transform"] = new JsonArray(new JsonArray(2, 0, 0, offset), new JsonArray(0, 2, 0, 0),
                    new JsonArray(0, 0, 2, 0)),
            };
        }
        if (proceduralDirectrix)
            directrix = WithSolvedDirectrix(model, "oblique-directrix-cache",
                kind == "missing-directrix-cache" ? null : directrix, cacheFit);
        model["curves"]!.AsArray().Add(new JsonObject { ["id"] = "oblique-directrix", ["geometry"] = directrix });
        var axis = kind == "in-plane" ? new Vector3d(.4, -.2, 0) : translation;
        model["procedural_surfaces"] = new JsonArray(new JsonObject
        {
            ["id"] = "oblique-sweep", ["definition"] = new JsonObject
            {
                ["kind"] = "linear_sweep", ["directrix"] = "oblique-directrix",
                ["direction"] = Coordinate(axis.X, axis.Y, axis.Z),
            },
        });
        Find(model, "surfaces", "oblique-s0")["geometry"] = new JsonObject
        {
            ["kind"] = "procedural", ["construction"] = "oblique-sweep",
        };

        var imported = CadIrGeometryReader.ReadBodies(Encode(document));
        if (kind is "missing-directrix-cache" or "loose-directrix-cache")
        {
            await Assert.That(imported.Regions.IsEmpty).IsTrue();
            var reason = kind == "missing-directrix-cache"
                ? "requires a solved cache for directrix 'oblique-directrix'"
                : "has a cache fit for directrix 'oblique-directrix' above its face tolerance";
            await Assert.That(imported.Failures.Single().Message).Contains(reason);
            return;
        }
        if (kind is "in-plane" or "placement-roundoff")
        {
            await Assert.That(imported.Regions.IsEmpty).IsTrue();
            await Assert.That(imported.Failures.Single().Message).Contains(kind == "in-plane" ? "directrix plane" : "roundoff");
            return;
        }
        await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var record = imported.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var face = record.Faces.Single();
        await Assert.That(face.Tolerance).IsEqualTo(cacheFit > 0 ? faceBudget : 0);
        var definition = (LinearExtrusionSurfaceRecord)face.SurfaceLabel!;
        var profile = (SplineCurveRecord)definition.Profile;
        await Assert.That(profile.Degree).IsEqualTo(2);
        await Assert.That(profile.Weights.All(weight => weight > 0)).IsTrue();
        await Assert.That(profile.Weights.IsEmpty).IsFalse();
        const int samples = 128;
        var area = 0d;
        for (var i = 0; i < samples; i++)
        {
            var (sin, cos) = Math.SinCos(start + (end - start) * (i + .5) / samples);
            area += new Vector3d(-major * sin, minor * cos, 0).Cross(translation).Length;
        }
        var expected = area * (end - start) * (high - low) / samples;
        await Assert.That(BrepOperations.Measure(record).SurfaceArea).IsEqualTo(expected).Within(2e-5);
        if (kind == "fitted-placed-ellipse")
        {
            await Assert.That(record.Tolerance!.Value).IsEqualTo(faceBudget);
            await Assert.That(record.Edges.All(edge => edge.Tolerance == 0)).IsTrue();
            await Assert.That(record.Vertices.All(vertex => vertex.Tolerance == 0)).IsTrue();
            // Use a smaller body tolerance to exercise the writer's face-specific value.
            var restored = await RoundTrip(record with { Tolerance = .25 * faceBudget }, "fitted-directrix");
            await Assert.That(restored.Faces.Single().Tolerance).IsEqualTo(faceBudget);
            await Assert.That(BrepOperations.Measure(restored).SurfaceArea).IsEqualTo(expected).Within(2e-5);
        }

        Point3d Point(double angle, double axial) => new Point3d(major * Math.Cos(angle), minor * Math.Sin(angle), 0)
            .Along(translation, axial);

        void ReplaceParallel(string key, double axial)
        {
            Find(model, "edges", $"oblique-e{key}")["carrier"]!["param_range"] = new JsonArray(start, end);
            Find(model, "curves", $"oblique-c{key}")["geometry"] = Conic(default(Point3d).Along(translation, axial));
        }

        JsonObject Conic(Point3d center, double scale = 1) => elliptical
            ? new() { ["kind"] = "ellipse", ["center"] = Coordinate(center.X, center.Y, center.Z),
                ["axis"] = Coordinate(0, 0, 1), ["major_direction"] = Coordinate(1, 0, 0),
                ["major_radius"] = major * scale, ["minor_radius"] = minor * scale }
            : new() { ["kind"] = "circle", ["center"] = Coordinate(center.X, center.Y, center.Z),
                ["axis"] = Coordinate(0, 0, 1), ["ref_direction"] = Coordinate(1, 0, 0), ["radius"] = major };
    }

    /// <summary>Verifies retained sweep parameters, including a rotated, translated and scaled line through nested placements.</summary>
    [Test]
    [Arguments("oblique")]
    [Arguments("revision")]
    [Arguments("parallel")]
    [Arguments("polyline")]
    [Arguments("placed")]
    [Arguments("placed-nonuniform")]
    [Arguments("cached-placed")]
    public async Task Should_bound_an_extrusion_of_a_linear_directrix_in_the_authored_chart(string kind)
    {
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddPlanarBody(model, "linear", "sheet",
            [new(0, 0, 0), new(2, 0, 0), new(1, 2, 0), new(3, 2, 0)],
            [([[0, 1, 3, 2]], new(1, 0, 0), new(0, 0, 1))]);
        var definition = new JsonObject
        {
            ["kind"] = kind == "revision" ? "extrusion" : "linear_sweep",
            ["directrix"] = "linear-c0-1",
            ["direction"] = kind == "parallel" ? Coordinate(2, 0, 0) : Coordinate(1, 2, 0),
        };
        if (kind == "polyline")
        {
            definition["directrix"] = "linear-polyline";
            model["curves"]!.AsArray().Add(new JsonObject
            {
                ["id"] = "linear-polyline", ["geometry"] = new JsonObject
                {
                    ["kind"] = "polyline", ["chordal_deflection"] = 0, ["samples"] = new JsonObject
                    {
                        ["kind"] = "parameterized", ["vertices"] = new JsonArray(
                            new JsonObject { ["point"] = Coordinate(0, 0, 0), ["parameter"] = 3 },
                            new JsonObject { ["point"] = Coordinate(1, 0, 0), ["parameter"] = 4 },
                            new JsonObject { ["point"] = Coordinate(2, 0, 0), ["parameter"] = 5 }),
                    },
                },
            });
        }
        var placed = kind is "placed" or "placed-nonuniform" or "cached-placed";
        if (placed)
        {
            definition["directrix"] = "linear-placed-line";
            model["curves"]!.AsArray().Add(new JsonObject
            {
                ["id"] = "linear-placed-line",
                ["geometry"] = new JsonObject
                {
                    ["kind"] = "transformed",
                    ["basis"] = new JsonObject
                    {
                        ["kind"] = "transformed",
                        ["basis"] = new JsonObject
                        {
                            ["kind"] = "line", ["origin"] = Coordinate(-1.5, 2, -2.5), ["direction"] = Coordinate(0, -1, 0),
                        },
                        ["transform"] = new JsonArray(new JsonArray(1, 0, 0, 1),
                            new JsonArray(0, kind == "placed-nonuniform" ? 2 : 1, 0, 0), new JsonArray(0, 0, 1, 0)),
                    },
                    ["transform"] = new JsonArray(new JsonArray(0, -2, 0, -2), new JsonArray(2, 0, 0, 1), new JsonArray(0, 0, 2, 5)),
                },
            });
            if (kind == "cached-placed")
            {
                var curve = Find(model, "curves", "linear-placed-line");
                curve["geometry"] = WithSolvedDirectrix(model, "linear-directrix-cache", curve["geometry"]!.DeepClone(), 0);
            }
        }
        if (kind == "revision")
        {
            definition["cache"] = new JsonObject
            {
                ["layout"] = "revision", ["form"] = new JsonObject
                {
                    ["revision"] = 2, ["tail_flag"] = false, ["flags"] = new JsonArray(true),
                    ["cache"] = new JsonObject { ["kind"] = "solved_cache", ["fit_tolerance"] = 0 },
                },
            };
            Find(model, "faces", "linear-f0")["sense"] = "reversed";
        }
        model["procedural_surfaces"] = new JsonArray(new JsonObject
        {
            ["id"] = "linear-sweep", ["definition"] = definition, ["record_bounds"] = null,
        });
        Find(model, "surfaces", "linear-s0")["geometry"] = new JsonObject { ["kind"] = "procedural", ["construction"] = "linear-sweep" };

        var imported = CadIrGeometryReader.ReadBodies(Encode(document));
        if (kind is "parallel" or "placed-nonuniform")
        {
            await Assert.That(imported.Regions.IsEmpty).IsTrue();
            await Assert.That(imported.Failures.Single().Message)
                .Contains(kind == "parallel" ? "parallel" : "scales unevenly");
            return;
        }
        await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var record = imported.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var face = record.Faces.Single();
        await Assert.That(face.FirstSideIsReversed).IsFalse();
        await Assert.That(face.ModeledDomain!.Value.UStart).IsEqualTo(3).Within(1e-9);
        await Assert.That(face.ModeledDomain.Value.UEnd).IsEqualTo(placed ? 4 : 5).Within(1e-9);
        var point = SurfaceConverter.ToKernel(face.Surface!).Evaluate(placed ? 3.5 : 4, .5);
        await Assert.That(point.X).IsEqualTo(1.5).Within(1e-9);
        await Assert.That(point.Y).IsEqualTo(1).Within(1e-9);
        await Assert.That(BrepOperations.Measure(record).SurfaceArea).IsEqualTo(4).Within(1e-8);
    }

    private static JsonObject WithSolvedDirectrix(JsonObject model, string id, JsonNode? solved, double fit)
    {
        model["procedural_curves"] = new JsonArray(new JsonObject
        {
            ["id"] = id, ["definition"] = new JsonObject
            {
                ["kind"] = "exact", ["cache"] = new JsonObject { ["fit_tolerance"] = fit },
            },
        });
        return new JsonObject { ["kind"] = "procedural", ["construction"] = id, ["cache"] = solved };
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_exchange_two_full_rims_of_a_round_solid_without_an_authored_meridian(bool frustum)
    {
        const double bottom = 2;
        const double height = 3;
        var top = frustum ? 3 : bottom;
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        Add("bodies", "body", new() { ["kind"] = "solid", ["regions"] = new JsonArray("region") });
        Add("regions", "region", new() { ["body"] = "body", ["shells"] = new JsonArray("shell") });
        Add("shells", "shell", new() { ["region"] = "region", ["members"] = new JsonArray(
            new JsonObject { ["kind"] = "face", ["id"] = "wall" }, new JsonObject { ["kind"] = "face", ["id"] = "floor" },
            new JsonObject { ["kind"] = "face", ["id"] = "lid" }) });
        var lateral = new JsonObject { ["kind"] = frustum ? "cone" : "cylinder", ["radius"] = bottom,
            ["origin"] = Coordinate(0, 0, 0), ["axis"] = Coordinate(0, 0, 1), ["ref_direction"] = Coordinate(1, 0, 0) };
        if (frustum)
        {
            lateral["ratio"] = 1;
            lateral["half_angle"] = Math.Atan((top - bottom) / height);
        }
        Add("surfaces", "lateral", new() { ["geometry"] = lateral });
        Add("faces", "wall", new() { ["shell"] = "shell", ["surface"] = "lateral", ["sense"] = "forward",
            ["loops"] = new JsonObject { ["classification"] = "unspecified", ["loops"] = new JsonArray("wall-upper", "wall-lower") } });
        AddRim("lower", "floor", bottom, 0, forward: true);
        AddRim("upper", "lid", top, height, forward: false);

        var imported = CadIrGeometryReader.ReadBodies(Encode(document));
        await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var record = imported.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Edges.Length).IsEqualTo(3);
        await Assert.That(record.Vertices.Length).IsEqualTo(2);
        await Assert.That(record.Faces.Length).IsEqualTo(3);
        var sharedSeam = record.Loops[record.Faces[0].Loops.Single()].Trims.GroupBy(trim => trim.Edge).Single(group => group.Count() == 2);
        await Assert.That(sharedSeam.Count(trim => trim.IsReversed)).IsEqualTo(1);
        var measured = BrepOperations.Measure(record);
        await Assert.That(measured.Volume).IsEqualTo(Math.PI * (bottom * bottom + bottom * top + top * top)).Within(2e-5);
        await Assert.That(measured.SurfaceArea).IsEqualTo(Math.PI * (bottom * bottom + top * top +
            (bottom + top) * double.Hypot(height, top - bottom))).Within(2e-5);

        var wire = CadIrGeometryWriter.WriteBody(record, "test:round-band");
        var encoded = JsonNode.Parse(wire)!["model"]!;
        var wall = encoded["surfaces"]!.AsArray().Select(row => row!["geometry"]!["kind"]!.GetValue<string>())
            .Single(kind => kind != "plane");
        await Assert.That(wall).IsEqualTo(frustum ? "cone" : "cylinder");
        await Assert.That(encoded["edges"]!.AsArray().Count).IsEqualTo(2);
        await Assert.That(encoded["coedges"]!.AsArray().Count).IsEqualTo(4);

        var importedAgain = CadIrGeometryReader.ReadBodies(wire);
        await Assert.That(importedAgain.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var restored = importedAgain.Regions.Single().Record;
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(restored.Edges.Length).IsEqualTo(3);
        var restoredMeasures = BrepOperations.Measure(restored);
        await Assert.That(restoredMeasures.Volume).IsEqualTo(measured.Volume).Within(2e-5);
        await Assert.That(restoredMeasures.SurfaceArea).IsEqualTo(measured.SurfaceArea).Within(2e-5);

        void AddRim(string rim, string cap, double radius, double heightAt, bool forward)
        {
            var capUse = cap + "-use";
            var wallUse = "wall-" + rim + "-use";
            Add("faces", cap, new() { ["shell"] = "shell", ["surface"] = cap + "-surface", ["sense"] = "forward",
                ["loops"] = new JsonObject { ["classification"] = "classified", ["outer"] = cap + "-loop", ["inner"] = new JsonArray() } });
            Add("surfaces", cap + "-surface", new() { ["geometry"] = new JsonObject
            {
                ["kind"] = "plane", ["origin"] = Coordinate(0, 0, heightAt), ["normal"] = Coordinate(0, 0, forward ? -1 : 1),
                ["u_axis"] = Coordinate(1, 0, 0),
            } });
            Add("loops", cap + "-loop", new() { ["face"] = cap,
                ["boundary"] = new JsonObject { ["kind"] = "ring", ["coedges"] = new JsonArray(capUse) } });
            Add("loops", "wall-" + rim, new() { ["face"] = "wall",
                ["boundary"] = new JsonObject { ["kind"] = "ring", ["coedges"] = new JsonArray(wallUse) } });
            Add("coedges", capUse, new() { ["owner_loop"] = cap + "-loop", ["edge"] = rim + "-edge",
                ["radial_next"] = wallUse, ["sense"] = forward ? "reversed" : "forward" });
            Add("coedges", wallUse, new() { ["owner_loop"] = "wall-" + rim, ["edge"] = rim + "-edge",
                ["radial_next"] = capUse, ["sense"] = forward ? "forward" : "reversed" });
            Add("edges", rim + "-edge", new()
            {
                ["start"] = rim + "-vertex", ["end"] = rim + "-vertex",
                ["carrier"] = new JsonObject { ["curve"] = rim + "-curve", ["param_range"] = new JsonArray(0, Math.Tau) },
            });
            Add("curves", rim + "-curve", new() { ["geometry"] = new JsonObject
            {
                ["kind"] = "circle", ["center"] = Coordinate(0, 0, heightAt), ["axis"] = Coordinate(0, 0, 1),
                ["ref_direction"] = Coordinate(1, 0, 0), ["radius"] = radius,
            } });
            Add("vertices", rim + "-vertex", new() { ["point"] = rim + "-point" });
            Add("points", rim + "-point", new() { ["position"] = Coordinate(radius, 0, heightAt) });
        }

        void Add(string arena, string id, JsonObject row)
        {
            row["id"] = id;
            model[arena]!.AsArray().Add(row);
        }
    }

    [Test]
    public async Task Should_preserve_independent_region_tolerances_and_write_a_polyline_on_its_original_parameter()
    {
        var document = CreateDocument();
        var model = document["model"]!.AsObject();
        AddPlanarBody(model, "tight", "sheet",
            [new(0, 0, 0), new(2, 0, 0), new(0, 2, 0), new(2, 2, 0)],
            [([[0, 1, 3, 2]], new(1, 0, 0), new(0, 0, 1))]);
        AddPlanarBody(model, "wide", "sheet",
            [new(0, 0, 1), new(2, 0, 1), new(0, 2, 1), new(2, 2, 1)],
            [([[0, 1, 3, 2]], new(1, 0, 0), new(0, 0, 1))]);
        Find(model, "faces", "tight-f0")["tolerance"] = 2e-7;
        Find(model, "faces", "wide-f0")["tolerance"] = 2e-4;
        Find(model, "edges", "wide-e0-1")["tolerance"] = 1e-3;

        var imported = CadIrGeometryReader.ReadBodies(Encode(document));
        await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var tight = imported.Regions.Single(region => region.BodyId == "tight-body").Record;
        var wide = imported.Regions.Single(region => region.BodyId == "wide-body").Record;
        await Assert.That(tight.Tolerance!.Value).IsEqualTo(2e-7);
        await Assert.That(wide.Tolerance!.Value).IsEqualTo(2e-4);
        await Assert.That(wide.Edges.Max(edge => edge.Tolerance)).IsEqualTo(1e-3);

        var edge = wide.Edges[0];
        var withPolyline = wide with
        {
            Edges = wide.Edges.SetItem(0, edge with
            {
                Curve = new PolylineRecord([new(0, 0, 1), new(1, 0, 1), new(2, 0, 1)]), Start = 0, End = 2,
            }),
        };
        var wire = JsonNode.Parse(CadIrGeometryWriter.WriteBody(withPolyline, "toolkit:polyline"))!["model"]!.AsObject();
        var knots = Find(wire, "curves", "toolkit:polyline:curve#0")["geometry"]!["knots"]!.AsArray()
            .Select(knot => knot!.GetValue<double>()).ToArray();
        await Assert.That(knots.SequenceEqual(new[] { 0d, 0d, 1d, 2d, 2d })).IsTrue();
        var restored = await RoundTrip(withPolyline, "polyline");
        await Assert.That(restored.Tolerance!.Value).IsEqualTo(2e-4);
        await Assert.That(BrepOperations.Measure(restored).SurfaceArea).IsEqualTo(4).Within(1e-8);
    }

    /// <summary>Writes the outer shell and its cavity before an independently owned open shell.</summary>
    [Test]
    public async Task Should_write_a_hollow_solid_before_an_open_sheet()
    {
        // Replays solidcore-cadir/src/write/tests.rs::a_hollow_solid_beside_a_sheet_reads_back_with_its_void.
        var source = CreateHollowSolidAndSheetRecord();
        source.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(source.Shells.Length).IsEqualTo(3);
        await Assert.That(source.Regions.Single(region => region.IsExterior).Shells.Select(use => use.Shell)
            .SequenceEqual([0, 1])).IsTrue();
        await Assert.That(source.Regions.Single(region => !region.IsExterior && !region.IsVoid).Shells.Select(use => use.Shell)
            .SequenceEqual([1, 2])).IsTrue();
        await Assert.That(source.Regions.Single(region => region.IsVoid).Shells.Select(use => use.Shell)
            .SequenceEqual([2])).IsTrue();

        var bytes = CadIrGeometryWriter.WriteBody(source, "toolkit:hollow-and-sheet");
        var wire = JsonNode.Parse(bytes)!["model"]!;
        await Assert.That(wire["bodies"]!.AsArray().Single()!["kind"]!.GetValue<string>()).IsEqualTo("general");
        var exportedRegions = wire["regions"]!.AsArray();
        await Assert.That(exportedRegions.Count).IsEqualTo(2);
        await Assert.That(ReadShellOrdinals(exportedRegions[0]!).SequenceEqual([1, 2])).IsTrue();
        await Assert.That(ReadShellOrdinals(exportedRegions[1]!).SequenceEqual([0])).IsTrue();

        var restored = CadIrGeometryReader.ReadBodies(bytes);
        await Assert.That(restored.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        await Assert.That(restored.Regions.Length).IsEqualTo(2);
        var restoredSolid = restored.Regions[0].Record;
        var restoredSheet = restored.Regions[1].Record;
        restoredSolid.ValidateTopology(requireMatchingTrimParameters: true);
        restoredSheet.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That((restoredSolid.Shells.Length, restoredSolid.Faces.Length,
            restoredSolid.Edges.Length, restoredSolid.Vertices.Length)).IsEqualTo((2, 12, 24, 16));
        await Assert.That((restoredSheet.Shells.Length, restoredSheet.Faces.Length,
            restoredSheet.Edges.Length, restoredSheet.Vertices.Length)).IsEqualTo((1, 5, 12, 8));
        var solid = BrepOperations.Measure(restoredSolid);
        var open = BrepOperations.Measure(restoredSheet);
        await Assert.That(solid.SolidCount).IsEqualTo(1);
        await Assert.That(solid.VoidCount).IsEqualTo(1);
        await Assert.That(solid.Volume).IsEqualTo(936).Within(1e-8);
        await Assert.That(open.SolidCount).IsEqualTo(0);
        await Assert.That(open.SurfaceArea).IsEqualTo(5).Within(1e-8);

        static IEnumerable<int> ReadShellOrdinals(JsonNode region) =>
            region["shells"]!.AsArray().Select(node =>
            {
                var id = node!.GetValue<string>();
                return int.Parse(id.AsSpan(id.LastIndexOf('#') + 1), System.Globalization.CultureInfo.InvariantCulture);
            });
    }

    /// <summary>Imports the fixed Rust wire with its ordered solid, cavity, and independent sheet.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_read_native_cadir_11_mixed_body_in_canonical_order(bool recovering)
    {
        // Replays solidcore-cadir/src/write/tests.rs::a_hollow_solid_beside_a_sheet_reads_back_with_its_void.
        var bytes = ReadNativeCadir11MixedBody();
        var import = recovering
            ? CadIrGeometryReader.ReadBodiesRecoveringFaces(bytes)
            : CadIrGeometryReader.ReadBodies(bytes);
        await AssertCadir11MixedBody(bytes, import);
    }

    /// <summary>Round-trips the managed equivalent through the opt-in CADIR 11 writer.</summary>
    [Test]
    public async Task Should_write_cadir_11_with_inverse_owners_and_explicit_edge_ends()
    {
        var bytes = CadIrGeometryWriter.WriteBodyV11(CreateHollowSolidAndSheetRecord(), "test:written", "part");
        await AssertCadir11MixedBody(bytes, CadIrGeometryReader.ReadBodies(bytes));
    }

    /// <summary>Orders CADIR 11 body arenas by identity while retaining independent topology for each region.</summary>
    [Test]
    public async Task Should_write_multiple_cadir_11_bodies_in_identity_order_with_separate_topology()
    {
        const string boxBodyId = "test:a:body#0";
        const string mixedBodyId = "test:z:body#0";
        const string boxRegionId = "test:a:region#0000000000";
        const string solidRegionId = "test:z:region#0000000000";
        const string sheetRegionId = "test:z:region#0000000001";
        var box = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(40, 0, 0)), 2, 3, 4));
        var bytes = CadIrGeometryWriter.WriteBodiesV11([new(CreateHollowSolidAndSheetRecord(), "test:z"), new(box, "test:a")]);
        var geometry = JsonNode.Parse(bytes)!["geometry"]!;
        await Assert.That(Rows("bodies").Select(body => Text(body, "id")).SequenceEqual([boxBodyId, mixedBodyId])).IsTrue();
        await Assert.That(Rows("regions").Select(region => (Text(region, "id"), Text(region, "body")))
            .SequenceEqual([(boxRegionId, boxBodyId), (solidRegionId, mixedBodyId), (sheetRegionId, mixedBodyId)])).IsTrue();

        var shellRegions = Rows("shells").ToDictionary(row => Text(row, "id"), row => Text(row, "region"));
        var faceRegions = Rows("faces").ToDictionary(row => Text(row, "id"), row => shellRegions[Text(row, "shell")]);
        var loopRegions = Rows("loops").ToDictionary(row => Text(row, "id"), row => faceRegions[Text(row, "face")]);
        var coedgesByRegion = Rows("coedges").ToLookup(row => loopRegions[Text(row, "owner_loop")]);
        var edges = Rows("edges").ToDictionary(row => Text(row, "id"));
        var vertices = Rows("vertices").Select(row => Text(row, "id")).ToHashSet();
        var boxEndpoints = ReadEndpoints(boxRegionId);
        var solidEndpoints = ReadEndpoints(solidRegionId);
        var sheetEndpoints = ReadEndpoints(sheetRegionId);
        await Assert.That((boxEndpoints.Count, solidEndpoints.Count, sheetEndpoints.Count)).IsEqualTo((8, 16, 8));
        await Assert.That(boxEndpoints.All(id => id.StartsWith("test:a:", StringComparison.Ordinal))).IsTrue();
        await Assert.That(solidEndpoints.Concat(sheetEndpoints).All(id => id.StartsWith("test:z:", StringComparison.Ordinal))).IsTrue();
        await Assert.That(solidEndpoints.Overlaps(sheetEndpoints)).IsFalse();
        await Assert.That(boxEndpoints.Concat(solidEndpoints).Concat(sheetEndpoints).All(vertices.Contains)).IsTrue();

        var imported = CadIrGeometryReader.ReadBodies(bytes);
        await Assert.That(imported.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        await Assert.That(imported.Regions.Length).IsEqualTo(3);
        var byBody = imported.Regions.ToLookup(region => region.BodyId);
        var restoredBox = byBody[boxBodyId].Single();
        var restoredSolid = byBody[mixedBodyId].Single(region => region.RegionId == solidRegionId);
        var restoredSheet = byBody[mixedBodyId].Single(region => region.RegionId == sheetRegionId);
        await Assert.That(restoredBox.RegionId).IsEqualTo(boxRegionId);
        foreach (var importedRegion in imported.Regions)
            importedRegion.Record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(Counts(restoredBox.Record)).IsEqualTo((1, 6, 12, 8));
        await Assert.That(Counts(restoredSolid.Record)).IsEqualTo((2, 12, 24, 16));
        await Assert.That(Counts(restoredSheet.Record)).IsEqualTo((1, 5, 12, 8));
        await Assert.That(BrepOperations.Measure(restoredBox.Record).Volume).IsEqualTo(24).Within(1e-8);
        var solidMeasure = BrepOperations.Measure(restoredSolid.Record);
        await Assert.That(solidMeasure.VoidCount).IsEqualTo(1);
        await Assert.That(solidMeasure.Volume).IsEqualTo(936).Within(1e-8);
        var sheetMeasure = BrepOperations.Measure(restoredSheet.Record);
        await Assert.That(sheetMeasure.SolidCount).IsEqualTo(0);
        await Assert.That(sheetMeasure.SurfaceArea).IsEqualTo(5).Within(1e-8);

        IEnumerable<JsonNode> Rows(string arena) => geometry[arena]!.AsArray().OfType<JsonNode>();

        HashSet<string> ReadEndpoints(string regionId) => coedgesByRegion[regionId]
            .Select(row => edges[Text(row, "edge")]["ends"]!)
            .SelectMany(ends => new[] { Text(ends, "start"), Text(ends, "end") }).ToHashSet(StringComparer.Ordinal);

        static string Text(JsonNode row, string field) => row[field]!.GetValue<string>();

        static (int Shells, int Faces, int Edges, int Vertices) Counts(BrepRecord record) =>
            (record.Shells.Length, record.Faces.Length, record.Edges.Length, record.Vertices.Length);
    }

    /// <summary>Imports the fixed Rust cylinder and sheet without changing their regions or shared rim topology.</summary>
    [Test]
    public async Task Should_read_native_cadir_11_cylinder_and_sheet()
    {
        var bytes = File.ReadAllBytes(Path.Combine(AppContext.BaseDirectory, "Reference", "solidcore-cadir-v11-cylinder-and-sheet.json"));
        await AssertCadir11CylinderAndSheet(bytes, CadIrGeometryReader.ReadBodies(bytes));
    }

    /// <summary>Writes a mixed curved body through the opt-in CADIR 11 API and reads both regions back.</summary>
    [Test]
    public async Task Should_write_cadir_11_cylinder_and_sheet_with_independent_regions()
    {
        var source = CreateCylinderAndSheetRecord();
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var bytes = CadIrGeometryWriter.WriteBodyV11(source, "test:written", "part");
        await AssertCadir11CylinderAndSheet(bytes, CadIrGeometryReader.ReadBodies(bytes));
    }

    private static async Task AssertCadir11CylinderAndSheet(byte[] bytes, CadIrGeometryImport import)
    {
        const string bodyId = "test:written:body#0";
        const string solidId = "test:written:region#0000000000";
        const string sheetId = "test:written:region#0000000001";
        const string solidShell = "test:written:shell#1";
        const string sheetShell = "test:written:shell#0";
        var document = JsonNode.Parse(bytes)!;
        await Assert.That(Text(document, "ir_version")).IsEqualTo("11");
        var geometry = document["geometry"]!;
        var body = Rows("bodies").Single();
        await Assert.That(Text(body, "id")).IsEqualTo(bodyId);
        await Assert.That(Text(body, "kind")).IsEqualTo("general");
        await Assert.That(body.AsObject().ContainsKey("regions")).IsFalse();
        var regions = Rows("regions").ToArray();
        await Assert.That(regions.Select(region => (Text(region, "id"), Text(region, "body"),
                region["shells"]!.AsArray().Single()!.GetValue<string>()))
            .SequenceEqual([(solidId, bodyId, solidShell), (sheetId, bodyId, sheetShell)])).IsTrue();
        var faces = Rows("faces").ToArray();
        await Assert.That(faces.Select(face => Text(face, "shell")).SequenceEqual(
            Enumerable.Repeat(solidShell, 3).Concat(Enumerable.Repeat(sheetShell, 5)))).IsTrue();

        var surfaces = Rows("surfaces").ToDictionary(row => Text(row, "id"), row => row["geometry"]!["value"]!);
        var solidFaces = faces.Where(face => Text(face, "shell") == solidShell).ToArray();
        await Assert.That(solidFaces.Select(face => Text(surfaces[Text(face, "surface")], "kind")).Order()
            .SequenceEqual(["cylinder", "plane", "plane"])).IsTrue();
        var cylinderFace = solidFaces.Single(face => Text(surfaces[Text(face, "surface")], "kind") == "cylinder");
        var cylinder = surfaces[Text(cylinderFace, "surface")];
        await Assert.That(cylinder["radius"]!.GetValue<double>()).IsEqualTo(4).Within(1e-8);
        var wallLoop = Text(cylinderFace["loops"]!, "outer");
        var wallCoedges = Rows("coedges").Where(coedge => Text(coedge, "owner_loop") == wallLoop).ToArray();
        await Assert.That(wallCoedges.Length).IsEqualTo(4);
        await Assert.That(wallCoedges.All(coedge => coedge["pcurves"]!.AsArray().Count == 0)).IsTrue();
        var rims = Rows("edges").Where(edge => Text(edge["ends"]!, "start") == Text(edge["ends"]!, "end")).ToArray();
        await Assert.That(rims.Length).IsEqualTo(2);
        var curves = Rows("curves").ToDictionary(row => Text(row, "id"), row => row["geometry"]!["value"]!);
        var coedges = Rows("coedges").ToLookup(coedge => Text(coedge, "edge"));
        foreach (var rim in rims)
        {
            var carrier = rim["carrier"]!;
            var circle = curves[Text(carrier, "curve")];
            await Assert.That(Text(circle, "kind")).IsEqualTo("circle");
            await Assert.That(circle["radius"]!.GetValue<double>()).IsEqualTo(4).Within(1e-8);
            var spatialRange = carrier["param_range"]!.AsArray();
            await Assert.That(spatialRange[0]!.GetValue<double>()).IsEqualTo(0).Within(1e-8);
            await Assert.That(spatialRange[1]!.GetValue<double>()).IsEqualTo(Math.Tau).Within(1e-8);

            var uses = coedges[Text(rim, "id")].Select(coedge => coedge["pcurves"]!.AsArray()).ToArray();
            await Assert.That(uses.Select(pcurves => pcurves.Count).Order().SequenceEqual([0, 1])).IsTrue();
            var capRange = uses.Single(pcurves => pcurves.Count == 1).Single()!["parameter_range"]!.AsArray();
            var capParameters = capRange.Select(value => value!.GetValue<double>()).Order().ToArray();
            await Assert.That(capParameters[0]).IsEqualTo(0).Within(1e-8);
            await Assert.That(capParameters[1]).IsEqualTo(4 * Math.Tau).Within(1e-8);
        }
        var vertices = Rows("vertices").ToDictionary(row => Text(row, "id"), row => Text(row, "point"));
        var points = Rows("points").ToDictionary(row => Text(row, "id"), row => row["position"]!);
        var rimHeights = rims.Select(edge => points[vertices[Text(edge["ends"]!, "start")]]["z"]!.GetValue<double>())
            .Order().ToArray();
        await Assert.That(rimHeights[0]).IsEqualTo(0).Within(1e-8);
        await Assert.That(rimHeights[1]).IsEqualTo(10).Within(1e-8);

        await Assert.That(import.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        await Assert.That(import.Regions.Length).IsEqualTo(2);
        var solid = import.Regions[0];
        var sheet = import.Regions[1];
        await Assert.That((solid.BodyId, solid.RegionId)).IsEqualTo((bodyId, solidId));
        await Assert.That((sheet.BodyId, sheet.RegionId)).IsEqualTo((bodyId, sheetId));
        await Assert.That(solid.FaceOrigins.SequenceEqual(faces.Take(3).Select(face => Text(face, "id")))).IsTrue();
        await Assert.That(sheet.FaceOrigins.SequenceEqual(faces.Skip(3).Select(face => Text(face, "id")))).IsTrue();
        solid.Record.ValidateTopology(requireMatchingTrimParameters: true);
        sheet.Record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(Counts(solid.Record)).IsEqualTo((1, 3, 3, 2));
        await Assert.That(Counts(sheet.Record)).IsEqualTo((1, 5, 12, 8));
        var support = solid.Record.Faces.Select(face => face.SurfaceLabel).OfType<CylinderSurfaceRecord>().Single();
        await Assert.That(support.Radius).IsEqualTo(4).Within(1e-8);
        await Assert.That(BrepConverter.ToKernel(solid.Record, validateTopology: true).IsManifoldSolid).IsTrue();
        var solidMeasure = BrepOperations.Measure(solid.Record);
        await Assert.That(solidMeasure.SolidCount).IsEqualTo(1);
        await Assert.That(solidMeasure.VoidCount).IsEqualTo(0);
        await Assert.That(solidMeasure.Volume).IsEqualTo(Math.PI * 4 * 4 * 10).Within(1e-8);
        var sheetMeasure = BrepOperations.Measure(sheet.Record);
        await Assert.That(sheetMeasure.SolidCount).IsEqualTo(0);
        await Assert.That(sheetMeasure.SurfaceArea).IsEqualTo(5).Within(1e-8);

        IEnumerable<JsonNode> Rows(string arena) => geometry[arena]!.AsArray().OfType<JsonNode>();

        static string Text(JsonNode row, string field) => row[field]!.GetValue<string>();

        static (int Shells, int Faces, int Edges, int Vertices) Counts(BrepRecord record) =>
            (record.Shells.Length, record.Faces.Length, record.Edges.Length, record.Vertices.Length);
    }

    /// <summary>Writes two solids and an open sheet with either a named cylinder or its exact tensor wall.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_write_cadir_11_cylinder_box_and_sheet_with_separate_regions(bool useTensorWall)
    {
        const string bodyId = "test:written:body#0";
        const string cylinderRegion = "test:written:region#0000000000";
        const string boxRegion = "test:written:region#0000000001";
        const string sheetRegion = "test:written:region#0000000002";
        const string cylinderShell = "test:written:shell#1";
        const string boxShell = "test:written:shell#2";
        const string sheetShell = "test:written:shell#0";

        var source = useTensorWall ? CreateTensorCylinderBoxAndSheetRecord() : CreateCylinderBoxAndSheetRecord();
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var bytes = CadIrGeometryWriter.WriteBodyV11(source, "test:written", "part");
        var geometry = JsonNode.Parse(bytes)!["geometry"]!;
        var body = Rows("bodies").Single();
        await Assert.That(Text(body, "id")).IsEqualTo(bodyId);
        await Assert.That(Text(body, "kind")).IsEqualTo("general");
        await Assert.That(body.AsObject().ContainsKey("regions")).IsFalse();
        await Assert.That(Rows("regions").Select(row => (Text(row, "id"), Text(row, "body"),
                row["shells"]!.AsArray().Single()!.GetValue<string>()))
            .SequenceEqual([(cylinderRegion, bodyId, cylinderShell), (boxRegion, bodyId, boxShell),
                (sheetRegion, bodyId, sheetShell)])).IsTrue();

        var faces = Rows("faces").ToArray();
        await Assert.That(faces.Select(face => Text(face, "shell")).SequenceEqual(Enumerable.Repeat(cylinderShell, 3)
            .Concat(Enumerable.Repeat(boxShell, 6)).Concat(Enumerable.Repeat(sheetShell, 5)))).IsTrue();
        var carriers = Rows("surfaces").ToDictionary(row => Text(row, "id"), row => row["geometry"]!["value"]!);
        var cylinderCarriers = faces.Take(3).Select(face => carriers[Text(face, "surface")]).ToArray();
        if (useTensorWall)
        {
            await Assert.That(cylinderCarriers.All(surface => Text(surface, "kind") is "nurbs" or "plane")).IsTrue();
            var wall = cylinderCarriers.Single(surface => Text(surface, "kind") == "nurbs" &&
                surface["u_degree"]!.GetValue<int>() == 2);
            await Assert.That(wall["v_degree"]!.GetValue<int>()).IsEqualTo(1);
            await Assert.That(Text(wall["poles"]!, "kind")).IsEqualTo("rational");
            await Assert.That(wall["normal_reversed"]!.GetValue<bool>()).IsFalse();
        }
        else
        {
            await Assert.That(cylinderCarriers.Select(surface => Text(surface, "kind")).Order()
                .SequenceEqual(["cylinder", "plane", "plane"])).IsTrue();
            var cylinder = cylinderCarriers.Single(surface => Text(surface, "kind") == "cylinder");
            await Assert.That(cylinder["radius"]!.GetValue<double>()).IsEqualTo(4).Within(1e-8);
        }
        await Assert.That(faces.Skip(3).All(face => Text(carriers[Text(face, "surface")], "kind") == "plane")).IsTrue();

        var import = CadIrGeometryReader.ReadBodies(bytes);
        await Assert.That(import.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        await Assert.That(import.Regions.Select(region => (region.RegionId, region.BodyId))
            .SequenceEqual([(cylinderRegion, bodyId), (boxRegion, bodyId), (sheetRegion, bodyId)])).IsTrue();
        var cylinderPart = import.Regions[0];
        var boxPart = import.Regions[1];
        var sheetPart = import.Regions[2];
        await Assert.That(cylinderPart.FaceOrigins.SequenceEqual(faces.Take(3).Select(face => Text(face, "id")))).IsTrue();
        await Assert.That(boxPart.FaceOrigins.SequenceEqual(faces.Skip(3).Take(6).Select(face => Text(face, "id")))).IsTrue();
        await Assert.That(sheetPart.FaceOrigins.SequenceEqual(faces.Skip(9).Select(face => Text(face, "id")))).IsTrue();
        await Assert.That(Counts(cylinderPart.Record)).IsEqualTo((1, 3, 3, 2));
        await Assert.That(Counts(boxPart.Record)).IsEqualTo((1, 6, 12, 8));
        await Assert.That(Counts(sheetPart.Record)).IsEqualTo((1, 5, 12, 8));
        await Assert.That(cylinderPart.Record.Faces.Count(face => face.SurfaceLabel is CylinderSurfaceRecord))
            .IsEqualTo(useTensorWall ? 0 : 1);
        await CheckRegion(cylinderPart.Record, true, 160 * Math.PI);
        await CheckRegion(boxPart.Record, true, 24);
        await CheckRegion(sheetPart.Record, false, 5);

        IEnumerable<JsonNode> Rows(string arena) => geometry[arena]!.AsArray().OfType<JsonNode>();

        static string Text(JsonNode row, string field) => row[field]!.GetValue<string>();

        static (int Shells, int Faces, int Edges, int Vertices) Counts(BrepRecord record) =>
            (record.Shells.Length, record.Faces.Length, record.Edges.Length, record.Vertices.Length);

        static async Task CheckRegion(BrepRecord record, bool isSolid, double measure)
        {
            record.ValidateTopology(requireMatchingTrimParameters: true);
            var kernel = BrepConverter.ToKernel(record, validateTopology: true);
            await Assert.That(kernel.IsManifoldSolid).IsEqualTo(isSolid);
            var properties = BrepOperations.Measure(record);
            await Assert.That(properties.SolidCount).IsEqualTo(isSolid ? 1 : 0);
            await Assert.That(properties.VoidCount).IsEqualTo(0);
            await Assert.That(isSolid ? properties.Volume : properties.SurfaceArea).IsEqualTo(measure).Within(1e-8);
        }
    }

    private static BrepRecord CreateCylinderBoxAndSheetRecord() => BuildCylinderBoxAndSheetRecord(useTensorWall: false);

    private static BrepRecord CreateTensorCylinderBoxAndSheetRecord() => BuildCylinderBoxAndSheetRecord(useTensorWall: true);

    private static BrepRecord BuildCylinderBoxAndSheetRecord(bool useTensorWall)
    {
        var cylinder = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(Frame3d.Identity, 4, 10));
        if (useTensorWall)
        {
            var wall = cylinder.Faces.Single(face => face.SurfaceLabel is CylinderSurfaceRecord);
            cylinder = cylinder with { Faces = cylinder.Faces.SetItem(cylinder.Faces.IndexOf(wall), wall with { SurfaceLabel = null }) };
        }

        var box = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(40, 0, 0)), 2, 3, 4));
        var compound = BrepRecord.CreateMaterialCompound([cylinder, box]).Record;
        return CreateOpenBoxBesideSolid(compound);
    }

    /// <summary>Rejects incomplete envelopes and orphaned face ownership before region conversion.</summary>
    [Test]
    [Arguments("scope")]
    [Arguments("owning shell")]
    public async Task Should_refuse_malformed_cadir_11_document_ownership(string field)
    {
        var document = JsonNode.Parse(ReadNativeCadir11MixedBody())!.AsObject();
        if (field == "scope")
            document["scope"] = new JsonArray();
        else
            document["geometry"]!["faces"]![0]!["shell"] = "test:written:shell#99";
        var bytes = Encode(document);
        await Assert.That(() => CadIrGeometryReader.ReadBodies(bytes)).Throws<JsonException>().WithMessageMatching($"*{field}*");
        await Assert.That(() => CadIrGeometryReader.ReadBodiesRecoveringFaces(bytes)).Throws<JsonException>().WithMessageMatching($"*{field}*");
    }

    /// <summary>Rejects a CADIR 11 face arena whose distinct IDs are out of order.</summary>
    [Test]
    public async Task Should_refuse_cadir_11_geometry_out_of_canonical_identity_order()
    {
        var document = JsonNode.Parse(ReadNativeCadir11MixedBody())!.AsObject();
        var faces = document["geometry"]!["faces"]!.AsArray();
        var first = faces[0];
        faces.RemoveAt(0);
        faces.Insert(1, first);
        await Assert.That(() => CadIrGeometryReader.ReadBodies(Encode(document))).Throws<JsonException>()
            .WithMessageMatching("*faces*canonical identity order*");
    }

    /// <summary>Keeps the independently owned sheet and the cavity if one outer face's carrier is missing.</summary>
    [Test]
    public async Task Should_recover_a_cadir_11_face_without_reordering_the_cavity_or_sheet()
    {
        var document = JsonNode.Parse(ReadNativeCadir11MixedBody())!.AsObject();
        var face = document["geometry"]!["faces"]![0]!;
        var removed = face["id"]!.GetValue<string>();
        face["surface"] = "test:written:surface#99";
        var bytes = Encode(document);
        var strict = CadIrGeometryReader.ReadBodies(bytes);
        await Assert.That(strict.Failures.Single().Message).Contains("surface#99");
        await Assert.That(strict.Regions.Single().RegionId).IsEqualTo("test:written:region#0000000001");

        var recovered = CadIrGeometryReader.ReadBodiesRecoveringFaces(bytes);
        await Assert.That(recovered.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var outer = recovered.Regions[0];
        var sheet = recovered.Regions[1];
        await Assert.That(outer.RegionId).IsEqualTo("test:written:region#0000000000");
        await Assert.That(sheet.RegionId).IsEqualTo(strict.Regions[0].RegionId);
        await Assert.That(outer.OmittedFaces.Single().FaceId).IsEqualTo(removed);
        await Assert.That(outer.Record.Shells.Length).IsEqualTo(2);
        await Assert.That(outer.Record.Faces.Length).IsEqualTo(11);
        var cavity = outer.Record.Regions.Single(region => region.IsVoid);
        await Assert.That(cavity.Shells.Single().Shell).IsEqualTo(1);
        outer.Record.ValidateTopology(requireMatchingTrimParameters: true);
        sheet.Record.ValidateTopology(requireMatchingTrimParameters: true);
    }

    private static byte[] ReadNativeCadir11MixedBody() =>
        File.ReadAllBytes(Path.Combine(AppContext.BaseDirectory, "Reference", "solidcore-cadir-v11-hollow-and-sheet.json"));

    private static async Task AssertCadir11MixedBody(byte[] bytes, CadIrGeometryImport import)
    {
        const string bodyId = "test:written:body#0";
        const string solidId = "test:written:region#0000000000";
        const string sheetId = "test:written:region#0000000001";
        var document = JsonNode.Parse(bytes)!;
        await Assert.That(document["ir_version"]!.GetValue<string>()).IsEqualTo("11");
        var geometry = document["geometry"]!.AsObject();
        foreach (var (_, arena) in geometry)
        {
            var ids = arena!.AsArray().Select(entity => entity!["id"]!.GetValue<string>()).ToArray();
            await Assert.That(ids.SequenceEqual(ids.Order(StringComparer.Ordinal))).IsTrue();
        }
        var body = geometry["bodies"]!.AsArray().Single()!.AsObject();
        await Assert.That(body["id"]!.GetValue<string>()).IsEqualTo(bodyId);
        await Assert.That(body["kind"]!.GetValue<string>()).IsEqualTo("general");
        await Assert.That(body.ContainsKey("regions")).IsFalse();
        var wireRegions = geometry["regions"]!.AsArray();
        await Assert.That(wireRegions.Count).IsEqualTo(2);
        await Assert.That(wireRegions.Select(region => region!["id"]!.GetValue<string>()).SequenceEqual([solidId, sheetId])).IsTrue();
        await Assert.That(wireRegions.All(region => region!["body"]!.GetValue<string>() == bodyId)).IsTrue();
        await Assert.That(ReadShellIds(wireRegions[0]!).SequenceEqual(["test:written:shell#1", "test:written:shell#2"])).IsTrue();
        await Assert.That(ReadShellIds(wireRegions[1]!).SequenceEqual(["test:written:shell#0"])).IsTrue();
        var wireFaces = geometry["faces"]!.AsArray();
        await Assert.That(wireFaces.Count).IsEqualTo(17);
        await Assert.That(wireFaces.Select(face => face!["shell"]!.GetValue<string>()).SequenceEqual(
            Enumerable.Repeat("test:written:shell#1", 6)
                .Concat(Enumerable.Repeat("test:written:shell#2", 6))
                .Concat(Enumerable.Repeat("test:written:shell#0", 5)))).IsTrue();

        var vertexIds = geometry["vertices"]!.AsArray().Select(vertex => vertex!["id"]!.GetValue<string>()).ToHashSet();
        await Assert.That(geometry["edges"]!.AsArray().All(edge =>
        {
            var row = edge!.AsObject();
            return !row.ContainsKey("start") && !row.ContainsKey("end") && row["ends"] is JsonObject ends &&
                vertexIds.Contains(ends["start"]!.GetValue<string>()) && vertexIds.Contains(ends["end"]!.GetValue<string>());
        })).IsTrue();

        await Assert.That(import.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        await Assert.That(import.Regions.Length).IsEqualTo(2);
        var solid = import.Regions[0];
        var sheet = import.Regions[1];
        await Assert.That(solid.BodyId).IsEqualTo(bodyId);
        await Assert.That(sheet.BodyId).IsEqualTo(bodyId);
        await Assert.That(solid.RegionId).IsEqualTo(solidId);
        await Assert.That(sheet.RegionId).IsEqualTo(sheetId);
        var orderedFaces = wireFaces.Select(face => face!["id"]!.GetValue<string>()).ToArray();
        await Assert.That(orderedFaces.SequenceEqual(Enumerable.Range(0, 17).Select(index =>
            FormattableString.Invariant($"test:written:face#{index:D10}")))).IsTrue();
        await Assert.That(solid.FaceOrigins.SequenceEqual(orderedFaces.Take(12))).IsTrue();
        await Assert.That(sheet.FaceOrigins.SequenceEqual(orderedFaces.Skip(12))).IsTrue();
        await Assert.That(solid.OmittedFaces.IsEmpty && sheet.OmittedFaces.IsEmpty).IsTrue();
        await Assert.That(solid.OmittedShellMembers.IsEmpty && sheet.OmittedShellMembers.IsEmpty).IsTrue();

        solid.Record.ValidateTopology(requireMatchingTrimParameters: true);
        sheet.Record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That((solid.Record.Shells.Length, solid.Record.Faces.Length, solid.Record.Edges.Length, solid.Record.Vertices.Length))
            .IsEqualTo((2, 12, 24, 16));
        await Assert.That((sheet.Record.Shells.Length, sheet.Record.Faces.Length, sheet.Record.Edges.Length, sheet.Record.Vertices.Length))
            .IsEqualTo((1, 5, 12, 8));
        var material = solid.Record.Regions.Single(region => !region.IsExterior && !region.IsVoid);
        var cavity = solid.Record.Regions.Single(region => region.IsVoid);
        await Assert.That(material.Shells.Select(use => use.Shell).SequenceEqual([0, 1])).IsTrue();
        await Assert.That(cavity.Shells.Single().Shell).IsEqualTo(1);
        await Assert.That(sheet.Record.Regions.Single().IsExterior).IsTrue();
        var solidMeasure = BrepOperations.Measure(solid.Record);
        var sheetMeasure = BrepOperations.Measure(sheet.Record);
        await Assert.That(solidMeasure.SolidCount).IsEqualTo(1);
        await Assert.That(solidMeasure.VoidCount).IsEqualTo(1);
        await Assert.That(solidMeasure.Volume).IsEqualTo(936).Within(1e-8);
        await Assert.That(sheetMeasure.SolidCount).IsEqualTo(0);
        await Assert.That(sheetMeasure.SurfaceArea).IsEqualTo(5).Within(1e-8);

        static IEnumerable<string> ReadShellIds(JsonNode region) =>
            region["shells"]!.AsArray().Select(id => id!.GetValue<string>());
    }

    private static BrepRecord CreateHollowSolidAndSheetRecord()
    {
        var outer = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var inner = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(3, 3, 3)), 4, 4, 4);
        return CreateOpenBoxBesideSolid(BrepConverter.ToRecord(Brep.Boolean(outer, inner, BrepBooleanOperation.Difference)));
    }

    private static BrepRecord CreateCylinderAndSheetRecord() =>
        CreateOpenBoxBesideSolid(BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(Frame3d.Identity, 4, 10)));

    private static BrepRecord CreateOpenBoxBesideSolid(BrepRecord solid)
    {
        var sheet = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(20, 0, 0)), 1, 1, 1));
        const int openFaceCount = 5;
        var openFaces = sheet.Faces.Take(openFaceCount).ToArray();
        var openShell = sheet.Shells[0] with
        {
            Faces = [.. sheet.Shells[0].Faces.Where(use => use.Face < openFaceCount)],
        };
        var vertices = sheet.Vertices.AddRange(solid.Vertices);
        var edges = sheet.Edges.Select(edge => edge with { Uses = null }).Concat(solid.Edges.Select(edge => edge with
        {
            StartVertex = edge.StartVertex + sheet.Vertices.Length,
            EndVertex = edge.EndVertex + sheet.Vertices.Length,
            Uses = null,
        }));
        var loops = openFaces.Select(face => sheet.Loops[face.Loops.Single()]).Concat(
            solid.Loops.Select(loop => loop with
            {
                Vertex = loop.Vertex + sheet.Vertices.Length,
                Trims = [.. loop.Trims.Select(trim => trim with
                {
                    Edge = trim.Edge + sheet.Edges.Length,
                    SingularVertex = trim.SingularVertex + sheet.Vertices.Length,
                })],
            }));
        var faces = openFaces.Select((face, index) => face with { Loops = [index] }).Concat(
            solid.Faces.Select(face => face with { Loops = [.. face.Loops.Select(loop => loop + openFaceCount)] }));
        var shells = solid.Shells.Select(shell => shell with
        {
            Faces = [.. shell.Faces.Select(use => use with { Face = use.Face + openFaceCount })],
        });
        var regions = solid.Regions.Select(region =>
        {
            var owned = region.Shells.Select(use => use with { Shell = use.Shell + 1 });
            return region with { Shells = region.IsExterior ? [new(0, false), .. owned] : [.. owned] };
        });
        return new BrepRecord(BrepRecord.CurrentVersion, vertices, [.. edges], [.. loops], [.. faces], [openShell, .. shells], [.. regions]);
    }

    private static void CombineShells(JsonObject model, string first, string second, string kind)
    {
        model["bodies"]![0]!["kind"] = kind;
        model["bodies"]!.AsArray().RemoveAt(1);
        model["regions"]!.AsArray().RemoveAt(1);
        model["regions"]![0]!["shells"]!.AsArray().Add($"{second}-shell");
        model["shells"]![1]!["region"] = $"{first}-region";
    }

    private static async Task<BrepRecord> RoundTrip(BrepRecord record, string scope)
    {
        var import = CadIrGeometryReader.ReadBodies(CadIrGeometryWriter.WriteBody(record, $"toolkit:{scope}"));
        await Assert.That(import.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var restored = import.Regions.Single().Record;
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        return restored;
    }

    private static JsonObject SplineGeometry(JsonArray knots, JsonArray poles, bool rational) => new()
    {
        ["kind"] = "nurbs",
        ["degree"] = 2,
        ["knots"] = knots,
        ["periodic"] = false,
        ["poles"] = new JsonObject { ["form"] = rational ? "rational" : "polynomial", ["points"] = poles },
    };

    private static JsonNode Find(JsonObject model, string arena, string id) =>
        model[arena]!.AsArray().Single(row => row!["id"]!.GetValue<string>() == id)!;

    private static byte[] Encode(JsonObject value) => Encoding.UTF8.GetBytes(value.ToJsonString());

    private static JsonObject CreateDocument()
    {
        var model = new JsonObject();
        foreach (var arena in new[] { "bodies", "regions", "shells", "faces", "loops", "coedges", "edges", "vertices", "points", "surfaces", "curves", "subds" })
            model.Add(arena, new JsonArray());
        return new()
        {
            ["ir_version"] = "10",
            ["decode_depth"] = "geometry",
            ["units"] = new JsonObject { ["length"] = "millimeter" },
            ["tolerances"] = new JsonObject { ["linear"] = 1e-6, ["angular"] = 1e-10 },
            ["model"] = model,
            ["native"] = new JsonObject(),
        };
    }

    // Cube topology follows the pinned SolidCore CADIR source test. The line origins are shifted
    // so the managed importer must honor nonzero edge parameter origins.
    private static void AddCube(JsonObject model, string prefix, double side = 10, Point3d start = default)
    {
        var points = Enumerable.Range(0, 8).Select(corner => new Point3d(
            start.X + ((corner & 1) != 0 ? side : 0),
            start.Y + ((corner & 2) != 0 ? side : 0),
            start.Z + ((corner & 4) != 0 ? side : 0))).ToArray();
        var x = new Vector3d(1, 0, 0);
        var y = new Vector3d(0, 1, 0);
        var z = new Vector3d(0, 0, 1);
        AddPlanarBody(model, prefix, "solid", points,
        [
            ([[0, 2, 3, 1]], y, z.Scale(-1)), ([[4, 5, 7, 6]], x, z),
            ([[0, 1, 5, 4]], x, y.Scale(-1)), ([[2, 6, 7, 3]], z, y),
            ([[0, 4, 6, 2]], z, x.Scale(-1)), ([[1, 3, 7, 5]], y, x),
        ]);
    }

    private static void AddPlanarBody(JsonObject model, string prefix, string kind, Point3d[] points,
        (int[][] Rings, Vector3d U, Vector3d Normal)[] faces)
    {
        var body = Id("body");
        var region = Id("region");
        var shell = Id("shell");
        Put("bodies", body, new() { ["kind"] = kind, ["regions"] = new JsonArray(region) });
        Put("regions", region, new() { ["body"] = body, ["shells"] = new JsonArray(shell) });
        var members = new JsonArray();
        Put("shells", shell, new() { ["region"] = region, ["members"] = members });

        for (var i = 0; i < points.Length; i++)
        {
            Put("points", Id($"p{i}"), new() { ["position"] = Coordinate(points[i].X, points[i].Y, points[i].Z) });
            Put("vertices", Id($"v{i}"), new() { ["point"] = Id($"p{i}") });
        }
        var radial = new Dictionary<(int First, int Last), JsonObject>();
        for (var i = 0; i < faces.Length; i++)
        {
            var (boundaries, u, normal) = faces[i];
            var face = Id($"f{i}");
            var support = Id($"s{i}");
            var outer = Id($"l{i}-0");
            var inner = new JsonArray();
            var first = points[boundaries[0][0]];
            members.Add(new JsonObject { ["id"] = face, ["kind"] = "face" });
            Put("surfaces", support, new() { ["geometry"] = new JsonObject
            {
                ["kind"] = "plane",
                ["origin"] = Coordinate(first.X, first.Y, first.Z),
                ["normal"] = Coordinate(normal.X, normal.Y, normal.Z),
                ["u_axis"] = Coordinate(u.X, u.Y, u.Z),
            } });
            Put("faces", face, new()
            {
                ["shell"] = shell,
                ["surface"] = support,
                ["sense"] = "forward",
                ["loops"] = new JsonObject { ["classification"] = "classified", ["outer"] = outer, ["inner"] = inner },
            });
            for (var boundary = 0; boundary < boundaries.Length; boundary++)
            {
                var loop = Id($"l{i}-{boundary}");
                if (boundary > 0)
                    inner.Add(loop);
                PutRing(face, loop, boundaries[boundary]);
            }
        }

        void PutRing(string face, string loop, int[] corners)
        {
            var rings = new JsonArray();
            Put("loops", loop, new() { ["face"] = face, ["boundary"] = new JsonObject { ["kind"] = "ring", ["coedges"] = rings } });
            for (var k = 0; k < corners.Length; k++)
            {
                var from = corners[k];
                var to = corners[(k + 1) % corners.Length];
                var (a, b) = (Math.Min(from, to), Math.Max(from, to));
                var edge = Id($"e{a}-{b}");
                var coedge = $"{loop}-ce{k}";
                var use = new JsonObject
                {
                    ["owner_loop"] = loop, ["edge"] = edge, ["sense"] = from == a ? "forward" : "reversed",
                    ["radial_next"] = coedge,
                };
                rings.Add(coedge);
                Put("coedges", coedge, use);
                if (radial.TryGetValue((a, b), out var prior))
                {
                    var priorId = prior["id"]!.GetValue<string>();
                    prior["radial_next"] = coedge;
                    use["radial_next"] = priorId;
                    continue;
                }
                radial.Add((a, b), use);
                var difference = points[b].OffsetFrom(points[a]);
                var length = difference.Length;
                var direction = difference.Divide(length);
                var origin = points[a].Along(direction, -3);
                var curve = Id($"c{a}-{b}");
                Put("curves", curve, new() { ["geometry"] = new JsonObject
                {
                    ["kind"] = "line",
                    ["origin"] = Coordinate(origin.X, origin.Y, origin.Z),
                    ["direction"] = Coordinate(direction.X, direction.Y, direction.Z),
                } });
                Put("edges", edge, new()
                {
                    ["carrier"] = new JsonObject { ["curve"] = curve, ["param_range"] = new JsonArray(3, 3 + length) },
                    ["start"] = Id($"v{a}"),
                    ["end"] = Id($"v{b}"),
                });
            }
        }

        string Id(string name) => $"{prefix}-{name}";

        void Put(string arena, string id, JsonObject row)
        {
            row["id"] = id;
            model[arena]!.AsArray().Add(row);
        }

    }

    private static JsonObject Coordinate(double x, double y, double z) => new() { ["x"] = x, ["y"] = y, ["z"] = z };
}
