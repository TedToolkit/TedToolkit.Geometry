using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepFacetedWriterTests
{
    [Test]
    [Arguments("cube")]
    [Arguments("near")]
    [Arguments("gap")]
    [Arguments("missing-face")]
    [Arguments("open-flag")]
    [Arguments("split")]
    [Arguments("collapsed")]
    [Arguments("hole")]
    [Arguments("brep")]
    [Arguments("triangles")]
    public async Task Should_match_the_pinned_welded_faceted_geometry_and_shell_rules(string key)
    {
        var native = await SolidCoreReference.ReadObservations("step_voids", "TEDTOOLKIT_STEP_VOIDS_SOLIDCORE_REFERENCE");
        var expected = native[$"faceted-output-{key}"];
        var source = Build(key);
        var strict = TryWrite(source, StepFacetedMode.RequireClosedShell);
        var open = TryWrite(source, StepFacetedMode.AllowOpenShells);
        var actual = new List<double> { Flag(strict is not null), Flag(open is not null), Flag(strict is not null && strict.Text == open?.Text) };
        if (open is not null)
        {
            var exchange = StepPart21.Parse(open.Text);
            var items = open.Bodies.Single();
            var mapped = StepGeometryReader.ReadFileGeometry(exchange);
            var body = mapped.Bodies.Single();
            var uses = new Dictionary<(ulong, ulong), int>();
            foreach (var face in body.Topology.Faces)
                foreach (var bound in face.Bounds)
                {
                    var loop = ((StepTopologyLoop.Polygon)bound.Loop).PointIds;
                    var start = loop[^1];
                    foreach (var end in loop)
                    {
                        var edge = start < end ? (start, end) : (end, start);
                        uses[edge] = uses.GetValueOrDefault(edge) + 1;
                        start = end;
                    }
                }
            actual.AddRange([Flag(body.Topology.Kind == StepTopologyBodyKind.Faceted), body.Topology.Shells.Length,
                body.Topology.Faces.Length, body.Vertices.Count, body.PolygonEdges.Length,
                uses.Values.Count(count => count == 1), uses.Values.Count(count => count == 2),
                body.Topology.Faces.Sum(face => face.Bounds.Count(bound => !bound.IsOuter)),
                body.Topology.Faces.Sum(face => face.Bounds.Count(bound => !bound.IsForward))]);
            await Assert.That(body.Topology.Id).IsEqualTo(items.Solids.Single());
            await Assert.That(body.Topology.Name).IsEqualTo("Facets' sample");
            await Assert.That(exchange.Header.FileName).IsEqualTo("Facets.stp");
            await Assert.That(exchange.Entities[open.ShapeRepresentationId].Name).IsEqualTo("SHAPE_REPRESENTATION");
            await Assert.That(exchange.Entities.Values.Count(entity => entity.Name == "FACETED_BREP_SHAPE_REPRESENTATION")).IsEqualTo(1);
            await Assert.That(items.Faces.SequenceEqual(body.Topology.Faces.Select(face => face.Id))).IsTrue();
        }
        await Assert.That(actual.SequenceEqual(expected)).IsTrue()
            .Because($"expected [{string.Join(", ", expected)}], observed [{string.Join(", ", actual)}]");

        if (strict is not null)
        {
            var exchange = StepPart21.Parse(strict.Text);
            var restored = new StepGeometryReader(exchange).ReadSolid(strict.Bodies[0].Solids.Single());
            restored.ValidateTopology();
            var measured = BrepOperations.Measure(restored, 1e-9);
            await Assert.That(measured.SurfaceArea).IsEqualTo(24d).Within(1e-10);
            await Assert.That(measured.Volume).IsEqualTo(8d).Within(1e-10);
        }
    }

    [Test]
    public async Task Should_leave_the_destination_unchanged_when_geometry_is_invalid()
    {
        var destination = new StepPart21Writer();
        var writer = new StepGeometryWriter(destination);
        var valid = Build("cube");
        writer.AddFacetedBody(valid);
        var count = destination.Count;
        var uses = valid.Shells[0].Faces;
        var missing = new StepFacetedFace([new([0, -1, 2])]);
        var alternating = new StepFacetedFace([new([0, 1, 0, 1])]);
        var invalid = new[]
        {
            Build("collapsed"),
            valid with { Vertices = valid.Vertices.SetItem(0, new(double.PositiveInfinity, 0, 0)) },
            valid with { Shells = [new(uses.SetItem(0, missing), true)] },
            valid with { Shells = [new(uses.SetItem(0, alternating), true)] },
        };
        foreach (var body in invalid)
        {
            var refused = false;
            try
            {
                writer.AddFacetedBody(body, StepFacetedMode.AllowOpenShells);
            }
            catch (ArgumentException)
            {
                refused = true;
            }
            await Assert.That(refused).IsTrue();
            await Assert.That(destination.Count).IsEqualTo(count);
        }
    }

    private static double Flag(bool value) => value ? 1d : 0d;

    private static StepPartExport? TryWrite(StepFacetedBody body, StepFacetedMode mode)
    {
        try
        {
            return StepPartWriter.WriteFaceted([body], mode, new() { FileName = "Facets.stp" });
        }
        catch (ArgumentException)
        {
            return null;
        }
    }

    private static StepFacetedBody Build(string key)
    {
        const string name = "Facets' sample";
        if (key == "collapsed")
            return new([new(0, 0, 0), new(.5e-6, 0, 0), new(1, 0, 0)], [new([new([new([0, 1, 2])])], true)], name);
        if (key == "hole")
            return new([new(0, 0, 0), new(4, 0, 0), new(4, 4, 0), new(0, 4, 0), new(1, 1, 0), new(2, 1, 0), new(2, 2, 0), new(1, 2, 0)],
                [new([new([new([0, 1, 2, 3]), new([4, 5, 6, 7], false, false)])], true)], name);
        if (key is "brep" or "triangles")
        {
            var record = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 2, 2, 2));
            return key == "brep" ? StepFacetedBody.FromBrep(StepBrepExportModel.Create(record), name).Single()
                : BrepTessellator.Tessellate(record).ToStepFacetedBody(isClosed: true, name);
        }

        var delta = key switch { "near" => .5e-6, "gap" => 2e-6, _ => 0 };
        var (vertices, faces) = Cube(delta);
        var shells = key switch
        {
            "split" => ImmutableArray.Create(new StepFacetedShell(faces[..3], true), new StepFacetedShell(faces[3..], true)),
            "missing-face" => [new(faces[..5], true)],
            "open-flag" => [new(faces[..5], false)],
            _ => [new(faces, true)],
        };
        return new(vertices, shells, name);
    }

    private static (ImmutableArray<Coordinate3> Points, ImmutableArray<StepFacetedFace> Faces) Cube(double delta)
    {
        Coordinate3[] corners = [new(0, 0, 0), new(2, 0, 0), new(2, 2, 0), new(0, 2, 0),
            new(0, 0, 2), new(2, 0, 2), new(2, 2, 2), new(0, 2, 2)];
        int[][] order = [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]];
        var vertices = new List<Coordinate3>();
        var seen = new HashSet<int>();
        var faces = new List<StepFacetedFace>();
        foreach (var face in order)
        {
            var indices = new List<int>();
            foreach (var index in face)
            {
                var point = corners[index];
                indices.Add(vertices.Count);
                vertices.Add(seen.Add(index) ? point : point with { X = point.X - delta });
            }
            faces.Add(new([new([..indices])]));
        }
        if (delta == .5e-6)
        {
            faces[0] = new([new([0, vertices.Count, 1, 2, 3, 0])]);
            vertices.Add(new(-.25e-6, 0, 0));
        }
        return ([..vertices], [..faces]);
    }
}
