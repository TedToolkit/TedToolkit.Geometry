using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepBrepWriterTests
{
    private const double GeometryTolerance = 1e-10;
    private static readonly string[] TopologyNames = ["VERTEX_POINT", "EDGE_CURVE", "ORIENTED_EDGE", "FACE_OUTER_BOUND",
        "FACE_BOUND", "VERTEX_LOOP", "ADVANCED_FACE", "OPEN_SHELL", "CLOSED_SHELL", "ORIENTED_CLOSED_SHELL", "SURFACE_CURVE", "PCURVE"];

    [Test]
    [Arguments(10, "plain", 0, 600, 1000)]
    [Arguments(50, "one", 1, 624, 992)]
    [Arguments(51, "two", 2, 630, 991)]
    public async Task Should_write_outward_material_boundaries_and_shared_cavity_edges(int sourceId, string key,
        int cavities, int area, int volume)
    {
        var fixture = Fixture("step_voids");
        var source = cavities == 0 ? fixture.ReadShell((ulong)sourceId) : fixture.ReadSolid((ulong)sourceId);
        var (items, exchange, file) = Write(source, key);
        await Assert.That(items.SurfaceModel).IsNull();
        var solid = items.Solids.Single();
        var entity = exchange.Entities[solid];
        await Assert.That(entity.Name).IsEqualTo(cavities == 0 ? "MANIFOLD_SOLID_BREP" : "BREP_WITH_VOIDS");
        await Assert.That(entity.Parameters[0]).IsEqualTo(new Text(key));
        var reader = new StepGeometryReader(exchange);

        var raw = await InspectPlanarFaces(items, exchange, reader, closed: true);
        await Near(raw.Area, area, "area from the emitted face bounds");
        await Near(raw.SignedVolume, volume, "signed volume from the raw STEP loops");
        var rust = await SolidCoreReference.ReadObservations("step_voids", "TEDTOOLKIT_STEP_VOIDS_SOLIDCORE_REFERENCE");
        await CompareNative(exchange, reader.ReadSolid(solid), rust[$"written-{key}"]);

        // SolidCore's reversed-bound regression checks each face against its shell neighbors.
        foreach (var bound in exchange.Entities.Values.Where(item => item.Name == "FACE_OUTER_BOUND"))
        {
            var loop = Referenced(bound.Parameters[1]);
            var normal = $"#{bound.Id}=FACE_OUTER_BOUND('',#{loop},.T.);";
            var reversed = $"#{bound.Id}=FACE_OUTER_BOUND('',#{loop},.F.);";
            await Assert.That(file.Contains(normal, StringComparison.Ordinal)).IsTrue();
            var model = new StepGeometryReader(StepPart21.Parse(file.Replace(normal, reversed, StringComparison.Ordinal))).ReadSolid(solid);
            var measured = BrepOperations.Measure(model);
            await Near(measured.SurfaceArea, area, "area with a reversed bound");
            await Near(measured.Volume, volume, "volume with a reversed bound");
        }
    }

    [Test]
    [Arguments(false, "hole")]
    [Arguments(true, "vertex-loop")]
    public async Task Should_write_a_sheet_hole_and_its_optional_point_bound(bool pointBound, string key)
    {
        var fixture = Fixture("step_faceted");
        var source = pointBound ? fixture.ReadShell(140) : fixture.ReadPlanarFace(89);
        var (items, exchange, _) = Write(source, key);
        await Assert.That(items.Solids.Length).IsEqualTo(0);
        var reader = new StepGeometryReader(exchange);
        var raw = await InspectPlanarFaces(items, exchange, reader, closed: false);
        await Near(raw.Area, 84, "sheet area from the outer and inner loops");
        var model = reader.ReadSurfaceModel(items.SurfaceModel!.Value).Single();
        await Assert.That(model.Loops.Length).IsEqualTo(pointBound ? 3 : 2);
        if (pointBound)
            await Assert.That(model.Vertices[model.Loops.Single(loop => loop.Vertex.HasValue).Vertex!.Value].Point)
                .IsEqualTo(new Coordinate3(2, 2, 0));

        var rust = await SolidCoreReference.ReadObservations("step_voids", "TEDTOOLKIT_STEP_VOIDS_SOLIDCORE_REFERENCE");
        await CompareNative(exchange, model, rust[$"written-{key}"]);
    }

    [Test]
    public async Task Should_write_both_spline_charts_on_one_shared_edge()
    {
        var source = Fixture("step_spline_shell", context: 27).ReadShell(87);
        var (items, exchange, _) = Write(source, "Spline sheet");
        var reader = new StepGeometryReader(exchange);
        var model = reader.ReadSurfaceModel(items.SurfaceModel!.Value).Single();
        var shared = exchange.Entities.Values.Where(entity => entity.Name == "EDGE_CURVE")
            .Select(entity => (StepSurfaceCurve)reader.ReadCurve(Referenced(entity.Parameters[3])))
            .Single(curve => curve.Associations.Length == 2);
        var rust = await SolidCoreReference.ReadObservations("step_spline_shell", "TEDTOOLKIT_SOLIDCORE_STEP_SPLINE_SHELL_REFERENCE");
        await CompareNative(exchange, model, rust["written-spline-sheet"]);
        await Near(BrepOperations.Measure(model, GeometryTolerance).SurfaceArea, 1 + Math.Sqrt(1.25), "area of the two planar panels");
        await Assert.That(model.Edges.Length).IsEqualTo(7);
        for (var face = 0; face < items.Faces.Length; face++)
        {
            var support = Referenced(exchange.Entities[items.Faces[face]].Parameters[2]);
            var trim = shared.Associations.OfType<StepParameterCurve>().Single(curve => curve.SurfaceId == support);
            var native = rust[$"shared-use-{face}"];
            await Assert.That(trim.DomainStart).IsEqualTo(shared.DomainStart);
            await Assert.That(trim.DomainEnd).IsEqualTo(shared.DomainEnd);
            for (var i = 0; i < 5; i++)
            {
                var t = trim.DomainStart + (trim.DomainEnd - trim.DomainStart) * (i / 4d);
                var sample = 1 + 5 * i;
                var uv = trim.Evaluate(t);
                var lifted = trim.EvaluateOnSurface(t);
                await Near(uv.X, native[sample], "shared trim U");
                await Near(uv.Y, native[sample + 1], "shared trim V");
                var expected = new Point3d(native[sample + 2], native[sample + 3], native[sample + 4]);
                await Near(lifted.OffsetFrom(expected).Length, 0, "shared trim lift");
            }
        }
    }

    [Test]
    [Arguments(0, false)]
    [Arguments(1, true)]
    public async Task Should_refuse_lower_dimensional_shells_before_emitting_geometry(int observation, bool point)
    {
        var vertex = new VertexRecord(default, null);
        var end = new VertexRecord(new(1, 0, 0), null);
        var edge = new EdgeRecord(new SegmentRecord(vertex.Point, end.Point), 0, 1, 0, 1, false, null);
        var record = new BrepRecord(BrepRecord.CurrentVersion, point ? [vertex] : [vertex, end], point ? [] : [edge], [], [],
            [point ? ShellRecord.FromVertex(0) : new ShellRecord([], [0])], [new RegionRecord(true, false, [new(0, false)])]);
        await AssertNativeLayoutRefusal(record, observation);
    }

    [Test]
    public async Task Should_refuse_a_closed_shell_between_two_material_regions()
    {
        var cavity = Fixture("step_voids").ReadSolid(50);
        var record = cavity with { Regions = [.. cavity.Regions.Select(region => region with { IsVoid = false })] };
        await AssertNativeLayoutRefusal(record, observation: 2);
    }

    private static async Task AssertNativeLayoutRefusal(BrepRecord record, int observation)
    {
        record.ValidateTopology();
        var rust = await SolidCoreReference.ReadObservations("step_voids", "TEDTOOLKIT_STEP_VOIDS_SOLIDCORE_REFERENCE");
        await Assert.That(rust["layout-refusals"][observation]).IsEqualTo(1d);
        var data = new StepPart21Writer();
        var writer = new StepGeometryWriter(data);
        await Assert.That(() => writer.AddBrep(record)).Throws<NotSupportedException>();
        await Assert.That(data.Count).IsEqualTo(0);
    }

    private static async Task<(double Area, double SignedVolume)> InspectPlanarFaces(StepBrepItems items, StepExchange exchange,
        StepGeometryReader reader, bool closed)
    {
        var incidence = new Dictionary<ulong, List<bool>>();
        var reversedFaces = exchange.Entities.Values
            .Where(entity => entity.Name == "ORIENTED_CLOSED_SHELL" && entity.Parameters[3].AsBoolean() == false)
            .SelectMany(entity => References(exchange.Entities[Referenced(entity.Parameters[2])].Parameters[1]))
            .ToHashSet();
        var area = 0d;
        var volume = 0d;
        foreach (var id in items.Faces)
        {
            var face = exchange.Entities[id];
            var support = Referenced(face.Parameters[2]);
            var plane = (PlanarSurface3d)reader.ReadSurface(support);
            var normal = plane.AxisU.Cross(plane.AxisV).Scale(face.Parameters[3].AsBoolean() == true ? 1 : -1);
            var areaVector = default(Vector3d);
            foreach (var boundId in References(face.Parameters[1]))
            {
                var bound = exchange.Entities[boundId];
                var loop = exchange.Entities[Referenced(bound.Parameters[1])];
                if (loop.Name == "VERTEX_LOOP")
                    continue;
                var edges = References(loop.Parameters[1]).Select(reader.ReadEdgeUse).ToArray();
                for (var i = 0; i < edges.Length; i++)
                {
                    var use = edges[i];
                    await Assert.That(use.End.Id).IsEqualTo(edges[(i + 1) % edges.Length].Start.Id);
                    if (!incidence.TryGetValue(use.Edge.Id, out var directions))
                        incidence.Add(use.Edge.Id, directions = []);
                    directions.Add(use.IsReversed);
                    var edge = exchange.Entities[use.Edge.Id];
                    var curve = (StepSurfaceCurve)reader.ReadCurve(Referenced(edge.Parameters[3]));
                    var trim = curve.Associations.OfType<StepParameterCurve>().Single(candidate => candidate.SurfaceId == support);
                    var first = trim.EvaluateOnSurface(trim.DomainStart);
                    var last = trim.EvaluateOnSurface(trim.DomainEnd, SplineKnotSide.Left);
                    await Near(first.OffsetFrom(use.Edge.Start.Point).Length, 0, "UV lift at the shared start vertex");
                    await Near(last.OffsetFrom(use.Edge.End.Point).Length, 0, "UV lift at the shared end vertex");
                    areaVector = areaVector.Add(use.Start.Point.OffsetFrom(default).Cross(use.End.Point.OffsetFrom(default)).Scale(.5));
                }
            }
            var signedArea = areaVector.Dot(normal);
            await Assert.That(signedArea).IsGreaterThan(0);
            area += signedArea;
            volume += (reversedFaces.Contains(id) ? -1 : 1) * plane.Origin.OffsetFrom(default).Dot(areaVector) / 3;
        }
        foreach (var directions in incidence.Values)
        {
            await Assert.That(directions.Count).IsEqualTo(closed ? 2 : 1);
            if (closed)
                await Assert.That(directions[0] == directions[1]).IsFalse();
        }
        return (area, volume);
    }

    private static async Task CompareNative(StepExchange exchange, BrepRecord restored, double[] rust)
    {
        restored.ValidateTopology();
        for (var i = 0; i < TopologyNames.Length; i++)
            await Assert.That(exchange.Entities.Values.Count(entity => entity.Name == TopologyNames[i])).IsEqualTo((int)rust[i]);
        var measured = BrepOperations.Measure(restored, GeometryTolerance);
        await Near(measured.SurfaceArea, rust[^2], "SolidCore STEP round-trip area");
        await Near(measured.Volume, rust[^1], "SolidCore STEP round-trip volume");
    }

    private static async Task Near(double actual, double expected, string context) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(GeometryTolerance * Math.Max(1, Math.Abs(expected))).Because(context);

    private static StepGeometryReader Fixture(string name, ulong? context = null) =>
        new(StepPart21.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", $"{name}.stp"))), context);

    private static (StepBrepItems Items, StepExchange Exchange, string Text) Write(BrepRecord source, string key)
    {
        var data = new StepPart21Writer();
        var items = new StepGeometryWriter(data).AddBrep(source, key);
        var text = data.WriteFile("topology.stp", "AUTOMOTIVE_DESIGN");
        return (items, StepPart21.Parse(text), text);
    }

    private static ulong Referenced(StepParameter parameter) => ((Reference)parameter).Id;

    private static IEnumerable<ulong> References(StepParameter parameter) => ((List)parameter).Items.Select(Referenced);
}
