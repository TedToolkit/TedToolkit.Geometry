using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepBrepExportModelTests
{
    [Test]
    [Arguments("box", 10, 1000)]
    [Arguments("one", 50, 992)]
    [Arguments("two", 51, 991)]
    public async Task Export_model_selects_the_material_boundary_and_independent_void_orientation(string name, int sourceId, int volume)
    {
        var reader = new StepGeometryReader(Fixture("step_voids"));
        var source = sourceId == 10 ? reader.ReadShell(10) : reader.ReadSolid((ulong)sourceId);
        var model = StepBrepExportModel.Create(source);
        var native = await ReadNative();
        await Compare(Observe(model, planarShellVolume: true), native[$"export-model-{name}"]);
        await Assert.That(ReferenceEquals(model.Geometry, source)).IsTrue();
        var body = model.Bodies.Single();
        await Assert.That(body.Shells[0].IsForward).IsTrue();
        foreach (var cavity in body.Shells.Skip(1))
        {
            await Assert.That(cavity.IsClosed).IsTrue();
            await Assert.That(cavity.IsForward).IsFalse();
            await Assert.That(ShellVolume(model.Geometry, cavity)).IsGreaterThan(0);
        }

        var writer = new StepPart21Writer();
        var items = new StepGeometryWriter(writer).AddExportModel(model, name);
        var parsed = StepPart21.Parse(writer.WriteFile("export-model.stp", "AUTOMOTIVE_DESIGN"));
        var wrappers = parsed.Entities.Values.Where(entity => entity.Name == "ORIENTED_CLOSED_SHELL").ToArray();
        await Assert.That(wrappers.Length).IsEqualTo(body.Shells.Length - 1);
        foreach (var wrapper in wrappers)
            await Assert.That(wrapper.Parameters[3].AsBoolean()).IsFalse();
        var restored = new StepGeometryReader(parsed).ReadSolid(items.Solids.Single());
        await Assert.That(BrepOperations.Measure(restored).Volume).IsEqualTo(volume).Within(1e-8);
    }

    [Test]
    public async Task A_sheet_maps_both_sides_to_one_face_with_the_original_inner_bound()
    {
        var source = new StepGeometryReader(Fixture("step_faceted")).ReadPlanarFace(89);
        var model = StepBrepExportModel.Create(source);
        var native = await ReadNative();
        await Compare(Observe(model, planarShellVolume: false), native["export-model-sheet"]);
        var shell = model.Bodies.Single().Shells.Single();
        await Assert.That(shell.IsClosed).IsFalse();
        await Assert.That(shell.Faces.Length).IsEqualTo(2);
        await Assert.That(shell.Faces[0].FaceIndex).IsEqualTo(shell.Faces[1].FaceIndex);
        await Assert.That(shell.Faces[0].IsReversed == shell.Faces[1].IsReversed).IsFalse();
        var bounds = shell.Faces[0].Bounds;
        await Assert.That(bounds[0].IsOuter).IsTrue();
        await Assert.That(bounds[1].IsOuter).IsFalse();
        await Assert.That(bounds.SelectMany(bound => bound.Edges).Select(use => use.EdgeIndex).Distinct().Count())
            .IsEqualTo(source.Edges.Length);
    }

    [Test]
    public async Task A_cylindrical_seam_keeps_two_occurrences_of_one_edge_and_their_own_trims()
    {
        var source = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 4));
        var model = StepBrepExportModel.Create(source);
        var native = await ReadNative();
        await Compare(Observe(model, planarShellVolume: false), native["export-model-cylinder"]);
        var seams = model.Bodies.SelectMany(body => body.Shells).SelectMany(shell => shell.Faces)
            .SelectMany(face => face.Bounds).SelectMany(bound => bound.Edges.GroupBy(use => use.EdgeIndex).Where(uses => uses.Count() > 1))
            .ToArray();
        var seam = seams.Single().ToArray();
        await Compare([seam.Length, seam.Count(use => use.Trim.Edge.HasValue)], native["export-model-cylinder-seams"]);
        await Assert.That(seam[0].IsForward == seam[1].IsForward).IsFalse();
        await Assert.That(seam[0].Trim.ParameterCurve.Equals(seam[1].Trim.ParameterCurve)).IsFalse();
    }

    private static double[] Observe(StepBrepExportModel model, bool planarShellVolume)
    {
        var values = new List<double> { model.Bodies.Length };
        foreach (var body in model.Bodies)
        {
            values.AddRange([(int)body.Kind, body.Shells.Length, model.Geometry.Vertices.Length,
                model.Geometry.Edges.Length, model.Geometry.Faces.Length]);
            foreach (var shell in body.Shells)
            {
                var bounds = shell.Faces.SelectMany(face => face.Bounds).ToArray();
                var edges = bounds.SelectMany(bound => bound.Edges).ToArray();
                values.AddRange([shell.IsClosed ? 1 : 0, shell.IsForward ? 1 : 0, shell.Faces.Length,
                    bounds.Length, edges.Length, edges.GroupBy(edge => edge.EdgeIndex).Count(uses => uses.Count() == 2),
                    planarShellVolume ? ShellVolume(model.Geometry, shell) : 0]);
            }
        }
        return values.ToArray();
    }

    private static double ShellVolume(BrepRecord geometry, StepBrepExportShell shell)
    {
        var volume = 0d;
        foreach (var bound in shell.Faces.SelectMany(face => face.Bounds))
        {
            if (bound.Edges.Length < 3)
                continue;
            var first = Start(bound.Edges[0]);
            for (var i = 1; i + 1 < bound.Edges.Length; i++)
                volume += first.Dot(Start(bound.Edges[i]).Cross(Start(bound.Edges[i + 1]))) / 6;
        }
        return volume;

        Vector3d Start(StepBrepExportEdgeUse occurrence)
        {
            var edge = geometry.Edges[occurrence.EdgeIndex];
            var point = geometry.Vertices[(occurrence.IsForward ? edge.StartVertex : edge.EndVertex)!.Value].Point;
            return new(point.X, point.Y, point.Z);
        }
    }

    private static StepExchange Fixture(string key) =>
        StepPart21.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", $"{key}.stp")));

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("step_voids", "TEDTOOLKIT_STEP_VOIDS_SOLIDCORE_REFERENCE");

    private static async Task Compare(double[] actual, double[] expected)
    {
        await Assert.That(actual.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-9).Because($"export model value {i}");
    }
}
