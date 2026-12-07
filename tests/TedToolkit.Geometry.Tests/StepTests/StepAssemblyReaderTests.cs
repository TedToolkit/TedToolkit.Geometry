using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepAssemblyReaderTests
{
    private const string UniformOperator = "#97=CARTESIAN_TRANSFORMATION_OPERATOR_3D";
    private const string NonUniformOperator = "#95=CARTESIAN_TRANSFORMATION_OPERATOR_3D_NON_UNIFORM";

    [Test]
    public async Task Should_expand_step_product_occurrences_and_mapped_bodies_like_solidcore()
    {
        var native = await Native();
        var structure = Read(Fixture());
        var summary = native["structure"];
        int[] counts = [structure.Definitions.Count, structure.Representations.Count, structure.Maps.Count,
            structure.Relationships.Count, structure.Occurrences.Count];
        await Assert.That(counts.SequenceEqual(summary.Take(5).Select(count => (int)count))).IsTrue();
        await Assert.That(structure.Roots.SequenceEqual(summary.Skip(5).Select(value => (ulong)value))).IsTrue();

        var actual = structure.GetInstances();
        var instances = native["instances"].Chunk(3).ToArray();
        await Assert.That(actual.Length).IsEqualTo(instances.Length);
        for (var i = 0; i < instances.Length; i++)
        {
            await Assert.That(actual[i].DefinitionId).IsEqualTo((ulong)instances[i][0]);
            await Assert.That(actual[i].OccurrenceId).IsEqualTo(instances[i][1] >= 0 ? (ulong?)instances[i][1] : null);
            await Assert.That(actual[i].ParentIndex).IsEqualTo(instances[i][2] >= 0 ? (int?)instances[i][2] : null);
        }

        var bodies = StepAssemblyOperations.GetPlacedBodies(structure);
        await AssertPlacements(bodies, native["placements"]);

        // The source mapping origin, measured in inches, lands at the target through both placements.
        var world = bodies[0].Placement.Transform(new Point3d(6.35, 12.7, 0));
        await Assert.That(world.OffsetFrom(new(75.4, 47.8, 32.4)).Length).IsLessThan(1e-12);
        await Assert.That(bodies.Count(body => body.EntityId == 152)).IsEqualTo(4);
    }

    /// <summary>Verifies that equivalent Cartesian operator labels preserve mapped and occurrence placements.</summary>
    [Test]
    [Arguments(NonUniformOperator + "('','',#92", NonUniformOperator + "('',#92")]
    [Arguments(NonUniformOperator + "('','',#92", NonUniformOperator + "('map','operator','description',#92")]
    [Arguments(UniformOperator + "('','',$,$", UniformOperator + "('',$,$")]
    [Arguments(UniformOperator + "('','',$,$", UniformOperator + "('',*,$")]
    [Arguments(UniformOperator + "('','',$,$,#67,1.,$)", UniformOperator + "_NON_UNIFORM('',$,$,#67,1.,$,$,$)")]
    public async Task Should_preserve_assembly_placements_with_alternate_operator_labels(string original, string replacement)
    {
        var fixture = Fixture();
        await Assert.That(fixture.Contains(original, StringComparison.Ordinal)).IsTrue();
        var bodies = StepAssemblyOperations.GetPlacedBodies(Read(fixture.Replace(original, replacement, StringComparison.Ordinal)));

        // The archive captures the equivalent two-label operators in the unmodified fixture.
        await AssertPlacements(bodies, (await Native())["placements"]);
    }

    [Test]
    public async Task Should_refuse_invalid_assembly_and_map_references_like_solidcore()
    {
        var fixture = Fixture();
        var native = (await Native())["refusals"];
        (string Before, string After)[] cases =
        [
            ("#22,#32,$", "#22,#12,$"),
            ("#160=REPRESENTATION_MAP(#74,#130)", "#160=REPRESENTATION_MAP(#74,#110)"),
            ("#115=MAPPED_ITEM('tilted',#160,#95)", "#115=MAPPED_ITEM('tilted',#160,#999)"),
        ];
        for (var i = 0; i < cases.Length; i++)
        {
            var (before, after) = cases[i];
            await Assert.That(native[i]).IsEqualTo(1d);
            await Assert.That(() => Read(fixture.Replace(before, after, StringComparison.Ordinal))).Throws<FormatException>();
        }
        var singular = fixture.Replace("#160=REPRESENTATION_MAP(#74,#130)", "#160=REPRESENTATION_MAP(#96,#130)", StringComparison.Ordinal)
            .Replace("#97=CARTESIAN", "#96=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',#90,#90,#60,1.,$);\n#97=CARTESIAN", StringComparison.Ordinal);
        var structure = Read(singular);
        await Assert.That(native[3]).IsEqualTo(1d);
        await Assert.That(() => StepAssemblyOperations.GetPlacedBodies(structure)).Throws<FormatException>();
    }

    [Test]
    public async Task Should_read_one_local_solid_at_each_of_its_exported_placements()
    {
        var part = new StepPartBody(BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4)), "Box");
        var first = new Transform3d(new(10, 20, 30), new(0, 1, 0), new(-1, 0, 0));
        var second = Transform3d.Identity.Translate(new(-3, 5, 8));
        var export = StepAssemblyWriter.Write([new("Assembly", Children: [new(1, first), new(1, second)]), new("Part", [part])], 0);
        var structure = Read(export.Text);
        var instances = StepAssemblyOperations.GetPlacedBodies(structure);
        await Assert.That(instances.Length).IsEqualTo(2);
        await Assert.That(instances[0].EntityId).IsEqualTo(instances[1].EntityId);
        await Assert.That(instances[0].Placement).IsEqualTo(first);
        await Assert.That(instances[1].Placement).IsEqualTo(second);
        var reader = new StepGeometryReader(structure.Exchange, instances[0].RepresentationContextId);
        var record = reader.ReadSolid(instances[0].EntityId);
        await Assert.That(BrepOperations.Measure(record).Volume).IsEqualTo(24).Within(1e-12);
        var vertex = BrepConverter.ToKernel(record).Vertices[0].Point;
        await Assert.That(instances[0].Placement.Transform(vertex)).IsEqualTo(first.Transform(vertex));
        await Assert.That(instances[1].Placement.Transform(vertex)).IsEqualTo(second.Transform(vertex));
    }

    [Test]
    public async Task Should_bound_nesting_and_the_expanded_product_count()
    {
        var part = new StepPartBody(BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1)));
        await Assert.That(Read(Chain(32, false)).GetInstances().Length).IsEqualTo(33);
        await Assert.That(() => Read(Chain(33, false))).Throws<FormatException>();
        var reused = Read(Chain(17, true));
        await Assert.That(reused.Definitions.Count).IsEqualTo(18);
        await Assert.That(() => reused.GetInstances()).Throws<FormatException>();

        string Chain(int depth, bool shared) => StepAssemblyWriter.Write(Enumerable.Range(0, depth + 1)
            .Select(i => i == depth ? new StepAssemblyProduct("Part", [part]) :
                new("Link", Children: shared ? [new(i + 1, default), new(i + 1, default)] : [new(i + 1, default)])).ToArray(), 0).Text;
    }

    private static async Task AssertPlacements(ImmutableArray<StepPlacedBody> bodies, double[] nativePlacements)
    {
        var placements = nativePlacements.Chunk(17).ToArray();
        await Assert.That(bodies.Length).IsEqualTo(placements.Length);
        var matrix = new double[16];
        for (var i = 0; i < placements.Length; i++)
        {
            var body = bodies[i];
            var expected = placements[i];
            await Assert.That(body.EntityId).IsEqualTo((ulong)expected[0]);
            await Assert.That(body.RepresentationContextId).IsEqualTo(body.EntityId is 150 or 152 ? (ulong?)8 : 9);
            body.Placement.CopyRowVectorMatrixTo(matrix);
            for (var j = 0; j < matrix.Length; j++)
                await Assert.That(matrix[j]).IsEqualTo(expected[j + 1]).Within(2e-12);
        }
    }

    private static StepProductStructure Read(string text) => StepProductStructure.Read(StepPart21.Parse(text));

    private static string Fixture() => File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_assembly.stp"));

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("step_assembly_placement", "TEDTOOLKIT_STEP_ASSEMBLY_PLACEMENT_REFERENCE");
}
