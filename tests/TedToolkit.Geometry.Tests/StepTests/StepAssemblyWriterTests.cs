using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepAssemblyWriterTests
{
    [Test]
    public async Task Should_write_one_definition_for_each_reused_product_and_compose_its_placements()
    {
        var body = Box();
        var quarterTurn = new Transform3d(new(50, -3, 7), new(0, 1, 0), new(-1, 0, 0), new(0, 0, 1));
        StepAssemblyProduct[] products = [new("Unreachable", [body]), new(" ", [body]),
            new("Mount", Children: [new(1, Displaced(2, 0, 0), "Seat")]),
            new("Root", Children: [new(2, quarterTurn, "Left"), new(2, Displaced(-5, 3, 0), "Right"), new(1, Displaced(-3, 4, 1))]),
            new("Unreachable cycle", Children: [new(4, Transform3d.Identity)])];
        var export = StepAssemblyWriter.Write(products, 3);
        var exchange = StepPart21.Parse(export.Text);
        var reader = new StepGeometryReader(exchange);
        var rust = await Native();
        var productsAndBodies = rust["assembly-products"];
        await Assert.That(export.Products.Length).IsEqualTo(products.Length);
        await Assert.That(export.Products[0]).IsNull();
        await Assert.That(export.Products[4]).IsNull();
        await Assert.That(export.RootShapeRepresentationId).IsEqualTo(export.Products[3]!.ShapeRepresentationId);
        await Assert.That(Count(exchange, "PRODUCT")).IsEqualTo((int)productsAndBodies[0]);
        foreach (var product in exchange.Entities.Values.Where(entity => entity.Name == "PRODUCT"))
            await Assert.That(product.Parameters[0]).IsEqualTo(new Text(""));
        await Assert.That(Count(exchange, "MANIFOLD_SOLID_BREP")).IsEqualTo((int)productsAndBodies[1]);
        for (var i = 0; i < products.Length; i++)
        {
            var item = export.Products[i];
            await Assert.That(item?.Bodies.Length ?? 0).IsEqualTo((int)productsAndBodies[2 + i * 2]);
            await Assert.That(item?.Bodies.Sum(body => body.Faces.Length) ?? 0).IsEqualTo((int)productsAndBodies[3 + i * 2]);
        }

        string[] productNames = ["Part", "Mount", "Root"];
        string[] occurrenceNames = ["Seat", "Left", "Right", "Part:3"];
        var observations = new List<double>();
        var frames = new Dictionary<string, Frame3d>(StringComparer.Ordinal);
        var targetIds = new HashSet<ulong>();
        foreach (var dependent in exchange.Entities.Values.Where(entity => entity.Name == "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION"))
        {
            var relationship = Referenced(exchange, dependent.Parameters[0]);
            var shape = Referenced(exchange, dependent.Parameters[1]);
            var occurrence = Referenced(exchange, shape.Parameters[2]);
            await Assert.That(occurrence.Name).IsEqualTo("NEXT_ASSEMBLY_USAGE_OCCURRENCE");
            var name = ((Text)occurrence.Parameters[0]).Value;
            var parentName = DefinitionName(exchange, occurrence.Parameters[3]);
            var childName = DefinitionName(exchange, occurrence.Parameters[4]);
            var representations = relationship.FindRecord("REPRESENTATION_RELATIONSHIP")!;
            var child = Referenced(exchange, representations.Parameters[2]);
            var parent = Referenced(exchange, representations.Parameters[3]);
            var parentIndex = Array.IndexOf(productNames, parentName);
            var childIndex = Array.IndexOf(productNames, childName);
            await Assert.That(parent.Id).IsEqualTo(export.Products[parentIndex + 1]!.ShapeRepresentationId);
            await Assert.That(child.Id).IsEqualTo(export.Products[childIndex + 1]!.ShapeRepresentationId);
            var transform = Referenced(exchange, relationship.FindRecord("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION")!.Parameters[0]);
            var target = ((Reference)transform.Parameters[3]).Id;
            await Assert.That(targetIds.Add(target)).IsTrue();
            await Assert.That(References(parent.Parameters[1]).Contains(target)).IsTrue();
            await Assert.That(reader.ReadFrame(((Reference)transform.Parameters[2]).Id)).IsEqualTo(Frame3d.Identity);
            var frame = reader.ReadFrame(target);
            frames.Add(name, frame);
            observations.AddRange([parentIndex, childIndex, Array.IndexOf(occurrenceNames, name),
                frame.Origin.X, frame.Origin.Y, frame.Origin.Z, frame.XAxis.X, frame.XAxis.Y, frame.XAxis.Z,
                frame.YAxis.X, frame.YAxis.Y, frame.YAxis.Z, frame.ZAxis.X, frame.ZAxis.Y, frame.ZAxis.Z]);
        }
        var expected = rust["assembly-occurrences"];
        await Assert.That(observations.Count).IsEqualTo(expected.Length);
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(observations[i]).IsEqualTo(expected[i]);

        // The same point in the one shared box reaches three independent positions in the root.
        var point = new Point3d(1, 2, 3);
        var mounted = frames["Seat"].ToWorld(point);
        await Assert.That(frames["Left"].ToWorld(mounted)).IsEqualTo(new Point3d(48, 0, 10));
        await Assert.That(frames["Right"].ToWorld(mounted)).IsEqualTo(new Point3d(-2, 5, 3));
        await Assert.That(frames["Part:3"].ToWorld(point)).IsEqualTo(new Point3d(-2, 6, 4));
        await Assert.That(BrepOperations.Measure(reader.ReadSolid(export.Products[1]!.Bodies.Single().Solids.Single())).Volume)
            .IsEqualTo(1000d).Within(1e-8);
    }

    [Test]
    public async Task Should_bound_the_depth_of_shared_products_without_expanding_their_occurrence_paths()
    {
        var body = Box();
        var rust = (await Native())["assembly-depth"];
        var accepted = StepPart21.Parse(StepAssemblyWriter.Write(SharedChain(body, 65), 0).Text);
        await Assert.That(Count(accepted, "PRODUCT")).IsEqualTo(65);
        await Assert.That(Count(accepted, "MANIFOLD_SOLID_BREP")).IsEqualTo(1);
        await Assert.That(Count(accepted, "NEXT_ASSEMBLY_USAGE_OCCURRENCE")).IsEqualTo((int)rust[0]);
        var targets = accepted.Entities.Values.Where(entity => entity.Name == "ITEM_DEFINED_TRANSFORMATION")
            .Select(entity => ((Reference)entity.Parameters[3]).Id);
        await Assert.That(targets.Distinct().Count()).IsEqualTo(128);
        await Assert.That(rust[1]).IsEqualTo(1d);
        await Assert.That(() => StepAssemblyWriter.Write(SharedChain(body, 66), 0)).Throws<ArgumentException>();

        var shared = StepAssemblyWriter.Write(SharedAtDepth(body, 34), 0);
        await Assert.That(shared.Products.Count(product => product is not null) == 65).IsEqualTo(rust[2] == 1);
        await Assert.That(rust[3]).IsEqualTo(1d);
        await Assert.That(() => StepAssemblyWriter.Write(SharedAtDepth(body, 35), 0)).Throws<ArgumentException>();
        var cycle = SharedAtDepth(body, 3);
        cycle[30] = cycle[30] with { Children = [new(31, Transform3d.Identity)] };
        await Assert.That(rust[4]).IsEqualTo(1d);
        await Assert.That(() => StepAssemblyWriter.Write(cycle, 0)).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_refuse_nonrigid_and_nonfinite_occurrences_like_solidcore()
    {
        var body = Box();
        var placements = new List<Transform3d>();
        Vector3d[] invalidZ = [new(100, 0, 1), new(0, 0, 2), new(0, 1e-3, 1), new(0, 0, -1)];
        foreach (var z in invalidZ)
            placements.Add(new(default, new(1, 0, 0), new(0, 1, 0), z));
        (int Index, double Coefficient)[] invalidHomogeneous = [(15, 2), (15, 0), (3, .5), (7, -1e-3), (11, 1)];
        var matrix = new double[16];
        foreach (var (index, coefficient) in invalidHomogeneous)
        {
            Transform3d.Identity.CopyRowVectorMatrixTo(matrix);
            matrix[index] = coefficient;
            placements.Add(Transform3d.FromRowVectorMatrix(matrix));
        }
        placements.Add(Displaced(double.NaN, 0, 0));
        var rust = (await Native())["assembly-invalid-placements"];
        await Assert.That(placements.Count).IsEqualTo(rust.Length);
        for (var i = 0; i < placements.Count; i++)
        {
            var root = new StepAssemblyProduct("Root", Children: [new(1, placements[i])]);
            await Assert.That(rust[i]).IsEqualTo(1d);
            await Assert.That(() => StepAssemblyWriter.Write([root, new("Part", [body])], 0)).Throws<ArgumentException>();
        }
    }

    [Test]
    public async Task Should_validate_roots_and_all_child_indices_and_require_reachable_geometry()
    {
        var body = Box();
        StepAssemblyProduct[] products = [new("Root"), new("Stray", [body])];
        var rust = (await Native())["assembly-invalid-roots"];
        await Assert.That(rust[0]).IsEqualTo(1d);
        await Assert.That(() => StepAssemblyWriter.Write(products, 0)).Throws<ArgumentException>();
        await Assert.That(rust[1]).IsEqualTo(1d);
        await Assert.That(() => StepAssemblyWriter.Write(products, 12)).Throws<ArgumentOutOfRangeException>();
        var accepted = StepAssemblyWriter.Write(products, 1);
        await Assert.That(accepted.Products[0]).IsNull();
        await Assert.That(accepted.Products[1]!.Bodies.Single().Solids.Length).IsEqualTo(1);
        products[0] = new("Unreachable", Children: [new(99, Transform3d.Identity)]);
        await Assert.That(rust[2]).IsEqualTo(1d);
        await Assert.That(() => StepAssemblyWriter.Write(products, 1)).Throws<ArgumentException>();
    }

    private static StepAssemblyProduct[] SharedChain(StepPartBody body, int levels) =>
        Enumerable.Range(0, levels).Select(index => index == levels - 1 ? new StepAssemblyProduct("Box", [body]) :
            new("Link", Children: [new(index + 1, Transform3d.Identity), new(index + 1, Transform3d.Identity)])).ToArray();

    private static StepAssemblyProduct[] SharedAtDepth(StepPartBody body, int additionalLevels)
    {
        var products = new StepAssemblyProduct[31 + additionalLevels];
        products[0] = new("Root", Children: [new(1, Transform3d.Identity), new(31, Transform3d.Identity)]);
        for (var index = 1; index < 30; index++)
            products[index] = new("Common", Children: [new(index + 1, Transform3d.Identity)]);
        products[30] = new("Box", [body]);
        for (var index = 31; index < products.Length; index++)
            products[index] = new("Longer", Children: [new(index == products.Length - 1 ? 1 : index + 1, Transform3d.Identity)]);
        return products;
    }

    private static Transform3d Displaced(double x, double y, double z) => Transform3d.Identity.WithOrigin(new(x, y, z));

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("step_assembly", "TEDTOOLKIT_STEP_ASSEMBLY_SOLIDCORE_REFERENCE");

    private static StepPartBody Box() => new(new StepGeometryReader(StepPart21.Parse(
        File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_voids.stp")))).ReadShell(10), "Box");

    private static int Count(StepExchange exchange, string name) => exchange.Entities.Values.Count(entity => entity.Name == name);

    private static StepEntity Referenced(StepExchange exchange, StepParameter parameter) => exchange.Entities[((Reference)parameter).Id];

    private static IEnumerable<ulong> References(StepParameter parameter) => ((List)parameter).Items.OfType<Reference>().Select(reference => reference.Id);

    private static string DefinitionName(StepExchange exchange, StepParameter parameter)
    {
        var definition = Referenced(exchange, parameter);
        var formation = Referenced(exchange, definition.Parameters[2]);
        return ((Text)Referenced(exchange, formation.Parameters[2]).Parameters[1]).Value;
    }
}
