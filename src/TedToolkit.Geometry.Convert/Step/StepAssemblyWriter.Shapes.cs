// Adapts AP242 shape representations in SolidCore's solidcore-step/src/write/product.rs. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Convert.Step;

public static partial class StepAssemblyWriter
{
    private const string Schema = "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF { 1 0 10303 442 1 1 4 }";

    internal static StepPartExport WriteFacetedPart(ReadOnlySpan<StepFacetedBody> bodies, StepFacetedMode mode, StepHeader? header,
        string partName)
    {
        if (bodies.IsEmpty)
            throw new ArgumentException("A faceted part requires at least one body.", nameof(bodies));
        var writer = new StepPart21Writer();
        var geometry = new StepGeometryWriter(writer);
        var productContexts = AddProductContexts(writer);
        var units = AddUnits(writer);
        var context = AddContext(writer, units, StepGeometryWriter.FacetedWeldToleranceMillimeters, 1);
        var origin = geometry.AddFrame(Frame3d.Identity);
        var name = new Text(ProductName(partName));
        var (product, _, root) = AddProduct(writer, name, header is null ? "" : header.PartNumber,
            header is null ? "" : header.Revision, origin, [], context, productContexts);
        var items = new List<ulong>();
        var output = ImmutableArray.CreateBuilder<StepBrepItems>(bodies.Length);
        foreach (var body in bodies)
        {
            var emitted = geometry.AddFacetedBody(body, mode);
            output.Add(emitted);
            items.AddRange(emitted.Solids);
        }
        AddLinkedRepresentations(writer, "FACETED_BREP_SHAPE_REPRESENTATION", [new(context, items)], name, origin, root);
        writer.AddDistinct("PRODUCT_RELATED_PRODUCT_CATEGORY", new Text("part"), Empty, References([product]));
        return new(writer.WriteFile(Ap242Header(header)), root, output.MoveToImmutable());
    }

    private static double BodyAccuracy(StepPartBody body, int productIndex, int bodyIndex)
    {
        if (body is null || body.Record is null || body.Name is null ||
            !double.IsFinite(body.DistanceUncertaintyMillimeters) || body.DistanceUncertaintyMillimeters < 0)
            throw new ArgumentException($"Body {bodyIndex} of product {productIndex} requires a record, name and finite nonnegative uncertainty.");
        body.Record.ValidateStructure();
        ValidateBodyColors(body);
        var uncertainty = Math.Max(MinimumUncertainty, body.DistanceUncertaintyMillimeters);
        foreach (var vertex in body.Record.Vertices)
            uncertainty = Math.Max(uncertainty, vertex.Tolerance);
        return uncertainty;
    }

    private static StepHeader Ap242Header(StepHeader? header)
    {
        header ??= new StepHeader();
        ArgumentNullException.ThrowIfNull(header.FileName);
        return header with
        {
            Schemas = [Schema], ImplementationLevel = "2;1",
            Descriptions = header.Descriptions.IsDefaultOrEmpty ? [""] : header.Descriptions,
            Authors = header.Authors.IsDefaultOrEmpty ? [""] : header.Authors,
            Organizations = header.Organizations.IsDefaultOrEmpty ? [""] : header.Organizations,
        };

    }

    private static ImmutableArray<StepBrepItems> AddBodies(StepPart21Writer writer, StepGeometryWriter geometry,
        ReadOnlySpan<StepPartBody> bodies, ReadOnlySpan<double> accuracies, ulong[] units, Dictionary<double, ulong> contexts,
        ulong origin, ulong root, Text name, List<ulong> styled)
    {
        var solids = new List<ShapeRun>();
        var sheets = new List<ShapeRun>();
        var output = ImmutableArray.CreateBuilder<StepBrepItems>(bodies.Length);
        for (var i = 0; i < bodies.Length; i++)
        {
            var body = bodies[i];
            if (body.Record.Shells.IsEmpty && body.Record.Faces.IsEmpty && body.Record.Edges.IsEmpty && body.Record.Vertices.IsEmpty)
            {
                output.Add(new([], null, []));
                continue;
            }
            var before = writer.NonFiniteRealCount;
            var items = geometry.AddBrep(body.Record, body.Name, accuracies[i]);
            if (writer.NonFiniteRealCount != before)
                throw new ArgumentException($"Body {i} cannot be written with finite STEP coordinates.", nameof(bodies));
            output.Add(items);
            AddBodyStyles(writer, body, items, styled);
            if (!contexts.TryGetValue(accuracies[i], out var bodyContext))
            {
                bodyContext = AddContext(writer, units, accuracies[i], contexts.Count + 1);
                contexts.Add(accuracies[i], bodyContext);
            }
            if (!items.Solids.IsEmpty)
                Run(solids, bodyContext).AddRange(items.Solids);
            if (items.SurfaceModel is ulong sheet)
                Run(sheets, bodyContext).Add(sheet);
        }

        AddLinkedRepresentations(writer, "ADVANCED_BREP_SHAPE_REPRESENTATION", solids, name, origin, root);
        AddLinkedRepresentations(writer, "MANIFOLD_SURFACE_SHAPE_REPRESENTATION", sheets, name, origin, root);
        return output.MoveToImmutable();
    }

    private static (ulong Product, ulong Definition) AddProductContexts(StepPart21Writer writer)
    {
        var application = new Reference(writer.AddDistinct("APPLICATION_CONTEXT", new Text("managed model based 3d engineering")));
        writer.AddDistinct("APPLICATION_PROTOCOL_DEFINITION", new Text("international standard"),
            new Text("ap242_managed_model_based_3d_engineering"), new Integer(2014), application);
        var productContext = writer.AddDistinct("PRODUCT_CONTEXT", Empty, application, new Text("mechanical"));
        var definitionContext = writer.AddDistinct("PRODUCT_DEFINITION_CONTEXT", new Text("part definition"), application, new Text("design"));
        return (productContext, definitionContext);
    }

    private static (ulong Product, ulong Definition, ulong Representation) AddProduct(StepPart21Writer writer, Text name,
        string partNumber, string revision, ulong origin, ulong[] placements, ulong context, (ulong Product, ulong Definition) productContexts)
    {
        ArgumentNullException.ThrowIfNull(partNumber);
        ArgumentNullException.ThrowIfNull(revision);
        var product = writer.AddDistinct("PRODUCT", new Text(partNumber), name, Empty, References([productContexts.Product]));
        var formation = writer.AddDistinct("PRODUCT_DEFINITION_FORMATION", new Text(revision), Empty, new Reference(product));
        var definition = writer.AddDistinct("PRODUCT_DEFINITION", new Text("design"), Empty, new Reference(formation), new Reference(productContexts.Definition));
        var shape = writer.AddDistinct("PRODUCT_DEFINITION_SHAPE", Empty, Empty, new Reference(definition));
        // A named property distinguishes an authored number such as BODY-1 from a generated product name.
        if (partNumber.Length != 0)
        {
            var property = writer.AddDistinct("PROPERTY_DEFINITION", new Text("part_number"), Empty, new Reference(definition));
            var item = writer.AddDistinct("DESCRIPTIVE_REPRESENTATION_ITEM", Empty, new Text(partNumber));
            var value = writer.AddDistinct("REPRESENTATION", Empty, References([item]), new Reference(context));
            writer.AddDistinct("PROPERTY_DEFINITION_REPRESENTATION", new Reference(property), new Reference(value));
        }
        var representation = writer.AddDistinct("SHAPE_REPRESENTATION", name, References(placements.Prepend(origin)), new Reference(context));
        writer.AddDistinct("SHAPE_DEFINITION_REPRESENTATION", new Reference(shape), new Reference(representation));
        return (product, definition, representation);
    }

    private static ulong[] AddUnits(StepPart21Writer writer)
    {
        var named = new StepRecord("NAMED_UNIT", [new Derived()]);
        var millimeters = writer.AddComplex(named, new("LENGTH_UNIT", []), new("SI_UNIT", [new Enumeration("MILLI"), new Enumeration("METRE")]));
        var radians = writer.AddComplex(named, new("PLANE_ANGLE_UNIT", []), new("SI_UNIT", [new Omitted(), new Enumeration("RADIAN")]));
        var steradians = writer.AddComplex(named, new("SOLID_ANGLE_UNIT", []), new("SI_UNIT", [new Omitted(), new Enumeration("STERADIAN")]));
        return [millimeters, radians, steradians];
    }

    private static ulong AddContext(StepPart21Writer writer, ulong[] units, double accuracy, int number)
    {
        var uncertainty = writer.AddDistinct("UNCERTAINTY_MEASURE_WITH_UNIT", new Typed("LENGTH_MEASURE", [new Real(accuracy)]),
            new Reference(units[0]), new Text("distance_accuracy_value"), new Text("confusion accuracy"));
        return writer.AddComplex(
            new StepRecord("GEOMETRIC_REPRESENTATION_CONTEXT", [new Integer(3)]),
            new("GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT", [References([uncertainty])]),
            new("GLOBAL_UNIT_ASSIGNED_CONTEXT", [References(units)]),
            new("REPRESENTATION_CONTEXT", [new Text($"Context #{number}"), new Text("3D Context with UNIT and UNCERTAINTY")]));
    }

    private static List<ulong> Run(List<ShapeRun> runs, ulong context)
    {
        if (runs.Count == 0 || runs[^1].Context != context)
            runs.Add(new(context, []));
        return runs[^1].Items;
    }

    private static void AddLinkedRepresentations(StepPart21Writer writer, string kind, List<ShapeRun> runs,
        Text name, ulong origin, ulong root)
    {
        // Readers encounter the product's linked representations from the last relationship first.
        for (var i = runs.Count - 1; i >= 0; i--)
        {
            var run = runs[i];
            var representation = writer.AddDistinct(kind, name, References(run.Items.Append(origin)), new Reference(run.Context));
            writer.AddDistinct("SHAPE_REPRESENTATION_RELATIONSHIP", Empty, Empty, new Reference(root), new Reference(representation));
        }
    }

    private static StepParameter.List References(IEnumerable<ulong> ids) => new([.. ids.Select(id => (StepParameter)new Reference(id))]);

    private sealed record ShapeRun(ulong Context, List<ulong> Items);
}
