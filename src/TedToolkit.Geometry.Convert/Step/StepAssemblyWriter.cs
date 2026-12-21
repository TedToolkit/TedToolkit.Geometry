// Adapts products_with_face_ids, walk_tree and rigid_frame in SolidCore's STEP writer. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Convert.Step;

/// <summary>A placement of a product within its parent's coordinate system.</summary>
/// <param name="ProductIndex">The referenced product's index in the input table.</param>
/// <param name="Placement">The rigid, right-handed mapping from child to parent coordinates.</param>
/// <param name="Name">The occurrence name. A blank name uses the child name and occurrence position.</param>
public readonly record struct StepProductOccurrence(int ProductIndex, Transform3d Placement, string Name = "");

/// <summary>A reusable product with bodies in local coordinates and placed child products.</summary>
/// <param name="Name">The product name. A blank name is written as <c>Part</c>.</param>
/// <param name="Bodies">The product's own bodies, in input order.</param>
/// <param name="Children">The product's child occurrences, in input order.</param>
public sealed record StepAssemblyProduct(string Name, ImmutableArray<StepPartBody> Bodies = default,
    ImmutableArray<StepProductOccurrence> Children = default)
{
    /// <summary>The product's part number, or an empty string when unspecified.</summary>
    public string PartNumber { get; init; } = "";

    /// <summary>The product definition formation's revision, or an empty string when unspecified.</summary>
    public string Revision { get; init; } = "";
}

/// <summary>The emitted representation and body correspondence of one product definition.</summary>
/// <param name="ShapeRepresentationId">The product's shape representation instance.</param>
/// <param name="Bodies">The emitted items and face IDs in input body order.</param>
public sealed record StepProductExport(ulong ShapeRepresentationId, ImmutableArray<StepBrepItems> Bodies);

/// <summary>The exported AP242 assembly and its correspondence to the input products.</summary>
/// <param name="Text">The complete Part 21 exchange text.</param>
/// <param name="RootShapeRepresentationId">The root product's shape representation instance.</param>
/// <param name="Products">The emitted products in input order, with null entries for unreachable products.</param>
public sealed record StepAssemblyExport(string Text, ulong RootShapeRepresentationId, ImmutableArray<StepProductExport?> Products);

/// <summary>Writes an assembly of reusable product definitions and rigid occurrences to STEP AP242.</summary>
public static partial class StepAssemblyWriter
{
    private const int MaximumLevels = 65;
    private const double MinimumUncertainty = StepGeometryWriter.MinimumBrepDistanceUncertainty;
    private const double RigidTolerance = 1e-6;
    private static readonly Text Empty = new("");

    /// <summary>Writes the products reachable from a selected root and returns their emitted topology IDs.</summary>
    /// <param name="products">The product definitions referenced by assembly occurrences.</param>
    /// <param name="rootProductIndex">The root definition's index.</param>
    /// <param name="header">Optional file metadata for the AP242 exchange. Product identifiers come from each product.</param>
    /// <returns>The STEP exchange and its product and body correspondence.</returns>
    /// <exception cref="ArgumentException">A reference, placement, or input record is invalid, a reachable path is cyclic or longer than sixty-five products, or the root reaches no faces.</exception>
    /// <exception cref="NotSupportedException">A reachable body has no supported STEP representation.</exception>
    public static StepAssemblyExport Write(ReadOnlySpan<StepAssemblyProduct> products, int rootProductIndex, StepHeader? header = null)
    {
        if ((uint)rootProductIndex >= (uint)products.Length)
            throw new ArgumentOutOfRangeException(nameof(rootProductIndex));
        ValidateReferences(products);
        var heights = new int[products.Length];
        Visit(products, heights, rootProductIndex, 0);

        var accuracies = new double[products.Length][];
        var largestUncertainty = MinimumUncertainty;
        var hasFaces = false;
        for (var i = 0; i < products.Length; i++)
        {
            if (heights[i] == 0)
                continue;
            var bodies = products[i].Bodies.AsSpan();
            accuracies[i] = new double[bodies.Length];
            for (var j = 0; j < bodies.Length; j++)
            {
                var body = bodies[j];
                var accuracy = BodyAccuracy(body, i, j);
                hasFaces |= !body.Record.Faces.IsEmpty;
                accuracies[i][j] = accuracy;
                largestUncertainty = Math.Max(largestUncertainty, accuracy);
            }
        }
        if (!hasFaces)
            throw new ArgumentException("The root product must reach at least one face.", nameof(products));

        var writer = new StepPart21Writer();
        var geometry = new StepGeometryWriter(writer);
        var productContexts = AddProductContexts(writer);
        var units = AddUnits(writer);
        var context = AddContext(writer, units, largestUncertainty, 1);
        var contexts = new Dictionary<double, ulong> { [largestUncertainty] = context };
        var origin = geometry.AddFrame(Frame3d.Identity);
        var placements = new ulong[products.Length][];
        for (var i = 0; i < products.Length; i++)
            if (heights[i] > 0)
                placements[i] = AddPlacements(writer, geometry, products[i].Children.AsSpan());

        var definitionIds = new ulong[products.Length];
        var output = new StepProductExport?[products.Length];
        var productIds = new List<ulong>();
        var styled = new List<ulong>();
        for (var i = 0; i < products.Length; i++)
        {
            if (heights[i] == 0)
                continue;
            var product = products[i];
            var name = new Text(ProductName(product.Name));
            var (id, definition, representation) = AddProduct(writer, name, product.PartNumber, product.Revision,
                origin, placements[i], context, productContexts);
            productIds.Add(id);
            definitionIds[i] = definition;
            var bodyItems = AddBodies(writer, geometry, product.Bodies.AsSpan(), accuracies[i], units, contexts,
                origin, representation, name, styled);
            output[i] = new(representation, bodyItems);
        }

        writer.AddDistinct("PRODUCT_RELATED_PRODUCT_CATEGORY", new Text("part"), Empty, References(productIds));
        for (var parent = 0; parent < products.Length; parent++)
        {
            if (heights[parent] == 0)
                continue;
            var children = products[parent].Children.AsSpan();
            for (var slot = 0; slot < children.Length; slot++)
            {
                var occurrence = children[slot];
                var child = occurrence.ProductIndex;
                var name = string.IsNullOrWhiteSpace(occurrence.Name) ? $"{ProductName(products[child].Name)}:{slot + 1}" : occurrence.Name;
                AddOccurrence(writer, new(name), definitionIds[parent], definitionIds[child], output[parent]!.ShapeRepresentationId,
                    output[child]!.ShapeRepresentationId, origin, placements[parent][slot]);
            }
        }
        if (styled.Count != 0)
            writer.AddDistinct("MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION", Empty, References(styled), new Reference(context));
        AddPresentationLayers(writer, products, output);
        return new(writer.WriteFile(Ap242Header(header)), output[rootProductIndex]!.ShapeRepresentationId, [.. output]);
    }

    private static void AddPresentationLayers(StepPart21Writer writer, ReadOnlySpan<StepAssemblyProduct> products,
        ReadOnlySpan<StepProductExport?> output)
    {
        OrderedDictionary<string, List<ulong>>? layers = null;
        for (var product = 0; product < output.Length; product++)
        {
            if (output[product] is not { } emitted)
                continue;
            var bodies = products[product].Bodies.AsSpan();
            for (var body = 0; body < bodies.Length; body++)
            {
                var name = bodies[body].LayerName?.Trim();
                var items = emitted.Bodies[body];
                if (string.IsNullOrEmpty(name) || (items.Solids.IsEmpty && items.SurfaceModel is null))
                    continue;

                // A shared product contributes its representation items once, in input order.
                layers ??= new(StringComparer.Ordinal);
                if (!layers.TryGetValue(name, out var members))
                {
                    members = [];
                    layers.Add(name, members);
                }
                members.AddRange(items.Solids);
                if (items.SurfaceModel is ulong surfaceModel)
                    members.Add(surfaceModel);
            }
        }

        if (layers is not null)
            foreach (var (name, members) in layers)
                writer.AddDistinct("PRESENTATION_LAYER_ASSIGNMENT", new Text(name), Empty, References(members));
    }

    private static void ValidateReferences(ReadOnlySpan<StepAssemblyProduct> products)
    {
        for (var i = 0; i < products.Length; i++)
        {
            var product = products[i];
            if (product is null || product.Name is null)
                throw new ArgumentException($"Product {i} requires a definition and name.", nameof(products));
            if (product.PartNumber is null || product.Revision is null)
                throw new ArgumentException($"Product {i} requires nonnull part number and revision values.", nameof(products));
            foreach (var occurrence in product.Children.AsSpan())
                if ((uint)occurrence.ProductIndex >= (uint)products.Length)
                    throw new ArgumentException($"Product {i} references an index outside the product table.", nameof(products));
        }
    }

    private static int Visit(ReadOnlySpan<StepAssemblyProduct> products, int[] heights, int index, int level)
    {
        if (heights[index] < 0)
            throw new ArgumentException("The reachable assembly has a product cycle.", nameof(products));
        if (level >= MaximumLevels || level + heights[index] > MaximumLevels)
            throw new ArgumentException("A reachable assembly path may have at most sixty-five products.", nameof(products));
        if (heights[index] > 0)
            return heights[index];

        // Mark the current path. On return, cache its height for deeper occurrences of the same definition.
        heights[index] = -1;
        var childHeight = 0;
        foreach (var child in products[index].Children.AsSpan())
            childHeight = Math.Max(childHeight, Visit(products, heights, child.ProductIndex, level + 1));
        return heights[index] = childHeight + 1;
    }

    private static ulong[] AddPlacements(StepPart21Writer writer, StepGeometryWriter geometry, ReadOnlySpan<StepProductOccurrence> children)
    {
        var placements = new ulong[children.Length];
        for (var i = 0; i < children.Length; i++)
        {
            var placement = children[i].Placement;
            if (!IsRigid(placement))
                throw new ArgumentException("An assembly occurrence requires a finite right-handed rotation and translation.", nameof(children));
            placements[i] = writer.AddDistinct("AXIS2_PLACEMENT_3D", Empty, new Reference(geometry.AddPoint(placement.Origin)),
                new Reference(geometry.AddDirection(placement.ZAxis)), new Reference(geometry.AddDirection(placement.XAxis)));
        }
        return placements;
    }

    private static bool IsRigid(Transform3d placement)
    {
        Span<double> matrix = stackalloc double[16];
        placement.CopyRowVectorMatrixTo(matrix);
        foreach (var coefficient in matrix)
            if (!double.IsFinite(coefficient))
                return false;

        var x = placement.XAxis;
        var y = placement.YAxis;
        var z = placement.ZAxis;
        return Math.Abs(matrix[3]) < RigidTolerance && Math.Abs(matrix[7]) < RigidTolerance &&
            Math.Abs(matrix[11]) < RigidTolerance && Math.Abs(matrix[15] - 1) < RigidTolerance &&
            Math.Abs(x.Dot(x) - 1) < RigidTolerance && Math.Abs(y.Dot(y) - 1) < RigidTolerance &&
            Math.Abs(z.Dot(z) - 1) < RigidTolerance && Math.Abs(x.Dot(y)) < RigidTolerance &&
            Math.Abs(x.Dot(z)) < RigidTolerance && Math.Abs(y.Dot(z)) < RigidTolerance &&
            x.Cross(y).Dot(z) > 1 - RigidTolerance;
    }

    private static void AddOccurrence(StepPart21Writer writer, Text name, ulong parentDefinition, ulong childDefinition,
        ulong parentRepresentation, ulong childRepresentation, ulong origin, ulong target)
    {
        var use = writer.AddDistinct("NEXT_ASSEMBLY_USAGE_OCCURRENCE", name, name, Empty,
            new Reference(parentDefinition), new Reference(childDefinition), new Omitted());
        var shape = writer.AddDistinct("PRODUCT_DEFINITION_SHAPE", Empty, Empty, new Reference(use));
        var transform = writer.AddDistinct("ITEM_DEFINED_TRANSFORMATION", Empty, Empty, new Reference(origin), new Reference(target));
        var relationship = writer.AddComplex(
            new StepRecord("REPRESENTATION_RELATIONSHIP", [Empty, Empty, new Reference(childRepresentation), new Reference(parentRepresentation)]),
            new("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION", [new Reference(transform)]), new("SHAPE_REPRESENTATION_RELATIONSHIP", []));
        writer.AddDistinct("CONTEXT_DEPENDENT_SHAPE_REPRESENTATION", new Reference(relationship), new Reference(shape));
    }

    private static string ProductName(string name) => string.IsNullOrWhiteSpace(name) ? "Part" : name;
}
