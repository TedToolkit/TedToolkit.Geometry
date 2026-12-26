// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the geometric product structure in SolidCore's solidcore-record/src/step/product.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record.Step;

/// <summary>A product definition and the representations marked as its shape.</summary>
/// <param name="FormationId">The product definition formation instance.</param>
/// <param name="ProductId">The product instance.</param>
/// <param name="Shapes">Representation IDs in shape assignment order.</param>
public sealed record StepProductDefinition(ulong FormationId, ulong ProductId, ImmutableArray<ulong> Shapes)
{
    /// <summary>The product's part number, or an empty string when none is usable.</summary>
    /// <remarks>An explicit part number or drawing number property can supply an identifier when the product ID is absent or unusable.</remarks>
    public string PartNumber { get; init; } = "";

    /// <summary>The revision, from a usable revision property or product definition formation ID.</summary>
    /// <remarks>Empty when unspecified.</remarks>
    public string Revision { get; init; } = "";
}

/// <summary>A named collection of geometry in a single STEP representation context.</summary>
/// <param name="ContextId">The representation context, if present.</param>
/// <param name="Items">The original item instance IDs in file order.</param>
public sealed record StepShapeRepresentation(ulong? ContextId, ImmutableArray<ulong> Items);

/// <summary>The source representation and its mapping origin for a reusable STEP representation map.</summary>
/// <param name="RepresentationId">The source representation.</param>
/// <param name="OriginId">The placement of the mapping origin in the source representation's units.</param>
public sealed record StepRepresentationMap(ulong RepresentationId, ulong OriginId);

/// <summary>The representation relationship between two local coordinate systems.</summary>
/// <param name="FirstRepresentationId">The first representation.</param>
/// <param name="SecondRepresentationId">The second representation.</param>
/// <param name="Placement">The relationship's transformation, when present.</param>
public sealed record StepRepresentationRelationship(ulong FirstRepresentationId, ulong SecondRepresentationId,
    StepRelationshipPlacement? Placement);

/// <summary>A STEP transformation attached to a representation relationship.</summary>
public abstract record StepRelationshipPlacement
{
    private StepRelationshipPlacement() { }

    /// <summary>A single placement or Cartesian operator in the second representation's units.</summary>
    public sealed record Operator(ulong FrameId) : StepRelationshipPlacement;

    /// <summary>Two placements associated with the corresponding representations, in their respective units.</summary>
    public sealed record Frames(ulong FirstFrameId, ulong SecondFrameId) : StepRelationshipPlacement;
}

/// <summary>A reference from a parent definition to a reusable child definition.</summary>
/// <param name="ParentId">The parent product definition instance.</param>
/// <param name="ChildId">The child product definition instance.</param>
/// <param name="Relationships">The placement relationship IDs in assignment order.</param>
public sealed record StepAssemblyOccurrence(ulong ParentId, ulong ChildId, ImmutableArray<ulong> Relationships);

/// <summary>One occurrence of a product definition in the expanded assembly tree.</summary>
/// <param name="DefinitionId">The shared product definition.</param>
/// <param name="OccurrenceId">The assembly occurrence, or null for a root.</param>
/// <param name="ParentIndex">The index of the parent in the instance sequence, or null for a root.</param>
public readonly record struct StepProductInstance(ulong DefinitionId, ulong? OccurrenceId, int? ParentIndex);

/// <summary>The geometry-related product structure of a STEP Part 21 exchange, keyed by original instance IDs.</summary>
public sealed partial class StepProductStructure
{
    /// <summary>The greatest supported depth of an occurrence or nested representation map, with a root at depth zero.</summary>
    public const int MaximumDepth = 32;
    /// <summary>The maximum number of expanded product instances.</summary>
    public const int MaximumInstances = 100_000;

    private StepProductStructure(StepExchange exchange,
        ImmutableSortedDictionary<ulong, StepProductDefinition> definitions,
        ImmutableSortedDictionary<ulong, StepShapeRepresentation> representations,
        ImmutableSortedDictionary<ulong, StepRepresentationMap> maps,
        ImmutableSortedDictionary<ulong, StepRepresentationRelationship> relationships,
        ImmutableSortedDictionary<ulong, StepAssemblyOccurrence> occurrences,
        ImmutableArray<ulong> roots, ImmutableArray<StepStyledItem> styles)
    {
        Exchange = exchange;
        Definitions = definitions;
        Representations = representations;
        Maps = maps;
        Relationships = relationships;
        Occurrences = occurrences;
        Roots = roots;
        Styles = styles;
    }

    /// <summary>The source exchange, including the original names and placement entities.</summary>
    public StepExchange Exchange { get; }
    /// <summary>Product definitions in instance ID order.</summary>
    public ImmutableSortedDictionary<ulong, StepProductDefinition> Definitions { get; }
    /// <summary>Representations with bodies or reachable through shapes, maps, or relationships.</summary>
    public ImmutableSortedDictionary<ulong, StepShapeRepresentation> Representations { get; }
    /// <summary>Representation maps used by mapped items.</summary>
    public ImmutableSortedDictionary<ulong, StepRepresentationMap> Maps { get; }
    /// <summary>Plain and transformed representation relationships in instance ID order.</summary>
    public ImmutableSortedDictionary<ulong, StepRepresentationRelationship> Relationships { get; }
    /// <summary>Assembly occurrences in instance ID order.</summary>
    public ImmutableSortedDictionary<ulong, StepAssemblyOccurrence> Occurrences { get; }
    /// <summary>Definitions with no parent occurrence, in instance ID order.</summary>
    public ImmutableArray<ulong> Roots { get; }
    /// <summary>Authored styled items in instance ID order, or an empty array when none are present.</summary>
    public ImmutableArray<StepStyledItem> Styles { get; }

    /// <summary>Reads geometric product structure from a parsed exchange.</summary>
    /// <param name="exchange">The parsed Part 21 file.</param>
    /// <returns>The shared definitions, representations, occurrences, and authored styles.</returns>
    /// <exception cref="ArgumentNullException">The exchange is null.</exception>
    /// <exception cref="FormatException">A required reference or supported style is invalid, or a definition or map chain is cyclic or too deep.</exception>
    public static StepProductStructure Read(StepExchange exchange)
    {
        ArgumentNullException.ThrowIfNull(exchange);
        return new Reader(exchange).Read();
    }

    /// <summary>Enumerates every definition occurrence in depth-first order, including repeated uses.</summary>
    /// <exception cref="FormatException">The expanded tree exceeds <see cref="MaximumInstances"/> instances.</exception>
    public ImmutableArray<StepProductInstance> GetInstances()
    {
        var children = Occurrences.ToLookup(pair => pair.Value.ParentId);
        var instances = ImmutableArray.CreateBuilder<StepProductInstance>();
        foreach (var root in Roots)
            Visit(root, null, null);
        return instances.ToImmutable();

        void Visit(ulong definition, ulong? occurrence, int? parent)
        {
            if (instances.Count == MaximumInstances)
                throw new FormatException($"STEP assembly exceeds {MaximumInstances} product instances.");
            var index = instances.Count;
            instances.Add(new(definition, occurrence, parent));
            foreach (var child in children[definition])
                Visit(child.Value.ChildId, child.Key, index);
        }
    }
}
