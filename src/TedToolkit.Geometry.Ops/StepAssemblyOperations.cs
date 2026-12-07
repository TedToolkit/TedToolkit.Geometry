// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's solidcore-ops/src/step_assembly.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Ops;

/// <summary>A placed occurrence of a body entity from a STEP representation.</summary>
/// <param name="EntityId">The shared body instance ID in the source exchange.</param>
/// <param name="RepresentationContextId">The context for reading the body's local geometry, or null for default units.</param>
/// <param name="Placement">The mapping from local geometry in millimeters to the assembly's world coordinates.</param>
public readonly record struct StepPlacedBody(ulong EntityId, ulong? RepresentationContextId, Transform3d Placement);

/// <summary>Resolves geometric placements in a STEP assembly into world coordinates.</summary>
public static class StepAssemblyOperations
{
    /// <summary>Expands the product structure's root definitions into placed body occurrences.</summary>
    /// <param name="structure">The product structure read from the source exchange.</param>
    /// <returns>The body occurrences in assembly and representation traversal order.</returns>
    /// <remarks>Shared geometry keeps its body entity ID and is emitted once at each placement.</remarks>
    /// <exception cref="ArgumentNullException">The structure is null.</exception>
    /// <exception cref="FormatException">A placement, nesting level, or expanded instance count is invalid.</exception>
    public static ImmutableArray<StepPlacedBody> GetPlacedBodies(StepProductStructure structure)
    {
        ArgumentNullException.ThrowIfNull(structure);
        return new Expansion(structure).Run();
    }

    private sealed class Expansion(StepProductStructure structure)
    {
        private readonly Dictionary<ulong, ulong[]> _definitionRepresentations = [];
        private readonly Dictionary<ulong, StepGeometryReader> _readers = [];
        private readonly Dictionary<(ulong Frame, ulong? Context), Transform3d> _frames = [];
        private readonly ImmutableArray<StepPlacedBody>.Builder _placed = ImmutableArray.CreateBuilder<StepPlacedBody>();
        private readonly ILookup<ulong, ulong> _plainLinks = structure.Relationships.Values.Where(link => link.Placement is null)
            .SelectMany(link => new[] { (link.FirstRepresentationId, link.SecondRepresentationId),
                (link.SecondRepresentationId, link.FirstRepresentationId) }).ToLookup(link => link.Item1, link => link.Item2);
        private StepGeometryReader? _defaultReader;

        internal ImmutableArray<StepPlacedBody> Run()
        {
            var instances = structure.GetInstances();
            var placements = new Transform3d[instances.Length];
            var depths = new int[instances.Length];
            for (var i = 0; i < instances.Length; i++)
            {
                var instance = instances[i];
                var representations = GetRepresentations(instance.DefinitionId);
                if (instance.ParentIndex is { } parent)
                {
                    var local = GetOccurrenceTransform(structure.Occurrences[instance.OccurrenceId!.Value], representations);
                    placements[i] = local.Then(placements[parent]);
                    depths[i] = depths[parent] + 1;
                }
                var walked = new HashSet<ulong>();
                foreach (var representation in representations)
                    VisitRepresentation(representation, placements[i], depths[i], walked);
            }
            return _placed.ToImmutable();
        }

        private ulong[] GetRepresentations(ulong definition)
        {
            if (_definitionRepresentations.TryGetValue(definition, out var cached))
                return cached;
            var visited = new HashSet<ulong>();
            var reachable = new List<ulong>();
            var pending = new Stack<ulong>(structure.Definitions[definition].Shapes);
            while (pending.TryPop(out var representation))
            {
                if (!visited.Add(representation))
                    continue;
                reachable.Add(representation);
                foreach (var adjacent in _plainLinks[representation])
                    pending.Push(adjacent);
            }
            return _definitionRepresentations[definition] = reachable.ToArray();
        }

        private void VisitRepresentation(ulong id, Transform3d world, int depth, HashSet<ulong> walked)
        {
            if (depth > StepProductStructure.MaximumDepth)
                throw new FormatException($"STEP mapped items exceed the maximum depth at representation #{id}.");
            if (!walked.Add(id))
                return;
            var representation = structure.Representations[id];
            foreach (var member in representation.Items)
            {
                var entity = structure.Exchange.Entities[member];
                switch (entity.Name)
                {
                    case "MANIFOLD_SOLID_BREP":
                    case "BREP_WITH_VOIDS":
                    case "FACETED_BREP":
                    case "SHELL_BASED_SURFACE_MODEL":
                        _placed.Add(new(member, representation.ContextId, world));
                        break;
                    case "MAPPED_ITEM":
                        // The structure reader has already validated the map and target references.
                        var mapId = ((StepParameter.Reference)entity.Parameters[1]).Id;
                        var targetId = ((StepParameter.Reference)entity.Parameters[2]).Id;
                        var map = structure.Maps[mapId];
                        var origin = ReadFrame(map.OriginId, map.RepresentationId);
                        if (!origin.TryInvertAffine(out var inverse))
                            throw new FormatException($"STEP representation map #{mapId} has a singular origin.");
                        var placed = inverse.Then(ReadFrame(targetId, id)).Then(world);
                        var mappedWalk = new HashSet<ulong>();
                        VisitRepresentation(map.RepresentationId, placed, depth + 1, mappedWalk);
                        foreach (var adjacent in _plainLinks[map.RepresentationId])
                            VisitRepresentation(adjacent, placed, depth + 1, mappedWalk);
                        break;
                }
            }
        }

        private Transform3d GetOccurrenceTransform(StepAssemblyOccurrence occurrence, ulong[] childRepresentations)
        {
            if (occurrence.Relationships.IsEmpty)
                return Transform3d.Identity;
            var id = occurrence.Relationships[0];
            var relationship = structure.Relationships[id];
            switch (relationship.Placement)
            {
                case StepRelationshipPlacement.Operator op:
                    return ReadFrame(op.FrameId, relationship.SecondRepresentationId);
                case StepRelationshipPlacement.Frames frames:
                    var first = ReadFrame(frames.FirstFrameId, relationship.FirstRepresentationId);
                    var second = ReadFrame(frames.SecondFrameId, relationship.SecondRepresentationId);
                    var childIsFirst = childRepresentations.Contains(relationship.FirstRepresentationId) ||
                        !childRepresentations.Contains(relationship.SecondRepresentationId);
                    var (source, target) = childIsFirst ? (first, second) : (second, first);
                    if (!source.TryInvertAffine(out var inverse))
                        throw new FormatException($"STEP relationship #{id} has a singular occurrence placement.");
                    return inverse.Then(target);
                default:
                    return Transform3d.Identity;
            }
        }

        private Transform3d ReadFrame(ulong frame, ulong representation)
        {
            var context = structure.Representations[representation].ContextId;
            var key = (frame, context);
            if (_frames.TryGetValue(key, out var placement))
                return placement;
            StepGeometryReader reader;
            if (context is not { } contextId)
                reader = _defaultReader ??= new(structure.Exchange);
            else if (!_readers.TryGetValue(contextId, out reader!))
                _readers[contextId] = reader = new(structure.Exchange, contextId);
            return _frames[key] = reader.ReadAssemblyPlacement(frame);
        }
    }
}
