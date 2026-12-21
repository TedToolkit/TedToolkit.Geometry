// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's solidcore-record/src/step/product.rs.

using System.Collections.Immutable;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Record.Step;

public sealed partial class StepProductStructure
{
    private sealed partial class Reader(StepExchange exchange)
    {
        private readonly Dictionary<ulong, ulong> _properties = [];
        private readonly Dictionary<ulong, StepProductDefinition> _definitions = [];
        private readonly Dictionary<ulong, StepShapeRepresentation> _representations = [];
        private readonly Dictionary<ulong, StepRepresentationMap> _maps = [];
        private readonly Dictionary<ulong, StepRepresentationRelationship> _relationships = [];
        private readonly Dictionary<ulong, StepAssemblyOccurrence> _occurrences = [];
        private readonly List<(StepEntity Entity, ImmutableArray<StepParameter> Parameters, StepParameter? Operator)> _links = [];
        private readonly Stack<ulong> _pendingRepresentations = new();
        private readonly StepGeometryRecordReader _placementReader = new(exchange);
        private readonly Dictionary<ulong, double> _placementLengthFactors = [];
        private readonly HashSet<(ulong? ContextId, ulong FrameId)> _validatedFrames = [];

        internal StepProductStructure Read()
        {
            DiscoverEntities(new StepProductMetadataReader(exchange));
            foreach (var entity in exchange.Entities.Values)
                switch (entity.Name)
                {
                    case "SHAPE_DEFINITION_REPRESENTATION":
                        AssignShape(entity);
                        break;
                    case "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION":
                        AssignPlacement(entity);
                        break;
                }
            ReadRepresentations();
            ReadRelationships();
            ValidateReferences();
            var used = _occurrences.Values.Select(value => value.ChildId).ToHashSet();
            var roots = _definitions.Keys.Where(id => !used.Contains(id)).Order().ToImmutableArray();
            return new(exchange, _definitions.ToImmutableSortedDictionary(), _representations.ToImmutableSortedDictionary(),
                _maps.ToImmutableSortedDictionary(), _relationships.ToImmutableSortedDictionary(),
                _occurrences.ToImmutableSortedDictionary(), roots, ReadStyles());
        }

        private void DiscoverEntities(StepProductMetadataReader metadata)
        {
            foreach (var entity in exchange.Entities.Values)
            {
                switch (entity.Name)
                {
                    case "PRODUCT_DEFINITION":
                    case "PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS":
                        var formation = Require(ReferenceAt(entity, 2, "product formation"));
                        var product = Require(ReferenceAt(formation, 2, "product"));
                        if (product.Name != "PRODUCT")
                            throw Error(product.Id, "Expected a PRODUCT.");
                        var (partNumber, revision) = metadata.Read(entity.Id);
                        _definitions.Add(entity.Id, new(formation.Id, product.Id, [])
                        {
                            PartNumber = partNumber,
                            Revision = revision,
                        });
                        break;
                    case "PRODUCT_DEFINITION_SHAPE":
                    case "PROPERTY_DEFINITION":
                        _properties.Add(entity.Id, ReferenceAt(entity, 2, "represented definition"));
                        break;
                    case "NEXT_ASSEMBLY_USAGE_OCCURRENCE":
                    case "ASSEMBLY_COMPONENT_USAGE":
                    case "SPECIFIED_HIGHER_USAGE_OCCURRENCE":
                        _occurrences.Add(entity.Id, new(ReferenceAt(entity, 3, "parent definition"),
                            ReferenceAt(entity, 4, "child definition"), []));
                        break;
                }

                if (RelationshipParameters(entity) is { } link)
                {
                    _links.Add((entity, link.Parameters, link.Operator));
                    _pendingRepresentations.Push(ReferenceAt(entity.Id, link.Parameters, 2, "first representation"));
                    _pendingRepresentations.Push(ReferenceAt(entity.Id, link.Parameters, 3, "second representation"));
                }
                if (RepresentationParameters(entity) is { } representation &&
                    representation.ElementAtOrDefault(1) is List list && list.Items.Any(item =>
                        item is Reference reference && exchange.Entities.TryGetValue(reference.Id, out var member) && IsBody(member.Name)))
                    _pendingRepresentations.Push(entity.Id);
            }
        }

        private void AssignShape(StepEntity entity)
        {
            var represented = FindProperty(entity, 0);
            var representation = ReferenceAt(entity, 1, "shape representation");
            if (!_definitions.TryGetValue(represented, out var definition))
                return;
            _definitions[represented] = definition with { Shapes = definition.Shapes.Add(representation) };
            _pendingRepresentations.Push(representation);
        }

        private void AssignPlacement(StepEntity entity)
        {
            var represented = FindProperty(entity, 1);
            var relationship = ReferenceAt(entity, 0, "placement relationship");
            // A context-dependent representation can also be attached to the part itself.
            if (_occurrences.TryGetValue(represented, out var occurrence))
                _occurrences[represented] = occurrence with { Relationships = occurrence.Relationships.Add(relationship) };
        }

        private void ReadRepresentations()
        {
            while (_pendingRepresentations.TryPop(out var id))
            {
                if (_representations.ContainsKey(id))
                    continue;
                var entity = Require(id);
                var parameters = RepresentationParameters(entity) ?? throw Error(id, "Expected a representation.");
                if (parameters.ElementAtOrDefault(1) is not List list)
                    throw Error(id, "Expected a representation item list.");
                var context = (parameters.ElementAtOrDefault(2) as Reference)?.Id;
                var items = ImmutableArray.CreateBuilder<ulong>(list.Items.Length);
                foreach (var item in list.Items)
                {
                    var member = Require(ReferenceId(id, item, "representation item"));
                    items.Add(member.Id);
                    if (member.Name != "MAPPED_ITEM")
                        continue;
                    var map = Require(ReferenceAt(member, 1, "mapping source"));
                    var target = ReadFrameReference(member, 2, "mapping target");
                    ValidateFrame(member.Id, target, "mapping target", context);
                    if (map.Name != "REPRESENTATION_MAP")
                        throw Error(map.Id, "Expected a REPRESENTATION_MAP.");
                    if (_maps.ContainsKey(map.Id))
                        continue;
                    var source = ReferenceAt(map, 1, "mapped representation");
                    _maps.Add(map.Id, new(source, ReadFrameReference(map, 0, "mapping origin")));
                    _pendingRepresentations.Push(source);
                }
                _representations.Add(entity.Id, new(context, items.MoveToImmutable()));
            }
            foreach (var (id, map) in _maps)
                ValidateFrame(id, map.OriginId, "mapping origin", _representations[map.RepresentationId].ContextId);
        }

        private void ReadRelationships()
        {
            foreach (var (entity, parameters, transform) in _links)
            {
                var first = ReferenceAt(entity.Id, parameters, 2, "first representation");
                var second = ReferenceAt(entity.Id, parameters, 3, "second representation");
                StepRelationshipPlacement? placement = null;
                if (transform is not null)
                {
                    var op = Require(ReferenceId(entity.Id, transform, "relationship transformation"));
                    if (op.Name == "ITEM_DEFINED_TRANSFORMATION")
                    {
                        var a = ReadFrameReference(op, 2, "first transform item");
                        var b = ReadFrameReference(op, 3, "second transform item");
                        var firstItems = _representations[first].Items;
                        var secondItems = _representations[second].Items;
                        // Some exporters list the two transform items in the opposite order.
                        if ((secondItems.Contains(a) && !firstItems.Contains(a)) ||
                            (firstItems.Contains(b) && !secondItems.Contains(b)))
                            (a, b) = (b, a);
                        ValidateFrame(entity.Id, a, "first transform item", _representations[first].ContextId);
                        ValidateFrame(entity.Id, b, "second transform item", _representations[second].ContextId);
                        placement = new StepRelationshipPlacement.Frames(a, b);
                    }
                    else
                    {
                        var frame = RequireFrame(op.Id).Id;
                        ValidateFrame(entity.Id, frame, "relationship transformation", _representations[second].ContextId);
                        placement = new StepRelationshipPlacement.Operator(frame);
                    }
                }
                _relationships.Add(entity.Id, new(first, second, placement));
            }
            foreach (var entity in exchange.Entities.Values)
                if (entity.Name == "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION" &&
                    !_relationships.ContainsKey(ReferenceAt(entity, 0, "placement relationship")))
                    throw Error(entity.Id, "Expected a representation relationship.");
        }

        private void ValidateReferences()
        {
            foreach (var (id, occurrence) in _occurrences)
                if (!_definitions.ContainsKey(occurrence.ParentId) || !_definitions.ContainsKey(occurrence.ChildId))
                    throw Error(id, "An occurrence must reference two product definitions.");
            CheckNesting(_definitions.Keys, _occurrences.Values.Select(o => (o.ParentId, o.ChildId)), "assembly");
            var mapped = _representations.SelectMany(pair => pair.Value.Items
                .Select(id => exchange.Entities[id]).Where(item => item.Name == "MAPPED_ITEM")
                .Select(item => (pair.Key, _maps[ReferenceAt(item, 1, "mapping source")].RepresentationId)));
            CheckNesting(_representations.Keys, mapped, "mapped item");
        }

        private static void CheckNesting(IEnumerable<ulong> nodes, IEnumerable<(ulong Parent, ulong Child)> edges, string role)
        {
            var children = edges.ToLookup(edge => edge.Parent, edge => edge.Child);
            var incoming = nodes.ToDictionary(id => id, _ => 0);
            foreach (var group in children)
                foreach (var child in group)
                    incoming[child]++;
            var pending = new Queue<(ulong Id, int Depth)>(incoming.Where(pair => pair.Value == 0).Select(pair => (pair.Key, 0)));
            var depths = new Dictionary<ulong, int>();
            var visited = 0;
            while (pending.TryDequeue(out var next))
            {
                if (next.Depth > MaximumDepth)
                    throw Error(next.Id, $"The {role} nesting exceeds {MaximumDepth} levels below the root.");
                visited++;
                foreach (var child in children[next.Id])
                {
                    depths[child] = Math.Max(depths.GetValueOrDefault(child), next.Depth + 1);
                    if (--incoming[child] == 0)
                        pending.Enqueue((child, depths[child]));
                }
            }
            if (visited != incoming.Count)
                throw Error(incoming.First(pair => pair.Value > 0).Key, $"The {role} graph contains a cycle.");
        }

        private static (ImmutableArray<StepParameter> Parameters, StepParameter? Operator)? RelationshipParameters(StepEntity entity)
        {
            if (entity.Records.Length > 1)
                return entity.FindRecord("REPRESENTATION_RELATIONSHIP") is { } relationship ?
                    (relationship.Parameters, entity.FindRecord("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION")?.Parameters.ElementAtOrDefault(0)) : null;
            return entity.Name switch
            {
                "REPRESENTATION_RELATIONSHIP" or "SHAPE_REPRESENTATION_RELATIONSHIP" => (entity.Parameters, null),
                "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION" => (entity.Parameters, entity.Parameters.ElementAtOrDefault(4)),
                _ => null,
            };
        }

        private static ImmutableArray<StepParameter>? RepresentationParameters(StepEntity entity)
        {
            if (entity.Records.Length > 1)
                return (entity.FindRecord("REPRESENTATION") ?? entity.Records.FirstOrDefault(record =>
                    record.Name.EndsWith("REPRESENTATION", StringComparison.Ordinal) && record.Parameters.Length >= 3))?.Parameters;
            return entity.Name.EndsWith("REPRESENTATION", StringComparison.Ordinal) || entity.Name == "DRAUGHTING_MODEL" ?
                entity.Parameters : null;
        }

        private ulong FindProperty(StepEntity entity, int index)
        {
            var id = ReferenceAt(entity, index, "property definition");
            return _properties.TryGetValue(id, out var represented) ? represented :
                throw Error(entity.Id, $"Instance #{id} is outside the property definition table.");
        }

        private ulong ReadFrameReference(StepEntity entity, int index, string role) =>
            RequireFrame(ReferenceAt(entity, index, role)).Id;

        private StepEntity RequireFrame(ulong id)
        {
            var frame = Require(id);
            return frame.Name is "AXIS2_PLACEMENT_2D" or "AXIS2_PLACEMENT_3D" or
                "CARTESIAN_TRANSFORMATION_OPERATOR_3D" or "CARTESIAN_TRANSFORMATION_OPERATOR_3D_NON_UNIFORM" ?
                frame : throw Error(id, "Expected an axis placement or a three-dimensional Cartesian operator.");
        }

        private void ValidateFrame(ulong owner, ulong frame, string role, ulong? context)
        {
            var key = (context, frame);
            if (_validatedFrames.Contains(key))
                return;

            var lengthFactor = 1d;
            if (context is ulong contextId && !_placementLengthFactors.TryGetValue(contextId, out lengthFactor))
            {
                lengthFactor = StepFileUnitReader.ReadPlacementLengthFactor(exchange, contextId);
                _placementLengthFactors.Add(contextId, lengthFactor);
            }
            try
            {
                _placementReader.ValidateAssemblyPlacement(frame, lengthFactor);
            }
            catch (StepGeometryDataException error)
            {
                throw new StepGeometryDataException(owner, $"Invalid {role} #{frame}. {error.Message}");
            }
            _validatedFrames.Add(key);
        }

        private StepEntity Require(ulong id) => exchange.Entities.TryGetValue(id, out var entity) ?
            entity : throw Error(id, "The referenced entity is missing.");

        private static ulong ReferenceAt(StepEntity entity, int index, string role) => ReferenceAt(entity.Id, entity.Parameters, index, role);

        private static ulong ReferenceAt(ulong id, ImmutableArray<StepParameter> parameters, int index, string role) =>
            ReferenceId(id, parameters.ElementAtOrDefault(index), role);

        private static ulong ReferenceId(ulong id, StepParameter? parameter, string role) => parameter is Reference reference ?
            reference.Id : throw Error(id, $"Expected a reference for the {role}.");

        private static FormatException Error(ulong id, string message) => new($"STEP instance #{id}. {message}");

        private static bool IsBody(string name) => name is "MANIFOLD_SOLID_BREP" or "BREP_WITH_VOIDS" or
            "FACETED_BREP" or "SHELL_BASED_SURFACE_MODEL";
    }
}
