// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the STEP body index in SolidCore's solidcore-step/src/topology.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private sealed class StepImportIndex
    {
        private readonly Dictionary<ulong, ulong> _contexts = [];
        private readonly Dictionary<ulong, (string? Name, string PartNumber, string Revision)> _products = [];

        internal StepImportIndex(StepExchange exchange)
        {
            var representations = new Dictionary<ulong, ulong>();
            var propertyByShape = new Dictionary<ulong, ulong>();
            var relationships = new Dictionary<ulong, List<ulong>>();
            var metadata = new StepProductMetadataReader(exchange);
            foreach (var entity in exchange.Entities.Values)
            {
                var parameters = RepresentationParameters(entity);
                if (parameters.HasValue && parameters.Value.ElementAtOrDefault(1) is List members)
                    foreach (var member in members.Items.OfType<Reference>())
                    {
                        representations.TryAdd(member.Id, entity.Id);
                        if (parameters.Value.ElementAtOrDefault(2) is Reference context)
                            _contexts.TryAdd(member.Id, context.Id);
                    }

                if (entity.Name == "SHAPE_DEFINITION_REPRESENTATION" &&
                    GetReference(entity, 0) is { } property && GetReference(entity, 1) is { } shape)
                    propertyByShape.TryAdd(shape, property);
                if (entity.Records.Length == 1 && entity.Name is "SHAPE_REPRESENTATION_RELATIONSHIP" or "REPRESENTATION_RELATIONSHIP" &&
                    GetReference(entity, 2) is { } first && GetReference(entity, 3) is { } second)
                {
                    AddRelationship(first, second);
                    AddRelationship(second, first);
                }
            }

            foreach (var (item, representation) in representations)
            {
                if (!exchange.Entities.TryGetValue(item, out var entity) || BodyOrder(entity.Name) != 0)
                    continue;
                ulong? property = propertyByShape.TryGetValue(representation, out var direct) ? direct : null;
                if (property is null && relationships.TryGetValue(representation, out var related))
                    foreach (var adjacent in related)
                        if (propertyByShape.TryGetValue(adjacent, out var linked))
                        {
                            property = linked;
                            break;
                        }
                if (property is { } id && ReadProduct(id) is { } product)
                    _products.Add(item, product);
            }
            return;

            void AddRelationship(ulong id, ulong adjacent)
            {
                if (!relationships.TryGetValue(id, out var links))
                    relationships.Add(id, links = []);
                links.Add(adjacent);
            }

            (string? Name, string PartNumber, string Revision)? ReadProduct(ulong property)
            {
                if (!exchange.Entities.TryGetValue(property, out var definitionShape) ||
                    GetReference(definitionShape, 2) is not { } definitionId ||
                    !exchange.Entities.TryGetValue(definitionId, out var definition) ||
                    GetReference(definition, 2) is not { } formationId ||
                    !exchange.Entities.TryGetValue(formationId, out var formation) ||
                    GetReference(formation, 2) is not { } productId ||
                    !exchange.Entities.TryGetValue(productId, out var product) || product.Name != "PRODUCT")
                    return null;
                var name = ((product.Parameters.ElementAtOrDefault(1) ?? product.Parameters.ElementAtOrDefault(0)) as Text)?.Value;
                var (partNumber, revision) = metadata.Read(definitionId);
                return (name, partNumber, revision);
            }
        }

        internal void Inherit(StepImportItem item)
        {
            if (item.SourceId == item.EntityId)
                return;
            if (_contexts.TryGetValue(item.SourceId, out var context))
                _contexts[item.EntityId] = context;
            if (_products.TryGetValue(item.SourceId, out var product))
                _products[item.EntityId] = product;
        }

        internal ulong? GetContext(ulong id) => _contexts.TryGetValue(id, out var context) ? context : null;
        internal (string? Name, string PartNumber, string Revision)? GetProduct(ulong id) =>
            _products.TryGetValue(id, out var product) ? product : null;

        private static ulong? GetReference(StepEntity entity, int index) =>
            (entity.Parameters.ElementAtOrDefault(index) as Reference)?.Id;

        private static ImmutableArray<StepParameter>? RepresentationParameters(StepEntity entity)
        {
            if (entity.Records.Length > 1)
                return (entity.FindRecord("REPRESENTATION") ?? entity.Records.FirstOrDefault(record =>
                    record.Name.EndsWith("REPRESENTATION", StringComparison.Ordinal) && record.Parameters.Length >= 3))?.Parameters;
            return entity.Name.EndsWith("REPRESENTATION", StringComparison.Ordinal) ? entity.Parameters : null;
        }
    }
}
