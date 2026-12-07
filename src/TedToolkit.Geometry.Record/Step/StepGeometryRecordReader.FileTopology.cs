// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology discovery in step-export/src/map.rs and solidcore-record/src/step/model.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record.Step;

public sealed partial class StepGeometryRecordReader
{
    /// <summary>Reads the local topology of the file's bodies and standalone faces.</summary>
    /// <remarks>Geometry references remain in file ID space. Each unreadable topology root has its own failure.</remarks>
    public StepTopologyFile ReadFileTopology() => ReadFileTopology(out _);

    internal StepTopologyFile ReadFileTopology(out bool usedFaceFallback)
    {
        var contexts = ImmutableSortedDictionary.CreateBuilder<ulong, ulong>();
        var contextUnits = new Dictionary<ulong, StepFileUnits>();
        var bodyUnits = ImmutableSortedDictionary.CreateBuilder<ulong, StepFileUnits>();
        var bodies = ImmutableArray.CreateBuilder<StepTopologyBody>();
        var roots = new List<StepEntity>();
        var failures = ImmutableArray.CreateBuilder<StepTopologyFailure>();
        var unitDiagnostics = ImmutableArray.CreateBuilder<StepFileDiagnostic>();
        var declaredUnits = new HashSet<StepFileUnits>();
        var assemblyInstances = 0;
        foreach (var entity in _exchange.Entities.Values)
        {
            ImmutableArray<StepParameter>? representation = entity.Records.Length > 1
                ? entity.FindRecord("REPRESENTATION")?.Parameters
                : entity.Name.EndsWith("REPRESENTATION", StringComparison.Ordinal) ? entity.Parameters : null;
            if (representation is { } parameters && parameters.ElementAtOrDefault(1) is StepParameter.List items &&
                parameters.ElementAtOrDefault(2) is StepParameter.Reference context)
            {
                foreach (var item in items.Items.OfType<StepParameter.Reference>())
                    contexts.TryAdd(item.Id, context.Id);
            }
            if (entity.FindRecord("MAPPED_ITEM") is not null ||
                (entity.Records.Length == 1 && entity.Name == "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION"))
                assemblyInstances++;
            if (entity.Records.Length == 1 && TryGetTopologyBodyKind(entity.Name, out _))
                roots.Add(entity);
            if (entity.FindRecord("GLOBAL_UNIT_ASSIGNED_CONTEXT") is not null)
            {
                try
                {
                    declaredUnits.Add(UnitsForContext(entity.Id));
                }
                catch (StepGeometryDataException)
                {
                    // A malformed declaration cannot supply fallback units.
                }
            }
        }
        var fallback = declaredUnits.Count == 1 ? declaredUnits.Single() : new StepFileUnits();
        if (declaredUnits.Count == 0)
            unitDiagnostics.Add(new(null, "No usable unit context. Using millimeters and radians for unassigned bodies."));
        else if (declaredUnits.Count > 1)
            unitDiagnostics.Add(new(null, FormattableString.Invariant(
                $"{declaredUnits.Count} distinct unit contexts. Using millimeters and radians for unassigned bodies.")));
        foreach (var root in roots)
            AddBody(root, reportFailure: true);

        var shellFaces = new HashSet<ulong>();
        var wrapperTargets = new HashSet<ulong>();
        var looseCandidates = new List<StepEntity>();
        foreach (var entity in _exchange.Entities.Values)
        {
            if (entity.Records.Length != 1)
                continue;
            if (entity.Name is "OPEN_SHELL" or "CLOSED_SHELL")
            {
                if (entity.Parameters.ElementAtOrDefault(1) is not StepParameter.List faces)
                    continue;
                foreach (var reference in faces.Items.OfType<StepParameter.Reference>())
                {
                    shellFaces.Add(reference.Id);
                    if (FindUnwrappedFace(reference.Id) is { } basis)
                        shellFaces.Add(basis);
                }
            }
            else if (entity.Name == "ORIENTED_FACE")
            {
                looseCandidates.Add(entity);
                if (entity.Parameters.ElementAtOrDefault(2) is StepParameter.Reference target)
                    wrapperTargets.Add(target.Id);
            }
            else if (IsTopologyFace(entity.Name))
                looseCandidates.Add(entity);
        }
        foreach (var candidate in looseCandidates)
        {
            if (shellFaces.Contains(candidate.Id) || wrapperTargets.Contains(candidate.Id))
                continue;
            if (candidate.Name == "ORIENTED_FACE" && FindUnwrappedFace(candidate.Id) is { } basis && shellFaces.Contains(basis))
                continue;
            AddBody(candidate, reportFailure: true);
        }
        usedFaceFallback = bodies.Count == 0;
        if (usedFaceFallback)
            foreach (var candidate in FileFallbackFaces())
                AddBody(candidate, reportFailure: false);

        ImmutableArray<StepTopologyBody> ordered = [.. bodies.OrderBy(static body => body.Id)];
        return new(_exchange.Header, ordered, failures.ToImmutable(), contexts.ToImmutable(),
            [.. _exchange.FindDanglingReferences().Distinct()], assemblyInstances)
        {
            FallbackUnits = fallback,
            BodyUnits = bodyUnits.ToImmutable(),
            UnitDiagnostics = unitDiagnostics.ToImmutable(),
            ParameterCurves = IndexFileParameterCurves(ordered.Select(body => (body, bodyUnits[body.Id]))),
        };

        StepFileUnits UnitsForContext(ulong id)
        {
            if (!contextUnits.TryGetValue(id, out var units))
                contextUnits.Add(id, units = StepFileUnitReader.Read(_exchange, id));
            return units;
        }

        void AddBody(StepEntity entity, bool reportFailure)
        {
            try
            {
                var units = fallback;
                if (contexts.TryGetValue(entity.Id, out var contextId))
                    units = UnitsForContext(contextId);
                else if (reportFailure)
                    unitDiagnostics.Add(new(entity.Id, "No representation context. Using the file fallback units."));
                bodies.Add(ReadTopologyBody(entity.Id));
                bodyUnits.Add(entity.Id, units);
            }
            catch (Exception error) when (error is StepGeometryDataException or NotSupportedException)
            {
                if (reportFailure)
                    failures.Add(new(entity.Id, entity.Name, error.Message));
            }
        }
    }

    internal IEnumerable<StepEntity> FileFallbackFaces() =>
        _exchange.Entities.Values.Where(static entity => entity.Records.Length == 1 && IsTopologyFace(entity.Name));

    private ulong? FindUnwrappedFace(ulong id)
    {
        for (var depth = 0; depth <= TopologyReferenceDepth; depth++)
        {
            if (!_exchange.Entities.TryGetValue(id, out var entity))
                return null;
            if (entity.Name != "ORIENTED_FACE" || entity.Records.Length != 1)
                return id;
            if (entity.Parameters.ElementAtOrDefault(2) is not StepParameter.Reference inner)
                return null;
            id = inner.Id;
        }
        return null;
    }
}
