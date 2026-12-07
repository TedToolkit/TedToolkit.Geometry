// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts bare topology discovery and body input in SolidCore's solidcore-step/src/topology.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    /// <summary>Finds the unreferenced solid entities, shells, and faces in an exchange.</summary>
    /// <param name="exchange">The parsed Part 21 file.</param>
    /// <returns>The standalone body IDs, ordered by topology kind and then by instance ID.</returns>
    /// <remarks>Style, layer, and invisibility assignments do not consume their topology.</remarks>
    public static ImmutableArray<ulong> GetUnlistedBodyIds(StepExchange exchange)
    {
        ArgumentNullException.ThrowIfNull(exchange);
        var referenced = new HashSet<ulong>();
        foreach (var entity in exchange.Entities.Values)
            foreach (var record in entity.Records)
            {
                if (record.Name.EndsWith("STYLED_ITEM", StringComparison.Ordinal) ||
                    record.Name is "PRESENTATION_LAYER_ASSIGNMENT" or "INVISIBILITY")
                    continue;
                foreach (var parameter in record.Parameters)
                    AddReferences(parameter, 0);
            }

        var bodies = ImmutableArray.CreateBuilder<ulong>();
        for (var kind = 0; kind < 3; kind++)
            foreach (var entity in exchange.Entities.Values)
                if (BodyOrder(entity.Name) == kind && !referenced.Contains(entity.Id))
                    bodies.Add(entity.Id);
        return bodies.ToImmutable();

        void AddReferences(StepParameter parameter, int depth)
        {
            switch (parameter)
            {
                case StepParameter.Reference reference:
                    referenced.Add(reference.Id);
                    break;
                case StepParameter.List list when depth < 64:
                    foreach (var child in list.Items)
                        AddReferences(child, depth + 1);
                    break;
                case StepParameter.Typed typed when depth < 64:
                    foreach (var child in typed.Arguments)
                        AddReferences(child, depth + 1);
                    break;
            }
        }
    }

    /// <summary>Reads a solid, surface model, standalone shell, or standalone face in the reader's units.</summary>
    /// <param name="id">The topology instance ID.</param>
    /// <returns>The local B-rep bodies. A mixed surface model can return several bodies.</returns>
    /// <exception cref="StepGeometryException">A topology reference or boundary is invalid.</exception>
    /// <exception cref="NotSupportedException">The topology or its geometry has no supported body representation.</exception>
    public ImmutableArray<BrepRecord> ReadBody(ulong id)
    {
        var entity = RequireEntity(id);
        return BodyOrder(entity.Name) switch
        {
            0 when entity.Name == "SHELL_BASED_SURFACE_MODEL" => ReadSurfaceModel(id),
            0 => [ReadSolid(id)],
            1 => [ReadShell(id)],
            2 => [AssembleShells(id, [new(id, IsClosed: false, IsReversed: false, [id])], solid: false)],
            _ => throw new NotSupportedException($"STEP instance #{id} is not body topology."),
        };
    }

    private static int BodyOrder(string name) => name switch
    {
        "MANIFOLD_SOLID_BREP" or "BREP_WITH_VOIDS" or "FACETED_BREP" or "SHELL_BASED_SURFACE_MODEL" => 0,
        "CLOSED_SHELL" or "OPEN_SHELL" or "ORIENTED_CLOSED_SHELL" or "ORIENTED_OPEN_SHELL" => 1,
        "ADVANCED_FACE" or "FACE_SURFACE" or "FACE" or "ORIENTED_FACE" => 2,
        _ => -1,
    };
}
