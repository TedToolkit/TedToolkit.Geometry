// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the exact-round branch of solidcore-ops/src/blend_definition.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Reads the exact-round definitions stored alongside spline or revolution forms.</summary>
    /// <param name="body">The portable body containing the face table.</param>
    /// <returns>One entry per face in record order. Faces described by a direct analytic label have null entries.</returns>
    public static ImmutableArray<ExactRoundSurfaceRecord?> GetExactRoundDefinitions(BrepRecord body)
    {
        ArgumentNullException.ThrowIfNull(body);
        body.ValidateStructure();
        return [.. body.Faces.Select(face => face.SurfaceLabel as ExactRoundSurfaceRecord is
            { NetKind: ExactRoundNetKindRecord.Revolution or ExactRoundNetKindRecord.BSpline } round ? round : null)];
    }

    /// <summary>Checks and attaches exact-round definitions to selected spline faces of a portable body.</summary>
    /// <param name="body">The portable body holding the target spline forms.</param>
    /// <param name="definitions">Distinct face IDs paired with their exact-round definitions.</param>
    /// <returns>A new body record with the certified definitions attached when all checks succeed.</returns>
    /// <exception cref="ArgumentException">An index or surface is invalid, or the form disagrees with the definition.</exception>
    /// <exception cref="NotSupportedException">A supplied exact class has no supported certification path.</exception>
    /// <seealso cref="ExactRoundBuilder.CertifyExactRoundForm"/>
    public static BrepRecord AdoptExactRoundDefinitions(BrepRecord body,
        ReadOnlySpan<(BrepFaceId Face, ExactRoundSurfaceRecord Definition)> definitions)
    {
        ArgumentNullException.ThrowIfNull(body);
        body.ValidateStructure();
        if (definitions.IsEmpty)
            return body;

        var faces = body.Faces.ToBuilder();
        var seen = new HashSet<BrepFaceId>();
        foreach (var (id, definition) in definitions)
        {
            if ((uint)id.Index >= (uint)faces.Count || !seen.Add(id) || definition is null ||
                faces[id.Index] is not { Surface: not null, ProceduralBlend: null })
                throw new ArgumentException("Provide one exact definition for each distinct spline face.", nameof(definitions));
            faces[id.Index] = faces[id.Index] with { SurfaceLabel = definition };
        }

        var candidate = body with { Faces = faces.MoveToImmutable() };
        var kernel = BrepConverter.ToKernel(candidate);
        foreach (var (id, _) in definitions)
        {
            var face = kernel.GetFace(id);
            if (!ExactRoundBuilder.CertifyExactRoundForm((ExactRoundFaceLabel)face.SurfaceLabel!, face.NurbsForm))
                throw new ArgumentException($"The exact definition does not certify the form of face {id.Index}.", nameof(definitions));
        }
        return candidate;
    }
}
