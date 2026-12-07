// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the procedural branch of solidcore-ops/src/blend_definition.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Reads the procedural blend definitions stored on the faces of a portable body.</summary>
    /// <param name="body">The portable body containing the face table.</param>
    /// <returns>One entry per face in record order, with null for faces without a procedural definition.</returns>
    /// <remarks>This checks the record structure. Use <see cref="AdoptProceduralBlendDefinitions"/> to certify
    /// definitions against a body's spline forms.</remarks>
    public static ImmutableArray<ProceduralBlendFaceRecord?> GetProceduralBlendDefinitions(BrepRecord body)
    {
        ArgumentNullException.ThrowIfNull(body);
        body.ValidateStructure();
        return [.. body.Faces.Select(face => face.ProceduralBlend)];
    }

    /// <summary>Certifies and attaches procedural blend definitions to selected faces of a portable body.</summary>
    /// <param name="body">The body holding the target spline forms.</param>
    /// <param name="definitions">Distinct face IDs in record order paired with their definitions and chart maps.</param>
    /// <returns>The portable body with the definitions attached. The result is returned only if every definition is certified.</returns>
    /// <exception cref="ArgumentException">A face index, spline form, or definition is invalid, or certification fails.</exception>
    public static BrepRecord AdoptProceduralBlendDefinitions(BrepRecord body,
        ReadOnlySpan<(BrepFaceId Face, ProceduralBlendFaceRecord Definition)> definitions) =>
        AdoptFaceDefinitions(body, definitions, static (face, definition) => face with { ProceduralBlend = definition });

    /// <summary>Reads the weld section definitions stored on a portable body's faces.</summary>
    /// <param name="body">The portable body containing the face table.</param>
    /// <returns>One entry per face in record order, with null for faces without a weld section definition.</returns>
    public static ImmutableArray<WeldBeadSectionDefinitionRecord?> GetWeldSectionDefinitions(BrepRecord body)
    {
        ArgumentNullException.ThrowIfNull(body);
        body.ValidateStructure();
        return [.. body.Faces.Select(face => face.SurfaceLabel as WeldBeadSectionDefinitionRecord)];
    }

    /// <summary>Certifies and attaches weld section definitions to selected spline faces.</summary>
    /// <param name="body">The portable body holding the target spline forms.</param>
    /// <param name="definitions">Distinct face IDs paired with the definitions to apply.</param>
    /// <returns>The updated portable body after every supplied definition is certified.</returns>
    /// <exception cref="ArgumentException">A face index, spline form or definition is invalid, or certification fails.</exception>
    public static BrepRecord AdoptWeldSectionDefinitions(BrepRecord body,
        ReadOnlySpan<(BrepFaceId Face, WeldBeadSectionDefinitionRecord Definition)> definitions) =>
        AdoptFaceDefinitions(body, definitions, static (face, definition) => face with { SurfaceLabel = definition });

    private static BrepRecord AdoptFaceDefinitions<T>(BrepRecord body,
        ReadOnlySpan<(BrepFaceId Face, T Definition)> definitions, Func<FaceRecord, T, FaceRecord> attach) where T : class
    {
        ArgumentNullException.ThrowIfNull(body);
        body.ValidateStructure();
        if (definitions.IsEmpty)
            return body;

        var faces = body.Faces.ToBuilder();
        var seen = new HashSet<BrepFaceId>();
        foreach (var (face, definition) in definitions)
        {
            if ((uint)face.Index >= (uint)faces.Count || !seen.Add(face) || definition is null)
                throw new ArgumentException("Provide one definition for each distinct, existing face index.", nameof(definitions));
            faces[face.Index] = attach(faces[face.Index], definition);
        }

        var candidate = body with { Faces = faces.MoveToImmutable() };
        _ = BrepConverter.ToKernel(candidate);
        return candidate;
    }
}
