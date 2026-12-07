// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the portable screw_sweep entry point in solidcore-ops/src/sweep.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Creates a capped screw sweep of portable profile curves.</summary>
    /// <param name="profile">Closed planar section curves in model coordinates.</param>
    /// <param name="axisOrigin">A point on the screw axis.</param>
    /// <param name="axisDirection">The finite nonzero rotation axis.</param>
    /// <param name="pitch">The signed advance per turn.</param>
    /// <param name="turns">The positive number of turns.</param>
    /// <param name="radialOffsets">Optional (turn, offset) stations for radial movement before rotation.</param>
    /// <param name="tolerance">The permitted model-space deviation of the walls.</param>
    /// <returns>The portable manifold body.</returns>
    public static BrepRecord SweepScrew(ReadOnlySpan<CurveRecord> profile, Point3d axisOrigin, Vector3d axisDirection,
        double pitch, double turns, ReadOnlySpan<(double Turn, double Offset)> radialOffsets = default, double tolerance = 1e-5) =>
        BrepConverter.ToRecord(BrepPrimitives.CreateScrewSweep(ReadSweepSection(profile), axisOrigin, axisDirection,
            pitch, turns, radialOffsets, tolerance));

    /// <summary>Reads the screw wall definitions stored on the faces of a portable body.</summary>
    /// <param name="body">The portable body.</param>
    /// <returns>One entry per face, in record order. Faces without a screw definition return null.</returns>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentException">The body's record structure is invalid.</exception>
    public static ImmutableArray<ScrewSweepFaceDefinitionRecord?> GetScrewSweepDefinitions(BrepRecord body)
    {
        ArgumentNullException.ThrowIfNull(body);
        body.ValidateStructure();
        return [.. body.Faces.Select(face => face.ScrewSweep)];
    }

    /// <summary>Adopts screw wall definitions where a portable body's existing spline faces match them.</summary>
    /// <param name="body">The portable body holding the target spline forms.</param>
    /// <param name="definitions">Distinct spline face IDs and their proposed screw wall definitions.</param>
    /// <returns>The body with certified definitions attached. A nonmatching proposal leaves its face as supplied.</returns>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentException">A face index, spline face or record structure is invalid.</exception>
    public static BrepRecord AdoptScrewSweepDefinitions(BrepRecord body,
        ReadOnlySpan<(BrepFaceId Face, ScrewSweepFaceDefinitionRecord Definition)> definitions)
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
                throw new ArgumentException("Provide one screw wall definition for each distinct, existing face.", nameof(definitions));
            faces[face.Index] = faces[face.Index] with { ScrewSweep = definition };
        }
        var proposed = body with { Faces = faces.ToImmutable() };
        var kernel = BrepConverter.ToKernel(proposed);
        foreach (var (face, _) in definitions)
            if (kernel.GetFace(face).ScrewSweepDefinition is null)
                faces[face.Index] = body.Faces[face.Index];
        return body with { Faces = faces.MoveToImmutable() };
    }
}
