// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts replacement_contacts in SolidCore's solidcore-ops/src/form_surface_replace.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

/// <summary>Checks portable support data for planar-face replacement.</summary>
public static class FormSurfaceReplacementOperations
{
    /// <summary>Finds the base walls contacted by a skin that qualifies for planar-face replacement.</summary>
    /// <param name="opening">The selected base face's zero-based index.</param>
    /// <param name="selected">The oriented opening frame. Its X and Y axes define the outward unit normal.</param>
    /// <param name="cutPlanes">The convex base's outward wall frames in face order for subtraction, or null for addition.</param>
    /// <param name="size">The base size used to scale the separation threshold.</param>
    /// <param name="tolerance">The finite model tolerance from 1e-9 to 0.1, inclusive.</param>
    /// <param name="baseFaces">The portable base support records in canonical order.</param>
    /// <param name="skinFaces">The matched skin support records in canonical order.</param>
    /// <param name="contacts">Wall indices mapped to skin face indices. An empty result qualifies for direct sewing.</param>
    /// <returns>Whether the supplied support proves separation or admissible wall contact.</returns>
    /// <remarks>Conversion is deferred until qualification needs each face.</remarks>
    public static bool TryGetContacts(int opening, FrameRecord selected, IReadOnlyList<FrameRecord>? cutPlanes,
        double size, double tolerance, IEnumerable<FormSurfaceReplacementFaceRecord> baseFaces,
        IEnumerable<FormSurfaceReplacementFaceRecord> skinFaces, out ImmutableSortedDictionary<int, ImmutableArray<int>> contacts)
    {
        ArgumentNullException.ThrowIfNull(baseFaces);
        ArgumentNullException.ThrowIfNull(skinFaces);
        var walls = cutPlanes?.Select(ReadPlane).ToArray();
        return FormSurfaceReplacement3d.TryGetContacts(opening, ReadPlane(selected), walls, size, tolerance,
            baseFaces.Select(ReadFace), skinFaces.Select(ReadFace), out contacts);
    }

    private static Plane3d ReadPlane(FrameRecord plane) =>
        new(Read(plane.Origin), ReadVector(plane.XAxis).Cross(ReadVector(plane.YAxis)));

    private static FaceReplacementSupport3d ReadFace(FormSurfaceReplacementFaceRecord face) =>
        new(SurfaceConverter.ToKernel(face.Surface), face.Boundary.IsDefaultOrEmpty ? Array.Empty<HomogeneousPoint3d>() : Read(face.Boundary),
            face.HasLinearLoop, face.EdgeCount, face.Closed);
}
