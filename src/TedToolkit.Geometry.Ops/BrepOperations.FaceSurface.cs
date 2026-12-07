// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/face_surface.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Reads a face's support for evaluation in its modeled UV chart.</summary>
    /// <param name="record">The portable body, including the selected face and its definition.</param>
    /// <param name="face">The face index in the record.</param>
    /// <returns>The support and the modeled rectangle.</returns>
    public static BrepFaceSurface3d GetFaceSurface(BrepRecord record, BrepFaceId face) =>
        BrepConverter.ToKernel(record).GetFaceSurface(face);

    /// <summary>Reads a face's support for evaluation in its modeled UV chart.</summary>
    /// <param name="body">The snapshot containing the selected face.</param>
    /// <param name="face">The face index in the snapshot.</param>
    /// <returns>The support and the modeled rectangle.</returns>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face index is invalid.</exception>
    public static BrepFaceSurface3d GetFaceSurface(this Brep body, BrepFaceId face)
    {
        ArgumentNullException.ThrowIfNull(body);
        if ((uint)face.Index >= body.Faces.Length)
            throw new ArgumentOutOfRangeException(nameof(face));
        return new(body.GetFace(face));
    }

    /// <summary>Measures distances to the perpendicular feet on a record face's untrimmed support.</summary>
    /// <param name="record">The portable body containing the selected face.</param>
    /// <param name="face">The face ID in record order.</param>
    /// <param name="points">The finite query positions in model coordinates.</param>
    /// <returns>One distance per query position, or null where the support has no accepted foot.</returns>
    /// <inheritdoc cref="Brep.GetFaceSurfaceFeet" path="/exception"/>
    public static double?[] GetFaceSurfaceGaps(BrepRecord record, BrepFaceId face, ReadOnlySpan<Coordinate3> points)
    {
        var body = BrepConverter.ToKernel(record);
        var positions = new Point3d[points.Length];
        for (var i = 0; i < points.Length; i++)
            positions[i] = new(points[i].X, points[i].Y, points[i].Z);
        return Array.ConvertAll(body.GetFaceSurfaceFeet(face, positions), static foot => foot?.Distance);
    }

    /// <summary>Finds the isolated meetings of a whole line with one trimmed record face.</summary>
    /// <param name="record">The portable body containing the selected face.</param>
    /// <inheritdoc cref="Brep.GetFaceLineHits" path="/param[not(@name='record')]|/returns|/exception"/>
    public static BrepFaceLineHit[] GetFaceLineHits(BrepRecord record, BrepFaceId face, Point3d through, Vector3d direction) =>
        BrepConverter.ToKernel(record).GetFaceLineHits(face, through, direction);

    /// <summary>Searches one trimmed record face for certified transverse line crossings.</summary>
    /// <param name="record">The portable body containing the selected face.</param>
    /// <inheritdoc cref="Brep.SearchCertifiedFaceLineIntersections" path="/param[not(@name='record')]|/returns|/exception"/>
    public static SplineLineSearchResult SearchCertifiedFaceLineIntersections(BrepRecord record, BrepFaceId face, Line3d line,
        ParameterInterval lineRange, int boxBudget = 4096, CancellationToken cancellationToken = default) =>
        BrepConverter.ToKernel(record).SearchCertifiedFaceLineIntersections(face, line, lineRange, boxBudget, cancellationToken);

    /// <summary>Finds the nearest meeting of a whole line and a trimmed record face.</summary>
    /// <param name="record">The portable body containing the selected face.</param>
    /// <inheritdoc cref="Brep.FindNearestFaceLineHit" path="/param[not(@name='record')]|/returns|/exception"/>
    public static BrepFaceLineHit? FindNearestFaceLineHit(BrepRecord record, BrepFaceId face, Point3d through,
        Vector3d direction, double tieTolerance = 0) =>
        BrepConverter.ToKernel(record).FindNearestFaceLineHit(face, through, direction, tieTolerance);
}
