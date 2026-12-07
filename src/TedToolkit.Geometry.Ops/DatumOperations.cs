// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the surface and vertex queries in solidcore-ops/src/datum.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

/// <summary>Reads datum geometry from portable curves, surfaces, and body entities.</summary>
public static partial class DatumOperations
{
    /// <summary>Gets a face's analytic support, including a torus from a certified circular round.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The face index is outside the record.</exception>
    /// <exception cref="DatumConstructionException">The face does not supply an analytic label.</exception>
    public static AnalyticSurfaceDefinition GetFaceAnalytic(BrepRecord record, BrepFaceId face) =>
        ReadFaceAnalytic(record, face) ?? throw new DatumConstructionException(DatumFailure.NotAnalytic,
            "The selected face does not supply an analytic support.", face);

    /// <summary>Gets the axis of a cylindrical, conical, or toroidal face label.</summary>
    /// <exception cref="DatumConstructionException">The selected face does not supply an axis.</exception>
    public static Line3d GetFaceAxis(BrepRecord record, BrepFaceId face) =>
        ReadFaceDatum(record, face, DatumSurfaceQueries.GetAxis, DatumFailure.NoAxis, "The selected face does not supply an axis.");

    /// <summary>Gets the center of a spherical or toroidal face label.</summary>
    /// <exception cref="DatumConstructionException">The selected face does not supply a center.</exception>
    public static Point3d GetFaceCenter(BrepRecord record, BrepFaceId face) =>
        ReadFaceDatum(record, face, DatumSurfaceQueries.GetCenter, DatumFailure.NoCenter, "The selected face does not supply a center.");

    /// <summary>Gets the foot on the face's support and its natural normal.</summary>
    /// <remarks>Analytic labels use their untrimmed support. Other supports are projected locally from the middle of their modeled rectangle.</remarks>
    /// <exception cref="DatumConstructionException">The normal is ambiguous or the local projection does not converge.</exception>
    public static SurfaceDatum GetFaceFootAndNormal(BrepRecord record, BrepFaceId face, Point3d point, DatumTolerances? tolerances = null)
    {
        if (!point.IsFinite)
            throw new ArgumentException("The query point must be finite.", nameof(point));
        if (ReadFaceAnalytic(record, face) is { } definition)
        {
            try
            {
                return DatumSurfaceQueries.GetFootAndNormal(definition, point, tolerances);
            }
            catch (DatumConstructionException error)
            {
                throw AtFace(error, face);
            }
        }

        var support = BrepOperations.GetFaceSurface(record, face);
        var center = new Point2d(support.Domain.U.Midpoint, support.Domain.V.Midpoint);
        if (!support.TryGetClosestPoint(point, center, out var foot))
            throw new DatumConstructionException(DatumFailure.ProjectionDidNotConverge, "The face projection did not converge.", face);
        if (!support.TryGetNormal(foot.Parameters, out var normal))
            throw new DatumConstructionException(DatumFailure.NoDirection, "The projected point has no unique face normal.", face);
        return new(foot.Position, normal);
    }

    /// <summary>Constructs the plane through the foot with the support's natural normal.</summary>
    public static Frame3d GetTangentPlane(BrepRecord record, BrepFaceId face, Point3d point, DatumTolerances? tolerances = null)
    {
        var datum = GetFaceFootAndNormal(record, face, point, tolerances);
        return DatumConstruction.PlaneFromNormal(datum.Point, datum.Normal);
    }

    /// <summary>Constructs the line through the foot along the support's natural normal.</summary>
    public static Line3d GetNormalLine(BrepRecord record, BrepFaceId face, Point3d point, DatumTolerances? tolerances = null)
    {
        var datum = GetFaceFootAndNormal(record, face, point, tolerances);
        return DatumConstruction.CreateLine(datum.Point, datum.Normal);
    }

    /// <summary>Gets the nearest vertex and its point. Equal distances choose the lowest record index.</summary>
    /// <exception cref="DatumConstructionException">The record contains no vertex.</exception>
    public static (BrepVertexId Vertex, Point3d Point) GetNearestVertex(BrepRecord record, Point3d target)
    {
        ArgumentNullException.ThrowIfNull(record);
        if (!target.IsFinite)
            throw new ArgumentException("The query point must be finite.", nameof(target));
        if (record.Vertices.IsDefaultOrEmpty)
            throw new DatumConstructionException(DatumFailure.NoVertex, "The body does not supply a vertex.");
        var points = record.Vertices.Select(vertex => Read(vertex.Point)).ToArray();
        var (index, _) = DatumConstruction.NearestPoint(points, target);
        return (new(index), points[index]);
    }

    private static T ReadFaceDatum<T>(BrepRecord record, BrepFaceId face, Func<AnalyticSurfaceDefinition, T> query,
        DatumFailure missing, string message)
    {
        var surface = ReadFaceAnalytic(record, face) ?? throw new DatumConstructionException(missing, message, face);
        try
        {
            return query(surface);
        }
        catch (DatumConstructionException error)
        {
            throw AtFace(error, face);
        }
    }

    private static AnalyticSurfaceDefinition? ReadFaceAnalytic(BrepRecord record, BrepFaceId face)
    {
        ArgumentNullException.ThrowIfNull(record);
        if ((uint)face.Index >= record.Faces.Length)
            throw new ArgumentOutOfRangeException(nameof(face));
        var item = record.Faces[face.Index];
        var label = item.SurfaceLabel ?? item.Plane;
        if (label is null)
            return null;
        if (label is ExactRoundSurfaceRecord round)
        {
            if (item.Surface is null || !ExactRoundBuilder.CertifyExactRoundForm(BrepConverter.ReadExactRound(round),
                SurfaceConverter.ReadSpline(item.Surface), out var torus))
                throw new ArgumentException("The exact round does not certify the selected face's spline form.", nameof(record));
            return torus;
        }
        try
        {
            return SurfaceConverter.ToAnalyticDatum(label);
        }
        catch (DatumConstructionException error) when (error.Reason == DatumFailure.NotAnalytic)
        {
            return null;
        }
        catch (DatumConstructionException error)
        {
            throw AtFace(error, face);
        }
    }

    private static DatumConstructionException AtFace(DatumConstructionException error, BrepFaceId face) =>
        new(error.Reason, error.Message, face, error);
}
