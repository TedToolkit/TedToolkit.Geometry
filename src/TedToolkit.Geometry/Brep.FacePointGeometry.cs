// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts point_side and principal_curvatures in SolidCore's query/continuity.rs.

namespace TedToolkit.Geometry;

/// <summary>The side of a face determined by projection onto its support.</summary>
public enum BrepFaceSide
{
    /// <summary>The signed normal separation is within the supplied tolerance.</summary>
    On,
    /// <summary>The point lies in the direction of the primary face normal.</summary>
    Front,
    /// <summary>The point lies opposite the primary face normal.</summary>
    Back,
}

/// <summary>Convex-positive principal curvatures and the corresponding frame at a face support point.</summary>
/// <param name="Point">The closest point on the untrimmed face support.</param>
/// <param name="SurfaceParameters">The parameters on the original support chart.</param>
/// <param name="Normal">The unit normal in the primary face use's sense.</param>
/// <param name="MaximumPrincipalCurvature">The larger principal curvature in inverse model units.</param>
/// <param name="MinimumPrincipalCurvature">The smaller principal curvature in inverse model units.</param>
/// <param name="GaussianCurvature">The product of the principal curvatures.</param>
/// <param name="MeanCurvature">The mean of the principal curvatures.</param>
/// <param name="MaximumPrincipalDirection">A unit tangent along the larger principal curvature.</param>
/// <param name="MinimumPrincipalDirection">A unit tangent along the smaller principal curvature.</param>
/// <remarks>Principal directions describe axes. Equal curvatures admit any orthonormal tangent basis.</remarks>
public readonly record struct BrepFacePrincipalCurvatures(
    Point3d Point, Point2d SurfaceParameters, Vector3d Normal,
    double MaximumPrincipalCurvature, double MinimumPrincipalCurvature, double GaussianCurvature, double MeanCurvature,
    Vector3d MaximumPrincipalDirection, Vector3d MinimumPrincipalDirection);

public sealed partial class Brep
{
    /// <summary>Classifies a point by its signed normal separation from the closest point on the face support.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="point">The finite point to project.</param>
    /// <param name="tolerance">The finite nonnegative tolerance in model units. Equality counts as on the support.</param>
    /// <returns>The face side, or null when projection or normal evaluation fails.</returns>
    /// <remarks>The search uses the full natural rectangle of the support, including portions outside the face trims.</remarks>
    public BrepFaceSide? GetFaceSide(BrepFaceId face, Point3d point, double tolerance)
    {
        if (!point.IsFinite)
            throw new ArgumentException("The query point must be finite.", nameof(point));
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        if (!TryProjectFaceSupport(RequireFaceForQuery(face), point, out var drop, out var normal))
            return null;
        var offset = point.OffsetFrom(drop.Point).Dot(normal);
        if (!double.IsFinite(offset))
            return null;
        return offset > tolerance ? BrepFaceSide.Front : offset < -tolerance ? BrepFaceSide.Back : BrepFaceSide.On;
    }

    /// <summary>Finds the convex-positive principal curvatures where a point projects onto a face support.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="point">The finite point to project.</param>
    /// <returns>The projected frame and curvatures, or null when the projection or regular curvature is unavailable.</returns>
    /// <remarks>
    /// The projection uses the natural support domain regardless of the face trims. Curvatures are
    /// positive where the surface bends away from the primary face normal. A pole has no regular principal frame.
    /// </remarks>
    public BrepFacePrincipalCurvatures? GetFacePrincipalCurvatures(BrepFaceId face, Point3d point)
    {
        if (!point.IsFinite)
            throw new ArgumentException("The query point must be finite.", nameof(point));
        var entity = RequireFaceForQuery(face);
        if (!TryProjectFaceSupport(entity, point, out var drop, out var orientedNormal))
            return null;

        var uv = drop.Parameters;
        SurfaceCurvature3d curvature;
        if (entity.Plane is { } plane)
        {
            if (!SurfaceDifferentials.EvaluateJet(plane, uv).TryGetCurvature(out curvature))
                return null;
        }
        else
        {
            var surface = entity.NurbsForm;
            if (surface.ClassifySingularity(uv.X, uv.Y) != SurfaceSingularDirections.None ||
                !surface.TryEvaluateCurvature(uv.X, uv.Y, out curvature))
                return null;
        }

        return entity.FirstSideIsReversed
            ? new(drop.Point, uv, orientedNormal, curvature.MaximumPrincipalCurvature, curvature.MinimumPrincipalCurvature,
                curvature.GaussianCurvature, curvature.MeanCurvature, curvature.MaximumPrincipalDirection, curvature.MinimumPrincipalDirection)
            : new(drop.Point, uv, orientedNormal, -curvature.MinimumPrincipalCurvature, -curvature.MaximumPrincipalCurvature,
                curvature.GaussianCurvature, -curvature.MeanCurvature, curvature.MinimumPrincipalDirection, curvature.MaximumPrincipalDirection);
    }

    private static bool TryProjectFaceSupport(BrepFace face, Point3d point, out SurfacePointDrop drop, out Vector3d normal) =>
        TryProjectFaceSupport(face, point, face.FirstSideIsReversed, null, out drop, out normal);

    internal static bool TryProjectFaceSupport(BrepFace face, Point3d point, bool reversed, Point2d? preferredParameters,
        out SurfacePointDrop drop, out Vector3d normal, Bounds2d? domain = null)
    {
        normal = default;
        var surface = face.NurbsForm;
        var bounds = domain ?? surface.ActiveSurfaceBounds;
        // Keep exactly affine spline supports on the same projection path as authored planes.
        var plane = face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(surface, relativeTolerance: 0);
        if (plane is not null)
        {
            if (!plane.TryDropPoint(point, out drop, bounds))
                return false;
            normal = plane.Normal;
        }
        else
        {
            if (!TryDropOnSpline(surface, bounds, point, preferredParameters, out drop) ||
                !surface.TryEvaluateNormal(drop.Parameters.X, drop.Parameters.Y, out normal))
                return false;
        }

        if (reversed)
            normal = normal.Scale(-1);
        return true;
    }

    private static bool TryDropOnSpline(BSplineSurface surface, Bounds2d bounds, Point3d point, Point2d? preferredParameters,
        out SurfacePointDrop drop) =>
        (preferredParameters is { } seed && surface.TryDropPointFromSeed(point, bounds, seed, out drop)) ||
        surface.TryDropPoint(point, out drop, bounds, preferredParameters: preferredParameters);
}
