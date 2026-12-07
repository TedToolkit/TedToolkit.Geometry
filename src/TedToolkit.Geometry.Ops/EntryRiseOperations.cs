// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/entry_rise.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Entry-rise queries on analytic supports and portable bodies.</summary>
public static class EntryRiseOperations
{
    /// <inheritdoc cref="EntryRiseQueries.GetAnalyticRise"/>
    public static double GetAnalyticRise(AnalyticSurfaceDefinition support, Vector3d faceNormal, Point3d position, Point3d foot,
        Vector3d normal, double reach, Bounds3d? bounds = null, double tolerance = 0) =>
        EntryRiseQueries.GetAnalyticRise(support, faceNormal, position, foot, normal, reach, bounds, tolerance);

    /// <summary>Tests whether a portable spline has a control hull that can contain a point.</summary>
    public static bool MaySplineHullContain(SurfaceRecord surface, Point3d point, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(surface);
        try
        {
            return EntryRiseQueries.MaySplineHullContain(SurfaceConverter.ToKernel(surface), point, tolerance);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return true;
        }
    }

    /// <summary>Measures sample-ray entry rise on one trimmed face of a portable body.</summary>
    /// <param name="body">The portable body whose face index is used.</param>
    /// <inheritdoc cref="Brep.GetRayScannedEntryRise" path="/param|/returns"/>
    public static double GetRayScannedRise(BrepRecord body, BrepFaceId face, Point3d foot, Vector3d normal, double reach,
        CancellationToken cancellationToken = default) =>
        BrepConverter.ToKernel(body).GetRayScannedEntryRise(face, foot, normal, reach, cancellationToken);

    /// <summary>Measures entry rise on a portable body's trimmed spline support.</summary>
    /// <param name="body">The portable body whose face index is used.</param>
    /// <inheritdoc cref="Brep.GetSplineEntryRise" path="/param|/returns"/>
    public static double? GetSplineRise(BrepRecord body, BrepFaceId face, Point3d foot, Vector3d faceNormal, Vector3d normal,
        double reach, double tolerance, Bounds2d? parameterDomain = null, CancellationToken cancellationToken = default) =>
        BrepConverter.ToKernel(body).GetSplineEntryRise(face, foot, faceNormal, normal, reach, tolerance, parameterDomain, cancellationToken);

    /// <summary>Finds where material resumes along a sampled column in a portable body.</summary>
    /// <param name="body">The portable body to query.</param>
    /// <inheritdoc cref="Brep.GetEntryColumnReentry" path="/param|/returns"/>
    public static double? GetColumnReentry(BrepRecord body, Point3d origin, Vector3d normal, double reach, double top, double slack,
        CancellationToken cancellationToken = default) =>
        BrepConverter.ToKernel(body).GetEntryColumnReentry(origin, normal, reach, top, slack, cancellationToken);
}
