// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/identify_fillet.rs::{identify_fillet,identify_fillet_u_or_v}.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Controls geometry and rail acceptance when recognizing a fillet face.</summary>
/// <param name="Tolerance">The finite positive model tolerance for separating rails and classifying ribs.</param>
/// <param name="TangencyAngleRadians">The allowable sampled rail angle in [0, π/2].</param>
/// <param name="RequireTangentRails">Whether manifold rails must be tangent to their adjacent face.</param>
/// <param name="RequireManifoldRails">Whether to limit rail candidates to edges with two face occurrences.</param>
/// <param name="IncludeRadiusRange">Whether to estimate a varying radius range on the recognized surface.</param>
public sealed record FilletFaceRecognitionOptions(double Tolerance = Brep.DefaultTolerance, double TangencyAngleRadians = Math.PI / 36,
    bool RequireTangentRails = true, bool RequireManifoldRails = false, bool IncludeRadiusRange = false);

/// <summary>Names the surface directions with eligible fillet rails.</summary>
[Flags]
public enum FilletRailDirections
{
    /// <summary>Eligible rail edges follow U.</summary>
    U = 1,
    /// <summary>Eligible rail edges follow V.</summary>
    V = 2,
    /// <summary>Both directions have eligible rail edges.</summary>
    Both = U | V,
}

/// <summary>Reports a fillet candidate and the boundary edges that support the recognition.</summary>
/// <param name="Directions">All directions in which the outline supplies two eligible rails.</param>
/// <param name="RailAxis">The rail axis used for the returned measurements and edge IDs.</param>
/// <param name="Section">The sampled rib shape, with <see cref="FilletSectionKind.Other"/> for a rail match without a common rib shape.</param>
/// <param name="Law">The sampled constant or variable measure. An unclassified rib uses the upstream constant-radius designation.</param>
/// <param name="ConstantRadius">The common radius when identified.</param>
/// <param name="ConstantChordLength">The common rib chord when identified.</param>
/// <param name="EstimatedRadiusRange">The estimated range when requested for a varying radius.</param>
/// <param name="MinimumRailEdges">The outer-loop edges on the low isoparametric rail, in boundary order.</param>
/// <param name="MaximumRailEdges">The outer-loop edges on the high isoparametric rail, in boundary order.</param>
public sealed record BrepFilletRecognition(FilletRailDirections Directions, SurfaceParameterAxis RailAxis,
    FilletSectionKind Section, FilletSurfaceLaw Law, double? ConstantRadius, double? ConstantChordLength,
    ParameterInterval? EstimatedRadiusRange, ImmutableArray<BrepEdgeId> MinimumRailEdges, ImmutableArray<BrepEdgeId> MaximumRailEdges);

public sealed partial class Brep
{
    /// <summary>Identifies a candidate fillet face from its outer-loop rails and sampled spline ribs.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="options">The recognition and rail requirements, or null for the default options.</param>
    /// <param name="railAxis">One rail axis to test, or null to test both.</param>
    /// <param name="cancellationToken">Cancels rail comparisons and rib sampling.</param>
    /// <returns>The candidate and its rails, or null when the boundary supplies no eligible rail pair.</returns>
    /// <remarks>On an eligible edge the spatial midpoint must lie within ten of its edge tolerances of
    /// the isoparametric rail. A zero-tolerance edge must meet the rail exactly. Tangency is sampled on
    /// manifold edges. Other edges can qualify if manifold rails are optional. If both axes qualify, the
    /// smaller positive radius takes precedence, then the longer estimated rail axis. A tie selects V.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face or rail axis is invalid.</exception>
    /// <exception cref="ArgumentException">The supplied tolerances are invalid.</exception>
    /// <exception cref="ArithmeticException">A required evaluation exceeds double precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepFilletRecognition? RecognizeFilletFace(BrepFaceId face, FilletFaceRecognitionOptions? options = null,
        SurfaceParameterAxis? railAxis = null, CancellationToken cancellationToken = default)
    {
        var entity = RequireFaceForQuery(face);
        if (railAxis is not (null or SurfaceParameterAxis.U or SurfaceParameterAxis.V))
            throw new ArgumentOutOfRangeException(nameof(railAxis));
        options ??= new();
        if (!(options.Tolerance > 0 && double.IsFinite(options.Tolerance) &&
              options.TangencyAngleRadians >= 0 && options.TangencyAngleRadians <= Math.PI / 2))
            throw new ArgumentException("Fillet recognition requires a finite positive distance and a valid angle.", nameof(options));
        cancellationToken.ThrowIfCancellationRequested();

        var eligible = ReadEligibleFilletEdges(face, options, cancellationToken);
        if (eligible.Length == 0)
            return null;
        var u = railAxis == SurfaceParameterAxis.V ? null : RecognizeDirection(entity.Surface, SurfaceParameterAxis.U, eligible, options, cancellationToken);
        var v = railAxis == SurfaceParameterAxis.U ? null : RecognizeDirection(entity.Surface, SurfaceParameterAxis.V, eligible, options, cancellationToken);
        if (u is null || v is null)
            return u ?? v;

        bool chooseU;
        if (u.ConstantRadius is > 0 && v.ConstantRadius is > 0)
            chooseU = u.ConstantRadius < v.ConstantRadius;
        else
        {
            var (alongU, alongV) = entity.Surface.ApproximateSize();
            chooseU = alongU > alongV;
        }
        return (chooseU ? u : v) with { Directions = FilletRailDirections.Both };
    }

    private (BrepEdgeId Edge, Point3d Point, double Tolerance)[] ReadEligibleFilletEdges(BrepFaceId face, FilletFaceRecognitionOptions options,
        CancellationToken cancellationToken)
    {
        var eligible = new List<(BrepEdgeId, Point3d, double)>();
        foreach (var id in GetFaceEdgeIds(face, outerLoopOnly: true))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var uses = GetRadialEdgeUses(id);
            var manifold = uses.Length == 2;
            if (!manifold && options.RequireManifoldRails)
                continue;
            if (manifold && options.RequireTangentRails)
            {
                var primary = uses[0];
                var side = new BrepFaceUse(primary.Face, GetFace(primary.Face).FirstSideIsReversed);
                if (IsRadialSectorTangent(primary, side, options.TangencyAngleRadians,
                    projectWhenTrimMissing: true, cancellationToken: cancellationToken) != true)
                    continue;
            }
            var edge = GetEdge(id);
            var midpoint = edge.Curve.Evaluate(edge.Interval.Midpoint);
            // Cap the multiplication so an extreme finite topology tolerance remains usable.
            eligible.Add((id, midpoint, Math.Min(double.MaxValue, 10 * edge.Tolerance)));
        }
        return eligible.ToArray();
    }

    private static BrepFilletRecognition? RecognizeDirection(BSplineSurface support, SurfaceParameterAxis axis,
        (BrepEdgeId Edge, Point3d Point, double Tolerance)[] edges, FilletFaceRecognitionOptions options,
        CancellationToken cancellationToken)
    {
        var range = support.ActiveSurfaceBounds;
        var alongU = axis == SurfaceParameterAxis.U;
        var minimum = alongU ? support.CreateIsoCurveAtV(range.Min.Y) : support.CreateIsoCurveAtU(range.Min.X);
        var maximum = alongU ? support.CreateIsoCurveAtV(range.Max.Y) : support.CreateIsoCurveAtU(range.Max.X);
        var midpoint = minimum.Evaluate(minimum.DomainStart + .5 * (minimum.DomainEnd - minimum.DomainStart));
        if (Matches(maximum, midpoint, options.Tolerance))
            return null;

        var low = ImmutableArray.CreateBuilder<BrepEdgeId>();
        var high = ImmutableArray.CreateBuilder<BrepEdgeId>();
        foreach (var (id, point, tolerance) in edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (Matches(minimum, point, tolerance))
                low.Add(id);
            if (Matches(maximum, point, tolerance))
                high.Add(id);
        }
        if (low.Count == 0 || high.Count == 0)
            return null;

        var recognized = support.RecognizeFillet(axis, options.Tolerance, options.IncludeRadiusRange, cancellationToken);
        return new(alongU ? FilletRailDirections.U : FilletRailDirections.V, axis, recognized?.Section ?? FilletSectionKind.Other,
            recognized?.Law ?? FilletSurfaceLaw.ConstantRadius, recognized?.ConstantRadius, recognized?.ConstantChordLength,
            recognized?.EstimatedRadiusRange, low.ToImmutable(), high.ToImmutable());

        static bool Matches(BSplineCurve rail, Point3d point, double tolerance)
        {
            var domain = new ParameterInterval(rail.DomainStart, rail.DomainEnd);
            var hit = rail.DropPoint(point, new(CurvePointQuery.Intersect, tolerance, domain.Midpoint), domain).Solution;
            return hit is { } found && (tolerance == 0 ? found.Distance == 0 : found.Distance < tolerance);
        }
    }
}
