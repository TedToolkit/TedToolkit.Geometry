// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCraft kernel-solidcore/src/curvature_comb.rs::face_min_radius.

namespace TedToolkit.Geometry;

/// <summary>The smallest radius found by a trimmed face curvature search and the surface point attaining it.</summary>
/// <param name="Radius">The reciprocal of the largest absolute principal curvature found, in model units.</param>
/// <param name="Point">The point on the measured face at which the search found that radius.</param>
public readonly record struct FaceMinimumRadius(double Radius, Point3d Point);

public sealed partial class Brep
{
    /// <summary>Searches a trimmed face for the smallest principal radius of curvature.</summary>
    /// <param name="face">The face in this snapshot.</param>
    /// <param name="cancellationToken">Cancels trim preparation, sampling and refinement.</param>
    /// <returns>The smallest radius found and its point, or null when the face is flat or no regular point can be sampled.</returns>
    /// <remarks>A blend uses its exact retained definition and a sweep uses its spline form.
    /// The search samples 32 rows and refines the sharpest point found within the trims. Curvatures
    /// at or below 10⁻⁶ inverse model units are treated as flat. A sharper unsampled region may be missed.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside this snapshot.</exception>
    /// <exception cref="ArithmeticException">A trim loop cannot be read or paired into inside ranges.</exception>
    /// <exception cref="NotSupportedException">The surface has no supported evaluator.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public FaceMinimumRadius? GetFaceMinimumRadius(BrepFaceId face, CancellationToken cancellationToken = default)
    {
        const int grid = 32;
        const int maximumSteps = 400;
        const double stop = 1e-9;
        const double flat = 1e-6;
        cancellationToken.ThrowIfCancellationRequested();
        var entity = RequireFaceForQuery(face);
        if (entity.Plane is not null)
            return null;

        var form = entity.NurbsForm;
        var domain = entity.ModeledDomain ?? form.ActiveSurfaceBounds;
        if (!SurfaceEvaluationPlan.TryCreate(form, domain, out var plan, out var failure))
            throw new NotSupportedException($"The face has no supported curvature evaluator: {failure}");
        var trims = new MinimumRadiusTrims(this, entity, domain, plan.Evaluator as PeriodicSplineSurface3d, cancellationToken);
        if (trims.Extent is not { } extent)
            return null;

        var du = extent.Width / grid;
        var dv = extent.Height / grid;
        if (!(du > 0 && dv > 0 && double.IsFinite(du) && double.IsFinite(dv)))
            return null;
        var best = double.NegativeInfinity;
        Point2d uv = default;
        Point3d point = default;
        for (var row = 0; row < grid; row++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var v = extent.Min.Y + dv * (row + .5);
            foreach (var range in trims.Ranges(alongU: true, v))
            {
                var steps = (int)Math.Clamp(Math.Ceiling(range.Length / du), 1, grid);
                for (var i = 0; i <= steps; i++)
                    Keep(new(range.Min + range.Length * i / steps, v), requireInside: false);
            }
        }
        if (!double.IsFinite(best))
            return null;

        var su = du;
        var sv = dv;
        for (var i = 0; i < maximumSteps; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (su < extent.Width * stop && sv < extent.Height * stop)
                break;

            // Each accepted move is the origin of the next compass direction in this step.
            var moved = Keep(new(uv.X + su, uv.Y), requireInside: true);
            moved |= Keep(new(uv.X - su, uv.Y), requireInside: true);
            moved |= Keep(new(uv.X, uv.Y + sv), requireInside: true);
            moved |= Keep(new(uv.X, uv.Y - sv), requireInside: true);
            if (!moved)
            {
                su *= .5;
                sv *= .5;
            }
        }
        return best > flat ? new(1 / best, point) : null;

        bool Keep(Point2d candidate, bool requireInside)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!candidate.IsFinite)
                return false;
            try
            {
                SurfaceDerivatives3d jet;
                var read = entity.ProceduralBlend is { } definition
                    ? definition.TryEvaluateJet(candidate.X, candidate.Y, out jet)
                    : plan.TryEvaluateSecondDerivatives(candidate, out jet);
                if (!read || !jet.Position.IsFinite || !jet.TryGetCurvature(out var curvature))
                    return false;
                var sharpness = Math.Max(Math.Abs(curvature.MaximumPrincipalCurvature), Math.Abs(curvature.MinimumPrincipalCurvature));
                if (!(double.IsFinite(sharpness) && sharpness > best) ||
                    requireInside && !trims.Contains(candidate))
                    return false;
                best = sharpness;
                uv = candidate;
                point = jet.Position;
                return true;
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                return false;
            }
        }
    }
}
