// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts the bounded SmSurface::GlobalPointSolve operations in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>The geometric condition used to select bounded surface-point solutions.</summary>
public enum SurfacePointQuery
{
    /// <summary>Finds the nearest surface points in the closed search domain.</summary>
    Closest,

    /// <summary>Finds the farthest surface points in the closed search domain.</summary>
    Farthest,

    /// <summary>Finds parameters where the connector is orthogonal to the available surface tangents.</summary>
    Normal,

    /// <summary>Finds local minimum distances within the requested surface-contact tolerance.</summary>
    Intersect,
}

/// <summary>Controls a global surface-point query on a bounded spline.</summary>
/// <param name="Query">The geometric condition.</param>
/// <param name="DistanceTolerance">The nonnegative model-space tolerance for contacts, proximity bounds, and equivalent extrema.</param>
/// <param name="SingleResult">Whether to keep one best solution component. A continuous component is kept as one result.</param>
/// <param name="DistanceLimit">An optional upper bound for closest and normal queries, or lower bound for farthest queries.</param>
public readonly record struct SurfacePointSearchOptions(SurfacePointQuery Query = SurfacePointQuery.Closest,
    double DistanceTolerance = 0, bool SingleResult = false, double? DistanceLimit = null);

/// <summary>An isolated surface parameter pair or a rectangular family with one distance.</summary>
/// <param name="Parameters">The original parameter rectangle. An isolated result has two zero-width intervals.</param>
/// <param name="Point">The original surface position at the minimum parameter pair.</param>
/// <param name="Distance">The Euclidean distance from the target to the representative position.</param>
public readonly record struct SurfacePointSolution(Bounds2d Parameters, Point3d Point, double Distance)
{
    /// <summary>Gets whether the solution contains more than one parameter pair.</summary>
    public bool IsRange => Parameters.Width > 0 || Parameters.Height > 0;
}

public sealed partial class BSplineSurface
{
    /// <summary>Finds bounded distance extrema, normal points, or contacts on the spline.</summary>
    /// <param name="target">The finite spatial target.</param>
    /// <param name="options">The operation, distance tolerance, and optional distance bound.</param>
    /// <param name="domain">The closed UV rectangle, or null for the active surface domain.</param>
    /// <returns>Isolated parameters and supported constant-distance components in increasing UV order.</returns>
    /// <remarks>
    /// Extrema include constrained edges, corners, and interior knot lines. A normal may use either incident
    /// span at an interior knot. A distance bound is expanded by the supplied distance tolerance.
    /// </remarks>
    /// <exception cref="ArgumentException">The target is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A search option or domain is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry or search cannot be resolved in finite double precision.</exception>
    public SurfacePointSolution[] SolvePoint(Point3d target, SurfacePointSearchOptions options = default, Bounds2d? domain = null)
    {
        ValidatePointSearch(target, options);
        var bounds = ValidateActiveDomain(domain, nameof(domain));
        return new DropSearch(this, target, bounds, options.Query, GetDropScale(target), options.DistanceTolerance, null, options).Solve();
    }

    internal static void ValidatePointSearch(Point3d target, SurfacePointSearchOptions options)
    {
        if (!target.IsFinite)
            throw new ArgumentException("The target must be finite.", nameof(target));
        if (options.Query is < SurfacePointQuery.Closest or > SurfacePointQuery.Intersect ||
            !(options.DistanceTolerance >= 0 && double.IsFinite(options.DistanceTolerance)) ||
            options.DistanceLimit is { } limit && !(limit >= 0 && double.IsFinite(limit)))
            throw new ArgumentOutOfRangeException(nameof(options));
    }

    private sealed partial class DropSearch
    {
        private readonly List<DropCandidate>? _queryCandidates = queryOptions is not null ? [] : null;
        private readonly List<(DropPatch Patch, Bounds2d Rectangle)>? _queryPatches =
            queryOptions is not null && mode != SurfacePointQuery.Normal ? [] : null;
        private readonly bool _collectAllDistances =
            queryOptions is { SingleResult: false } && mode is SurfacePointQuery.Normal or SurfacePointQuery.Intersect;

        private readonly record struct DropCandidate(Bounds2d Range, double Score);

        public SurfacePointSolution[] Solve()
        {
            return SolveCandidates().Select(ReadSolution).ToArray();

            SurfacePointSolution ReadSolution(DropCandidate candidate)
            {
                var uv = candidate.Range.Min;
                var point = surface.Evaluate(uv.X, uv.Y);
                var distance = point.OffsetFrom(target).Length;
                if (!double.IsFinite(distance))
                    throw new ArithmeticException("The surface point witness distance exceeds double precision.");
                return new(candidate.Range, point, distance);
            }
        }

        public Bounds2d[] SolveDirectionalParameters() =>
            SolveCandidates().Select(candidate => candidate.Range).ToArray();

        private DropCandidate[] SolveCandidates()
        {
            Traverse();
            var candidates = _queryCandidates!;
            candidates.RemoveAll(candidate => candidate.Score > ScoreCutoff + RelativeDistanceRoundoff ||
                _queryPatches is not null && !IsConstrainedExtremum(candidate.Range.Min));
            if (candidates.Count == 0)
                return [];
            MergeComponents(candidates);
            var ordered = candidates.OrderBy(candidate => candidate.Range.Min.X).ThenBy(candidate => candidate.Range.Min.Y)
                .ThenBy(candidate => candidate.Range.Max.X).ThenBy(candidate => candidate.Range.Max.Y);
            if (queryOptions is not { SingleResult: true })
                return ordered.ToArray();
            var best = candidates.Min(candidate => candidate.Score);
            return [ordered.First(candidate => candidate.Score <= best + RelativeDistanceRoundoff)];
        }

        private static double GetScoreLimit(SurfacePointQuery query, double tolerance, double? limit) => query switch
        {
            SurfacePointQuery.Intersect => tolerance,
            SurfacePointQuery.Farthest when limit is { } minimum => -Math.Max(0, minimum - tolerance),
            _ when limit is { } maximum => maximum + tolerance,
            _ => double.PositiveInfinity,
        };

        private static Bounds2d ReadComponent(Bounds2d rectangle, Point2d uv, ParameterInterval edge, bool alongU,
            bool independentU, bool independentV)
        {
            var u = independentU ? rectangle.U : alongU ? new(rectangle.U.Evaluate(edge.Min), rectangle.U.Evaluate(edge.Max)) : new(uv.X);
            var v = independentV ? rectangle.V : alongU ? new(uv.Y) : new(rectangle.V.Evaluate(edge.Min), rectangle.V.Evaluate(edge.Max));
            return new(u, v);
        }

        private void CollectCandidate(Bounds2d range, double score)
        {
            var candidates = _queryCandidates!;
            var uResolution = (Resolution / 16) * domain.Width;
            var vResolution = (Resolution / 16) * domain.Height;
            for (var i = 0; i < candidates.Count; i++)
            {
                var other = candidates[i];
                if ((range.Width > 0) != (other.Range.Width > 0) || (range.Height > 0) != (other.Range.Height > 0) ||
                    !SamePair(range.Min, other.Range.Min) || !SamePair(range.Max, other.Range.Max))
                    continue;
                if (score < other.Score)
                    candidates[i] = new(range, score);
                return;
            }
            candidates.Add(new(range, score));

            bool SamePair(Point2d a, Point2d b) => Math.Abs(a.X - b.X) <= uResolution && Math.Abs(a.Y - b.Y) <= vResolution;
        }

        private static void MergeComponents(List<DropCandidate> candidates)
        {
            for (var i = 0; i < candidates.Count; i++)
            {
                var a = candidates[i];
                for (var j = i + 1; j < candidates.Count; j++)
                {
                    var b = candidates[j];
                    if (Math.Abs(a.Score - b.Score) > RelativeDistanceRoundoff ||
                        !TryMerge(a.Range, b.Range, out var merged))
                        continue;
                    candidates[i] = new(merged, Math.Min(a.Score, b.Score));
                    candidates.RemoveAt(j);
                    // The joined rectangle can now fit a component visited before either piece.
                    i = -1;
                    break;
                }
            }

            static bool TryMerge(Bounds2d a, Bounds2d b, out Bounds2d result)
            {
                if (Contains(a, b) || Contains(b, a) ||
                    a.U == b.U && a.V.TryIntersect(b.V, out _) || a.V == b.V && a.U.TryIntersect(b.U, out _))
                {
                    result = a.Include(b.Min).Include(b.Max);
                    return true;
                }
                result = default;
                return false;
            }

            static bool Contains(Bounds2d a, Bounds2d b) =>
                a.U.Contains(b.Min.X) && a.U.Contains(b.Max.X) && a.V.Contains(b.Min.Y) && a.V.Contains(b.Max.Y);
        }

        private bool IsConstrainedExtremum(Point2d uv)
        {
            var sign = mode == SurfacePointQuery.Farthest ? -1 : 1;
            foreach (var (patch, rectangle) in _queryPatches!)
            {
                if (!rectangle.U.Contains(uv.X) || !rectangle.V.Contains(uv.Y))
                    continue;
                var u = rectangle.Width > 0 ? (uv.X - rectangle.Min.X) / rectangle.Width : 0;
                var v = rectangle.Height > 0 ? (uv.Y - rectangle.Min.Y) / rectangle.Height : 0;
                if (!IsConstrainedMinimum(patch.Evaluate(u, v), u, v, rectangle.Width > 0, rectangle.Height > 0, sign))
                    return false;
            }
            return true;
        }

        private (double U, double V, double UU, double UV, double VV) ReadObjective(DropJet jet) =>
            support is not null
                ? (jet.U.X, jet.V.X, jet.UU.X, jet.UV.X, jet.VV.X)
                : (jet.Point.Dot(jet.U), jet.Point.Dot(jet.V),
                    jet.U.LengthSquared + jet.Point.Dot(jet.UU), jet.U.Dot(jet.V) + jet.Point.Dot(jet.UV),
                    jet.V.LengthSquared + jet.Point.Dot(jet.VV));

        private bool IsConstrainedMinimum(DropJet jet, double u, double v, bool alongU, bool alongV, int sign)
        {
            var magnitude = jet.Point.Length;
            var objective = ReadObjective(jet);
            var slopeU = sign * objective.U;
            var slopeV = sign * objective.V;
            var tolerance = NormalAccuracy * Math.Max(1, magnitude);
            var epsilonU = support is not null ? NormalAccuracy : tolerance * jet.U.Length;
            var epsilonV = support is not null ? NormalAccuracy : tolerance * jet.V.Length;
            var dirU = u == 0 ? 1 : u == 1 ? -1 : 0;
            var dirV = v == 0 ? 1 : v == 1 ? -1 : 0;
            if (alongU && HasDescendingDirection(slopeU, epsilonU, dirU) ||
                alongV && HasDescendingDirection(slopeV, epsilonV, dirV))
                return false;

            // Only directions with zero first variation are constrained by the Hessian.
            var criticalU = alongU && Math.Abs(slopeU) <= epsilonU;
            var criticalV = alongV && Math.Abs(slopeV) <= epsilonV;
            var uu = sign * objective.UU;
            var vv = sign * objective.VV;
            var cross = sign * objective.UV;
            var error = 1024 * DropRoundoff * Math.Max(Math.Abs(cross),
                support is not null ? Math.Max(1, Math.Max(Math.Abs(uu), Math.Abs(vv))) :
                    Math.Max(jet.U.LengthSquared + magnitude * jet.UU.Length, jet.V.LengthSquared + magnitude * jet.VV.Length));
            if (criticalU && uu < -error || criticalV && vv < -error)
                return false;
            if (!criticalU || !criticalV || dirU * dirV * cross >= 0 && dirU != 0 && dirV != 0)
                return true;
            return Math.Abs(cross) <= Math.Sqrt(Math.Max(0, uu + error)) * Math.Sqrt(Math.Max(0, vv + error)) + error;

            static bool HasDescendingDirection(double slope, double epsilon, int direction) =>
                direction == 0 ? Math.Abs(slope) > epsilon : direction * slope < -epsilon;
        }
    }
}
