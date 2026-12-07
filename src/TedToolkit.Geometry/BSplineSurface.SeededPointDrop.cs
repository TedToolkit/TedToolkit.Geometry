// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the seeded path of SmSurface::DropPoint and the local acceptance checks in USD BRep v1.0.2.
// Also adapts SolidCore's surface_point_solve/p2.rs and p3.rs to the managed bounded solver.
// The seeded maximum uses the normal equations in SolidCore's surface/surface/p5.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Refines a starting parameter pair to a local point solution on this spline.</summary>
    /// <param name="target">The finite spatial target.</param>
    /// <param name="seed">The finite starting parameters. The search clamps them to the rectangle.</param>
    /// <param name="drop">The local witness on success, or the default value when no witness is accepted.</param>
    /// <param name="mode">The condition to satisfy at the local witness.</param>
    /// <param name="distanceTolerance">The finite nonnegative model-space contact tolerance for on-surface mode.</param>
    /// <param name="domain">The search rectangle with positive width and height, or null for the active domain.</param>
    /// <returns>Whether refinement produced a witness satisfying the selected condition.</returns>
    /// <remarks>Closest mode can settle at a constrained minimum on an edge or corner. Normal mode
    /// requires orthogonality to both available tangents. The search starts at one seed and reports one witness.
    /// A distance extremum on a knot line must satisfy the conditions on each incident side.</remarks>
    /// <exception cref="ArgumentException">The target or seed is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The mode, tolerance, or search rectangle is invalid.</exception>
    /// <exception cref="ArithmeticException">The coordinate range relative to the target exceeds double precision.</exception>
    public bool TryDropPointFromSeed(Point3d target, Point2d seed, out SurfacePointDrop drop,
        SurfacePointDropMode mode = SurfacePointDropMode.Closest, double distanceTolerance = 1e-8, Bounds2d? domain = null)
    {
        if (!(distanceTolerance >= 0 && double.IsFinite(distanceTolerance)))
            throw new ArgumentOutOfRangeException(nameof(distanceTolerance));
        var query = mode switch
        {
            SurfacePointDropMode.Closest => SurfacePointQuery.Closest,
            SurfacePointDropMode.Normal => SurfacePointQuery.Normal,
            SurfacePointDropMode.OnSurface => SurfacePointQuery.Intersect,
            _ => throw new ArgumentOutOfRangeException(nameof(mode)),
        };
        return TrySolvePointFromSeed(target, seed, query, distanceTolerance, domain, out drop);
    }

    /// <summary>Refines a starting parameter pair to a local maximum of model-space distance.</summary>
    /// <param name="target">The finite spatial target.</param>
    /// <param name="seed">The finite starting parameters, clamped to the search rectangle.</param>
    /// <param name="drop">The local maximum on success, or the default value on failure.</param>
    /// <param name="domain">The search rectangle with positive width and height, or null for the active domain.</param>
    /// <returns>Whether refinement produced a witness that satisfies the constrained local maximum checks.</returns>
    /// <remarks>A maximum may lie on an edge, corner, or knot line. A stationary seed with no improving step may yield no result.</remarks>
    /// <exception cref="ArgumentException">The target or seed is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The search rectangle is invalid.</exception>
    /// <exception cref="ArithmeticException">The coordinate range relative to the target exceeds double precision.</exception>
    public bool TryFindFarthestPointFromSeed(Point3d target, Point2d seed, out SurfacePointDrop drop, Bounds2d? domain = null) =>
        TrySolvePointFromSeed(target, seed, SurfacePointQuery.Farthest, 0, domain, out drop);

    private bool TrySolvePointFromSeed(Point3d target, Point2d seed, SurfacePointQuery query, double distanceTolerance,
        Bounds2d? domain, out SurfacePointDrop drop)
    {
        if (!target.IsFinite)
            throw new ArgumentException("The target must be finite.", nameof(target));
        if (!seed.IsFinite)
            throw new ArgumentException("The starting parameters must be finite.", nameof(seed));
        var bounds = ValidateActiveDomain(domain, nameof(domain));
        if (!(bounds.Width > 0 && bounds.Height > 0 && double.IsFinite(bounds.Width) && double.IsFinite(bounds.Height)))
            throw new ArgumentOutOfRangeException(nameof(domain), "Both parameter ranges must have a positive finite length.");
        var scale = GetDropScale(target);
        var search = new DropSearch(this, target, bounds, query, scale, distanceTolerance, seed);
        try
        {
            var solved = search.TryRunFromSeed(seed, out drop, normalizeTangents: true, requireNearby: false);
            if (query == SurfacePointQuery.Normal)
                return solved;
            if (solved && search.MeetsIncidentKnotPieces(drop))
                return true;

            var start = solved ? drop.Parameters : new Point2d(bounds.U.Clamp(seed.X), bounds.V.Clamp(seed.Y));
            foreach (var piece in GetSeedPieces(bounds, start))
            {
                if (piece == bounds)
                    continue;
                var pieceSearch = new DropSearch(this, target, piece, query, scale, distanceTolerance, start);
                if (pieceSearch.TryRunFromSeed(start, out drop, normalizeTangents: true, requireNearby: false) &&
                    search.MeetsIncidentKnotPieces(drop))
                    return true;
            }
        }
        catch (ArithmeticException)
        {
            // A one-sided jet can fail even when the original point evaluation is finite.
        }
        drop = default;
        return false;
    }

    private IEnumerable<Bounds2d> GetSeedPieces(Bounds2d bounds, Point2d point)
    {
        var (left, right) = ReadIncidentIntervals(_knotsU, DegreeU, bounds.U, point.X);
        var (bottom, top) = ReadIncidentIntervals(_knotsV, DegreeV, bounds.V, point.Y);
        yield return new(left, bottom);
        if (right is { } u)
            yield return new(u, bottom);
        if (top is { } v)
        {
            yield return new(left, v);
            if (right is { } upperU)
                yield return new(upperU, v);
        }
    }

    private static (ParameterInterval First, ParameterInterval? Second) ReadIncidentIntervals(double[] knots, int degree,
        ParameterInterval range, double position)
    {
        var lower = range.Min;
        var upper = range.Max;
        var atBreak = false;
        for (var first = degree + 1; first < knots.Length - degree - 1;)
        {
            var knot = knots[first];
            var next = first + 1;
            while (next < knots.Length && knots[next] == knot)
                next++;
            if (knot >= range.Max)
                break;
            if (knot > range.Min && next - first >= degree)
            {
                if (knot > position)
                {
                    upper = knot;
                    break;
                }
                if (knot == position)
                    atBreak = true;
                else
                    lower = knot;
            }
            first = next;
        }
        return atBreak ? (new(lower, position), new(position, upper)) : (new(lower, upper), null);
    }

    internal bool TryDropPointFromSeed(Point3d target, Bounds2d domain, Point2d seed, out SurfacePointDrop drop,
        bool normalizeTangents = false)
    {
        var search = new DropSearch(this, target, domain, SurfacePointQuery.Closest, GetDropScale(target), 0, seed);
        try
        {
            return search.TryRunFromSeed(seed, out drop, normalizeTangents);
        }
        catch (ArithmeticException)
        {
            // The bounded search can use normalized control patches when local derivatives exceed double precision.
            drop = default;
            return false;
        }
    }

    private sealed partial class DropSearch
    {
        public bool MeetsIncidentKnotPieces(SurfacePointDrop drop)
        {
            var uv = drop.Parameters;
            var uKnot = domain.Min.X < uv.X && uv.X < domain.Max.X && Array.BinarySearch(surface._knotsU, uv.X) >= 0;
            var vKnot = domain.Min.Y < uv.Y && uv.Y < domain.Max.Y && Array.BinarySearch(surface._knotsV, uv.Y) >= 0;
            if (!uKnot && !vKnot)
                return true;
            var at = drop.Point.OffsetFrom(target).Divide(scale).Length;
            var sign = mode == SurfacePointQuery.Farthest ? -1 : 1;
            foreach (var piece in surface.GetSeedPieces(domain, uv))
            {
                var u = (uv.X - piece.Min.X) / piece.Width;
                var v = (uv.Y - piece.Min.Y) / piece.Height;
                var jet = ReadSeededJet(piece, u, v).Jet;
                var delta = sign * (jet.Point.Length - at);
                if (!double.IsFinite(delta) || delta < -RelativeDistanceRoundoff || Math.Abs(delta) <= RelativeDistanceRoundoff &&
                    !IsConstrainedMinimum(jet, u, v, alongU: true, alongV: true, sign))
                    return false;
            }
            return true;
        }

        private (Point3d Position, DropJet Jet) ReadSeededJet(Bounds2d bounds, double u, double v)
        {
            var uv = ToSource(bounds, u, v);
            Span<Vector3d> derivatives = stackalloc Vector3d[5];
            var point = surface.EvaluateDerivatives(uv.X, uv.Y, 2, derivatives,
                u == 1 ? SplineKnotSide.Left : SplineKnotSide.Right,
                v == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
            var du = derivatives[2].Divide(scale).Scale(bounds.Width);
            var dv = derivatives[0].Divide(scale).Scale(bounds.Height);
            var duu = derivatives[4].Divide(scale).Scale(bounds.Width).Scale(bounds.Width);
            var duv = derivatives[3].Divide(scale).Scale(bounds.Width).Scale(bounds.Height);
            var dvv = derivatives[1].Divide(scale).Scale(bounds.Height).Scale(bounds.Height);
            return (point, new(point.OffsetFrom(target).Divide(scale), du, dv, duu, duv, dvv));
        }

        public bool TryRunFromSeed(Point2d seed, out SurfacePointDrop drop, bool normalizeTangents, bool requireNearby = true)
        {
            drop = default;
            var uRange = domain.U;
            var vRange = domain.V;
            var uSeed = (uRange.Clamp(seed.X) - uRange.Min) / uRange.Length;
            var vSeed = (vRange.Clamp(seed.Y) - vRange.Min) / vRange.Length;
            var sign = mode == SurfacePointQuery.Farthest ? -1 : 1;
            var solver = new LocalSolverNd(Equations, LocalDomain, new()
            {
                DesiredAccuracy = 2e-15,
                MaximumIterations = 36,
                BoundaryPolicy = LocalSystemBoundaryPolicy.Ignore,
                StepCuttingEnabled = true,
            });
            Span<double> answer = stackalloc double[2];
            if (sign < 0)
            {
                if (!TryFindMaximum(answer))
                    return false;
            }
            else if (!solver.Solve([uSeed, vSeed], 2e-14, answer).HasSolution)
                return false;

            var (position, jet) = ReadJet(answer[0], answer[1]);
            if (!AcceptCondition(jet, answer[0], answer[1]))
                return false;

            var distance = position.OffsetFrom(target).Length;
            if (!double.IsFinite(distance) || mode == SurfacePointQuery.Intersect && distance > distanceTolerance)
                return false;
            if (requireNearby && distance >= SurfaceEffectiveZero &&
                (Math.Abs(answer[0] - uSeed) > .5 || Math.Abs(answer[1] - vSeed) > .5 ||
                 jet.Point.Length > ReadJet(uSeed, vSeed).Jet.Point.Length + RelativeDistanceRoundoff))
                return false;

            drop = new(ToSource(domain, answer[0], answer[1]), position, distance, false);
            return true;

            bool TryFindMaximum(Span<double> answer)
            {
                var u = uSeed;
                var v = vSeed;
                var jet = ReadJet(u, v).Jet;
                if (AcceptCondition(jet, u, v))
                {
                    answer[0] = u;
                    answer[1] = v;
                    return true;
                }
                var distance = jet.Point.Length;
                if (SolveMaximum(u, v, distance, answer))
                    return true;

                // The normal equations can lead to a minimum. Ascend the distance on the
                // rectangle before retrying the stationary solve near the maximum.
                for (var iteration = 0; iteration < 35; iteration++)
                {
                    var objective = ReadObjective(jet);
                    var du = AtActiveBound(u, -objective.U) ? 0 : objective.U;
                    var dv = AtActiveBound(v, -objective.V) ? 0 : objective.V;
                    var tolerance = NormalAccuracy * Math.Max(1, distance);
                    if (Math.Abs(du) <= tolerance * jet.U.Length && Math.Abs(dv) <= tolerance * jet.V.Length)
                        break;
                    var largest = Math.Max(Math.Abs(du), Math.Abs(dv));
                    if (!(largest > 0 && double.IsFinite(largest)))
                        return false;
                    du /= largest;
                    dv /= largest;
                    var improved = false;
                    for (var step = .25; step >= 1d / (1 << 20); step *= .5)
                    {
                        var nextU = Math.Clamp(u + du * step, 0, 1);
                        var nextV = Math.Clamp(v + dv * step, 0, 1);
                        if (nextU == u && nextV == v)
                            break;
                        var next = ReadJet(nextU, nextV).Jet;
                        var nextDistance = next.Point.Length;
                        if (!(nextDistance > distance && double.IsFinite(nextDistance)))
                            continue;
                        (u, v, jet, distance) = (nextU, nextV, next, nextDistance);
                        improved = true;
                        break;
                    }
                    if (AcceptCondition(jet, u, v))
                    {
                        answer[0] = u;
                        answer[1] = v;
                        return true;
                    }
                    if (!improved)
                        break;
                }
                return SolveMaximum(u, v, distance, answer);
            }

            bool SolveMaximum(double u, double v, double distance, Span<double> answer)
            {
                if (!solver.Solve([u, v], 2e-14, answer).HasSolution)
                    return false;
                var candidate = ReadJet(answer[0], answer[1]).Jet;
                return candidate.Point.Length + RelativeDistanceRoundoff >= distance && AcceptCondition(candidate, answer[0], answer[1]);
            }

            bool AcceptCondition(DropJet jet, double u, double v)
            {
                if (sign < 0 && !(jet.Point.IsFinite && jet.U.IsFinite && jet.V.IsFinite &&
                    jet.UU.IsFinite && jet.UV.IsFinite && jet.VV.IsFinite))
                    return false;
                if (mode != SurfacePointQuery.Normal)
                    return IsConstrainedMinimum(jet, u, v, alongU: true, alongV: true, sign);
                var tolerance = NormalAccuracy * Math.Max(1, jet.Point.Length);
                return Math.Abs(jet.Point.Dot(jet.U)) <= tolerance * jet.U.Length &&
                    Math.Abs(jet.Point.Dot(jet.V)) <= tolerance * jet.V.Length;
            }

            (Point3d Position, DropJet Jet) ReadJet(double u, double v) => ReadSeededJet(domain, u, v);

            bool Equations(ReadOnlySpan<double> uv, Span<double> values, DenseMatrix? jacobian, ParameterDomain? _,
                out LocalSystemEvaluation evaluation)
            {
                evaluation = default;
                var (u, v) = (uv[0], uv[1]);
                var jet = ReadJet(u, v).Jet;
                var objective = ReadObjective(jet);
                var fixU = mode != SurfacePointQuery.Normal && AtActiveBound(u, sign * objective.U);
                var fixV = mode != SurfacePointQuery.Normal && AtActiveBound(v, sign * objective.V);
                var lengthU = normalizeTangents && !fixU ? jet.U.Length : 1;
                var lengthV = normalizeTangents && !fixV ? jet.V.Length : 1;
                if (!(lengthU > 0 && lengthV > 0))
                    return false;
                values[0] = fixU ? 0 : objective.U / lengthU;
                values[1] = fixV ? 0 : objective.V / lengthV;
                if (jacobian is not null)
                {
                    var unitU = normalizeTangents && !fixU ? jet.U.Divide(lengthU) : default;
                    var unitV = normalizeTangents && !fixV ? jet.V.Divide(lengthV) : default;
                    // Differentiate the residual along each unit tangent.
                    jacobian[0, 0] = fixU ? 1 : (objective.UU - values[0] * unitU.Dot(jet.UU)) / lengthU;
                    jacobian[0, 1] = fixU || fixV ? 0 : (objective.UV - values[0] * unitU.Dot(jet.UV)) / lengthU;
                    jacobian[1, 0] = fixU || fixV ? 0 : (objective.UV - values[1] * unitV.Dot(jet.UV)) / lengthV;
                    jacobian[1, 1] = fixV ? 1 : (objective.VV - values[1] * unitV.Dot(jet.VV)) / lengthV;
                }
                return double.IsFinite(values[0]) && double.IsFinite(values[1]);
            }

            static bool AtActiveBound(double parameter, double signedSlope) =>
                (parameter == 0 && signedSlope > 0) || (parameter == 1 && signedSlope < 0);
        }
    }
}
