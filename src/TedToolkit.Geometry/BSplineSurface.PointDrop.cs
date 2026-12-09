// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmSurface::DropPoint and the bounded GlobalPointSolve path in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>The geometric acceptance condition for a point drop.</summary>
public enum SurfacePointDropMode
{
    /// <summary>Accepts the closest surface point in the closed rectangle.</summary>
    Closest,

    /// <summary>Requires the connector to be orthogonal to the surface tangents.</summary>
    Normal,

    /// <summary>Requires a drop within the supplied model-space distance tolerance.</summary>
    OnSurface,
}

/// <summary>A spatial witness and its corresponding surface parameters.</summary>
/// <param name="Parameters">The original U and V parameters.</param>
/// <param name="Point">The evaluated point on the original surface.</param>
/// <param name="Distance">The spatial distance from the target to the witness.</param>
/// <param name="HasMultipleSolutions">Whether equivalent best parameters or a continuous best range were found.</param>
public readonly record struct SurfacePointDrop(Point2d Parameters, Point3d Point, double Distance, bool HasMultipleSolutions);

public sealed partial class BSplineSurface
{
    private const double DropRoundoff = 2.220446049250313e-16;

    /// <summary>Drops a finite spatial point onto a bounded portion of the spline surface.</summary>
    /// <param name="target">The spatial point to drop.</param>
    /// <param name="drop">The selected witness on success, or the default value when no drop meets the mode.</param>
    /// <param name="domain">The closed UV rectangle, or null for the active domain.</param>
    /// <param name="mode">The geometric condition the selected witness must meet.</param>
    /// <param name="distanceTolerance">The finite nonnegative distance threshold in on-surface mode.</param>
    /// <param name="preferredParameters">An optional UV preference for choosing among equivalent best distances.</param>
    /// <returns>Whether a drop satisfying the requested condition was found.</returns>
    /// <remarks>Closest mode includes constrained edge and corner minima. Normal mode uses both available surface tangent directions.</remarks>
    /// <exception cref="ArgumentException">The target or preferred parameters are nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The mode, domain, or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The projection cannot be resolved in finite double precision.</exception>
    public bool TryDropPoint(Point3d target, out SurfacePointDrop drop, Bounds2d? domain = null,
        SurfacePointDropMode mode = SurfacePointDropMode.Closest, double distanceTolerance = 1e-8,
        Point2d? preferredParameters = null)
    {
        if (!target.IsFinite)
            throw new ArgumentException("The target must be finite.", nameof(target));
        if (preferredParameters is { } hint && !(double.IsFinite(hint.X) && double.IsFinite(hint.Y)))
            throw new ArgumentException("The preferred parameters must be finite.", nameof(preferredParameters));
        if (mode is < SurfacePointDropMode.Closest or > SurfacePointDropMode.OnSurface)
            throw new ArgumentOutOfRangeException(nameof(mode));
        if (!(distanceTolerance >= 0 && double.IsFinite(distanceTolerance)))
            throw new ArgumentOutOfRangeException(nameof(distanceTolerance));

        var bounds = ValidateActiveDomain(domain, nameof(domain));
        var query = mode switch
        {
            SurfacePointDropMode.Closest => SurfacePointQuery.Closest,
            SurfacePointDropMode.Normal => SurfacePointQuery.Normal,
            _ => SurfacePointQuery.Intersect,
        };
        var search = new DropSearch(this, target, bounds, query, GetDropScale(target), distanceTolerance, preferredParameters);
        return search.Run(out drop);
    }

    internal bool TryGetClosestDrop(Point3d target, double maximumDistance, Point2d? preferredParameters,
        out SurfacePointDrop drop)
    {
        if (!target.IsFinite)
            throw new ArgumentException("The target must be finite.", nameof(target));
        if (preferredParameters is { IsFinite: false })
            throw new ArgumentException("The preferred parameters must be finite.", nameof(preferredParameters));
        if (!(maximumDistance >= 0))
            throw new ArgumentOutOfRangeException(nameof(maximumDistance));
        drop = default;
        if (maximumDistance == 0)
            return false;

        return new DropSearch(this, target, ActiveSurfaceBounds, SurfacePointQuery.Closest,
            GetDropScale(target), 0, preferredParameters, closestCutoff: maximumDistance).Run(out drop);
    }

    private double GetDropScale(Point3d target)
    {
        var scale = 0d;
        foreach (var control in _controlPoints)
            scale = Math.Max(scale, control.OffsetFrom(target).MaximumMagnitude);
        if (!double.IsFinite(scale))
            throw new ArithmeticException("Surface coordinates relative to the target exceed double precision.");
        return scale > 0 ? scale : 1;
    }

    internal Bounds2d ValidateActiveDomain(Bounds2d? domain, string parameterName)
    {
        var bounds = domain ?? new Bounds2d(DomainU.Start, DomainV.Start, DomainU.End, DomainV.End);
        if (!bounds.IsValid || bounds.Min.X < DomainU.Start || bounds.Max.X > DomainU.End ||
            bounds.Min.Y < DomainV.Start || bounds.Max.Y > DomainV.End)
            throw new ArgumentOutOfRangeException(parameterName, "The UV rectangle must lie in the active surface domain.");
        return bounds;
    }

    internal int CountInteriorKnotLines(Bounds2d domain) =>
        ReadSpans(_knotsU, DegreeU, domain.U).Length - 1 + ReadSpans(_knotsV, DegreeV, domain.V).Length - 1;

    private sealed partial class DropSearch(BSplineSurface surface, Point3d target, Bounds2d domain, SurfacePointQuery mode,
        double scale, double distanceTolerance, Point2d? preference, SurfacePointSearchOptions? queryOptions = null,
        DirectionalSearchNet? support = null, double closestCutoff = double.PositiveInfinity,
        CancellationToken cancellationToken = default)
    {
        private const double Resolution = 1d / (1 << 19);
        private const double NormalAccuracy = 4e-12;
        private const double RelativeDistanceRoundoff = 256 * DropRoundoff;
        private static readonly ParameterDomain LocalDomain = new([new(0, 1), new(0, 1)]);
        private readonly double _limit = support?.ScoreLimit ??
            (double.IsPositiveInfinity(closestCutoff) ? GetScoreLimit(mode, distanceTolerance, queryOptions?.DistanceLimit) : closestCutoff) / scale;
        private readonly double _band = queryOptions is { SingleResult: false } && mode is SurfacePointQuery.Closest or SurfacePointQuery.Farthest
            ? distanceTolerance / scale : 0;
        private double _bestScore = double.PositiveInfinity;
        private Point2d _best;
        private Vector3d _direction;
        private bool _multiple;
        private int _remaining = 200_000;
        private Point2d? _controlNetSeed;

        public bool Run(out SurfacePointDrop drop)
        {
            cancellationToken.ThrowIfCancellationRequested();
            Traverse();
            drop = default;
            if (!double.IsFinite(_bestScore))
                return false;
            var point = surface.Evaluate(_best.X, _best.Y);
            var distance = point.OffsetFrom(target).Length;
            if (!double.IsFinite(distance))
                throw new ArithmeticException("The surface witness distance exceeds double precision.");
            if (mode == SurfacePointQuery.Intersect && distance > distanceTolerance + RelativeDistanceRoundoff * scale)
                return false;
            if (distance >= closestCutoff)
                return false;
            drop = new(_best, point, distance, _multiple);
            return true;
        }

        private void Traverse()
        {
            var uSpans = ReadSpans(surface._knotsU, surface.DegreeU, domain.U);
            var vSpans = ReadSpans(surface._knotsV, surface.DegreeV, domain.V);
            foreach (var (u, spanU) in uSpans)
                foreach (var (v, spanV) in vSpans)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var rectangle = new Bounds2d(u, v);
                    var patch = surface.CreateDropPatch(rectangle, spanU, spanV, target, scale, support?.Coordinates);
                    _queryPatches?.Add((patch, rectangle));
                    SearchPatch(patch, rectangle);
                }
        }

        private void SearchPatch(DropPatch root, Bounds2d rectangle)
        {
            if (!MayImprove(root))
                return;
            var (constantU, constantV) = support is null ? root.GetIndependentDistanceAxes() : root.GetIndependentDirectionalAxes();
            SearchEdge(alongU: true, fixedParameter: 0);
            if (!constantV)
                SearchEdge(alongU: true, fixedParameter: 1);
            if (!constantU && !constantV)
            {
                SearchEdge(alongU: false, fixedParameter: 0);
                SearchEdge(alongU: false, fixedParameter: 1);
                SearchInterior(root, rectangle);
            }
            else if (constantU && !constantV)
                SearchEdge(alongU: false, fixedParameter: 0);

            void SearchEdge(bool alongU, double fixedParameter)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var isNormal = mode == SurfacePointQuery.Normal;
                var edgeMode = mode switch
                {
                    SurfacePointQuery.Normal => CurvePointQuery.Normal,
                    SurfacePointQuery.Farthest => CurvePointQuery.Farthest,
                    SurfacePointQuery.Intersect when queryOptions is not null => CurvePointQuery.Intersect,
                    _ => CurvePointQuery.Closest,
                };
                var options = new CurvePointSearchOptions(edgeMode, DistanceTolerance: Math.Min(double.MaxValue,
                    (edgeMode == CurvePointQuery.Intersect ? _limit : _band) + RelativeDistanceRoundoff));
                var upper = fixedParameter == 1;
                var ranges = support is null
                    ? root.Edge(alongU, upper).SolvePointInSpans(default, options, new(0, 1)).Select(solution => solution.Parameters)
                    : root.FindDirectionalEdgeCandidates(alongU, upper);
                foreach (var range in ranges)
                {
                    Accept(range.Min, range);
                    if (range.Length > 0)
                    {
                        Accept(range.Max, range);
                        var free = alongU ? rectangle.U : rectangle.V;
                        var desired = alongU ? preference?.X : preference?.Y;
                        if (desired is { } value && free.Length > 0)
                            Accept(Math.Clamp((value - free.Min) / free.Length, range.Min, range.Max), range);
                    }
                }

                void Accept(double freeParameter, ParameterInterval edgeRange)
                {
                    var u = alongU ? freeParameter : fixedParameter;
                    var v = alongU ? fixedParameter : freeParameter;
                    var jet = root.Evaluate(u, v);
                    var uv = ToSource(rectangle, u, v);
                    if (isNormal && !IsNormal(jet, rectangle, uv))
                        return;
                    var nondegenerate = rectangle.Width > 0 && rectangle.Height > 0;
                    var constantFamily = (constantU && rectangle.Width > 0 || constantV && rectangle.Height > 0) &&
                        (!isNormal || nondegenerate);
                    var hasEdgeRange = edgeRange.Length > 0 && (alongU ? rectangle.Width : rectangle.Height) > 0;
                    var provedRange = constantFamily || hasEdgeRange && !isNormal && mode != SurfacePointQuery.Intersect;
                    var range = _queryCandidates is not null && provedRange
                        ? ReadComponent(rectangle, uv, edgeRange, alongU, constantFamily && constantU, constantFamily && constantV)
                        : (Bounds2d?)null;
                    Add(uv, jet.Point, constantFamily || !isNormal && hasEdgeRange, range);
                    if (constantFamily && preference is { } preferred)
                    {
                        var newU = constantU && rectangle.Width > 0
                            ? Math.Clamp((preferred.X - rectangle.Min.X) / rectangle.Width, 0, 1) : u;
                        var newV = constantV && rectangle.Height > 0
                            ? Math.Clamp((preferred.Y - rectangle.Min.Y) / rectangle.Height, 0, 1) : v;
                        Add(ToSource(rectangle, newU, newV), root.Evaluate(newU, newV).Point, true);
                    }
                }
            }
        }

        private void SearchInterior(DropPatch root, Bounds2d rectangle)
        {
            var solver = new LocalSolverNd(Equations, LocalDomain, new()
            {
                DesiredAccuracy = 2e-15,
                MaximumIterations = 36,
                BoundaryPolicy = LocalSystemBoundaryPolicy.Ignore,
                StepCuttingEnabled = true,
            });
            var unit = new ParameterInterval(0, 1);
            var seed = _controlNetSeed ??= ReadGlobalSeed();
            var seedU = (seed.X - rectangle.Min.X) / rectangle.Width;
            var seedV = (seed.Y - rectangle.Min.Y) / rectangle.Height;
            if (seedU > 0 && seedU < 1 && seedV > 0 && seedV < 1 && (seedU != .5 || seedV != .5))
                TryRefine(seedU, seedV, unit, unit);
            TryRefine(.5, .5, unit, unit);
            var pending = new Stack<(DropPatch Patch, ParameterInterval U, ParameterInterval V)>();
            pending.Push((root, unit, unit));
            while (pending.TryPop(out var cell))
            {
                cancellationToken.ThrowIfCancellationRequested();
                var lower = ReadLowerScore(cell.Patch);
                if (lower > ScoreCutoff + RelativeDistanceRoundoff || !cell.Patch.MayHaveStationaryPoint(support is not null))
                    continue;
                if (_remaining-- == 0)
                    throw new ArithmeticException("The surface point projection did not resolve within the subdivision budget.");
                var u = cell.U.Evaluate(.5);
                var v = cell.V.Evaluate(.5);
                var width = Math.Max(cell.U.Length, cell.V.Length);
                if (width <= Resolution && TryRefine(u, v, cell.U, cell.V))
                    continue;
                if (width <= Resolution / 1024)
                {
                    // These boxes can still enclose a zero within the outward rounding of the derivative bounds.
                    var jet = root.Evaluate(u, v);
                    var uv = ToSource(rectangle, u, v);
                    if (IsNormal(jet, rectangle, uv))
                        Add(uv, jet.Point);
                    else if (lower + 8 * RelativeDistanceRoundoff < Math.Min(_limit, _bestScore))
                        throw new ArithmeticException("The surface projection could not refine an interior candidate.");
                    continue;
                }
                var alongU = cell.U.Length >= cell.V.Length;
                var (a, b) = cell.Patch.Bisect(alongU);
                if (alongU)
                {
                    pending.Push((b, new(u, cell.U.Max), cell.V));
                    pending.Push((a, new(cell.U.Min, u), cell.V));
                }
                else
                {
                    pending.Push((b, cell.U, new(v, cell.V.Max)));
                    pending.Push((a, cell.U, new(cell.V.Min, v)));
                }
            }

            bool TryRefine(double u, double v, ParameterInterval cellU, ParameterInterval cellV)
            {
                Span<double> answer = stackalloc double[2];
                solver.Solve([u, v], 2e-14, answer);
                if (!unit.Contains(answer[0]) || !unit.Contains(answer[1]))
                    return false;
                var uv = ToSource(rectangle, answer[0], answer[1]);
                var jet = root.Evaluate(answer[0], answer[1]);
                if (!IsNormal(jet, rectangle, uv))
                    return false;
                Add(uv, jet.Point);
                var allowance = Math.Max(cellU.Length, cellV.Length) / 32 + RelativeDistanceRoundoff;
                return cellU.Contains(answer[0], allowance) && cellV.Contains(answer[1], allowance);
            }

            bool Equations(ReadOnlySpan<double> uv, Span<double> values, DenseMatrix? jacobian, ParameterDomain? _,
                out LocalSystemEvaluation evaluation)
            {
                evaluation = default;
                var jet = root.Evaluate(uv[0], uv[1]);
                var objective = ReadObjective(jet);
                values[0] = objective.U;
                values[1] = objective.V;
                if (jacobian is not null)
                {
                    jacobian[0, 0] = objective.UU;
                    jacobian[1, 0] = jacobian[0, 1] = objective.UV;
                    jacobian[1, 1] = objective.VV;
                }
                return double.IsFinite(values[0]) && double.IsFinite(values[1]);
            }
        }

        private Point2d ReadGlobalSeed()
        {
            if (support is { } directional)
                return directional.Seed;
            var seed = mode == SurfacePointQuery.Farthest
                ? surface.ReadControlNetLegSeed(target, domain, scale, farthest: true)
                : surface.SelectControlNetPointSeed(target, domain, scale);
            var stride = surface.ReadPointSeedStride(target, seed, domain, mode, scale, out var initialScore);
            return stride is { } moved && moved.Score < initialScore ? moved.Parameters : seed;
        }

        private bool IsNormal(DropJet jet, Bounds2d rectangle, Point2d uv)
        {
            if (support is not null)
                return Math.Abs(jet.U.X) <= NormalAccuracy && Math.Abs(jet.V.X) <= NormalAccuracy;
            var (du, dv) = (jet.U, jet.V);
            if (rectangle.Width == 0 || rectangle.Height == 0)
                (_, du, dv) = surface.EvaluateWithDerivatives(uv.X, uv.Y);
            var tolerance = NormalAccuracy * Math.Max(1, jet.Point.Length);
            return IsPerpendicular(du) && IsPerpendicular(dv);

            bool IsPerpendicular(Vector3d tangent) =>
                !tangent.TryNormalizeDirection(out var direction) || Math.Abs(jet.Point.Dot(direction)) <= tolerance;
        }

        private bool MayImprove(DropPatch patch) =>
            ReadLowerScore(patch) <= ScoreCutoff + RelativeDistanceRoundoff;

        private double ScoreCutoff => _collectAllDistances ? _limit : Math.Min(_limit, _bestScore + _band);

        private double ReadLowerScore(DropPatch patch) =>
            support is not null ? -patch.UpperSignedCoordinate() :
            mode == SurfacePointQuery.Farthest ? -patch.UpperDistance() : patch.LowerDistance(_direction);

        private void Add(Point2d parameters, Vector3d point, bool multiple = false, Bounds2d? range = null)
        {
            var value = support is not null ? point.X : point.Length;
            if (!double.IsFinite(value))
                throw new ArithmeticException("A normalized surface drop candidate is nonfinite.");
            var score = mode == SurfacePointQuery.Farthest ? -value : value;
            if (score > ScoreCutoff + RelativeDistanceRoundoff)
                return;
            // Decide near-cutoff ties in model space before a preferred UV can replace an admissible witness.
            if (double.IsFinite(closestCutoff) && score >= _limit - RelativeDistanceRoundoff &&
                !(surface.Evaluate(parameters.X, parameters.Y).OffsetFrom(target).Length < closestCutoff))
                return;
            if (_queryCandidates is not null)
                CollectCandidate(range ?? new Bounds2d(parameters), score);
            if (score > _bestScore + RelativeDistanceRoundoff)
                return;
            if (score < _bestScore - RelativeDistanceRoundoff)
            {
                _bestScore = score;
                _best = parameters;
                _multiple = multiple;
                point.TryNormalizeDirection(out _direction);
                return;
            }

            var distinct = Math.Abs(_best.X - parameters.X) > Resolution * Math.Max(domain.Width, 0) ||
                           Math.Abs(_best.Y - parameters.Y) > Resolution * Math.Max(domain.Height, 0);
            _multiple |= multiple || distinct;
            if (distinct && Prefer(parameters, _best) || !distinct && score < _bestScore)
            {
                _bestScore = score;
                _best = parameters;
                point.TryNormalizeDirection(out _direction);
            }
        }

        private bool Prefer(Point2d candidate, Point2d incumbent)
        {
            if (preference is { } hint)
            {
                var a = double.Hypot(candidate.X - hint.X, candidate.Y - hint.Y);
                var b = double.Hypot(incumbent.X - hint.X, incumbent.Y - hint.Y);
                if (a != b)
                    return a < b;
            }
            return candidate.X < incumbent.X || candidate.X == incumbent.X && candidate.Y < incumbent.Y;
        }
    }

    private static (ParameterInterval Interval, int Span)[] ReadSpans(ReadOnlySpan<double> knots, int degree, ParameterInterval domain)
    {
        if (domain.Length == 0)
            return [(domain, SplineBasis.FindSpan(knots, degree, domain.Min))];
        var intervals = new List<(ParameterInterval, int)>();
        var index = SplineBasis.FindSpan(knots, degree, domain.Min);
        while (knots[index] < domain.Max)
        {
            var a = Math.Max(domain.Min, knots[index]);
            var b = Math.Min(domain.Max, knots[index + 1]);
            if (b > a)
                intervals.Add((new(a, b), index));
            index++;
        }
        return intervals.ToArray();
    }

    private static Point2d ToSource(Bounds2d rectangle, double u, double v) =>
        new(rectangle.U.Evaluate(u), rectangle.V.Evaluate(v));
}
