// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmSurface::IsClosed, IsPeriodic, and IsOnSeam in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const double ClosureAngleTolerance = Math.PI / 360;

    /// <summary>Checks positional closure across the two ends of a parameter range.</summary>
    /// <param name="axis">The parameter that crosses the possible seam.</param>
    /// <param name="domain">The rectangle to test, or null for the active rectangle.</param>
    /// <param name="distanceTolerance">A finite, nonnegative model tolerance, or null for a scaled tolerance.</param>
    /// <returns>Whether the paired boundary samples coincide and qualify as a closed section.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The axis, rectangle, or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A surface position exceeds the available coordinate range.</exception>
    public bool IsClosed(SurfaceParameterAxis axis, Bounds2d? domain = null, double? distanceTolerance = null)
    {
        var bounds = ValidateClosureQuery(axis, domain, distanceTolerance);
        return ReadClosure(axis, bounds, distanceTolerance, measureContinuity: false).IsClosed;
    }

    /// <summary>Checks positional closure and measures one-sided seam continuity through order two.</summary>
    /// <param name="axis">The parameter that crosses the possible seam.</param>
    /// <param name="domain">The rectangle to test, or null for the active rectangle.</param>
    /// <param name="distanceTolerance">A finite, nonnegative model tolerance, or null for a scaled tolerance.</param>
    /// <returns>The closure check and the lowest sampled continuity across the seam.</returns>
    /// <remarks>The continuity classification uses its own positional and derivative tolerances.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The axis, rectangle, or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A surface evaluation exceeds the available numerical range.</exception>
    public (bool IsClosed, SurfaceContinuityLevel Continuity) EvaluateClosure(
        SurfaceParameterAxis axis, Bounds2d? domain = null, double? distanceTolerance = null)
    {
        var bounds = ValidateClosureQuery(axis, domain, distanceTolerance);
        return ReadClosure(axis, bounds, distanceTolerance, measureContinuity: true);
    }

    /// <summary>Checks paired positions and the directions of both tangents across a possible seam.</summary>
    /// <param name="axis">The parameter that crosses the possible seam.</param>
    /// <param name="domain">The rectangle to test, or null for the active rectangle.</param>
    /// <returns>Whether all sampled tangent pairs and positions satisfy the periodicity test.</returns>
    /// <remarks>The query evaluates the supplied parameterization inside the rectangle.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The axis or rectangle is invalid.</exception>
    /// <exception cref="ArithmeticException">A surface position exceeds the available coordinate range.</exception>
    public bool IsPeriodic(SurfaceParameterAxis axis, Bounds2d? domain = null)
    {
        var bounds = ValidateClosureQuery(axis, domain, null);
        var alongU = axis == SurfaceParameterAxis.U;
        if ((alongU ? bounds.U.Length : bounds.V.Length) == 0)
            return false;

        var angleLimit = ScaledNumber.From(ClosureAngleTolerance);
        for (var i = 1; i < 7; i++)
        {
            var (start, end, _) = ClosureSample(bounds, alongU, i / 7d);
            var p0 = ReadScaledSurfaceTangents(start.X, start.Y, SplineKnotSide.Right, SplineKnotSide.Right, out var du0, out var dv0);
            var p1 = ReadScaledSurfaceTangents(end.X, end.Y,
                alongU ? SplineKnotSide.Left : SplineKnotSide.Right, alongU ? SplineKnotSide.Right : SplineKnotSide.Left,
                out var du1, out var dv1);
            var positionLimit = ScaledNumber.From(SurfaceEffectiveZero * (1 + p1.MaximumMagnitude));
            var gap = PositionOffset(p0, p1);
            if (!gap.Dot(gap).MagnitudeWithin(positionLimit) ||
                !PeriodicTangentsAgree(du0.Coordinates, du1.Coordinates, angleLimit) ||
                !PeriodicTangentsAgree(dv0.Coordinates, dv1.Coordinates, angleLimit))
                return false;
        }

        return true;
    }

    /// <summary>Finds the opposite active-domain representatives of a point near a closed boundary.</summary>
    /// <param name="parameters">A finite UV point, which may lie within tolerance outside the active rectangle.</param>
    /// <param name="distanceTolerance">A finite, nonnegative model-space tolerance.</param>
    /// <returns>The seam directions and the qualifying opposite UV points in U, V, then diagonal order.</returns>
    /// <remarks>
    /// The local tangent lengths convert the tolerance to parameter distances for the boundary test.
    /// Each returned point also fits the model-space tolerance.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The point or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A surface position exceeds the available coordinate range.</exception>
    public (SurfaceSeamDirections Directions, Point2d[] OppositeParameters) FindSeam(
        Point2d parameters, double distanceTolerance = SurfaceNeighborhoodTolerance)
    {
        ValidatePoleTolerance(distanceTolerance, nameof(distanceTolerance));
        if (!double.IsFinite(parameters.X) || !double.IsFinite(parameters.Y))
            throw new ArgumentOutOfRangeException(nameof(parameters));

        var bounds = ActiveSurfaceBounds;
        var u = Math.Clamp(parameters.X, bounds.Min.X, bounds.Max.X);
        var v = Math.Clamp(parameters.Y, bounds.Min.Y, bounds.Max.Y);
        var point = ReadScaledSurfaceTangents(u, v, SplineKnotSide.Right, SplineKnotSide.Right, out var du, out var dv);
        var distanceLimit = ScaledNumber.From(distanceTolerance);
        var uTolerance = ParameterDistanceTolerance(TangentLength(du), bounds.U.Length, distanceLimit);
        var vTolerance = ParameterDistanceTolerance(TangentLength(dv), bounds.V.Length, distanceLimit);
        if (!WithinParameterTolerance(parameters.X, u, uTolerance) || !WithinParameterTolerance(parameters.Y, v, vTolerance))
            return (SurfaceSeamDirections.None, []);

        var canCrossU = TryOppositeParameter(parameters.X, bounds.U, uTolerance, out var otherU);
        var canCrossV = TryOppositeParameter(parameters.Y, bounds.V, vTolerance, out var otherV);
        var result = SurfaceSeamDirections.None;
        var oppositeU = new Point2d(otherU, v);
        var oppositeV = new Point2d(u, otherV);
        if (canCrossU && IsEquivalent(oppositeU) &&
            EvaluateClosureCore(alongU: true, bounds, distanceTolerance, measureContinuity: false).IsClosed)
            result |= SurfaceSeamDirections.U;
        if (canCrossV && IsEquivalent(oppositeV) &&
            EvaluateClosureCore(alongU: false, bounds, distanceTolerance, measureContinuity: false).IsClosed)
            result |= SurfaceSeamDirections.V;

        var diagonal = new Point2d(otherU, otherV);
        return result switch
        {
            SurfaceSeamDirections.U => (result, [oppositeU]),
            SurfaceSeamDirections.V => (result, [oppositeV]),
            SurfaceSeamDirections.Both when IsEquivalent(diagonal) => (result, [oppositeU, oppositeV, diagonal]),
            SurfaceSeamDirections.Both => (result, [oppositeU, oppositeV]),
            _ => (result, []),
        };

        bool IsEquivalent(Point2d other) =>
            PositionOffset(point, ReadClosurePosition(other)).Length.MagnitudeWithin(distanceLimit);
    }

    private Bounds2d ValidateClosureQuery(SurfaceParameterAxis axis, Bounds2d? domain, double? distanceTolerance)
    {
        if (axis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V))
            throw new ArgumentOutOfRangeException(nameof(axis));
        if (distanceTolerance is { } tolerance)
            ValidatePoleTolerance(tolerance, nameof(distanceTolerance));
        return ValidateActiveDomain(domain, nameof(domain));
    }

    private ClosureMemo? _closureMemo;

    internal int ClosureMemoCount => Volatile.Read(ref _closureMemo)?.Count ?? 0;

    private (bool IsClosed, SurfaceContinuityLevel Continuity) ReadClosure(SurfaceParameterAxis axis, Bounds2d bounds,
        double? distanceTolerance, bool measureContinuity)
    {
        var key = new ClosureMemoKey(axis, BitConverter.DoubleToInt64Bits(bounds.Min.X), BitConverter.DoubleToInt64Bits(bounds.Min.Y),
            BitConverter.DoubleToInt64Bits(bounds.Max.X), BitConverter.DoubleToInt64Bits(bounds.Max.Y),
            distanceTolerance is double tolerance ? BitConverter.DoubleToInt64Bits(tolerance) : null, measureContinuity);
        var memo = Volatile.Read(ref _closureMemo);
        if (memo is not null && memo.TryRead(key, out var existing))
            return existing;

        // Compute outside the lock. An immutable surface and exact query key make concurrent answers identical.
        var result = EvaluateClosureCore(axis == SurfaceParameterAxis.U, bounds, distanceTolerance, measureContinuity);
        if (memo is null)
        {
            var created = new ClosureMemo();
            memo = Interlocked.CompareExchange(ref _closureMemo, created, null) ?? created;
        }
        memo.Keep(key, result);
        return result;
    }

    private readonly record struct ClosureMemoKey(SurfaceParameterAxis Axis, long MinimumU, long MinimumV,
        long MaximumU, long MaximumV, long? Tolerance, bool MeasureContinuity);

    private sealed class ClosureMemo
    {
        private const int Capacity = 8;
        private readonly List<(ClosureMemoKey Key, (bool IsClosed, SurfaceContinuityLevel Continuity) Result)> _entries = [];

        internal int Count
        {
            get { lock (_entries) return _entries.Count; }
        }

        internal bool TryRead(ClosureMemoKey key, out (bool IsClosed, SurfaceContinuityLevel Continuity) result)
        {
            lock (_entries)
            {
                foreach (var entry in _entries)
                    if (entry.Key == key)
                    {
                        result = entry.Result;
                        return true;
                    }
            }
            result = default;
            return false;
        }

        internal void Keep(ClosureMemoKey key, (bool IsClosed, SurfaceContinuityLevel Continuity) result)
        {
            lock (_entries)
            {
                if (_entries.Any(entry => entry.Key == key))
                    return;
                if (_entries.Count == Capacity)
                    _entries.RemoveAt(0);
                _entries.Add((key, result));
            }
        }
    }

    private (bool IsClosed, SurfaceContinuityLevel Continuity) EvaluateClosureCore(
        bool alongU, Bounds2d bounds, double? distanceTolerance, bool measureContinuity)
    {
        if ((alongU ? bounds.U.Length : bounds.V.Length) == 0)
            return (false, SurfaceContinuityLevel.Discontinuous);

        var continuity = SurfaceContinuityLevel.Unlimited;
        for (var i = 1; i < 7; i++)
        {
            var (start, end, middle) = ClosureSample(bounds, alongU, i / 7d);
            var p0 = ReadClosurePosition(start);
            var p1 = ReadClosurePosition(end);
            var limit = ScaledNumber.From(distanceTolerance ?? (1e-9 * (1 + p1.MaximumMagnitude)));
            if (!PositionOffset(p0, p1).Length.MagnitudeWithin(limit))
                return (false, SurfaceContinuityLevel.Discontinuous);

            var center = ReadClosurePosition(middle);
            var twice = limit.Multiply(ScaledNumber.From(2));
            if (IsShorter(PositionOffset(center, p0).Length, twice) && IsShorter(PositionOffset(center, p1).Length, twice) &&
                !HasSmallClosureRadius(middle, alongU, limit))
                return (false, SurfaceContinuityLevel.Discontinuous);

            if (!measureContinuity)
                continue;
            var before = ReadClosureJet(end, alongU, SplineKnotSide.Left);
            var after = ReadClosureJet(start, alongU, SplineKnotSide.Right);
            if (!CurveContinuity.TryCompare(before, after, out var comparison, ClosureAngleTolerance))
                throw new ArithmeticException("The seam continuity exceeds the supported numerical range.");
            var level = ToSurfaceContinuityLevel(comparison);
            if (level < continuity)
                continuity = level;
        }

        return (true, continuity);
    }

    private bool HasSmallClosureRadius(Point2d point, bool alongU, ScaledNumber radiusLimit)
    {
        Span<SurfaceTaylorControl> partials = stackalloc SurfaceTaylorControl[2];
        EvaluateDerivativeGridCore(point.X, point.Y, new(alongU ? 2 : 0, alongU ? 0 : 2, false),
            SplineKnotSide.Right, SplineKnotSide.Right, [], partials);
        var tangent = partials[0].Coordinates;
        var cross = tangent.Cross(partials[1].Coordinates);
        if (cross.IsZero)
            return false;
        var speed = tangent.Length;
        return speed.Multiply(speed).Multiply(speed).MagnitudeWithin(cross.Length.Multiply(radiusLimit));
    }

    private CurveDerivatives3d ReadClosureJet(Point2d point, bool alongU, SplineKnotSide side)
    {
        Span<Vector3d> partials = stackalloc Vector3d[2];
        var position = EvaluateDerivativeGridCore(point.X, point.Y, new(alongU ? 2 : 0, alongU ? 0 : 2, false),
            alongU ? side : SplineKnotSide.Right, alongU ? SplineKnotSide.Right : side, partials, []);
        return new(position, partials[0], partials[1]);
    }

    private Point3d ReadClosurePosition(Point2d point) =>
        EvaluateDerivativeGridCore(point.X, point.Y, new(0, 0, true), SplineKnotSide.Right, SplineKnotSide.Right, [], []);

    private static (Point2d Start, Point2d End, Point2d Middle) ClosureSample(Bounds2d bounds, bool alongU, double fraction)
    {
        if (alongU)
        {
            var v = bounds.V.Evaluate(fraction);
            return (new(bounds.Min.X, v), new(bounds.Max.X, v), new(Midpoint(bounds.U), v));
        }

        var u = bounds.U.Evaluate(fraction);
        return (new(u, bounds.Min.Y), new(u, bounds.Max.Y), new(u, Midpoint(bounds.V)));
    }

    private static bool PeriodicTangentsAgree(ScaledVector3d first, ScaledVector3d second, ScaledNumber limit)
    {
        if (first.IsZero || second.IsZero)
            return false;
        if (first.Subtract(second).Length.MagnitudeWithin(limit))
            return true;

        var a = first.Unit(first.Length);
        var b = second.Unit(second.Length);
        return ScaledNumber.From(a.Subtract(b).Length).MagnitudeWithin(limit);
    }

    private static ScaledVector3d PositionOffset(Point3d first, Point3d second) =>
        new(ScaledNumber.From(first.X).Subtract(ScaledNumber.From(second.X)),
            ScaledNumber.From(first.Y).Subtract(ScaledNumber.From(second.Y)),
            ScaledNumber.From(first.Z).Subtract(ScaledNumber.From(second.Z)));

    private static ScaledNumber ParameterDistanceTolerance(ScaledNumber speed, double width, ScaledNumber modelTolerance) =>
        IsShorter(speed, ScaledNumber.From(SurfaceEffectiveZero))
            ? ScaledNumber.From(width / 100)
            : modelTolerance.Divide(speed);

    private static bool WithinParameterTolerance(double parameter, double endpoint, ScaledNumber tolerance) =>
        ScaledNumber.From(parameter).Subtract(ScaledNumber.From(endpoint)).MagnitudeWithin(tolerance);

    private static bool TryOppositeParameter(double parameter, ParameterInterval range, ScaledNumber tolerance, out double opposite)
    {
        var minimum = WithinParameterTolerance(parameter, range.Min, tolerance);
        var maximum = WithinParameterTolerance(parameter, range.Max, tolerance);
        opposite = minimum && (!maximum || Math.Abs(parameter - range.Min) < Math.Abs(parameter - range.Max))
            ? range.Max
            : range.Min;
        return minimum || maximum;
    }
}
