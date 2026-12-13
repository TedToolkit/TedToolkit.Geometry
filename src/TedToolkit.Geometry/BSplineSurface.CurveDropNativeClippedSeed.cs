// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports the accepted triangle guess, lower V point solve, and single-U seam result in
// surface/surface_point_solve/p1.rs, p2.rs, and p3.rs for the regular clipped-drop route.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const double ClippedSeedZero = 1e-12;
    private const double ClippedSeedRootZero = 1e-6;

    /// <summary>Reads the point feet on the native accepted-triangle, lower-V boundary branch.</summary>
    /// <remarks>
    /// The stated chart is singly closed in U. The triangle and boundary-local branch must qualify
    /// before returning any candidates. A false result leaves other source branches to the caller.
    /// </remarks>
    internal bool TryReadNativeClippedPointFeet(Point3d target, Bounds2d chart, SurfacePointQuery mode,
        double surfaceZone, double callerZone, bool hasOwner, out Point2d[] feet)
    {
        feet = [];
        if (!TryReadNativeClippedTriangleSeed(target, chart, mode, surfaceZone, out var seed))
            return false;
        if (seed.Y != chart.V.Min || seed.X <= chart.U.Min + ClippedSeedZero || seed.X >= chart.U.Max - ClippedSeedZero)
            return false;

        var tight = ClippedSeedZero * (1.0 + target.MaximumMagnitude);
        var localLoose = hasOwner ? surfaceZone : mode == SurfacePointQuery.Intersect ? 0.01 : 100.0 * ClippedSeedRootZero;
        var current = ReadRegularClippedPoint(target, seed, SplineKnotSide.Right);
        if (!current.IsRegular || current.Converged(ClippedSeedZero / 1000.0) ||
            !TryClippedUvStep(current, out var initialStep) || initialStep.Y >= -tight)
            return false;

        // FindNextStep takes the native single-boundary branch. An already bound point
        // does not move in SnapToBoundaries, so solve the lower V isocurve from its U seed.
        var iso = CreateIsoCurveAtV(chart.V.Min);
        if (iso.SolveLocalPoint(target, seed.X, new(), chart.U) is not { } crossing)
            return false;
        var isoUv = new Point2d(crossing.Parameters.Min, seed.Y);
        var boundary = ReadRegularClippedPoint(target, isoUv, SplineKnotSide.Right);
        if (!boundary.IsRegular || isoUv.X <= chart.U.Min + ClippedSeedZero || isoUv.X >= chart.U.Max - ClippedSeedZero)
            return false;

        var candidateUv = seed;
        if (Math.Abs(boundary.F) < Math.Abs(current.F))
        {
            candidateUv = isoUv;
            current = boundary;
        }
        var signed = NativeClippedDot(current.Gap, boundary.Jet.DerivativeV);
        if (mode == SurfacePointQuery.Normal &&
            NativeClippedDot(boundary.Jet.DerivativeV, boundary.Jet.DerivativeV) +
                NativeClippedDot(current.Gap, boundary.Jet.DerivativeVV) < 0.0)
            signed = -signed;
        if (!(signed > -tight) || !current.Converged(localLoose) || !TryClippedUvStep(current, out var exitStep))
            return false;

        // This draft covers the terminal outward lower-V local result. A nonterminal
        // step can require more iterations of LocalPointSolve_1.
        if (exitStep.Y >= -tight && !current.Converged(tight))
            return false;
        if (mode == SurfacePointQuery.Normal ? exitStep.Y < -callerZone : current.GapLength > callerZone)
            return false;

        feet = ReadNativeClippedUSeamFeet(target, chart, candidateUv, current, mode, tight);
        return true;
    }

    /// <summary>Replays the accepted control-triangle guess and the native plane-step refinement.</summary>
    /// <remarks>Other RoughGuess routes, including the suspicious-net grid search, are outside this branch.</remarks>
    internal bool TryReadNativeClippedTriangleSeed(Point3d target, Bounds2d chart, SurfacePointQuery mode,
        double surfaceZone, out Point2d seed)
    {
        seed = default;
        if (mode is not (SurfacePointQuery.Normal or SurfacePointQuery.Intersect) ||
            !IsClosed(SurfaceParameterAxis.U, chart) || IsClosed(SurfaceParameterAxis.V, chart))
            return false;

        var triangle = ReadControlNetPointSeed(target, chart);
        if (triangle.IsSuspicious)
        {
            var limit = triangle.AverageSpacing / 100.0;
            var point = Evaluate(triangle.Parameters.X, triangle.Parameters.Y);
            if (!(triangle.Distance < limit && NativeClippedLength(point.OffsetFrom(target)) < limit))
                return false;
        }

        seed = RefineNativeStepPointGuess(target, chart, mode, surfaceZone, triangle.Parameters);
        return true;
    }

    private Point2d RefineNativeStepPointGuess(Point3d target, Bounds2d chart, SurfacePointQuery mode, double surfaceZone,
        Point2d guess)
    {
        var current = SelectClippedGuessSide(guess);
        var next = current;
        var previousScore = double.PositiveInfinity;
        for (var iteration = 0; iteration < 3; iteration++)
        {
            var at = ReadRegularClippedPoint(target, next, SplineKnotSide.Left);
            var score = at.GuessScore(mode);
            if (Math.Abs(score) < ClippedSeedRootZero)
                return SelectClippedGuessSide(next);
            if (score >= previousScore)
                return SelectClippedGuessSide(current);

            var su = at.Jet.DerivativeU;
            var sv = at.Jet.DerivativeV;
            var u2 = NativeClippedDot(su, su);
            var uv = NativeClippedDot(su, sv);
            var v2 = NativeClippedDot(sv, sv);
            var f = NativeClippedDot(at.Gap, su);
            var g = NativeClippedDot(at.Gap, sv);
            var determinant = u2 * v2 - uv * uv;
            var uShift = ReadGuessShift(determinant, -(f * v2 - uv * g));
            var vShift = ReadGuessShift(determinant, -(u2 * g - f * uv));
            if (Math.Abs(uShift) < chart.Width / 1000.0 && Math.Abs(vShift) < chart.Height / 1000.0)
                return SelectClippedGuessSide(next);

            var maxU = chart.Width * 0.10;
            var maxV = chart.Height * 0.10;
            current = next;
            previousScore = score;
            var moved = chart.Clamp(new(current.X + Math.Clamp(uShift, -maxU, maxU),
                current.Y + Math.Clamp(vShift, -maxV, maxV)));
            next = SelectClippedGuessSide(moved);
        }

        var finalScore = ReadRegularClippedPoint(target, next, SplineKnotSide.Left).GuessScore(mode);
        return SelectClippedGuessSide(finalScore < previousScore ? next : current);

        Point2d SelectClippedGuessSide(Point2d point)
        {
            if (!(point.X < chart.U.Min + ClippedSeedZero || point.X > chart.U.Max - ClippedSeedZero) ||
                !IsClosed(SurfaceParameterAxis.U, chart) ||
                (FindSeam(point, surfaceZone).Directions & SurfaceSeamDirections.U) == 0)
                return point;
            var eval = ReadRegularClippedPoint(target, point, SplineKnotSide.Left);
            var u = NativeClippedDot(eval.Gap, eval.Jet.DerivativeU) > 0.0 ? chart.U.Max : chart.U.Min;
            return new(u, point.Y);
        }

        static double ReadGuessShift(double determinant, double numerator) =>
            Math.Abs(determinant) <= ClippedSeedZero || Math.Abs(numerator) <= ClippedSeedZero ||
                Math.Abs(determinant) <= Math.Abs(numerator) * ClippedSeedRootZero ? 0.0 : numerator / determinant;
    }

    private Point2d[] ReadNativeClippedUSeamFeet(Point3d target, Bounds2d chart, Point2d primary, ClippedPointJet at,
        SurfacePointQuery mode, double tight)
    {
        var chartDiagonal = Math.Sqrt(chart.Width * chart.Width + chart.Height * chart.Height);
        var reach = 0.001 * chartDiagonal / NativeClippedLength(at.Jet.DerivativeU);
        var lower = primary.X < chart.U.Midpoint;
        var near = new Point2d(lower ? chart.U.Min : chart.U.Max, primary.Y);
        if (Math.Abs(primary.X - near.X) >= reach)
            return [primary];

        // CheckSeams compares both tests against the original primary, even if the near
        // side first replaces it. A successful opposite goes through native UV ordering.
        var score = at.SeamScore(mode);
        if (Math.Abs(primary.X - near.X) > tight &&
            ReadRegularClippedPoint(target, near, SplineKnotSide.Right).SeamScore(mode) <= score)
            primary = near;

        var opposite = new Point2d(lower ? chart.U.Max : chart.U.Min, primary.Y);
        if (!(ReadRegularClippedPoint(target, opposite, SplineKnotSide.Right).SeamScore(mode) < score + ClippedSeedRootZero))
            return [primary];

        var orderScale = (1.0 + primary.X) * ClippedSeedRootZero;
        return primary.X > opposite.X + orderScale ||
            (Math.Abs(primary.X - opposite.X) < orderScale && primary.Y > opposite.Y)
                ? [opposite, primary] : [primary, opposite];
    }

    private ClippedPointJet ReadRegularClippedPoint(Point3d target, Point2d uv, SplineKnotSide side)
    {
        var jet = EvaluateJet(uv.X, uv.Y, side, side);
        return new(jet, jet.Position.OffsetFrom(target));
    }

    private readonly record struct ClippedPointJet(SurfaceDerivatives3d Jet, Vector3d Gap)
    {
        private double G => NativeClippedDot(Gap, Jet.DerivativeV) / Math.Max(0.0001, NativeClippedLength(Jet.DerivativeV));
        public double F => NativeClippedDot(Gap, Jet.DerivativeU) / Math.Max(0.0001, NativeClippedLength(Jet.DerivativeU));
        public double GapLength => NativeClippedLength(Gap);
        public bool IsRegular
        {
            get
            {
                var u = NativeClippedDot(Jet.DerivativeU, Jet.DerivativeU);
                var v = NativeClippedDot(Jet.DerivativeV, Jet.DerivativeV);
                return u > 0.0 && v > 0.0 && !(u < v / 1e8 && u < 1.2e-8) && !(v < u / 1e8 && v < 1.2e-8);
            }
        }

        public bool Converged(double zone) => GapLength < zone || Math.Abs(F) + Math.Abs(G) < zone;

        public double SeamScore(SurfacePointQuery mode) =>
            mode == SurfacePointQuery.Normal ? Math.Abs(F) + Math.Abs(G) : GapLength;

        public double GuessScore(SurfacePointQuery mode) => mode == SurfacePointQuery.Normal
            ? Math.Abs(NativeClippedDot(Gap, UnitOrVertical(Jet.DerivativeU))) +
              Math.Abs(NativeClippedDot(Gap, UnitOrVertical(Jet.DerivativeV))) : GapLength;

        private static Vector3d UnitOrVertical(Vector3d tangent)
        {
            var length = NativeClippedLength(tangent);
            return length > ClippedSeedZero ? new(tangent.X / length, tangent.Y / length, tangent.Z / length) : new(0, 0, 1);
        }
    }

    private static bool TryClippedUvStep(ClippedPointJet at, out Vector2d step)
    {
        var su = at.Jet.DerivativeU;
        var sv = at.Jet.DerivativeV;
        var u2 = NativeClippedDot(su, su);
        var uv = NativeClippedDot(su, sv);
        var v2 = NativeClippedDot(sv, sv);
        var f = -NativeClippedDot(su, at.Gap);
        var g = -NativeClippedDot(sv, at.Gap);
        var determinant = u2 * v2 - uv * uv;
        var uStep = f * v2 - g * uv;
        var vStep = u2 * g - uv * f;
        if (determinant == 0.0 || Math.Abs(determinant) < Math.Abs(uStep) * ClippedSeedZero ||
            Math.Abs(determinant) < Math.Abs(vStep) * ClippedSeedZero)
        {
            step = default;
            return false;
        }
        step = new(uStep / determinant, vStep / determinant);
        return true;
    }

    private static double NativeClippedDot(Vector3d a, Vector3d b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
    private static double NativeClippedLength(Vector3d a) => Math.Sqrt(NativeClippedDot(a, a));
}
