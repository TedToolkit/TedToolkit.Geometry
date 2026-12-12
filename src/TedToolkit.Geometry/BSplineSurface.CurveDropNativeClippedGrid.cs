// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports the regular spline retry grid and terminal U-boundary normalization from
// solidcore d8b62e4fedef39826d12e5956c7ebcd4402c23e6, surface/surface_point_solve/p1.rs–p3.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Refines a failed local normal guess using the native spline control-net retry grids.</summary>
    /// <remarks>
    /// The input is the pre-solve refined guess and its original rough triangle cell. Call this only
    /// after the first local normal solve fails. The returned seed has moved far enough for a retry.
    /// </remarks>
    private bool TryRefineNativeClippedNormalGrid(Point3d target, Bounds2d chart, Point2d refinedGuess,
        int indexU, int indexV, out Point2d restart)
    {
        const int gridDivisions = 5;
        const double nativeBigDouble = 1e20;
        var min = chart.Clamp(GetGrevilleCoordinates(Math.Max(0, indexU - 1), Math.Max(0, indexV - 1)));
        var max = chart.Clamp(GetGrevilleCoordinates(Math.Min(ControlPointCountU - 1, indexU + 1),
            Math.Min(ControlPointCountV - 1, indexV + 1)));
        var subdomain = new Bounds2d(min, max);
        var best = refinedGuess;
        var bestScore = Score(best);
        var gridBest = refinedGuess;
        var gridScore = nativeBigDouble;
        var maxStepSquared = (0.10 * 0.10) * (chart.Width * chart.Width + chart.Height * chart.Height);

        for (var pass = 0; pass < 3; pass++)
        {
            for (var u = 0; u <= gridDivisions; u++)
            {
                var atU = subdomain.U.Evaluate((double)u / gridDivisions);
                for (var v = 0; v <= gridDivisions; v++)
                {
                    var point = new Point2d(atU, subdomain.V.Evaluate((double)v / gridDivisions));
                    var score = Score(point);
                    if (TryClippedUvStep(ReadRegularClippedPoint(target, point, SplineKnotSide.Right), out var stride))
                    {
                        var moved = chart.Clamp(new(point.X + stride.X, point.Y + stride.Y));
                        var movedScore = Score(moved);
                        if (stride.LengthSquared > maxStepSquared &&
                            TryClippedUvStep(ReadRegularClippedPoint(target, moved, SplineKnotSide.Right), out var nextStride))
                        {
                            var next = chart.Clamp(new(moved.X + nextStride.X, moved.Y + nextStride.Y));
                            var nextScore = Score(next);
                            if (nextScore < movedScore)
                            {
                                moved = next;
                                movedScore = nextScore;
                            }
                        }
                        if (movedScore < score)
                        {
                            point = moved;
                            score = movedScore;
                        }
                    }
                    if (score < gridScore)
                    {
                        gridBest = point;
                        gridScore = score;
                    }
                }
            }

            if (pass == 2)
                break;
            if (gridScore < bestScore)
            {
                best = gridBest;
                bestScore = gridScore;
            }
            var du = subdomain.Width / gridDivisions;
            var dv = subdomain.Height / gridDivisions;
            subdomain = new Bounds2d(chart.Clamp(new(gridBest.X - du, gridBest.Y - dv)),
                chart.Clamp(new(gridBest.X + du, gridBest.Y + dv)));
        }

        restart = gridScore > bestScore ? best : gridBest;
        var delta = restart.OffsetFrom(refinedGuess);
        return Math.Abs(delta.X) > ClippedSeedRootZero || Math.Abs(delta.Y) > ClippedSeedRootZero ||
            delta.LengthSquared > ClippedSeedRootZero * ClippedSeedRootZero;

        // CalcFuncVal's explicit first derivative uses the left jet. CheckBadGuessStride uses
        // its separate SurfaceEval default jet, matching the right-sided evaluation above.
        double Score(Point2d uv) => ReadRegularClippedPoint(target, uv, SplineKnotSide.Left).GuessScore(SurfacePointQuery.Normal);
    }

    /// <summary>Solves a regular interior-V terminal normal step on exactly one closed U side.</summary>
    /// <remarks>
    /// The caller retains ordinary local iterations. This covers the terminal branch of FindNextStep
    /// followed by ConvergedOnBoundary and the optional cross-seam step of LocalPointSolve_1.
    /// </remarks>
    private bool TryReadNativeClippedNormalUExit(Point3d target, Bounds2d chart, Point2d seed,
        double surfaceZone, bool hasOwner, out Point2d result)
    {
        result = default;
        var low = seed.X == chart.U.Min;
        var tight = ClippedSeedZero * (1.0 + target.MaximumMagnitude);
        var localLoose = hasOwner ? surfaceZone : 100.0 * ClippedSeedRootZero;
        if ((!low && seed.X != chart.U.Max) || seed.Y <= chart.V.Min + localLoose || seed.Y >= chart.V.Max - localLoose)
            return false;

        var current = ReadRegularClippedPoint(target, seed, SplineKnotSide.Right);
        if (!current.IsRegular || current.Converged(ClippedSeedZero / 1000.0) ||
            !TryClippedUvStep(current, out var step) || !PointsOut(step.X))
            return false;

        var iso = CreateIsoCurveAtU(seed.X);
        if (iso.SolveLocalPoint(target, seed.Y, new(), chart.V) is not { } foot)
            return false;
        var boundaryUv = new Point2d(seed.X, foot.Parameters.Min);
        var boundary = ReadRegularClippedPoint(target, boundaryUv, SplineKnotSide.Right);
        if (!boundary.IsRegular || boundaryUv.Y <= chart.V.Min + localLoose || boundaryUv.Y >= chart.V.Max - localLoose)
            return false;

        var uv = seed;
        if (AlongResidual(boundary) < AlongResidual(current))
        {
            uv = boundaryUv;
            current = boundary;
        }
        var su = boundary.Jet.DerivativeU;
        var signedResidual = NativeClippedDot(current.Gap, su);
        if (NativeClippedDot(su, su) + NativeClippedDot(current.Gap, boundary.Jet.DerivativeUU) < 0.0)
            signedResidual = -signedResidual;
        if (!(low ? signedResidual > -tight : signedResidual < tight) || current.Converged(tight) ||
            AlongResidual(current) >= tight || !TryClippedUvStep(current, out step) || !PointsOut(step.X))
            return false;

        // SnapToBoundaries leaves this exact U bound and interior V untouched. LocalPointSolve_1
        // crosses the seam only if the gap exceeds its loose tolerance.
        if (current.GapLength > localLoose)
        {
            var seam = FindSeam(uv, hasOwner ? surfaceZone : SurfaceNeighborhoodTolerance);
            if (seam.Directions != SurfaceSeamDirections.U || seam.OppositeParameters.Length != 1)
                return false;
            uv = seam.OppositeParameters[0];
            if (uv.X != (low ? chart.U.Max : chart.U.Min))
                return false;
            current = ReadRegularClippedPoint(target, uv, SplineKnotSide.Right);
        }
        if (!current.IsRegular || !current.Converged(localLoose))
            return false;

        result = uv;
        return true;

        // The measured branch pushes past even the positive tight threshold. This also qualifies
        // the negative-threshold boundary probes preceding the terminal step in the native solver.
        bool PointsOut(double du) => low ? du < -tight : du > tight;

        static double AlongResidual(ClippedPointJet at) => Math.Abs(NativeClippedDot(at.Gap, at.Jet.DerivativeV) /
            Math.Max(0.0001, NativeClippedLength(at.Jet.DerivativeV)));
    }

    /// <summary>Applies the final global Normalize boundary gate and checked U-seam ordering.</summary>
    /// <remarks>The candidate has already satisfied the regular local Normal convergence test.</remarks>
    private bool TryReadNativeClippedNormalResult(Point3d target, Bounds2d chart, Point2d result, double callerZone,
        out Point2d[] feet)
    {
        feet = [];
        var current = ReadRegularClippedPoint(target, result, SplineKnotSide.Right);
        if (!current.IsRegular)
            return false;
        if (TryClippedUvStep(current, out var step) &&
            ((result.X < chart.U.Min + ClippedSeedZero && step.X < -callerZone) ||
             (result.X > chart.U.Max - ClippedSeedZero && step.X > callerZone) ||
             (result.Y < chart.V.Min + ClippedSeedZero && step.Y < -callerZone) ||
             (result.Y > chart.V.Max - ClippedSeedZero && step.Y > callerZone)))
            return false;
        feet = ReadNativeClippedUSeamFeet(target, chart, result, current, SurfacePointQuery.Normal,
            ClippedSeedZero * (1.0 + target.MaximumMagnitude));
        return true;
    }
}
