// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/fillet_geom/p2.rs::calc_rail_int_edgeuse_with_solvers,
// blend/fillet_standard_solver/p2.rs::cr_initial_body and
// blend/fillet_solver/p1.rs::RailUvCurveIntersectEnfo for a regular pair.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private readonly record struct NativeCuspRailContact(double Parameter, Point2d First, Point2d Second);

    // The corner supplies the side edge's occurrence, its WR-610 continuation,
    // and the original filleted edge's occurrence on the other support. This
    // regular branch uses that occurrence to seed the other support.
    private static bool TryLocateNativeCuspRailContact(Brep body, BrepEdgeId guide, ICurve3d guideOnOther,
        BrepEdge side, ICurve3d preparedSideTrim, ParameterInterval sideChart, bool sideStartsHere,
        NativeCuspOffsetCarrier first, NativeCuspOffsetCarrier second, int railIndex, double radius,
        double approximationTolerance, double sideTolerance, double conversionTolerance,
        CancellationToken cancellationToken, out NativeCuspRailContact contact)
    {
        contact = default;
        var rail = railIndex == 0 ? first : second;
        var other = railIndex == 0 ? second : first;
        var sideClock = side.Interval;
        var lineLength = side.Curve.Evaluate(sideClock.Max).OffsetFrom(side.Curve.Evaluate(sideClock.Min)).Length;
        var near = lineLength > radius / 2 ? radius / lineLength : .01;
        ReadOnlySpan<double> guesses = sideStartsHere
            ? [near, .05, .1, .23, .5, .77, .9, .95, .99]
            : [1 - near, .95, .9, .77, .5, .23, .1, .05, .01];
        Span<double> seed = stackalloc double[5];
        Span<double> result = stackalloc double[5];
        var otherOffset = railIndex == 0 ? 3 : 1;
        var railOffset = railIndex == 0 ? 1 : 3;
        if (other.Zero is not { } otherBase)
            return false;
        var system = new LocalSolverNd(ReadEquations,
            new ParameterDomain([sideChart, rail.Chart.U, rail.Chart.V, other.Chart.U, other.Chart.V]),
            new()
            {
                DesiredAccuracy = NativeCuspTraceZero * NativeCuspTraceZero,
                MaximumIterations = 30,
                BoundaryPolicy = LocalSystemBoundaryPolicy.TotalHits,
                MaximumTotalBoundaryHits = 8,
            });
        foreach (var fraction in guesses)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var t = sideClock.Evaluate(fraction);
            var uv = preparedSideTrim.Evaluate(t);
            if (!TryReadCuspOffsetJet(rail, new(uv.X, uv.Y), out var lifted) ||
                body.ClosestPointOnEdge(guide, lifted.Point, approximationTolerance) is not { EdgeParameter: { } guideT })
                continue;
            var guess = guideOnOther.Evaluate(guideT);
            if (!other.Chart.Contains(new(guess.X, guess.Y)))
                continue;
            var (_, u, v) = otherBase.EvaluateWithDerivatives(guess.X, guess.Y);
            var angle = NativeCuspAngle(u, v) * (180 / Math.PI);
            var uSize = u.MaximumMagnitude;
            var vSize = v.MaximumMagnitude;
            // Near singular parameters the native setup instead runs the
            // global point solve. The regular cylindrical pair has no pole.
            if (angle < 30 || angle > 150 || uSize > 10000 * vSize || vSize > 10000 * uSize)
                continue;

            seed[0] = t;
            seed[1] = uv.X;
            seed[2] = uv.Y;
            seed[3] = guess.X;
            seed[4] = guess.Y;
            if (!system.Solve(seed, approximationTolerance + sideTolerance, result).HasSolution)
                continue;
            contact = new(result[0], new(result[railOffset], result[railOffset + 1]),
                new(result[otherOffset], result[otherOffset + 1]));
            return true;
        }
        return false;

        bool ReadEquations(ReadOnlySpan<double> x, Span<double> f, DenseMatrix? jacobian, ParameterDomain? domain,
            out LocalSystemEvaluation evaluation)
        {
            cancellationToken.ThrowIfCancellationRequested();
            evaluation = default;
            var uv = preparedSideTrim.EvaluateJet(x[0], SplineKnotSide.Right);
            if (!TryReadCuspOffsetJet(first, new(x[railOffset], x[railOffset + 1]), out var a) ||
                !TryReadCuspOffsetJet(second, new(x[otherOffset], x[otherOffset + 1]), out var b) ||
                a.U.LengthSquared < NativeCuspTraceZero * NativeCuspTraceZero ||
                a.V.LengthSquared < NativeCuspTraceZero * NativeCuspTraceZero ||
                b.U.LengthSquared < NativeCuspTraceZero * NativeCuspTraceZero ||
                b.V.LengthSquared < NativeCuspTraceZero * NativeCuspTraceZero)
                return false;
            f[0] = uv.Position.X - x[1];
            f[1] = uv.Position.Y - x[2];
            var gap = a.Point.OffsetFrom(b.Point);
            f[2] = gap.X;
            f[3] = gap.Y;
            f[4] = gap.Z;
            if (jacobian is not null)
            {
                jacobian[0, 0] = uv.FirstDerivative.X;
                jacobian[0, 1] = -1;
                jacobian[0, 2] = 0;
                jacobian[0, 3] = 0;
                jacobian[0, 4] = 0;
                jacobian[1, 0] = uv.FirstDerivative.Y;
                jacobian[1, 1] = 0;
                jacobian[1, 2] = -1;
                jacobian[1, 3] = 0;
                jacobian[1, 4] = 0;
                SetContactRow(2, a.U.X, a.V.X, b.U.X, b.V.X);
                SetContactRow(3, a.U.Y, a.V.Y, b.U.Y, b.V.Y);
                SetContactRow(4, a.U.Z, a.V.Z, b.U.Z, b.V.Z);
            }
            var uvTolerance = conversionTolerance * (1 + uv.Position.MaximumMagnitude);
            var spatialTolerance = conversionTolerance * (1 + a.Point.MaximumMagnitude);
            evaluation = new(Math.Abs(f[0]) < uvTolerance && Math.Abs(f[1]) < uvTolerance &&
                gap.MaximumMagnitude < spatialTolerance);
            return true;

            void SetContactRow(int i, double au, double av, double bu, double bv)
            {
                jacobian![i, 0] = 0;
                jacobian[i, railOffset] = au;
                jacobian[i, railOffset + 1] = av;
                jacobian[i, otherOffset] = -bu;
                jacobian[i, otherOffset + 1] = -bv;
            }
        }
    }
}
