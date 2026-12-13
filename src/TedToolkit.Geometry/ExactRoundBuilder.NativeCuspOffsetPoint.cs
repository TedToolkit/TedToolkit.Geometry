// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/fillet_solver/p4.rs::{c3_trace_start,c6_compute_point_values}
// and the constant-radius, unclipped path of blend/fillet_solver/p3.rs::step_solve.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private readonly record struct NativeCuspOffsetCarrier(ISurface3d Form, Bounds2d Chart, ISurface3d? Zero = null,
        BSplineSurface? PreparedStart = null, SurfaceParameterAxis PreparedRotation = SurfaceParameterAxis.V,
        double RotationBoundary = 0);
    private readonly record struct NativeCuspOffsetJet(Point3d Point, Vector3d U, Vector3d V, Vector3d Normal);

    private const double NativeCuspTraceZero = 1e-12;

    // The caller installs the trace's actual extended analytic charts and held through points.
    // At a tangent through point WR-603 passes the chord on the first offset surface.
    private static bool TryReadNativeCuspStart(NativeCuspOffsetCarrier first, NativeCuspOffsetCarrier second,
        Point2d firstUv, Point2d secondUv, Point2d nextOnFirst, double tolerance,
        CancellationToken cancellationToken, out NativeCuspOffsetStation station)
    {
        station = default;
        if (!TryReadCuspOffsetJet(first, firstUv, out var a) || !TryReadCuspOffsetJet(second, secondUv, out var b) ||
            !TryReadCuspOffsetJet(first, nextOnFirst, out var next))
            return false;
        var chord = next.Point.OffsetFrom(a.Point);
        return chord.Length > tolerance && TryReadNativeCuspOffsetPoint(first, second, firstUv, secondUv, chord, 1,
            tolerance, cancellationToken, out station, preparedStart: true);
    }

    private static bool TryReadNativeCuspOffsetPoint(NativeCuspOffsetCarrier first, NativeCuspOffsetCarrier second,
        Point2d firstUv, Point2d secondUv, Vector3d? previous, double direction, double tolerance,
        CancellationToken cancellationToken, out NativeCuspOffsetStation station, bool preparedStart = false)
    {
        station = default;
        if (!TryReadCuspOffsetJet(first, firstUv, out var a, preparedStart) ||
            !TryReadCuspOffsetJet(second, secondUv, out var b, preparedStart))
            return false;
        var line = a.Normal.Cross(b.Normal).Scale(direction);
        if (line.LengthSquared < 10000 * NativeCuspTraceZero * NativeCuspTraceZero)
        {
            if (previous is not { } chord || !chord.TryNormalizeDirection(out var start) ||
                !TryReadCuspRates(a, b, firstUv, secondUv, start, out var ra, out var rb))
                return false;
            var near = new NativeCuspOffsetStation(0, a.Point, start, ra, rb);
            const double step = 1e-3;
            var foundForward = TryStepNativeCuspOffsets(first, second, near, step, tolerance, cancellationToken,
                out var forwardFirst, out var forwardSecond);
            var foundBackward = TryStepNativeCuspOffsets(first, second, near, -step, tolerance, cancellationToken,
                out var backwardFirst, out var backwardSecond);
            if (!foundForward && !foundBackward)
                return false;
            var f = foundForward ? forwardFirst : backwardFirst;
            var g = foundForward ? forwardSecond : backwardSecond;
            if (!TryReadCuspOffsetJet(first, f, out var movedFirst) || !TryReadCuspOffsetJet(second, g, out var movedSecond))
                return false;
            var average = new Point3d((movedFirst.Point.X + movedSecond.Point.X) / 2,
                (movedFirst.Point.Y + movedSecond.Point.Y) / 2, (movedFirst.Point.Z + movedSecond.Point.Z) / 2);
            var difference = foundForward ? average.OffsetFrom(a.Point) : a.Point.OffsetFrom(average);
            line = new(difference.X / step, difference.Y / step, difference.Z / step);
            var steppedDirection = movedFirst.Normal.Cross(movedSecond.Normal).Scale(direction);
            if (steppedDirection.LengthSquared < NativeCuspTraceZero * NativeCuspTraceZero)
                return false;
            if (steppedDirection.Dot(line) < 0)
                line = line.Scale(-1);
        }
        if (!line.TryNormalizeDirection(out var derivative) ||
            !TryReadCuspRates(a, b, firstUv, secondUv, derivative, out var firstRail, out var secondRail))
            return false;
        var normalAngle = NativeCuspAngle(a.Normal, b.Normal);
        station = new(0, a.Point, derivative, firstRail, secondRail, Math.Min(normalAngle, Math.PI - normalAngle));
        return true;
    }

    private static bool TryReadCuspOffsetJet(NativeCuspOffsetCarrier side, Point2d uv, out NativeCuspOffsetJet jet,
        bool preparedStart = false)
    {
        jet = default;
        if (!side.Chart.Contains(uv))
            return false;
        var (point, du, dv) = preparedStart && side.Form is OffsetSurface3d offset &&
            TryEvaluatePreparedCuspBoundary(side, uv, out var basis)
                ? OffsetSurface3d.EvaluateOffset(basis, offset.Distance)
                : side.Form.EvaluateWithDerivatives(uv.X, uv.Y);
        if (!point.IsFinite || !du.Cross(dv).TryNormalizeDirection(out var normal))
            return false;
        jet = new(point, du, dv, normal);
        return true;
    }

    private static bool TryEvaluatePreparedCuspBoundary(NativeCuspOffsetCarrier side, Point2d uv,
        out SurfaceDerivatives3d basis)
    {
        basis = default;
        if (side.PreparedStart is not { } spline || !spline.ActiveSurfaceBounds.Contains(uv))
            return false;
        var alongU = side.PreparedRotation == SurfaceParameterAxis.U;
        var coordinate = alongU ? uv.X : uv.Y;
        var boundary = side.RotationBoundary;
        if (Math.Abs(coordinate - boundary) >= NativeCuspTraceZero * (1 + Math.Abs(boundary)))
            return false;
        basis = spline.EvaluateJet(alongU ? boundary : uv.X, alongU ? uv.Y : boundary,
            alongU ? SplineKnotSide.Left : SplineKnotSide.Right,
            alongU ? SplineKnotSide.Right : SplineKnotSide.Left);
        return true;
    }

    private static bool TryReadCuspRates(NativeCuspOffsetJet a, NativeCuspOffsetJet b, Point2d firstUv, Point2d secondUv,
        Vector3d tangent, out NativeCuspRailStation first, out NativeCuspRailStation second)
    {
        first = second = default;
        if (!new SurfaceTangentBasis3d(a.U, a.V).TryProject(tangent, out var u) ||
            !new SurfaceTangentBasis3d(b.U, b.V).TryProject(tangent, out var v))
            return false;
        first = new(firstUv, u);
        second = new(secondUv, v);
        return true;
    }

    private static double NativeCuspAngle(Vector3d a, Vector3d b)
    {
        var dot = a.Dot(b);
        var square = dot * dot / a.LengthSquared / b.LengthSquared;
        if (square < .81)
            return Math.Acos(Math.CopySign(Math.Sqrt(square), dot));
        var cross = a.Cross(b);
        var angle = Math.Asin(Math.Min(1, Math.Sqrt(cross.LengthSquared / a.LengthSquared / b.LengthSquared)));
        return dot < 0 ? Math.PI - angle : angle;
    }

    // StepSolve's local system through the stepped centre plane. The native clipped
    // isocurve and the through-point capture are handled by the trace caller.
    private static bool TryStepNativeCuspOffsets(NativeCuspOffsetCarrier first, NativeCuspOffsetCarrier second,
        NativeCuspOffsetStation at, double step, double tolerance, CancellationToken cancellationToken,
        out Point2d firstUv, out Point2d secondUv)
    {
        firstUv = secondUv = default;
        var nextA = at.FirstRail.Uv.Along(at.FirstRail.Derivative, step);
        var nextB = at.SecondRail.Uv.Along(at.SecondRail.Derivative, step);
        if (!first.Chart.Contains(nextA) || !second.Chart.Contains(nextB))
            return false;
        var origin = at.Center.Along(at.Derivative, step);
        return TrySolveNativeCuspOffsetPlane(first, second, origin, at.Derivative, nextA, nextB,
            tolerance, cancellationToken, out firstUv, out secondUv);
    }

    private static bool TrySolveNativeCuspOffsetPlane(NativeCuspOffsetCarrier first, NativeCuspOffsetCarrier second,
        Point3d origin, Vector3d initialNormal, Point2d firstSeed, Point2d secondSeed, double tolerance,
        CancellationToken cancellationToken, out Point2d firstUv, out Point2d secondUv)
    {
        firstUv = secondUv = default;
        var plane = initialNormal;
        var planeD = -Dot(plane, origin);
        var adjust = false;
        var system = new LocalSolverNd(Equations, new ParameterDomain([first.Chart.U, first.Chart.V, second.Chart.U, second.Chart.V]),
            new()
            {
                DesiredAccuracy = NativeCuspTraceZero * NativeCuspTraceZero,
                MaximumIterations = 30,
                BoundaryPolicy = LocalSystemBoundaryPolicy.TotalHits,
                MaximumTotalBoundaryHits = 8,
            });
        Span<double> result = stackalloc double[4];
        ReadOnlySpan<double> seed = [firstSeed.X, firstSeed.Y, secondSeed.X, secondSeed.Y];
        if (!system.Solve(seed, tolerance, result).HasSolution)
        {
            adjust = true;
            if (!system.Solve(seed, tolerance, result).HasSolution)
                return false;
        }
        firstUv = new(result[0], result[1]);
        secondUv = new(result[2], result[3]);
        return true;

        bool Equations(ReadOnlySpan<double> x, Span<double> residual, DenseMatrix? jacobian, ParameterDomain? domain,
            out LocalSystemEvaluation evaluation)
        {
            evaluation = default;
            cancellationToken.ThrowIfCancellationRequested();
            if (!TryReadCuspOffsetJet(first, new(x[0], x[1]), out var a) ||
                !TryReadCuspOffsetJet(second, new(x[2], x[3]), out var b))
                return false;
            if (adjust)
            {
                var midpoint = new Point3d((a.Point.X + b.Point.X) / 2, (a.Point.Y + b.Point.Y) / 2, (a.Point.Z + b.Point.Z) / 2);
                var other = a.Normal.Cross(b.Normal);
                plane = other.Dot(plane) < 0 ? other.Scale(-1) : other;
                planeD = -Dot(plane, midpoint);
            }
            var gap = a.Point.OffsetFrom(b.Point);
            residual[0] = Dot(plane, a.Point) + planeD;
            residual[1] = gap.X;
            residual[2] = gap.Y;
            residual[3] = gap.Z;
            if (jacobian is not null)
            {
                jacobian[0, 0] = plane.Dot(a.U);
                jacobian[0, 1] = plane.Dot(a.V);
                jacobian[0, 2] = 0;
                jacobian[0, 3] = 0;
                SetRow(1, a.U.X, a.V.X, b.U.X, b.V.X);
                SetRow(2, a.U.Y, a.V.Y, b.U.Y, b.V.Y);
                SetRow(3, a.U.Z, a.V.Z, b.U.Z, b.V.Z);
            }
            var conversion = (NativeCuspTraceZero / 10) * (1 + a.Point.MaximumMagnitude);
            evaluation = new(gap.MaximumMagnitude < conversion && Math.Abs(residual[0]) < conversion);
            return true;

            void SetRow(int i, double a0, double a1, double b0, double b1)
            {
                jacobian![i, 0] = a0;
                jacobian[i, 1] = a1;
                jacobian[i, 2] = -b0;
                jacobian[i, 3] = -b1;
            }
        }

        static double Dot(Vector3d normal, Point3d p) => normal.Dot(new Vector3d(p.X, p.Y, p.Z));
    }
}
