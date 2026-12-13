// SPDX-FileCopyrightText: Copyright (c) 2026 The SolidCore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the regular one-crossing branch of curve/curve/p7.rs and the local solve and
// smaller-gap retries of curve/curve/p3.rs::local_curve_intersect and p5.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private readonly record struct NativeSweepCurveLeaf(ParameterInterval Range, double TurningAngle);

    // Global candidate discovery identifies the relevant leaf pair. Only the source
    // one-crossing branch orders the chord guess, the two Newton equations and retries.
    internal static bool TryReplayNativeSweepCurveContact(BSplineCurve guide, BSplineCurve boundary,
        ParameterInterval boundaryRange, SplineCurveIntersection crossing, double tolerance,
        out (double Guide, double Boundary) contact, CancellationToken cancellationToken)
    {
        contact = default;
        var guideRange = new ParameterInterval(guide.DomainStart, guide.DomainEnd);
        if (!TryReadNativeSweepCurveLeaf(guide, guideRange, crossing.FirstParameter, out var first, cancellationToken) ||
            !TryReadNativeSweepCurveLeaf(boundary, boundaryRange, crossing.SecondParameter, out var second, cancellationToken))
            return false;

        var a = guide.Evaluate(first.Range.Min, SplineKnotSide.Left);
        var b = boundary.Evaluate(second.Range.Min, SplineKnotSide.Left);
        var du = guide.Evaluate(first.Range.Max, SplineKnotSide.Left).OffsetFrom(a);
        var dv = boundary.Evaluate(second.Range.Max, SplineKnotSide.Left).OffsetFrom(b);
        if (!TryReadAcuteSweepAngle(du, dv, out var angle))
            return false;
        var turning = first.TurningAngle + second.TurningAngle;
        var angleZero = 100 * SweepEffectiveZero * (1 + Math.Max(du.MaximumMagnitude, dv.MaximumMagnitude));
        var hasOneCrossing = turning < 100 * SweepEffectiveZero
            ? Math.Min(Math.Sqrt(du.LengthSquared), Math.Sqrt(dv.LengthSquared)) * angle > tolerance
            : 0.99 * (angle * (180 / Math.PI)) > turning + angleZero;
        if (!hasOneCrossing)
            return false;

        var firstChord = new Line3d(a, du);
        var secondChord = new Line3d(b, dv);
        var fractions = firstChord.TryGetClosestParameters(secondChord, out var found) ? found : (0.5, 0.5);
        double[] guess = [At(first.Range, fractions.Item1), At(second.Range, fractions.Item2)];
        var domain = new ParameterDomain([first.Range, second.Range]);
        Span<double> result = stackalloc double[2];
        var solvingMinimum = false;
        var intersectionSolver = new LocalSolverNd(Evaluate, domain, new LocalSystemOptions
            { DesiredAccuracy = SweepEffectiveZero / 10, BoundaryPolicy = LocalSystemBoundaryPolicy.AllCoordinates });
        if (!intersectionSolver.Solve(guess, 2 * tolerance, result).HasSolution)
            return false;
        var u = result[0];
        var v = result[1];
        var deviation = Gap(u, v);
        if (!(deviation < tolerance))
            return false;

        if (deviation > SweepEffectiveZero && (Math.Abs(u - guess[0]) > SweepSquareRootEffectiveZero ||
            Math.Abs(v - guess[1]) > SweepSquareRootEffectiveZero))
        {
            if (intersectionSolver.Solve([u, v], 2 * tolerance, result).HasSolution)
                TryKeepCloser(result);
        }
        if (deviation > SweepEffectiveZero &&
            !SweepParametersAreSame(first.Range.Min, first.Range.Max) && !SweepParametersAreSame(second.Range.Min, second.Range.Max))
        {
            solvingMinimum = true;
            var minimumSolver = new LocalSolverNd(Evaluate, domain, new LocalSystemOptions
                { DesiredAccuracy = SweepEffectiveZero / 10, BoundaryPolicy = LocalSystemBoundaryPolicy.TotalHits, MaximumTotalBoundaryHits = 8 });
            var minimum = minimumSolver.Solve([u, v], tolerance, result);
            if (minimum.HasSolution || minimum.Outcome == LocalSolveOutcome.OutOfBounds)
                TryKeepCloser(result);
        }

        // The tangent cleanup, endpoint and multiple-contact branches retain their own
        // producer. This result still belongs to the same regular interior leaf pair.
        var finalGuide = guide.EvaluateJet(u, SplineKnotSide.Left);
        var finalBoundary = boundary.EvaluateJet(v, SplineKnotSide.Left);
        if (!TryReadAcuteSweepAngle(finalGuide.FirstDerivative, finalBoundary.FirstDerivative, out var finalAngle) ||
            deviation > SweepEffectiveZero && finalAngle < 2 * (Math.PI / 180) ||
            !(first.Range.Min + SweepEffectiveZero < u && u < first.Range.Max - SweepEffectiveZero &&
                second.Range.Min + SweepEffectiveZero < v && v < second.Range.Max - SweepEffectiveZero))
            return false;
        contact = (u, v);
        return true;

        double Gap(double t, double s) => Math.Sqrt(guide.Evaluate(t, SplineKnotSide.Left)
            .OffsetFrom(boundary.Evaluate(s, SplineKnotSide.Left)).LengthSquared);

        void TryKeepCloser(ReadOnlySpan<double> proposed)
        {
            var gap = Gap(proposed[0], proposed[1]);
            if (gap < deviation)
                (u, v, deviation) = (proposed[0], proposed[1], gap);
        }

        bool Evaluate(ReadOnlySpan<double> parameters, Span<double> equations, DenseMatrix? jacobian, ParameterDomain? active,
            out LocalSystemEvaluation evaluation)
        {
            _ = active;
            cancellationToken.ThrowIfCancellationRequested();
            evaluation = default;
            var p = guide.EvaluateJet(parameters[0], SplineKnotSide.Left);
            var q = boundary.EvaluateJet(parameters[1], SplineKnotSide.Left);
            var gap = p.Position.OffsetFrom(q.Position);
            var gapSquared = gap.LengthSquared;
            var tangent = p.FirstDerivative;
            var other = q.FirstDerivative;
            var length1 = Math.Sqrt(tangent.LengthSquared);
            var length2 = Math.Sqrt(other.LengthSquared);
            if (!(length1 > SweepEffectiveZero && length2 > SweepEffectiveZero) ||
                gapSquared < 0.01 && (!TryReadAcuteSweepAngle(tangent, other, out var tangency) || tangency < .001 * (Math.PI / 180)))
                return false;

            if (solvingMinimum)
            {
                equations[0] = tangent.Dot(gap);
                equations[1] = other.Dot(gap);
                var squaredZero = SweepEffectiveZero * SweepEffectiveZero;
                // The displacement branch of FindCcNormalEnfo is inapplicable for
                // the nonzero regular gap for which this recovery was requested.
                if (gapSquared < squaredZero)
                    return false;
                evaluation = new(equations[0] * equations[0] / gapSquared < squaredZero &&
                    equations[1] * equations[1] / gapSquared < squaredZero);
                if (jacobian is not null)
                {
                    var mixed = -tangent.Dot(other);
                    jacobian[0, 0] = p.SecondDerivative.Dot(gap) + tangent.Dot(tangent);
                    jacobian[0, 1] = mixed;
                    jacobian[1, 0] = -mixed;
                    jacobian[1, 1] = q.SecondDerivative.Dot(gap) - other.Dot(other);
                }
                return true;
            }

            var unit1 = tangent.Divide(length1);
            var unit2 = other.Divide(length2);
            equations[0] = gap.Dot(unit1);
            equations[1] = gap.Dot(unit2);
            evaluation = new(NeedsRefinement: Math.Sqrt(gapSquared) >= SweepEffectiveZero *
                (1 + Math.Max(p.Position.MaximumMagnitude, q.Position.MaximumMagnitude)));
            if (jacobian is not null)
            {
                var j11 = tangent.Dot(unit1);
                var j22 = -other.Dot(unit2);
                var derivative1 = p.SecondDerivative.Subtract(unit1.Scale(unit1.Dot(p.SecondDerivative))).Divide(length1);
                var derivative2 = q.SecondDerivative.Subtract(unit2.Scale(unit2.Dot(q.SecondDerivative))).Divide(length2);
                jacobian[0, 0] = j11 + Math.Max(gap.Dot(derivative1), -j11 / 2);
                jacobian[0, 1] = -other.Dot(unit1);
                jacobian[1, 0] = tangent.Dot(unit2);
                jacobian[1, 1] = j22 + Math.Min(gap.Dot(derivative2), -j22 / 2);
            }
            return true;
        }

        static double At(ParameterInterval range, double t) =>
            t <= 0 ? range.Min : t >= 1 ? range.Max : range.Min + t * range.Length;
    }

    private static bool TryReadNativeSweepCurveLeaf(BSplineCurve curve, ParameterInterval active, double near,
        out NativeSweepCurveLeaf leaf, CancellationToken cancellationToken)
    {
        leaf = default;
        if (curve.Weights.ContainsAnyExcept(1d) || !(active.Min < near && near < active.Max))
            return false;
        var all = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        var chord = ReadNativeSweepFiveChordLength(curve, all) / Math.Min(250, 30d * (curve.Knots.Length - 1));
        var bezier = Array.Find(curve.GetBezierSpans(), candidate => candidate.DomainStart < near && near < candidate.DomainEnd);
        if (bezier is null)
            return false;
        double angle;
        while (!NativeSweepCurveLeafIsSmall(bezier, chord, out angle))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var width = bezier.DomainEnd - bezier.DomainStart;
            var middle = (bezier.DomainStart + bezier.DomainEnd) / 2;
            if (width < SweepSquareRootEffectiveZero || width / 2 < 0.0001 * all.Length || near == middle)
                return false;
            var (lower, upper) = bezier.Split(middle);
            bezier = near < middle ? lower : upper;
        }
        var window = new ParameterInterval(bezier.DomainStart, bezier.DomainEnd);
        if (!window.TryIntersect(active, out window) || !(window.Min < near && near < window.Max))
            return false;
        leaf = new(window, angle * 180 / Math.PI);
        return true;
    }

    private static bool TryReadAcuteSweepAngle(Vector3d a, Vector3d b, out double angle)
    {
        angle = 0;
        var aa = a.LengthSquared;
        var bb = b.LengthSquared;
        if (!(aa >= SweepEffectiveZero * SweepEffectiveZero && bb >= SweepEffectiveZero * SweepEffectiveZero))
            return false;
        var dot = a.Dot(b);
        var c = dot * dot / aa / bb;
        angle = c < .81 ? Math.Acos(Math.Sqrt(c)) : Math.Asin(Math.Sqrt(a.Cross(b).LengthSquared / aa / bb));
        return double.IsFinite(angle);
    }
}
