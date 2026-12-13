// SPDX-FileCopyrightText: Copyright (c) 2026 The SolidCore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts intersect/surface_tracer.rs::find_boundary_start_points_base, curve/curve/p3.rs
// ::CurvePropertyGs::local_solve_branch_with_note, and curve/curve/p4.rs::SilhouetteVector.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private readonly record struct NativeSweepCurveProperty(double Parameter, double Function);

    internal bool TryFindNativeSweepBoundarySeed(Bounds2d domain, double tolerance, out Point2d seed,
        CancellationToken cancellationToken)
    {
        seed = default;
        if (!Weights.IsEmpty)
            return false;
        var sites = new List<(Point2d Point, int Side)>(2);
        for (var side = 0; side < 4; side++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var fixedU = side % 2 == 0;
            var limits = fixedU ? domain.U : domain.V;
            var fixedParameter = side < 2 ? limits.Min : limits.Max;
            var iso = fixedU ? CreateIsoCurveAtU(fixedParameter, domain.V) : CreateIsoCurveAtV(fixedParameter, domain.U);
            if (!TryReadNativeSweepCurveProperties(iso, out var roots, cancellationToken))
                return false;
            foreach (var root in roots)
            {
                var guess = fixedU ? new Point2d(fixedParameter, root.Parameter) : new Point2d(root.Parameter, fixedParameter);
                if (!TryReadNativeSweepNormalZ(guess, out var initial) ||
                    !TryRefineNativeSweepBoundarySeed(guess, domain, tolerance, out var refined, cancellationToken) ||
                    !TryReadNativeSweepNormalZ(refined, out var residual))
                    return false;
                var accepted = Math.Abs(residual) < Math.Abs(initial) ? refined : guess;
                if (sites.Exists(item => Math.Abs(item.Point.X - accepted.X) < SweepEffectiveZero &&
                    Math.Abs(item.Point.Y - accepted.Y) < SweepEffectiveZero))
                    continue;
                sites.Add((accepted, side));
            }
        }
        if (sites is not [var first, var last] || first.Side == last.Side)
            return false;
        seed = last.Point; // Trace starts by popping the latest accepted boundary site.
        return true;
    }

    private static bool TryReadNativeSweepCurveProperties(BSplineCurve curve, out List<NativeSweepCurveProperty> roots,
        CancellationToken cancellationToken)
    {
        roots = [];
        var baseSpans = curve.GetBezierSpans();
        if (baseSpans.Length == 0 || curve.Degree < 2 || curve.Weights.ContainsAnyExcept(1d))
            return false;
        var interval = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        // GetNumberNaturalKnots includes knot repetitions in the source cache.
        var chord = ReadNativeSweepFiveChordLength(curve, interval) / Math.Min(250, 30d * (curve.Knots.Length - 1));
        var stack = new Stack<BSplineCurve>(baseSpans.AsEnumerable().Reverse());
        var solver = new LocalSolver1d(Evaluate);
        var passes = 0;
        ReadOnlySpan<double> guesses = [0.5, 0, 1, 0.25, 0.75];
        while (stack.TryPop(out var bezier))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (++passes > 1 << 16)
                return false;
            var leaf = new ParameterInterval(bezier.DomainStart, bezier.DomainEnd);
            var acceptSpan = leaf.Length / 2 < 0.0001 * interval.Length;
            if (!acceptSpan && !NativeSweepCurveLeafIsSmall(bezier, chord, out _))
            {
                var (lower, upper) = bezier.Split((leaf.Min + leaf.Max) / 2);
                stack.Push(upper);
                stack.Push(lower);
                continue;
            }

            var direct = 0;
            for (var i = 0; i < guesses.Length; i++)
            {
                var fraction = guesses[i];
                var guess = fraction == 0 ? leaf.Min : fraction == 1 ? leaf.Max : leaf.Min + fraction * leaf.Length;
                var solution = solver.Solve(guess, SweepSquareRootEffectiveZero, leaf, SweepEffectiveZero * SweepEffectiveZero);
                if (solution.Outcome == LocalSolveOutcome.EvaluationFailed)
                    continue;
                if (!solution.HasSolution)
                {
                    if (i == 0)
                        break;
                    continue;
                }
                var root = new NativeSweepCurveProperty(solution.Parameter, solution.Value);
                if (Math.Abs(root.Parameter - guess) <= SweepEffectiveZero && ++direct >= 3)
                    return false; // The caller handles whole-boundary and interval solutions.
                var existing = roots.FindIndex(candidate =>
                    Math.Abs(candidate.Parameter - root.Parameter) <= Math.Max(.0001 * interval.Length,
                        100 * SweepEffectiveZero * (1 + Math.Abs(candidate.Parameter))) &&
                    Math.Abs(candidate.Function - root.Function) <= SweepSquareRootEffectiveZero);
                if (existing < 0)
                    roots.Add(root);
                else if (root.Function < roots[existing].Function)
                    roots[existing] = root;
            }
        }
        roots.Sort(static (a, b) => a.Parameter.CompareTo(b.Parameter));
        return true;

        bool Evaluate(double parameter, bool signalErrors, out LocalFunctionSample sample)
        {
            _ = signalErrors;
            return TryReadNativeSweepCurveProperty(curve, parameter, out sample);
        }
    }

    private static double ReadNativeSweepFiveChordLength(BSplineCurve curve, ParameterInterval interval)
    {
        var last = curve.Evaluate(interval.Min, SplineKnotSide.Left);
        var length = 0d;
        for (var i = 1; i <= 5; i++)
        {
            var next = curve.Evaluate(i == 5 ? interval.Max : interval.Min + (i / 5d) * interval.Length, SplineKnotSide.Left);
            length += Math.Sqrt(next.OffsetFrom(last).LengthSquared);
            last = next;
        }
        return length;
    }

    private static bool NativeSweepCurveLeafIsSmall(BSplineCurve bezier, double chord, out double total)
    {
        const double angle = 15 * Math.PI / 180;
        var controls = bezier.ControlPoints;
        var basis = controls[^1].OffsetFrom(controls[0]);
        var basisSquared = basis.LengthSquared;
        total = 0;
        if (basisSquared < SweepEffectiveZero * SweepEffectiveZero)
            return false;
        var last = default(Vector3d);
        for (var i = 1; i < controls.Length; i++)
        {
            var distance = controls[i].OffsetFrom(controls[0]);
            var foot = controls[0].Along(basis, distance.Dot(basis) / basisSquared);
            if (controls[i].OffsetFrom(foot).LengthSquared > chord * chord)
                return false;
            var leg = controls[i].OffsetFrom(controls[i - 1]);
            var length = Math.Sqrt(leg.LengthSquared);
            if (length < SweepEffectiveZero * (1 + controls[i].MaximumMagnitude))
                continue;
            var unit = leg.Divide(length);
            if (last.LengthSquared > SweepEffectiveZero * SweepEffectiveZero)
                total += Math.Acos(Math.Clamp(last.Dot(unit), -1, 1));
            if (total > angle)
                return false;
            last = unit;
        }
        return true;
    }

    private static bool TryReadNativeSweepCurveProperty(BSplineCurve curve, double t, out LocalFunctionSample sample)
    {
        sample = default;
        var jet = curve.EvaluateJet(t, SplineKnotSide.Left);
        var first = jet.FirstDerivative;
        var second = jet.SecondDerivative;
        if (first.LengthSquared < SweepEffectiveZero || Math.Abs(first.Z) < SweepSquareRootEffectiveZero ||
            second.LengthSquared < SweepEffectiveZero || !TryUnitNativeSweepVector(first, out var a) ||
            !TryUnitNativeSweepVector(second, out var b))
            return false;
        var cross = a.Cross(b);
        if (cross.LengthSquared < SweepEffectiveZero)
            return false;
        var da = UnitDerivative(first, second);
        var db = UnitDerivative(second, jet.ThirdDerivative ?? default);
        var f = cross.Cross(a).Z;
        var derivative = cross.CrossDerivative(a, a.CrossDerivative(b, da, db), da).Z;
        sample = new(f, derivative);
        return double.IsFinite(f) && double.IsFinite(derivative);

        static Vector3d UnitDerivative(Vector3d value, Vector3d derivative)
        {
            var magnitude = Math.Sqrt(value.LengthSquared);
            var unit = value.Divide(magnitude);
            return derivative.Subtract(unit.Scale(unit.Dot(derivative))).Divide(magnitude);
        }
    }
}
