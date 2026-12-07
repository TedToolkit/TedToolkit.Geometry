// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts the tangent-contact refinement in SmCurve::GlobalCurveIntersect, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    private sealed partial class IntersectionPairSolver
    {
        public void SolveTangentNeighborhood(IntersectionHull boxFirst, IntersectionHull boxSecond)
        {
            var u = boxFirst.Domain.Evaluate(.5);
            var v = boxSecond.Domain.Evaluate(.5);
            var a = ReadPairJet(first.Hull.Curve, u);
            var b = ReadPairJet(second.Hull.Curve, v);
            if (!TryParallelDirections(a.FirstDerivative, b.FirstDerivative, out var axis, out _))
                return;
            var curvature = RelativeCurvature(a, b, axis);
            if (!curvature.TryNormalizeDirection(out var normal))
                return;

            // Equal projected coordinates and equal slopes in the relative curvature plane
            // retain rank where the two closest-point equations have become dependent.
            var solver = new LocalSolverNd(EvaluateTangent, new([boxFirst.Domain, boxSecond.Domain]),
                new() { DesiredAccuracy = 8e-16, MaximumIterations = 24, StepCuttingEnabled = true, BoundaryPolicy = LocalSystemBoundaryPolicy.Ignore });
            Span<double> parameters = stackalloc double[2];
            var result = solver.Solve([u, v], 1e-13, parameters);
            if (!result.HasSolution)
                return;
            u = boxFirst.Domain.Clamp(parameters[0]);
            v = boxSecond.Domain.Clamp(parameters[1]);
            a = ReadPairJet(first.Hull.Curve, u);
            b = ReadPairJet(second.Hull.Curve, v);
            var gap = a.Position.OffsetFrom(b.Position);
            if (gap.Length <= worldRoundoff && TryParallelDirections(a.FirstDerivative, b.FirstDerivative, out var tangentA, out var tangentB) &&
                tangentA.Cross(tangentB).Length <= 1e-8)
            {
                Add(u, v, isTangentCenter: true);
                return;
            }

            var bend = RelativeCurvature(a, b, axis).Dot(normal);
            if (!(bend > 0))
                return;
            var separation = gap.Divide(_scale).Dot(normal);
            if (separation >= 0)
            {
                // In three dimensions the plane estimate is only a seed. Check the model-space minimum.
                Solve(boxFirst, boxSecond, u, v);
                return;
            }

            // The osculating separation is negative at the middle of a close pair.
            // Seed refinement on each side without using the acceptance tolerance as a merge distance.
            var shift = Math.Sqrt(-2 * separation / bend);
            var dx = shift / a.FirstDerivative.Divide(_scale).Dot(axis);
            var dy = shift / b.FirstDerivative.Divide(_scale).Dot(axis);
            if (!(double.IsFinite(dx) && double.IsFinite(dy)))
                return;
            Solve(boxFirst, boxSecond, boxFirst.Domain.Clamp(u - dx), boxSecond.Domain.Clamp(v - dy));
            Solve(boxFirst, boxSecond, boxFirst.Domain.Clamp(u + dx), boxSecond.Domain.Clamp(v + dy));

            bool EvaluateTangent(ReadOnlySpan<double> position, Span<double> values, DenseMatrix? jacobian,
                ParameterDomain? domain, out LocalSystemEvaluation evaluation)
            {
                evaluation = default;
                var left = ReadPairJet(first.Hull.Curve, Math.Clamp(position[0], 0, 1));
                var right = ReadPairJet(second.Hull.Curve, Math.Clamp(position[1], 0, 1));
                var d1 = left.FirstDerivative.Divide(_scale);
                var d2 = right.FirstDerivative.Divide(_scale);
                var p1 = d1.Dot(axis);
                var p2 = d2.Dot(axis);
                if (p1 == 0 || p2 == 0)
                    return false;
                var slope1 = d1.Dot(normal) / p1;
                var slope2 = d2.Dot(normal) / p2;
                values[0] = left.Position.OffsetFrom(right.Position).Divide(_scale).Dot(axis);
                values[1] = slope1 - slope2;
                if (jacobian is not null)
                {
                    var dd1 = left.SecondDerivative.Divide(_scale);
                    var dd2 = right.SecondDerivative.Divide(_scale);
                    jacobian[0, 0] = p1;
                    jacobian[0, 1] = -p2;
                    jacobian[1, 0] = (dd1.Dot(normal) - slope1 * dd1.Dot(axis)) / p1;
                    jacobian[1, 1] = -(dd2.Dot(normal) - slope2 * dd2.Dot(axis)) / p2;
                }
                return double.IsFinite(values[0]) && double.IsFinite(values[1]);
            }
        }

        private bool VerifyReducedStationarity(Vector3d a, Vector3d b, Vector3d gap)
        {
            if (!TryParallelDirections(a, b, out var axis, out var other))
                return true;
            var slope = axis.Subtract(other.Divide(other.Dot(axis)));
            var rounding = worldRoundoff * slope.Length + 32 * PointQueryRoundoff * gap.Length;
            // Subtract the tangentially redundant equation before taking the dot product with the gap.
            return Math.Abs(slope.Dot(gap)) <= rounding;
        }

        private double ConditionedResolution(CurveDerivatives3d a, CurveDerivatives3d b)
        {
            if (_scale == 0 || worldRoundoff == 0 || !TryParallelDirections(a.FirstDerivative, b.FirstDerivative, out var u, out var v))
                return worldRoundoff;
            var sine = u.Cross(v).Length;
            var bend = RelativeCurvature(a, b, u).Length;
            var error = worldRoundoff / _scale;
            // Recover the displacement at which a linear or quadratic separation becomes resolvable.
            var discriminator = double.Hypot(sine, Math.Sqrt(2 * error) * Math.Sqrt(bend));
            var resolution = 2 * error / (sine + discriminator);
            return double.IsNaN(resolution) ? worldRoundoff : Math.Max(worldRoundoff, _scale * Math.Min(1e-3, resolution));
        }

        private Vector3d RelativeCurvature(CurveDerivatives3d a, CurveDerivatives3d b, Vector3d axis) =>
            ProjectedCurvature(a, axis).Subtract(ProjectedCurvature(b, axis));

        private Vector3d ProjectedCurvature(CurveDerivatives3d jet, Vector3d axis)
        {
            var velocity = jet.FirstDerivative.Divide(_scale);
            var acceleration = jet.SecondDerivative.Divide(_scale);
            var speed = velocity.Dot(axis);
            return acceleration.Subtract(velocity.Divide(speed).Scale(acceleration.Dot(axis))).Divide(speed).Divide(speed);
        }

        private static bool TryParallelDirections(Vector3d a, Vector3d b, out Vector3d firstUnit, out Vector3d secondUnit)
        {
            firstUnit = secondUnit = default;
            return a.TryNormalizeDirection(out firstUnit) && b.TryNormalizeDirection(out secondUnit) &&
                Math.Abs(firstUnit.Dot(secondUnit)) > .98;
        }
    }
}
