// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts PatternPoint from SolidCraft's crates/sketch/src/solver.rs.

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private static void ValidatePatternPoints(SketchSolveRequest2d request, CancellationToken cancellationToken)
    {
        foreach (var relation in request.PatternPoints)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)relation.Seed >= (uint)request.Points.Length || (uint)relation.Copy >= (uint)request.Points.Length ||
                relation.Seed == relation.Copy || relation.Center < -1 || relation.Center >= request.Points.Length ||
                !(Math.Abs(relation.Angle) <= Math.Tau) || !IsCoordinateValid(relation.Offset.X) || !IsCoordinateValid(relation.Offset.Y) ||
                !ValidDirection(relation.FirstDirection, request.Segments.Length) ||
                !ValidDirection(relation.SecondDirection, request.Segments.Length))
                throw new ArgumentOutOfRangeException(nameof(SketchSolveRequest2d.PatternPoints), "The pattern transform or operand is invalid.");
        }

        static bool ValidDirection(SketchPatternDirection2d? reference, int count) =>
            reference is not { } direction || ((uint)direction.Segment < (uint)count &&
                IsCoordinateValid(direction.Offset.X) && IsCoordinateValid(direction.Offset.Y));
    }

    private readonly record struct PatternPointEquation(BoundPoint Seed, BoundPoint Copy,
        BoundPoint Center, double Sin, double Cos, Vector2d Offset, PatternDirectionEquation? First, PatternDirectionEquation? Second)
    {
        public double Evaluate(double[] values, ComponentJacobian? jacobian, int row, int axis)
        {
            var center = Center.At(values);
            var seed = Seed.At(values).OffsetFrom(center);
            var copy = Copy.At(values).OffsetFrom(center);
            var unit = axis == 0 ? new Vector2d(1, 0) : new Vector2d(0, 1);
            var rotated = axis == 0 ? new Vector2d(Cos, -Sin) : new Vector2d(Sin, Cos);
            if (jacobian is not null)
            {
                Copy.AddDerivative(jacobian, row, unit);
                Seed.AddDerivative(jacobian, row, -rotated);
                Center.AddDerivative(jacobian, row, rotated - unit);
            }

            var delta = copy[axis] - rotated.Dot(seed) - Offset[axis];
            if (First is { } first)
                delta += first.Evaluate(values, jacobian, row, axis);
            if (Second is { } second)
                delta += second.Evaluate(values, jacobian, row, axis);
            return delta;
        }
    }

    private readonly record struct PatternDirectionEquation(BoundSegment Line, Vector2d Offset)
    {
        public double Evaluate(double[] values, ComponentJacobian? jacobian, int row, int axis)
        {
            var direction = Line.Direction(values);
            if (!direction.TryUnitize(out var unit))
                return 0;

            var gradient = axis == 0 ? new Vector2d(-Offset.X, Offset.Y) : new Vector2d(-Offset.Y, -Offset.X);
            var component = gradient.Dot(unit);
            if (jacobian is not null)
                Line.AddDerivative(jacobian, row, (gradient - unit * component) * (1 / direction.Length));
            return component;
        }
    }
}
