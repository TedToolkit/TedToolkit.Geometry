// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts first_order and twists in SolidCore's blend_corner/mixed/algebra.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

internal readonly record struct MixedCornerSide(HomogeneousBSplineCurve Boundary, HomogeneousBSplineCurve? Direction,
    HomogeneousBSplineCurve? AlternateTangent = null);

internal sealed record MixedCornerRibbon(HomogeneousBSplineCurve Boundary, HomogeneousBSplineCurve? Direction,
    HomogeneousBSplineCurve? AlternateTangent, CoonsRibbonEndpoint Start, CoonsRibbonEndpoint End)
{
    internal HomogeneousCoonsBoundary CreateCoonsBoundary() =>
        HomogeneousCoonsBoundary.FromHermiteRibbon(Boundary,
            Direction ?? throw new ArgumentException("A round ribbon requires a transverse direction."),
            Start, End, AlternateTangent);
}

internal static partial class MixedRoundCorner
{
    private readonly record struct RibbonEnd(int Side, int End)
    {
        internal int Index => 2 * Side + End;
    }

    private readonly record struct RibbonJoin(RibbonEnd First, RibbonEnd Second);

    private readonly record struct RibbonBasis(HomogeneousPoint3d Position, HomogeneousPoint3d BoundaryTangent,
        HomogeneousPoint3d Tangent, HomogeneousPoint3d TangentRate, HomogeneousPoint3d Direction,
        HomogeneousPoint3d DirectionRate, HomogeneousPoint3d SharedRate);

    // Both patches supply the two U-running sides followed by the two V-running sides, in Coons argument order.
    // The lower patch's first V side is the upper patch's first U side.
    internal static bool TrySolveRibbons(ReadOnlySpan<MixedCornerSide> sides, HomogeneousBSplineCurve planarDirection,
        HomogeneousBSplineCurve seamDirection, double modelScale, [NotNullWhen(true)] out MixedCornerRibbon[]? ribbons, out double seamRate)
    {
        if (sides.Length != 8)
            throw new ArgumentException("A mixed corner requires four sides for each of its two patches.", nameof(sides));
        if (!(modelScale > 0 && double.IsFinite(modelScale)))
            throw new ArgumentOutOfRangeException(nameof(modelScale));
        ribbons = null;
        seamRate = 0;
        var bases = new RibbonBasis[16];
        for (var i = 0; i < sides.Length; i++)
            for (var end = 0; end < 2; end++)
            {
                var side = sides[i];
                var (point, first, second) = side.Boundary.EvaluateHomogeneousJet(end);
                var (tangent, tangentRate) = (first, second);
                if (side.AlternateTangent is { } alternate)
                    (tangent, tangentRate, _) = alternate.EvaluateHomogeneousJet(end);
                var direction = IsSharedRibbon(i) ? (end == 0 ? planarDirection : seamDirection) :
                    side.Direction ?? throw new ArgumentException("Each unshared ribbon requires a transverse direction.", nameof(sides));
                var (d, dRate, _) = direction.EvaluateHomogeneousJet(end);
                var sharedRate = IsSharedRibbon(i) && end == 0 ? seamDirection.EvaluateHomogeneousJet(0).First : default;
                bases[2 * i + end] = new(point, first, tangent, tangentRate, d, dRate, sharedRate);
            }

        ReadOnlySpan<RibbonJoin> shared =
        [
            new(new(0, 0), new(2, 0)), new(new(4, 0), new(6, 0)),
            new(new(1, 0), new(2, 1)), new(new(4, 1), new(7, 0)),
        ];
        ReadOnlySpan<RibbonJoin> outside =
        [
            new(new(0, 1), new(3, 0)), new(new(1, 1), new(3, 1)),
            new(new(5, 0), new(6, 1)), new(new(5, 1), new(7, 1)),
        ];
        var coefficients = new Vector3d[16];
        foreach (var join in shared)
            if (!FitFirstPartials(join))
                return false;
        foreach (var join in outside)
            if (!FitFirstPartials(join))
                return false;

        var rates = new Vector3d[16];
        if (!TryFitRibbonTwists(shared, bases, coefficients, rates, modelScale, sharedRate: true, out var k) || !(k > 0))
            return false;
        for (var i = 0; i < outside.Length; i++)
            if (!TryFitRibbonTwists(outside.Slice(i, 1), bases, coefficients, rates, modelScale, sharedRate: false, out _))
                return false;

        var sharedDirection = CombineSharedRibbonDirections(planarDirection, seamDirection, k);
        ribbons = new MixedCornerRibbon[sides.Length];
        for (var i = 0; i < sides.Length; i++)
        {
            var start = 2 * i;
            var end = start + 1;
            var direction = sides[i].Direction;
            if (IsSharedRibbon(i))
            {
                direction = sharedDirection;
                // The end at the original vertex was solved per unit of the seam component.
                coefficients[end] = coefficients[end] with { Z = coefficients[end].Z / k };
                rates[end] = rates[end] with { Z = rates[end].Z / k };
            }
            ribbons[i] = new(sides[i].Boundary, direction!, sides[i].AlternateTangent,
                new(coefficients[start], rates[start]), new(coefficients[end], rates[end]));
        }
        seamRate = k;
        return true;

        bool FitFirstPartials(RibbonJoin join)
        {
            var a = join.First.Index;
            var b = join.Second.Index;
            return TryFitRibbonEnd(bases[a], bases[b].BoundaryTangent, modelScale, out coefficients[a]) &&
                TryFitRibbonEnd(bases[b], bases[a].BoundaryTangent, modelScale, out coefficients[b]);
        }
    }

    private static bool IsSharedRibbon(int index) => index is 2 or 4;

    private static bool TryFitRibbonEnd(RibbonBasis basis, HomogeneousPoint3d target, double scale, out Vector3d coefficients)
    {
        coefficients = default;
        var matrix = new DenseMatrix(4, 3);
        SetRibbonColumns(matrix, 0, 0, basis, 1);
        Span<double> right = [target.Numerator.X, target.Numerator.Y, target.Numerator.Z, target.Weight];
        Span<double> solved = stackalloc double[3];
        if (!TrySolveRibbonSystem(matrix, right, 1e-9 * scale, solved))
            return false;
        coefficients = ReadCoefficients(solved);
        return true;
    }

    private static bool TryFitRibbonTwists(ReadOnlySpan<RibbonJoin> joins, RibbonBasis[] bases, Vector3d[] coefficients,
        Vector3d[] rates, double scale, bool sharedRate, out double k)
    {
        k = 0;
        var unknowns = 6 * joins.Length + (sharedRate ? 1 : 0);
        var matrix = new DenseMatrix(4 * joins.Length, unknowns);
        var rhs = new double[matrix.RowCount];
        for (var i = 0; i < joins.Length; i++)
        {
            AddTerm(joins[i].First.Index, 4 * i, 6 * i, 1);
            AddTerm(joins[i].Second.Index, 4 * i, 6 * i + 3, -1);
        }

        Span<double> solution = stackalloc double[unknowns];
        if (!TrySolveRibbonSystem(matrix, rhs, 1e-8 * scale, solution))
            return false;
        for (var i = 0; i < joins.Length; i++)
        {
            rates[joins[i].First.Index] = ReadCoefficients(solution[(6 * i)..]);
            rates[joins[i].Second.Index] = ReadCoefficients(solution[(6 * i + 3)..]);
        }
        if (sharedRate)
            k = solution[^1];
        return true;

        void AddTerm(int end, int row, int column, double sign)
        {
            var basis = bases[end];
            var value = coefficients[end];
            SetRibbonColumns(matrix, row, column, basis, sign);
            for (var axis = 0; axis < 4; axis++)
            {
                if (sharedRate)
                    matrix[row + axis, unknowns - 1] += sign * value.Z * Coordinate(basis.SharedRate, axis);
                rhs[row + axis] -= sign * (value.X * Coordinate(basis.BoundaryTangent, axis) +
                    value.Y * Coordinate(basis.TangentRate, axis) + value.Z * Coordinate(basis.DirectionRate, axis));
            }
        }
    }

    private static void SetRibbonColumns(DenseMatrix matrix, int firstRow, int firstColumn, RibbonBasis basis, double sign)
    {
        for (var axis = 0; axis < 4; axis++)
        {
            matrix[firstRow + axis, firstColumn] = sign * Coordinate(basis.Position, axis);
            matrix[firstRow + axis, firstColumn + 1] = sign * Coordinate(basis.Tangent, axis);
            matrix[firstRow + axis, firstColumn + 2] = sign * Coordinate(basis.Direction, axis);
        }
    }

    private static double Coordinate(HomogeneousPoint3d value, int axis) => axis switch
    {
        0 => value.Numerator.X,
        1 => value.Numerator.Y,
        2 => value.Numerator.Z,
        _ => value.Weight,
    };

    private static Vector3d ReadCoefficients(ReadOnlySpan<double> values) => new(values[0], values[1], values[2]);

    private static bool TrySolveRibbonSystem(DenseMatrix matrix, ReadOnlySpan<double> rhs, double tolerance, Span<double> solution)
    {
        // The twist equations have more columns than rows. Factor their transpose and exchange the singular vectors.
        var underdetermined = matrix.RowCount < matrix.ColumnCount;
        var factor = underdetermined ? matrix.Transpose() : matrix;
        if (!factor.TryFactorSvd(out var svd))
            return false;
        var input = underdetermined ? svd.GetRightVectors() : svd.GetLeftVectors();
        var output = underdetermined ? svd.GetLeftVectors() : svd.GetRightVectors();
        var largest = 0d;
        foreach (var singular in svd.SingularValues)
            largest = Math.Max(largest, singular);
        solution.Clear();
        // The native rank gate is 1e-14 on eigenvalues of the normal matrix.
        var cutoff = largest * 1e-7;
        for (var column = 0; column < svd.SingularValues.Length; column++)
        {
            var singular = svd.SingularValues[column];
            if (!(singular > cutoff))
                continue;
            var weight = 0d;
            for (var i = 0; i < rhs.Length; i++)
                weight += input[i, column] * rhs[i];
            weight /= singular;
            for (var i = 0; i < solution.Length; i++)
                solution[i] += output[i, column] * weight;
        }
        var fitted = matrix.Multiply(solution);
        var residual = 0d;
        for (var i = 0; i < fitted.Length; i++)
            residual = double.Hypot(residual, fitted[i] - rhs[i]);
        return residual <= tolerance;
    }
}
