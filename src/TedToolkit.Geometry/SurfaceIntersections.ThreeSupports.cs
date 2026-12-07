// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts LocalSssSolution and SssIntersectEnfo in surface/surface/p3.rs.

namespace TedToolkit.Geometry;

/// <summary>Represents a bounded surface and the seed for a local intersection.</summary>
/// <param name="Surface">The supporting surface.</param>
/// <param name="Domain">The finite positive-area search rectangle.</param>
/// <param name="Parameters">The initial coordinates inside the rectangle.</param>
public readonly record struct SurfaceIntersectionSeed(ISurface3d Surface, Bounds2d Domain, Point2d Parameters);

/// <summary>Represents a common point of three surfaces with one witness in each chart.</summary>
/// <param name="Point">The point on the first surface.</param>
/// <param name="FirstParameters">The witness on the first surface.</param>
/// <param name="SecondParameters">The witness on the second surface.</param>
/// <param name="ThirdParameters">The witness on the third surface.</param>
/// <param name="Gap">The largest model-space distance between any two witnesses.</param>
public readonly record struct ThreeSurfaceIntersection(Point3d Point, Point2d FirstParameters, Point2d SecondParameters,
    Point2d ThirdParameters, double Gap);

public static partial class SurfaceIntersections
{
    /// <summary>Finds a common point near three supplied surface parameters.</summary>
    /// <param name="first">The bounded search and starting point on the first surface.</param>
    /// <param name="second">The bounded search and starting point on the second surface.</param>
    /// <param name="third">The bounded search and starting point on the third surface.</param>
    /// <param name="intersection">The three resolved witnesses on success.</param>
    /// <param name="tolerance">The finite positive maximum distance between any two witnesses.</param>
    /// <param name="cancellationToken">Cancels the local solve.</param>
    /// <returns>True when a common point with regular surface tangents is found in the supplied rectangles.</returns>
    /// <remarks>The solve uses six parameters. The result is local to the supplied seeds.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A surface, its domain, a seed, or the tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryIntersectThreeSurfaces(SurfaceIntersectionSeed first, SurfaceIntersectionSeed second,
        SurfaceIntersectionSeed third, out ThreeSurfaceIntersection intersection, double tolerance = 1e-6,
        CancellationToken cancellationToken = default)
    {
        ValidateSectionTolerance(tolerance);
        ValidateSeed(first, nameof(first));
        ValidateSeed(second, nameof(second));
        ValidateSeed(third, nameof(third));
        cancellationToken.ThrowIfCancellationRequested();
        intersection = default;

        var seeds = new[] { first, second, third };
        var domain = new ParameterDomain([first.Domain.U, first.Domain.V, second.Domain.U, second.Domain.V,
            third.Domain.U, third.Domain.V]);
        Span<double> start = [first.Parameters.X, first.Parameters.Y, second.Parameters.X, second.Parameters.Y,
            third.Parameters.X, third.Parameters.Y];
        Span<double> answer = stackalloc double[6];
        var solver = new LocalSolverNd(ReadEquations, domain, new()
        {
            DesiredAccuracy = Math.Min(1e-13, tolerance),
            BoundaryPolicy = LocalSystemBoundaryPolicy.TotalHits,
            MaximumTotalBoundaryHits = 8,
        });
        var status = solver.Solve(start, tolerance, answer);
        if (!status.HasSolution ||
            !TryReadSupport(first, new(answer[0], answer[1]), out var a) ||
            !TryReadSupport(second, new(answer[2], answer[3]), out var b) ||
            !TryReadSupport(third, new(answer[4], answer[5]), out var c))
            return false;

        var gap = Math.Max(a.Point.OffsetFrom(b.Point).Length,
            Math.Max(a.Point.OffsetFrom(c.Point).Length, b.Point.OffsetFrom(c.Point).Length));
        if (!(gap <= tolerance))
            return false;
        intersection = new(a.Point, new(answer[0], answer[1]), new(answer[2], answer[3]), new(answer[4], answer[5]), gap);
        return true;

        bool ReadEquations(ReadOnlySpan<double> parameters, Span<double> f, DenseMatrix? jacobian,
            ParameterDomain? _, out LocalSystemEvaluation evaluation)
        {
            cancellationToken.ThrowIfCancellationRequested();
            evaluation = default;
            Span<SurfaceTangentPair> jets = stackalloc SurfaceTangentPair[3];
            for (var i = 0; i < jets.Length; i++)
                if (!TryReadSupport(seeds[i], new(parameters[2 * i], parameters[2 * i + 1]), out jets[i]))
                    return false;

            WriteBlock(0, 2, jets[0], jets[1], f, jacobian);
            WriteBlock(3, 4, jets[0], jets[2], f, jacobian);
            return true;
        }
    }

    private static void ValidateSeed(SurfaceIntersectionSeed seed, string name)
    {
        if (seed.Surface is null || !(seed.Domain.Width > 0 && seed.Domain.Height > 0 &&
            double.IsFinite(seed.Domain.Width) && double.IsFinite(seed.Domain.Height)) || !seed.Domain.Contains(seed.Parameters) ||
            seed.Surface is BSplineSurface spline && (!spline.ActiveSurfaceBounds.Contains(seed.Domain.Min) ||
                !spline.ActiveSurfaceBounds.Contains(seed.Domain.Max)))
            throw new ArgumentOutOfRangeException(name);
    }

    private static bool TryReadSupport(SurfaceIntersectionSeed seed, Point2d uv, out SurfaceTangentPair result)
    {
        result = default;
        if (!seed.Domain.Contains(uv))
            return false;
        try
        {
            var (point, u, v) = seed.Surface is BSplineSurface spline
                ? spline.EvaluateWithDerivatives(uv.X, uv.Y, SplineKnotSide.Left, SplineKnotSide.Left)
                : seed.Surface.EvaluateWithDerivatives(uv.X, uv.Y);
            if (!point.IsFinite || !u.IsFinite || !v.IsFinite || u.Length < 1e-12 || v.Length < 1e-12)
                return false;
            u = Snap(u);
            v = Snap(v);
            if (!(u.Cross(v).Length >= 1e-8))
                return false;
            result = new(point, u, v);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentOutOfRangeException)
        {
            return false;
        }

        static Vector3d Snap(Vector3d tangent) => new(Zero(tangent.X), Zero(tangent.Y), Zero(tangent.Z));
        static double Zero(double value) => Math.Abs(value) < 1e-12 ? 0 : value;
    }

    private static void WriteBlock(int row, int otherColumn, SurfaceTangentPair first, SurfaceTangentPair other,
        Span<double> residual, DenseMatrix? jacobian)
    {
        var difference = first.Point.OffsetFrom(other.Point);
        residual[row] = difference.X;
        residual[row + 1] = difference.Y;
        residual[row + 2] = difference.Z;
        if (jacobian is null)
            return;
        var zeroColumn = otherColumn == 2 ? 4 : 2;
        Column(0, first.U);
        Column(1, first.V);
        Column(otherColumn, other.U.Scale(-1));
        Column(otherColumn + 1, other.V.Scale(-1));
        Column(zeroColumn, default);
        Column(zeroColumn + 1, default);

        void Column(int column, Vector3d vector)
        {
            jacobian[row, column] = vector.X;
            jacobian[row + 1, column] = vector.Y;
            jacobian[row + 2, column] = vector.Z;
        }
    }

    private readonly record struct SurfaceTangentPair(Point3d Point, Vector3d U, Vector3d V);
}
