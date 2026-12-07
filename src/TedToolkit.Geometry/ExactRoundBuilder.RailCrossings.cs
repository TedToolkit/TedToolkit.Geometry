// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the constant-offset branch of blend/fillet_solver/p2.rs, RailEdgeuseIntersect.

using static TedToolkit.Geometry.CertifiedSplinePartials;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TrySolveRailCrossing(RoundStationSupport first, RoundStationSupport second,
        Func<double, (Point2d Point, Vector2d Tangent)> trim,
        double fraction, Bounds2d otherBounds, double tolerance, CancellationToken cancellationToken,
        out Point3d center, out (Point2d Parameters, Point3d Point) crossing,
        out (Point2d Parameters, Point3d Point) paired, out double solvedFraction)
    {
        center = default;
        crossing = paired = default;
        solvedFraction = default;
        // Substitute the side trim for the crossing contact's two UV unknowns.
        var domain = new ParameterDomain([new(0, 1), GetAxis(alongU: true), GetAxis(alongU: false)]);
        var solver = new LocalSolverNd(Evaluate, domain, new()
        {
            DesiredAccuracy = tolerance * 0.01,
            MaximumIterations = 30,
            BoundaryPolicy = LocalSystemBoundaryPolicy.TotalHits,
            MaximumTotalBoundaryHits = 8,
        });
        Span<double> solution = stackalloc double[3];
        var result = solver.Solve([fraction, second.Seed.X, second.Seed.Y], tolerance, solution);
        if (!result.HasSolution || !ReadContacts(solution, out _, out var a, out var b, out crossing, out paired) ||
            a.Center.Subtract(b.Center).Length > tolerance)
            return false;

        // The crossing's offset center anchors the section to the source edge.
        center = a.Center.AsPoint();
        solvedFraction = solution[0];
        return true;

        ParameterInterval GetAxis(bool alongU)
        {
            if (second.AnalyticExtension is not null ||
                second.Support.Surface is PlanarSurface3d or CylinderSurface3d)
                return ParameterInterval.Unbounded;
            return alongU ? otherBounds.U : otherBounds.V;
        }

        bool Evaluate(ReadOnlySpan<double> x, Span<double> values, DenseMatrix? jacobian,
            ParameterDomain? domain, out LocalSystemEvaluation evaluation)
        {
            cancellationToken.ThrowIfCancellationRequested();
            evaluation = default;
            if (!ReadContacts(x, out var tangent, out var a, out var b, out _, out _))
                return false;
            var residual = a.Center.Subtract(b.Center);
            values[0] = residual.X;
            values[1] = residual.Y;
            values[2] = residual.Z;
            if (jacobian is not null)
            {
                var along = a.Apply(tangent.X, tangent.Y);
                jacobian[0, 0] = along.X;
                jacobian[1, 0] = along.Y;
                jacobian[2, 0] = along.Z;
                jacobian[0, 1] = -b.DerivativeU.X;
                jacobian[1, 1] = -b.DerivativeU.Y;
                jacobian[2, 1] = -b.DerivativeU.Z;
                jacobian[0, 2] = -b.DerivativeV.X;
                jacobian[1, 2] = -b.DerivativeV.Y;
                jacobian[2, 2] = -b.DerivativeV.Z;
            }
            return true;
        }

        bool ReadContacts(ReadOnlySpan<double> x, out Vector2d tangent, out OffsetDifferential a,
            out OffsetDifferential b, out (Point2d Parameters, Point3d Point) start,
            out (Point2d Parameters, Point3d Point) end)
        {
            a = b = default;
            start = end = default;
            tangent = default;
            var (uvA, trimTangent) = trim(x[0]);
            tangent = trimTangent;
            var uvB = new Point2d(x[1], x[2]);
            // Keep the authored seam chart of the crossing trim.
            OffsetBasisExtension? extensionA = null;
            var extensionB = second.AnalyticExtension;
            Span<Vector3d> partials = stackalloc Vector3d[StationCount];
            if (!TryReadStationSupport(first, ref extensionA, ref uvA, 2, partials) ||
                !TryOffsetDifferential(partials, first.Support.SignedOffset, default, out a))
                return false;
            var pointA = partials[0].AsPoint();
            if (!TryReadStationSupport(second, ref extensionB, ref uvB, 2, partials) ||
                !TryOffsetDifferential(partials, second.Support.SignedOffset, default, out b))
                return false;
            start = new(uvA, pointA);
            end = new(uvB, partials[0].AsPoint());
            return true;
        }
    }
}
