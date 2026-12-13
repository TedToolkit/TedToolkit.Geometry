// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts boundary participation in SolidCore's intersect/topology_solver/p2.rs::brep_point_solve.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct AffineBoundaryLift(Bounds2d Domain, RoundedVector3d Origin,
        RoundedVector3d AcrossU, RoundedVector3d AcrossV)
    {
        internal static bool TryCreate(BSplineSurface surface, out AffineBoundaryLift lift)
        {
            lift = default;
            if (surface.DegreeU != 1 || surface.DegreeV != 1 ||
                !IsSingleClampedSpan(surface.KnotsU) || !IsSingleClampedSpan(surface.KnotsV) ||
                !surface.Weights.IsEmpty && surface.Weights.IndexOfAnyExcept(surface.Weights[0]) >= 0)
                return false;
            var controls = surface.ControlPoints;
            var a = controls[0];
            var b = controls[1];
            var c = controls[2];
            var d = controls[3];
            if (!IsAffine(a.X, b.X, c.X, d.X) || !IsAffine(a.Y, b.Y, c.Y, d.Y) || !IsAffine(a.Z, b.Z, c.Z, d.Z))
                return false;
            var origin = new RoundedVector3d(a);
            lift = new(surface.ActiveSurfaceBounds, origin, new RoundedVector3d(c) - origin, new RoundedVector3d(b) - origin);
            return true;

            static bool IsAffine(double a, double b, double c, double d) => AffineCurveBounds.AreSignedProductsZero(
                [(a, 1, false), (d, 1, false), (b, 1, true), (c, 1, true)]);
        }

        internal RoundedSplineControl Map(RoundedSplineControl uv)
        {
            var u = uv.X.TightSubtract(uv.Weight.TightMultiply(Domain.Min.X)) /
                ((RoundedInterval)Domain.Max.X).TightSubtract(Domain.Min.X);
            var v = uv.Y.TightSubtract(uv.Weight.TightMultiply(Domain.Min.Y)) /
                ((RoundedInterval)Domain.Max.Y).TightSubtract(Domain.Min.Y);
            var point = Origin * uv.Weight + AcrossU * u + AcrossV * v;
            return new(point.X, point.Y, point.Z, uv.Weight);
        }

        internal bool Closes(Point2d first, Point2d last)
        {
            var scale = Math.Max(1, Domain.MaximumMagnitude);
            return first.OffsetFrom(last).Length <= (64 * 2.220446049250313e-16) * scale;
        }
    }

    private readonly record struct AffineProjectedTrim(ICurve3d Parameters, BSplineSurface Surface) : ICurve3d
    {
        public double DomainStart => Parameters.DomainStart;
        public double DomainEnd => Parameters.DomainEnd;

        public Point3d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right)
        {
            var uv = Parameters.Evaluate(parameter, side);
            return Surface.Evaluate(uv.X, uv.Y);
        }

        public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side)
        {
            var uv = Parameters.EvaluateJet(parameter, side);
            var (point, du, dv) = Surface.EvaluateWithDerivatives(uv.Position.X, uv.Position.Y);
            return new(point, du.Scale(uv.FirstDerivative.X).Add(dv.Scale(uv.FirstDerivative.Y)),
                du.Scale(uv.SecondDerivative.X).Add(dv.Scale(uv.SecondDerivative.Y)));
        }
    }
}
