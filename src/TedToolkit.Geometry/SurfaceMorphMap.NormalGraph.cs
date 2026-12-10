// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Supports the outward normal layer in SolidCore's deform/brep.rs dome regression.

using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class SurfaceMorphMap
{
    internal bool TryReadNormalGraph([NotNullWhen(true)] out NormalGraph? graph)
    {
        graph = null;
        var unit = new Bounds2d(0, 0, 1, 1);
        ReadOnlySpan<double> quadraticKnots = [0, 0, 0, 1, 1, 1];
        if (_directional is not null || _options is not { OffsetMode: SurfaceMorphOffsetMode.NormalToNormal, Scale: 1,
                SwapUV: false, FlipU: false, FlipV: false, BaseForward: true, TargetForward: true } ||
            _baseSurface is not PlanarSurface3d plane || plane.AxisU != new Vector3d(1, 0, 0) || plane.AxisV != new Vector3d(0, 1, 0) ||
            _targetSurface is not BSplineSurface { DegreeU: 2, DegreeV: 2, Weights.IsEmpty: true } spline ||
            _targetDomain != unit || spline.ActiveSurfaceBounds != unit ||
            !spline.KnotsU.SequenceEqual(quadraticKnots) || !spline.KnotsV.SequenceEqual(quadraticKnots) ||
            !TryReadGraphAxis(plane.Origin.X, _baseDomain.U, out var x, out var middleX) ||
            !TryReadGraphAxis(plane.Origin.Y, _baseDomain.V, out var y, out var middleY))
            return false;

        // The projected target net must be the exact affine grid of the base rectangle.
        ReadOnlySpan<double> xs = [x.Min, middleX, x.Max];
        ReadOnlySpan<double> ys = [y.Min, middleY, y.Max];
        for (var u = 0; u < xs.Length; u++)
        for (var v = 0; v < ys.Length; v++)
        {
            var control = spline.ControlPoints[u * ys.Length + v];
            if (control.X != xs[u] || control.Y != ys[v])
                return false;
        }

        graph = new(spline, x, y, plane.Origin.Z);
        return true;

        static bool TryReadGraphAxis(double origin, ParameterInterval range, out ParameterInterval physical, out double middle)
        {
            physical = default;
            middle = default;
            if (!TryExactGraphSum(origin, range.Min, out var lower) || !TryExactGraphSum(origin, range.Max, out var upper) ||
                !TryExactGraphSum(range.Max, -range.Min, out var width) ||
                !TryExactGraphSum(upper, -lower, out var physicalWidth) || !(width > 0 && width == physicalWidth) ||
                lower * .5 * 2 != lower || upper * .5 * 2 != upper || !TryExactGraphSum(lower * .5, upper * .5, out middle))
                return false;
            physical = new(lower, upper);
            return true;
        }

        static bool TryExactGraphSum(double a, double b, out double sum)
        {
            sum = a + b;
            var bHigh = sum - a;
            return double.IsFinite(sum) && (a - (sum - bHigh)) + (b - bHigh) == 0;
        }
    }

    internal sealed class NormalGraph
    {
        private readonly BSplineSurface _target;
        private readonly ParameterInterval _x;
        private readonly ParameterInterval _y;
        private readonly double _baseHeight;
        private readonly Interval _duDx;
        private readonly Interval _dvDy;

        internal NormalGraph(BSplineSurface target, ParameterInterval x, ParameterInterval y, double baseHeight)
        {
            (_target, _x, _y, _baseHeight) = (target, x, y, baseHeight);
            _duDx = ((Interval)1).TightDivide(x.Length);
            _dvDy = ((Interval)1).TightDivide(y.Length);
        }

        internal bool TryProveInjective(Bounds3d sourceHull, out double curvatureUpper, out double margin)
        {
            curvatureUpper = margin = default;
            var unit = new Interval(0, 1);
            if (!TryReadSourceHull(sourceHull, out var hull) || !TryReadGraphJet(unit, unit, order: 2, out var jet))
                return false;
            var (xx, xy, yy) = ReadHessian(jet);
            if (!xx.IsFinite || !xy.IsFinite || !yy.IsFinite)
                return false;

            // Gershgorin bounds the largest physical height-Hessian eigenvalue.
            // A positive graph curvature is bounded by the same nonnegative number.
            curvatureUpper = Math.Max(0, ((Interval)Math.Max(xx.High, yy.High)).TightAdd(xy.Magnitude).High);
            if (!double.IsFinite(curvatureUpper))
                return false;
            var height = hull.Z.TightSubtract(_baseHeight);
            margin = ((Interval)1).TightSubtract(((Interval)height.High).TightMultiply(curvatureUpper)).Low;
            // Semiconcavity gives each outward normal point a unique nearest generator:
            // |G(q) - (G(p) + h n(p))|² - h² >= (1 - h K) |q - p|².
            return double.IsFinite(margin) && margin > 0;
        }

        internal bool TryPrepareFit(Bounds3d sourceHull, [NotNullWhen(true)] out Fit? fit)
        {
            fit = null;
            if (!TryReadSourceHull(sourceHull, out var hull))
                return false;
            fit = new(this, hull);
            return true;
        }

        internal bool TryFitBoxCaps(Bounds3d sourceHull, double tolerance, CancellationToken token,
            [NotNullWhen(true)] out BSplineSurface? bottom, [NotNullWhen(true)] out BSplineSurface? top)
        {
            bottom = top = null;
            var (min, max) = (sourceHull.Min, sourceHull.Max);
            if (min.X != _x.Min || max.X != _x.Max || min.Y != _y.Min || max.Y != _y.Max || min.Z != _baseHeight)
                return false;

            // The published top uses the source box's exact constant positive normal height.
            var height = ((Interval)max.Z).TightSubtract(_baseHeight);
            if (!(height.Low > 0 && height.Low == height.High) ||
                !_target.TryFitNormalOffset(height.Low, tolerance, out top, out _, token))
                return false;
            bottom = _target;
            return true;
        }

        private bool TryReadSourceHull(Bounds3d sourceHull, out RoundedVector3d hull) =>
            TryReadBox(sourceHull, out hull) && _x.Min <= hull.X.Low && hull.X.High <= _x.Max &&
            _y.Min <= hull.Y.Low && hull.Y.High <= _y.Max && _baseHeight <= hull.Z.Low;

        private bool TryReadGraphJet(Interval u, Interval v, int order, out SurfaceCertification.GapSurfaceJet jet) =>
            SurfaceCertification.TryReadGapSurfaceJet(_target, u, v, order, out jet, useDifferenceNets: true);

        private (Interval Xx, Interval Xy, Interval Yy) ReadHessian(SurfaceCertification.GapSurfaceJet jet) =>
            (jet.UU.Z.TightMultiply(_duDx.Square()), jet.UV.Z.TightMultiply(_duDx.TightMultiply(_dvDy)),
             jet.VV.Z.TightMultiply(_dvDy.Square()));

        // The hull is an independent enclosure of all actual points of one source primitive.
        // Fit callers pass its rounded position jets, which may overrun that hull at chart rims.
        internal sealed class Fit(NormalGraph graph, RoundedVector3d hull)
        {
            internal bool TryEnclosePosition(RoundedVector3d source, out RoundedVector3d mapped) =>
                TryEnclose(source, includeJacobian: false, out mapped, out _);

            internal bool TryEnclosePositionAndJacobian(RoundedVector3d source, out RoundedVector3d mapped,
                out SurfaceMorphJacobianBounds jacobian) => TryEnclose(source, includeJacobian: true, out mapped, out jacobian);

            private bool TryEnclose(RoundedVector3d source, bool includeJacobian, out RoundedVector3d mapped,
                out SurfaceMorphJacobianBounds jacobian)
            {
                mapped = default;
                jacobian = default;
                if (!IsFiniteBox(source))
                    return false;
                source = new(Intersect(source.X, hull.X), Intersect(source.Y, hull.Y), Intersect(source.Z, hull.Z));
                if (!IsFiniteBox(source))
                    return false;

                var unit = new Interval(0, 1);
                var u = Intersect(source.X.TightSubtract(graph._x.Min).TightMultiply(graph._duDx), unit);
                var v = Intersect(source.Y.TightSubtract(graph._y.Min).TightMultiply(graph._dvDy), unit);
                if (!u.IsFinite || !v.IsFinite || !graph.TryReadGraphJet(u, v, includeJacobian ? 2 : 1, out var jet))
                    return false;

                var x = jet.U.Z.TightMultiply(graph._duDx);
                var y = jet.V.Z.TightMultiply(graph._dvDy);
                var g = new RoundedVector3d(source.X, source.Y, jet.Position.Z);
                var w = new RoundedVector3d(Negate(x), Negate(y), 1);
                var length = w.ScaledLength();
                length = new(Math.Max(1, length.Low), length.High);
                if (!length.IsFinite)
                    return false;
                var inverseLength = ((Interval)1).TightDivide(length);
                var n = w * inverseLength;
                var h = source.Z.TightSubtract(graph._baseHeight);
                h = new(Math.Max(0, h.Low), h.High);
                if (!h.IsFinite)
                    return false;
                mapped = g + n * h;
                if (!mapped.IsFinite)
                    return false;
                if (!includeJacobian)
                    return true;

                var (xx, xy, yy) = graph.ReadHessian(jet);
                var wx = new RoundedVector3d(Negate(xx), Negate(xy), 0);
                var wy = new RoundedVector3d(Negate(xy), Negate(yy), 0);
                var nx = (wx - n * n.Dot(wx)) * inverseLength;
                var ny = (wy - n * n.Dot(wy)) * inverseLength;
                var jx = new RoundedVector3d(1, 0, x) + nx * h;
                var jy = new RoundedVector3d(0, 1, y) + ny * h;
                if (!jx.IsFinite || !jy.IsFinite || !n.IsFinite)
                    return false;
                jacobian = new(ToBounds(jx), ToBounds(jy), ToBounds(n));
                return true;
            }

            private static Interval Intersect(Interval a, Interval b) => new(Math.Max(a.Low, b.Low), Math.Min(a.High, b.High));

            private static bool IsFiniteBox(RoundedVector3d box) => box.X.IsFinite && box.Y.IsFinite && box.Z.IsFinite;

            private static Interval Negate(Interval a) => new(-a.High, -a.Low);
        }
    }
}
