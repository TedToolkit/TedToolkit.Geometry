// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts the pruning predicate for SM_SO_SURFACE_PROJECTED_INTERSECT in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    // Bounds the two normal-alignment equations over a UV rectangle and a spatial control hull.
    internal sealed class NormalProjectionBounds(BSplineSurface surface, double scale, Point3d origin, Point3d? normalOrigin = null)
    {
        private readonly Dictionary<(int U, int V), NormalPatch> _patches = [];
        private readonly Vector3d? _normalOrigin = normalOrigin?.OffsetFrom(origin).Divide(scale);

        public bool MayContainCrossing(Bounds2d uv, Bounds3d spatial)
        {
            var min = spatial.Min.OffsetFrom(origin).Divide(scale);
            var max = spatial.Max.OffsetFrom(origin).Divide(scale);
            var source = new DropIntervals(new(min.X, max.X), new(min.Y, max.Y), new(min.Z, max.Z), default);
            foreach (var (u, spanU) in ReadAxis(surface._knotsU, surface.DegreeU, uv.U))
                foreach (var (v, spanV) in ReadAxis(surface._knotsV, surface.DegreeV, uv.V))
                {
                    if (!_patches.TryGetValue((spanU, spanV), out var patch))
                    {
                        var rectangle = new Bounds2d(surface._knotsU[spanU], surface._knotsV[spanV],
                            surface._knotsU[spanU + 1], surface._knotsV[spanV + 1]);
                        var full = surface.CreateDropPatch(rectangle, spanU, spanV, origin, scale, null);
                        _patches[(spanU, spanV)] = patch = full.CreateNormalPatch(rectangle);
                    }
                    if (patch.MayContainCrossing(u, v, source, _normalOrigin))
                        return true;
                }
            return false;
        }

        private static (ParameterInterval, int)[] ReadAxis(double[] knots, int degree, ParameterInterval range)
        {
            if (range.Length > 0)
                return ReadSpans(knots, degree, range);
            var left = SplineBasis.FindSpan(knots, degree, range.Min, SplineKnotSide.Left);
            var right = SplineBasis.FindSpan(knots, degree, range.Min);
            return left == right ? [(range, left)] : [(range, left), (range, right)];
        }
    }

    private sealed partial class DropPatch
    {
        public NormalPatch CreateNormalPatch(Bounds2d domain) => new(domain,
            new NormalNet(controls, degreeU + 1, degreeV + 1),
            new NormalNet(DifferenceGrid(alongU: true), degreeU, degreeV + 1),
            new NormalNet(DifferenceGrid(alongU: false), degreeU + 1, degreeV));

        private DropControl[] DifferenceGrid(bool alongU)
        {
            var countU = alongU ? degreeU : degreeU + 1;
            var countV = alongU ? CountV : degreeV;
            var stride = alongU ? CountV : 1;
            var differences = new DropControl[countU * countV];
            for (var i = 0; i < countU; i++)
                for (var j = 0; j < countV; j++)
                {
                    var first = controls[i * CountV + j];
                    var next = controls[i * CountV + j + stride];
                    differences[i * countV + j] = new(next.Numerator.Subtract(first.Numerator), next.Weight - first.Weight);
                }
            return differences;
        }
    }

    private sealed class NormalPatch(Bounds2d domain, NormalNet position, NormalNet tangentU, NormalNet tangentV)
    {
        private readonly Dictionary<(bool FixedU, double Parameter), EdgeNormalNets?> _edgeNets = [];

        public bool MayContainCrossing(ParameterInterval u, ParameterInterval v, DropIntervals spatial, Vector3d? normalOrigin)
        {
            var unitU = ToUnit(u, domain.U);
            var unitV = ToUnit(v, domain.V);
            if ((unitU.Length == 0) != (unitV.Length == 0))
            {
                var fixedU = unitU.Length == 0;
                var fixedParameter = fixedU ? unitU.Min : unitV.Min;
                if (!_edgeNets.TryGetValue((fixedU, fixedParameter), out var edge))
                    _edgeNets[(fixedU, fixedParameter)] = edge = CreateEdgeNets(fixedU, fixedParameter);
                if (edge is not null)
                    return edge.MayContainCrossing(fixedU ? unitV : unitU, spatial, normalOrigin);
            }
            var points = position.Enclose(unitU, unitV, cartesian: true);
            var gap = PositionGap(spatial, points, normalOrigin);
            return MayBeNormal(tangentU.Enclose(unitU, unitV, cartesian: false), points, gap) &&
                MayBeNormal(tangentV.Enclose(unitU, unitV, cartesian: false), points, gap);
        }

        private EdgeNormalNets? CreateEdgeNets(bool fixedU, double parameter)
        {
            var points = position.Slice(fixedU, parameter);
            var weight = points[0].Weight;
            foreach (var point in points)
                if (point.Weight != weight)
                    return null;

            var u = RemoveWeightDerivative(tangentU.Slice(fixedU, parameter), out var uMagnitude);
            var v = RemoveWeightDerivative(tangentV.Slice(fixedU, parameter), out var vMagnitude);
            return u is null || v is null ? null : new(new(points, points.Length, 1), u, v, uMagnitude, vMagnitude);

            NormalNet? RemoveWeightDerivative(DropControl[] derivative, out double magnitude)
            {
                magnitude = 0;
                var weightDerivative = derivative[0].Weight;
                foreach (var control in derivative)
                    if (control.Weight != weightDerivative)
                        return null;
                if (weightDerivative == 0)
                    return new(derivative, derivative.Length, 1);
                if (points.Length != derivative.Length)
                    return null;

                // On a constant-weight slice with constant transverse weight
                // derivative this subtraction is coefficient-wise. Retain axial
                // cancellation before enclosing the tangent instead of subtracting hulls.
                for (var i = 0; i < derivative.Length; i++)
                {
                    var correction = points[i].Point.Scale(weightDerivative);
                    var numerator = derivative[i].Numerator;
                    var tangent = numerator.Subtract(correction);
                    if (!tangent.IsFinite)
                        return null;
                    magnitude = Math.Max(magnitude, numerator.MaximumMagnitude + correction.MaximumMagnitude);
                    derivative[i] = new(tangent, 0);
                }
                return new(derivative, derivative.Length, 1);
            }
        }

        private sealed record EdgeNormalNets(NormalNet Position, NormalNet U, NormalNet V,
            double UMagnitude, double VMagnitude)
        {
            public bool MayContainCrossing(ParameterInterval along, DropIntervals spatial, Vector3d? normalOrigin)
            {
                var transverse = new ParameterInterval(0, 1);
                var points = Position.Enclose(along, transverse, cartesian: true);
                var gap = PositionGap(spatial, points, normalOrigin);
                return MayBeNormal(U.Enclose(along, transverse, cartesian: false), points, gap, UMagnitude) &&
                    MayBeNormal(V.Enclose(along, transverse, cartesian: false), points, gap, VMagnitude);
            }
        }

        private static DropIntervals PositionGap(DropIntervals spatial, DropIntervals points, Vector3d? normalOrigin)
        {
            if (normalOrigin is { } center)
                points = new(new(center.X, center.X), new(center.Y, center.Y), new(center.Z, center.Z), default);
            return new(Difference(spatial.X, points.X), Difference(spatial.Y, points.Y), Difference(spatial.Z, points.Z), default);
        }

        private static bool MayBeNormal(DropIntervals derivative, DropIntervals points, DropIntervals gap, double correctionMagnitude = 0)
        {
            // The positive degree and weight factors can be dropped from the sign of
            // gap · S'. Retain Q' − S W' before taking the interval dot product.
            var x = Difference(derivative.X, DropRange.Product(points.X, derivative.W));
            var y = Difference(derivative.Y, DropRange.Product(points.Y, derivative.W));
            var z = Difference(derivative.Z, DropRange.Product(points.Z, derivative.W));
            var magnitude = x.Magnitude + y.Magnitude + z.Magnitude;
            if (magnitude == 0 && correctionMagnitude == 0)
                return false;
            var value = DropRange.Product(gap.X, x).Add(DropRange.Product(gap.Y, y)).Add(DropRange.Product(gap.Z, z));
            var margin = 128 * DropRoundoff * (magnitude + derivative.W.Magnitude +
                correctionMagnitude * (gap.X.Magnitude + gap.Y.Magnitude + gap.Z.Magnitude));
            return value.Min <= margin && value.Max >= -margin;
        }

        private static ParameterInterval ToUnit(ParameterInterval selected, ParameterInterval whole) =>
            new((selected.Min - whole.Min) / whole.Length, (selected.Max - whole.Min) / whole.Length);

        private static DropRange Difference(DropRange first, DropRange second) =>
            new(first.Min - second.Max, first.Max - second.Min);
    }

    private sealed class NormalNet(DropControl[] controls, int countU, int countV)
    {
        private readonly double[] _knotsU = BezierKnots(countU);
        private readonly double[] _knotsV = BezierKnots(countV);

        public DropControl[] Slice(bool fixedU, double parameter)
        {
            var collapsed = new ParameterInterval(parameter);
            var whole = new ParameterInterval(0, 1);
            var net = Extract(fixedU ? collapsed : whole, fixedU ? whole : collapsed);
            if (fixedU)
                return net[..countV];
            var result = new DropControl[countU];
            for (var i = 0; i < result.Length; i++)
                result[i] = net[i * countV];
            return result;
        }

        public DropIntervals Enclose(ParameterInterval u, ParameterInterval v, bool cartesian)
        {
            var result = DropIntervals.Empty;
            foreach (var point in Extract(u, v))
                result = result.Include(cartesian ? new(point.Point, point.Weight) : point);
            return result;
        }

        private DropControl[] Extract(ParameterInterval u, ParameterInterval v)
        {
            // Extract derivative nets after differentiation. Collapsing a rectangle to an isoparameter
            // leaves the derivative transverse to that line defined.
            var net = controls;
            if (countU > 1 && (u.Min != 0 || u.Max != 1))
                net = ExtractAxis(net, countU, countV, 0, _knotsU, u.Min, u.Max, alongU: true);
            if (countV > 1 && (v.Min != 0 || v.Max != 1))
                net = ExtractAxis(net, countU, countV, 0, _knotsV, v.Min, v.Max, alongU: false);
            return net;
        }

        private static double[] BezierKnots(int count)
        {
            var knots = new double[2 * count];
            knots.AsSpan(count).Fill(1);
            return knots;
        }
    }
}
