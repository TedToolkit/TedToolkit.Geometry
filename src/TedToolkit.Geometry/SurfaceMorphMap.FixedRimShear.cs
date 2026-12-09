// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the volume-preserving dome translation in SolidCore's deform/brep.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class SurfaceMorphMap
{
    internal readonly record struct FixedRimShear(PlanarSurface3d Plane, BSplineSurface Target, int AxisU, int AxisV, int HeightAxis)
    {
        internal double Datum => Coordinate(Plane.Origin, HeightAxis);

        internal static double Coordinate(Point3d point, int axis) => axis switch
        {
            0 => point.X,
            1 => point.Y,
            _ => point.Z,
        };

        internal static Point3d SetCoordinate(Point3d point, int axis, double value) => axis switch
        {
            0 => new(value, point.Y, point.Z),
            1 => new(point.X, value, point.Z),
            _ => new(point.X, point.Y, value),
        };

        internal static int ReadAxis(Vector3d direction) =>
            Math.Abs(direction.X) == 1 && direction.Y == 0 && direction.Z == 0 ? 0 :
            direction.X == 0 && Math.Abs(direction.Y) == 1 && direction.Z == 0 ? 1 :
            direction.X == 0 && direction.Y == 0 && Math.Abs(direction.Z) == 1 ? 2 : -1;
    }

    internal bool TryReadFixedRimShear(out FixedRimShear shear)
    {
        shear = default;
        if (_baseSurface is not PlanarSurface3d plane || _targetSurface is not BSplineSurface target ||
            _directional is not null || _options is not { OffsetMode: SurfaceMorphOffsetMode.Translate, Scale: 1,
                SwapUV: false, FlipU: false, FlipV: false } ||
            target.ActiveSurfaceBounds != _targetDomain || !target.Weights.IsEmpty ||
            !IsBezierAxis(target.KnotsU, target.ControlPointCountU, target.DegreeU) ||
            !IsBezierAxis(target.KnotsV, target.ControlPointCountV, target.DegreeV))
            return false;
        var axisU = FixedRimShear.ReadAxis(plane.AxisU);
        var axisV = FixedRimShear.ReadAxis(plane.AxisV);
        if (axisU < 0 || axisV < 0 || axisU == axisV)
            return false;
        shear = new(plane, target, axisU, axisV, 3 - axisU - axisV);
        var originU = FixedRimShear.Coordinate(plane.Origin, axisU);
        var originV = FixedRimShear.Coordinate(plane.Origin, axisV);
        var signU = FixedRimShear.Coordinate(plane.AxisU.AsPoint(), axisU);
        var signV = FixedRimShear.Coordinate(plane.AxisV.AsPoint(), axisV);
        for (var i = 0; i <= target.DegreeU; i++)
        for (var j = 0; j <= target.DegreeV; j++)
        {
            var point = target.ControlPoints[i * target.ControlPointCountV + j];
            if (!MatchesBernsteinCoordinate(FixedRimShear.Coordinate(point, axisU), originU, signU, _baseDomain.U, i, target.DegreeU) ||
                !MatchesBernsteinCoordinate(FixedRimShear.Coordinate(point, axisV), originV, signV, _baseDomain.V, j, target.DegreeV) ||
                (i == 0 || i == target.DegreeU || j == 0 || j == target.DegreeV) &&
                FixedRimShear.Coordinate(point, shear.HeightAxis) != shear.Datum)
                return false;
        }
        return true;

        static bool IsBezierAxis(ReadOnlySpan<double> knots, int controls, int degree) =>
            degree is >= 1 and <= 3 && controls == degree + 1 && knots.Length == 2 * (degree + 1) &&
            knots[..(degree + 1)].IndexOfAnyExcept(knots[0]) < 0 && knots[(degree + 1)..].IndexOfAnyExcept(knots[^1]) < 0;

        static bool MatchesBernsteinCoordinate(double value, double origin, double sign, ParameterInterval range, int i, int degree)
        {
            // Test degree * (localControl - minimum) == i * width without rounding either side.
            var local = FloatingPointExpansion.Subtract([sign * value], [sign * origin, range.Min]);
            var width = FloatingPointExpansion.Subtract([range.Max], [range.Min]);
            return FloatingPointExpansion.TryScale(local, degree, out var scaledControl) &&
                FloatingPointExpansion.TryScale(width, i, out var scaledWidth) &&
                FloatingPointExpansion.IsZero(FloatingPointExpansion.Subtract(scaledControl, scaledWidth));
        }
    }

    internal bool TryBoundFixedRimShear(FixedRimShear shear, BSplineSurface source, BSplineSurface graph, out double error)
    {
        error = 0;
        if (!TryBoundTargetReuseRoundoff(source, shear.Target, shear.Plane, _targetDomain, out var mapError))
            return false;
        var domain = graph.ActiveSurfaceBounds;
        var span = Math.Min(domain.Width, domain.Height);
        var parameterScale = Math.Max(Math.Max(domain.U.MaximumMagnitude, domain.V.MaximumMagnitude),
            Math.Max(domain.Width, domain.Height));
        var scale = 0d;
        foreach (var point in graph.ControlPoints)
            scale = Math.Max(scale, point.MaximumMagnitude);
        if (!(double.IsNormal(span) && double.IsNormal(parameterScale) && double.IsNormal(scale) &&
              parameterScale <= double.MaxValue / 16 && scale <= double.MaxValue / 16))
            return false;
        // The represented graph has one clamped polynomial cell in each direction.
        // Bound its normalization and evaluation separately from the two-step point map.
        var condition = ((Interval)parameterScale).TightDivide(span).TightAdd(1);
        var graphError = ((Interval)scale).TightMultiply(CertifiedGeometry.Gamma(4096)).TightMultiply(condition);
        var total = graphError.TightAdd(mapError);
        error = total.High;
        return total.IsFinite;
    }
}
