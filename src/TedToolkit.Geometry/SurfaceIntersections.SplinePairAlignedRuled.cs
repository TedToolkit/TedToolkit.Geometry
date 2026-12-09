// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplinePairSection
    {
        private static bool HasAlignedRuledAxisCenters(CylinderSurface3d a, CylinderSurface3d b, RulingProjection frame, double limit)
        {
            var direction = new RoundedVector3d(frame.Height);
            var offset = RuledProfileStep(a.Frame.Origin, b.Frame.Origin).Dot(direction);
            var radius = ((RoundedInterval)a.Radius).TightSubtract(b.Radius).TightMultiply(direction.ScaledLength());
            return offset.IsFinite && radius.IsFinite && offset.Magnitude <= limit && radius.Magnitude <= limit;
        }

        private static RegularRuledClock? ReadAlignedRuledClock(RuledChart a, MonotoneProfile spanA, RuledChart b,
            MonotoneProfile spanB, RulingProjection frame, ParameterInterval levels, double roundoff,
            Func<double, double, SectionUvPair> readSite)
        {
            var u0 = spanA.Invert(levels.Min, frame, roundoff);
            var u1 = spanA.Invert(levels.Max, frame, roundoff);
            var s0 = spanB.Invert(levels.Min, frame, roundoff);
            var s1 = spanB.Invert(levels.Max, frame, roundoff);
            var holdA = new ParameterInterval(u0, u1);
            var holdB = new ParameterInterval(s0, s1);
            if (!(holdA.Length > AngularRoundoff && holdB.Length > AngularRoundoff))
                return null;

            var firstHeight = frame.Project(spanA.Curve, default, 0);
            var secondHeight = frame.Project(spanB.Curve, default, 0);
            if (!firstHeight.TryBoundCorrespondenceGap(holdA, secondHeight, holdB, out var bound,
                    reverseSecond: (u0 < u1) != (s0 < s1)))
                return null;
            var debit = ProjectionRoundoff(spanA.Curve) + ProjectionRoundoff(spanB.Curve);
            if (!(((RoundedInterval)bound).TightAdd(debit).High <= 8 * roundoff))
                return null;

            // Both angular coordinates increase or decrease affinely over the cell.
            // At a common extremum the projected rates vanish but the angular rates do not.
            var spanU = u1 - u0;
            var spanS = s1 - s0;
            return new(holdA.Length + holdB.Length, Read, ReadRates);

            double ProjectionRoundoff(BSplineCurve profile)
            {
                var scale = frame.Origin.MaximumMagnitude;
                foreach (var point in profile.ControlPoints)
                    scale = Math.Max(scale, point.MaximumMagnitude);
                return ((RoundedInterval)scale).TightMultiply(frame.Height.Length)
                    .TightMultiply(CertifiedGeometry.Gamma(32)).High;
            }

            SectionUvPair Read(double fraction) =>
                readSite(double.Lerp(u0, u1, fraction), double.Lerp(s0, s1, fraction));

            (Vector2d First, Vector2d Second) ReadRates(double fraction)
            {
                var pa = ReadTangent(spanA.Curve, double.Lerp(u0, u1, fraction)).Scale(spanU);
                var pb = ReadTangent(spanB.Curve, double.Lerp(s0, s1, fraction)).Scale(spanS);
                var offset = pb.Subtract(pa);
                return (MapRate(a.Map, spanU, offset.Dot(frame.FirstDual)),
                    MapRate(b.Map, spanS, -offset.Dot(frame.SecondDual)));
            }

            static Vector3d ReadTangent(BSplineCurve curve, double parameter) =>
                curve.EvaluateWithDerivative(parameter,
                    parameter == curve.DomainEnd ? SplineKnotSide.Left : SplineKnotSide.Right).Derivative;

            static Vector2d MapRate(SplineChartMap map, double angular, double axial) => map.Swap
                ? new(axial * map.Domain.Width, angular * map.Domain.Height)
                : new(angular * map.Domain.Width, axial * map.Domain.Height);
        }
    }
}
