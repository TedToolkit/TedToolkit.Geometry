// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the original-source homogeneous clipping in SolidCore's ssi/src/patch.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal SplineIntersectionControlProof ReadIntersectionControlProof(Bounds2d domain)
    {
        if (Math.Max(DegreeU, DegreeV) > 31)
            throw new ArithmeticException("The spline intersection cell exceeds the solver degree limit.");
        var spanU = SplineBasis.FindSpan(_knotsU, DegreeU, domain.U.Min);
        var spanV = SplineBasis.FindSpan(_knotsV, DegreeV, domain.V.Min);
        if (!(domain.U.Min < domain.U.Max && domain.U.Max <= _knotsU[spanU + 1] &&
              domain.V.Min < domain.V.Max && domain.V.Max <= _knotsV[spanV + 1]))
            throw new ArithmeticException("A spline intersection cell crosses a source knot span.");

        var firstU = spanU - DegreeU;
        var firstV = spanV - DegreeV;
        var countU = DegreeU + 1;
        var countV = DegreeV + 1;
        var minimum = _controlPoints[firstU * _countV + firstV];
        var maximum = minimum;
        var controls = new RoundedSplineControl[countU * countV];
        var weightScale = _weights.Length == 0 ? 1d : 0d;
        var minimumWeight = double.PositiveInfinity;
        for (var u = 0; u < countU; u++)
        for (var v = 0; v < countV; v++)
        {
            var index = (firstU + u) * _countV + firstV + v;
            var point = _controlPoints[index];
            minimum = new(Math.Min(minimum.X, point.X), Math.Min(minimum.Y, point.Y), Math.Min(minimum.Z, point.Z));
            maximum = new(Math.Max(maximum.X, point.X), Math.Max(maximum.Y, point.Y), Math.Max(maximum.Z, point.Z));
            if (_weights.Length != 0)
            {
                var weight = _weights[index];
                weightScale = Math.Max(weightScale, weight);
                minimumWeight = Math.Min(minimumWeight, weight);
            }
        }
        // Use zero within the source hull, otherwise its closest coordinate to zero. This avoids
        // introducing a large artificial translation into a span whose exact values approach zero,
        // while preserving precision when the whole source is translated far from the origin.
        var origin = new Point3d(Center(minimum.X, maximum.X), Center(minimum.Y, maximum.Y), Center(minimum.Z, maximum.Z));

        if (_weights.Length != 0 && !(((Interval)minimumWeight).TightDivide(weightScale).Low > 0))
            weightScale = 1;

        for (var u = 0; u < countU; u++)
        for (var v = 0; v < countV; v++)
        {
            var index = (firstU + u) * _countV + firstV + v;
            var point = _controlPoints[index];
            var weight = _weights.Length == 0 ? (Interval)1 : ((Interval)_weights[index]).TightDivide(weightScale);
            controls[u * countV + v] = new(Shift(point.X, origin.X), Shift(point.Y, origin.Y), Shift(point.Z, origin.Z), weight);

            Interval Shift(double value, double center) => SplineIntersectionControlProof.DirectedDifference(value, center).TightMultiply(weight);
        }

        // The span owning the lower parameter supplies its own poles, including at a full knot break.
        // Blossom directly in the original homogeneous chart; a Cartesian intermediate is never re-lifted.
        controls = ExtractAxis(controls, countU, countV, firstU, _knotsU, domain.U.Min, domain.U.Max, alongU: true);
        controls = ExtractAxis(controls, countU, countV, firstV, _knotsV, domain.V.Min, domain.V.Max, alongU: false);
        return new(controls, origin, DegreeU, DegreeV, _weights.Length != 0);

        static double Center(double lower, double upper) => lower > 0 ? lower : upper < 0 ? upper : 0;
    }

    internal static bool TryCertifyIntersectionCone(RoundedSplineControl[] controls, int degreeU, int degreeV,
        bool rational, Vector3d direction, out SurfaceNormalCone3d cone)
    {
        cone = default;
        var scale = 0d;
        foreach (var control in controls)
            scale = Math.Max(scale, Math.Max(control.X.Magnitude, Math.Max(control.Y.Magnitude, control.Z.Magnitude)));
        if (!(scale > 0 && double.IsFinite(scale)))
            return false;
        var normalized = Array.ConvertAll(controls, control => new RoundedSplineControl(control.X.TightDivide(scale),
            control.Y.TightDivide(scale), control.Z.TightDivide(scale), control.Weight));
        // The homogeneous normal polynomial has the same directions as the Cartesian normal with positive weights.
        var normal = OffsetPolynomialPatch.Read(normalized, degreeU, degreeV, rational).ReadReducedNormal();
        var axis = new RoundedVector3d(direction);
        var maximumAngle = Math.BitDecrement(Math.Acos(1e-9));
        var widest = 0d;
        var count = 0;
        for (var i = 0; i < normal.X.IntersectionCoefficientCount; i++)
        {
            var coefficient = new RoundedVector3d(normal.X.ReadIntersectionCoefficient(i),
                normal.Y.ReadIntersectionCoefficient(i), normal.Z.ReadIntersectionCoefficient(i));
            if (!coefficient.IsFinite)
                return false;
            if (coefficient == default)
                continue;
            var projection = coefficient.Dot(axis);
            var perpendicular = coefficient.Cross(axis).ScaledLength();
            if (!(projection.Low > 0 && projection.IsFinite && perpendicular.IsFinite))
                return false;
            // A cosine enclosure near one loses the small angle to rounding in the two lengths
            // and dot product. The positive dot and outward cross length bound the same angle
            // by atan2, preserving the distinction between genuinely shallow transverse charts.
            var angle = perpendicular.High == 0 ? 0 : Math.BitIncrement(Math.Atan2(perpendicular.High, projection.Low));
            if (!(angle < maximumAngle))
                return false;
            widest = Math.Max(widest, angle);
            count++;
        }
        if (count == 0)
            return false;
        cone = new(direction, widest);
        return true;
    }

    private sealed partial class OffsetPolynomial
    {
        internal int IntersectionCoefficientCount => Coefficients.Length;
        internal Interval ReadIntersectionCoefficient(int index) => Coefficients[index].Value;
    }
}
