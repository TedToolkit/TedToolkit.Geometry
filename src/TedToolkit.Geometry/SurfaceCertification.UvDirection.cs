// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts pcurve_ders in SolidCore's query/tangent_edge.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceCertification
{
    internal sealed class CertifiedUvDirection
    {
        private readonly double[]? _knots;
        private readonly RoundedSplineControl[]? _controls;
        private readonly int _degree;
        private readonly RoundedInterval _constantWeight;
        private readonly (RoundedInterval U, RoundedInterval V) _line;

        private CertifiedUvDirection(RoundedInterval u, RoundedInterval v) => _line = (u, v);

        private CertifiedUvDirection(ReadOnlySpan<double> knots, RoundedSplineControl[] controls, int degree)
        {
            _knots = knots.ToArray();
            _controls = controls;
            _degree = degree;
            var weight = controls[0].Weight;
            if (weight.Low == weight.High && weight != default && controls.All(control => control.Weight == weight))
                _constantWeight = weight;
        }

        internal static CertifiedUvDirection? TryCreate(ICurve3d trim)
        {
            while (trim is BoundedUvCurve bounded)
                trim = bounded.Source;
            return trim switch
            {
                LineSegment3d line => new(Difference(line.End.X, line.Start.X), Difference(line.End.Y, line.Start.Y)),
                Line3d line => new(line.Direction.X, line.Direction.Y),
                BSplineCurve spline => FromCartesian(spline),
                HomogeneousBSplineCurve spline => FromHomogeneous(spline),
                BSplineCurve2d spline => FromHomogeneous(spline.EmbeddedCurve),
                HomogeneousBSplineCurve2d spline => FromHomogeneous(spline.EmbeddedCurve),
                _ => null,
            };
        }

        internal bool TryRead(ParameterInterval range, out RoundedInterval du, out RoundedInterval dv)
        {
            (du, dv) = _line;
            if (_knots is null || _controls is null)
                return true;
            var first = SplineBasis.FindSpan(_knots, _degree, range.Min, SplineKnotSide.Left);
            var last = SplineBasis.FindSpan(_knots, _degree, range.Max, SplineKnotSide.Right);
            var row = new RoundedInterval[_degree + 1];
            var derivative = new RoundedInterval[_degree + 1];
            var found = false;
            for (var span = first; span <= last; span++)
            {
                if (_knots[span] >= _knots[span + 1])
                    continue;
                var interval = new RoundedInterval(Math.Max(range.Min, _knots[span]), Math.Min(range.Max, _knots[span + 1]));
                Array.Clear(row);
                Array.Clear(derivative);
                if (!TryReadBasis(_knots, span, interval, row, derivative, out var origin))
                    return false;
                var a = default(RoundedSplineControl);
                var ad = default(RoundedSplineControl);
                for (var j = 0; j < row.Length; j++)
                {
                    var control = _controls[origin + j];
                    if (_constantWeight != default)
                        control = new(Difference(control.X, _controls[origin].X),
                            Difference(control.Y, _controls[origin].Y), default, default);
                    else
                        a = RoundedSplineControl.Add(a, RoundedSplineControl.Scale(control, row[j]));
                    ad = RoundedSplineControl.Add(ad, RoundedSplineControl.Scale(control, derivative[j]));
                }
                var u = _constantWeight != default ? ad.X * _constantWeight : ad.X * a.Weight - a.X * ad.Weight;
                var v = _constantWeight != default ? ad.Y * _constantWeight : ad.Y * a.Weight - a.Y * ad.Weight;
                du = found ? du.Hull(u) : u;
                dv = found ? dv.Hull(v) : v;
                found = true;
            }
            return found && double.IsFinite(du.Low) && double.IsFinite(du.High) &&
                double.IsFinite(dv.Low) && double.IsFinite(dv.High);
        }

        private static CertifiedUvDirection FromCartesian(BSplineCurve spline)
        {
            var controls = new RoundedSplineControl[spline.ControlPoints.Length];
            for (var i = 0; i < controls.Length; i++)
            {
                var p = spline.ControlPoints[i];
                if (spline.Weights.IsEmpty)
                    controls[i] = new(p.X, p.Y, default, 1);
                else
                {
                    RoundedInterval w = spline.Weights[i];
                    controls[i] = new(w * p.X, w * p.Y, default, w);
                }
            }
            return new(spline.Knots, controls, spline.Degree);
        }

        private static CertifiedUvDirection FromHomogeneous(HomogeneousBSplineCurve spline)
        {
            var controls = new RoundedSplineControl[spline.ControlPoints.Length];
            for (var i = 0; i < controls.Length; i++)
            {
                var p = spline.ControlPoints[i];
                controls[i] = new(p.Numerator.X, p.Numerator.Y, default, p.Weight);
            }
            return new(spline.Knots, controls, spline.Degree);
        }

        private static RoundedInterval Difference(RoundedInterval a, RoundedInterval b) =>
            a == b && a.Low == a.High ? default : a - b;
    }
}
