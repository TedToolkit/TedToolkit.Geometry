// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts compose and srf_deriv_v in SolidCore's blend_corner/mixed/algebra.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    // Retain the original surface weights throughout. The image and V field have
    // degrees (p + q) * d and (p + q - 1) * d for a trim of degree d.
    internal (HomogeneousBSplineCurve Boundary, HomogeneousBSplineCurve CrossDerivative) ComposeHomogeneousTrim(BSplineCurve trim) =>
        ComposeTrimPieces(trim, FindHomogeneousTrimCuts(trim));

    // The offset caller proves the two endpoint collars and certifies the resulting lift on the actual support.
    internal HomogeneousBSplineCurve ComposeLaminaTrimWithoutRoundedEndCuts(BSplineCurve trim, double? firstCut, double? lastCut)
    {
        var cuts = Array.FindAll(FindHomogeneousTrimCuts(trim), cut => cut != firstCut && cut != lastCut);
        return ComposeTrimPieces(trim, cuts).Boundary;
    }

    private (HomogeneousBSplineCurve Boundary, HomogeneousBSplineCurve CrossDerivative) ComposeTrimPieces(BSplineCurve trim, double[] cuts)
    {
        var chart = ActiveSurfaceBounds;
        var toleranceU = Math.ScaleB(Math.Max(Math.Abs(chart.U.Min), Math.Abs(chart.U.Max)), -47);
        var toleranceV = Math.ScaleB(Math.Max(Math.Abs(chart.V.Min), Math.Abs(chart.V.Max)), -47);
        var degree = (long)trim.Degree * (DegreeU + (long)DegreeV);
        if (degree + 1 > Array.MaxLength || (degree + 1) * cuts.Length > Array.MaxLength)
            throw new ArgumentException("The homogeneous trim exceeds the supported control count.", nameof(trim));
        var image = new HomogeneousTrimNet((int)degree);
        var derivative = new HomogeneousTrimNet((int)degree - trim.Degree);
        for (var i = 0; i < cuts.Length - 1; i++)
        {
            var range = new ParameterInterval(cuts[i], cuts[i + 1]);
            var piece = trim.Extract(range);
            var sample = piece.Evaluate(range.Midpoint);
            var uv = new Point2d(sample.X, sample.Y);
            if (!chart.U.Contains(uv.X, toleranceU) || !chart.V.Contains(uv.Y, toleranceV))
                throw new ArgumentException("The trim leaves the active spline chart.", nameof(trim));
            uv = chart.Clamp(uv);
            var spanU = SplineBasis.FindSpan(_knotsU, DegreeU, uv.X);
            var spanV = SplineBasis.FindSpan(_knotsV, DegreeV, uv.Y);
            var cell = new Bounds2d(_knotsU[spanU], _knotsV[spanV], _knotsU[spanU + 1], _knotsV[spanV + 1]);
            var controls = ExtractSectionControls(this, cell, spanU, spanV, default, 1, normalizeWeights: false);
            var path = new Point2d[piece.ControlPoints.Length];
            for (var j = 0; j < path.Length; j++)
                path[j] = new(piece.ControlPoints[j].X, piece.ControlPoints[j].Y);
            image.Append(range.Min, ComposeSectionControls(controls, path, cell, DegreeU, DegreeV, piece.Weights));
            derivative.Append(range.Min, ComposeSectionControls(DifferentiateTrimCell(controls, cell), path,
                cell, DegreeU, DegreeV - 1, piece.Weights));
        }
        return (image.Build(cuts[^1]), derivative.Build(cuts[^1]));
    }

    private double[] FindHomogeneousTrimCuts(BSplineCurve trim)
    {
        var start = trim.DomainStart;
        var end = trim.DomainEnd;
        var cuts = new SortedSet<double> { start, end };
        foreach (var knot in trim.Knots)
            if (start < knot && knot < end)
                cuts.Add(knot);
        AddChartCuts(_knotsU.AsSpan(DegreeU, ControlPointCountU - DegreeU + 1), alongU: true);
        AddChartCuts(_knotsV.AsSpan(DegreeV, ControlPointCountV - DegreeV + 1), alongU: false);
        return cuts.ToArray();

        void AddChartCuts(ReadOnlySpan<double> knots, bool alongU)
        {
            var min = double.PositiveInfinity;
            var max = double.NegativeInfinity;
            foreach (var point in trim.ControlPoints)
            {
                var value = alongU ? point.X : point.Y;
                min = Math.Min(min, value);
                max = Math.Max(max, value);
            }
            var previous = double.NegativeInfinity;
            foreach (var knot in knots)
            {
                if (knot == previous || knot <= min || knot >= max)
                    continue;
                previous = knot;
                var plane = alongU ? new Plane3d(new(knot, 0, 0), new(1, 0, 0)) : new Plane3d(new(0, knot, 0), new(0, 1, 0));
                foreach (var contact in trim.IntersectPlane(plane))
                {
                    cuts.Add(contact.Parameters.Min);
                    cuts.Add(contact.Parameters.Max);
                }
            }
        }
    }

    private RoundedSplineControl[] DifferentiateTrimCell(RoundedSplineControl[] controls, Bounds2d cell)
    {
        var result = new RoundedSplineControl[(DegreeU + 1) * DegreeV];
        var scale = (Interval)DegreeV / ((Interval)cell.V.Max - cell.V.Min);
        for (var u = 0; u <= DegreeU; u++)
            for (var v = 0; v < DegreeV; v++)
            {
                var index = u * (DegreeV + 1) + v;
                var a = controls[index];
                var b = controls[index + 1];
                result[u * DegreeV + v] = RoundedSplineControl.Scale(
                    new(b.X - a.X, b.Y - a.Y, b.Z - a.Z, b.Weight - a.Weight), scale);
            }
        return result;
    }

    private sealed class HomogeneousTrimNet(int degree)
    {
        private readonly List<HomogeneousPoint3d> _controls = [];
        private readonly List<double> _knots = [];
        private RoundedSplineControl _last;

        internal void Append(double start, RoundedSplineControl[] span)
        {
            var reuse = _controls.Count > 0 && SameWithinRoundoff(_last, span[0]);
            for (var i = reuse ? 1 : 0; i < span.Length; i++)
            {
                var control = span[i];
                _controls.Add(new(new(Center(control.X), Center(control.Y), Center(control.Z)), Center(control.Weight)));
                _knots.Add(start);
            }
            _last = span[^1];
        }

        internal HomogeneousBSplineCurve Build(double end)
        {
            for (var i = 0; i <= degree; i++)
                _knots.Add(end);
            return new(degree, _controls.ToArray(), _knots.ToArray());
        }

        private static bool SameWithinRoundoff(RoundedSplineControl a, RoundedSplineControl b) =>
            EnclosuresMeet(a.X, b.X) && EnclosuresMeet(a.Y, b.Y) && EnclosuresMeet(a.Z, b.Z) && EnclosuresMeet(a.Weight, b.Weight);

        private static bool EnclosuresMeet(Interval a, Interval b) => a.Low <= b.High && b.Low <= a.High;

        private static double Center(Interval interval)
        {
            var value = double.Lerp(interval.Low, interval.High, .5);
            return double.IsFinite(value) ? value : throw new ArithmeticException("A composed trim control exceeds the finite range.");
        }
    }
}
