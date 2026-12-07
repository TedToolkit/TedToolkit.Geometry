// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rational Bézier stationary equations in surface/step_window.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class SurfaceBoundaryExtent
{
    internal sealed partial class ExtentChart
    {
        private const int MaximumRootBrackets = 1 << 16;
        private const int MaximumRootDepth = 52;

        internal double[]? ReadAngularStations(SurfaceBoundaryEdge edge)
        {
            if (_label is not (CylinderFaceLabel or ConeFaceLabel or SphereFaceLabel or TorusFaceLabel))
                return null;

            var knots = edge.Curve switch
            {
                BSplineCurve spline => spline.Knots,
                HomogeneousBSplineCurve spline => spline.Knots,
                _ => default,
            };
            if (knots.IsEmpty)
                return null;

            var stations = new SortedSet<double>();
            var previous = edge.Interval.Min;
            foreach (var knot in knots)
            {
                if (knot <= previous || knot >= edge.Interval.Max)
                    continue;
                AddSpan(new(previous, knot));
                stations.Add(knot);
                previous = knot;
            }
            AddSpan(new(previous, edge.Interval.Max));
            return stations.ToArray();

            void AddSpan(ParameterInterval span)
            {
                if (!CertifiedCurveSegments.TryRead(edge.Curve, span, reversed: false, subdivisionDepth: 0, out var nets) || nets.Count != 1)
                    throw new ArithmeticException("The angular analysis requires one finite positive-weight net on each active knot span.");
                ReadSpanStations(nets[0], span, stations);
            }
        }

        private void ReadSpanStations(RoundedSplineControl[] controls, ParameterInterval span, SortedSet<double> stations)
        {
            if (controls.Length < 2)
                return;
            var x = new Interval[controls.Length];
            var y = new Interval[controls.Length];
            var z = new Interval[controls.Length];
            var weights = new Interval[controls.Length];
            var origin = new RoundedVector3d(_frame.Origin);
            var u = new RoundedVector3d(_frame.XAxis);
            var v = new RoundedVector3d(_frame.YAxis);
            var w = new RoundedVector3d(_frame.ZAxis);
            var major = _label is TorusFaceLabel torus ? torus.MajorRadius : 0;
            var scale = major;
            for (var i = 0; i < controls.Length; i++)
            {
                var point = controls[i];
                weights[i] = point.Weight;
                var offset = new RoundedVector3d(point.X, point.Y, point.Z) - origin * point.Weight;
                x[i] = offset.Dot(u);
                y[i] = offset.Dot(v);
                z[i] = offset.Dot(w);
                scale = Math.Max(scale, Math.Max(x[i].Magnitude, Math.Max(y[i].Magnitude, z[i].Magnitude)));
            }
            if (!double.IsFinite(scale))
                throw new ArithmeticException("The boundary's angular polynomial exceeds the finite range.");
            if (scale == 0)
                return;

            for (var i = 0; i < x.Length; i++)
            {
                x[i] /= scale;
                y[i] /= scale;
                z[i] /= scale;
            }

            // Positive weights cancel out of the azimuth rate. Quadrant crossings also bound each unwrapping step.
            AddRootStations(x, span, stations);
            AddRootStations(y, span, stations);
            AddRootStations(Difference(RoundedBernstein.Product(x, Derivative(y)), RoundedBernstein.Product(y, Derivative(x))), span, stations);

            var dw = Derivative(weights);
            var dz = Numerator(z);
            AddRootStations(dz, span, stations);
            if (_label is not TorusFaceLabel)
                return;

            var r = (Interval)major / scale;
            var rSquare = r * r;
            var radialSquare = Sum(RoundedBernstein.Product(x, x), RoundedBernstein.Product(y, y));
            var weightedRadius = Scale(RoundedBernstein.Product(weights, weights), rSquare);
            AddRootStations(z, span, stations);
            AddRootStations(Difference(radialSquare, weightedRadius), span, stations);

            // Remove the square root of the projected radius. The squared equation can add candidates.
            var radialMotion = Sum(RoundedBernstein.Product(x, Numerator(x)), RoundedBernstein.Product(y, Numerator(y)));
            var e = Difference(RoundedBernstein.Product(radialSquare, dz), RoundedBernstein.Product(z, radialMotion));
            var f = RoundedBernstein.Product(RoundedBernstein.Product(weightedRadius, radialSquare), RoundedBernstein.Product(dz, dz));
            AddRootStations(Difference(RoundedBernstein.Product(e, e), f), span, stations);

            Interval[] Numerator(Interval[] component) => Difference(RoundedBernstein.Product(weights, Derivative(component)),
                RoundedBernstein.Product(dw, component));
        }

        private static void AddRootStations(Interval[] coefficients, ParameterInterval span, SortedSet<double> stations)
        {
            if (coefficients.Any(coefficient => !double.IsFinite(coefficient.Magnitude)))
                throw new ArithmeticException("The angular rate polynomial is not finite.");
            if (coefficients.Length <= 1 || coefficients.All(coefficient => coefficient.Low <= 0 && coefficient.High >= 0))
                return;

            var pending = new Stack<(Interval[] Coefficients, double Min, double Max, int Depth)>();
            pending.Push(((Interval[])coefficients.Clone(), 0, 1, 0));
            var count = 0;
            while (pending.TryPop(out var bracket))
            {
                if (++count > MaximumRootBrackets)
                    throw new ArithmeticException("The angular extrema could not be isolated within the subdivision limit.");
                var low = double.PositiveInfinity;
                var high = double.NegativeInfinity;
                var undecided = true;
                foreach (var value in bracket.Coefficients)
                {
                    low = Math.Min(low, value.Low);
                    high = Math.Max(high, value.High);
                    undecided &= value.Low <= 0 && value.High >= 0;
                }
                if (low > 0 || high < 0)
                    continue;

                var center = (bracket.Min + bracket.Max) / 2;
                if (undecided || bracket.Depth >= MaximumRootDepth)
                {
                    Add(bracket.Min);
                    Add(center);
                    Add(bracket.Max);
                    continue;
                }

                var work = bracket.Coefficients;
                var left = new Interval[work.Length];
                var right = new Interval[work.Length];
                left[0] = work[0];
                right[^1] = work[^1];
                for (var level = 1; level < work.Length; level++)
                {
                    var countAtLevel = work.Length - level;
                    for (var i = 0; i < countAtLevel; i++)
                        if (work[i] != work[i + 1])
                            work[i] = work[i] * .5 + work[i + 1] * .5;
                    left[level] = work[0];
                    right[countAtLevel - 1] = work[countAtLevel - 1];
                }
                pending.Push((right, center, bracket.Max, bracket.Depth + 1));
                pending.Push((left, bracket.Min, center, bracket.Depth + 1));
            }

            void Add(double fraction)
            {
                var parameter = span.Evaluate(fraction);
                if (span.Min < parameter && parameter < span.Max)
                    stations.Add(parameter);
            }
        }

        private static Interval[] Derivative(Interval[] data)
        {
            var derivative = new Interval[data.Length - 1];
            for (var i = 0; i < derivative.Length; i++)
                derivative[i] = (data[i + 1] - data[i]) * derivative.Length;
            return derivative;
        }

        private static Interval[] Difference(Interval[] a, Interval[] b)
        {
            for (var i = 0; i < a.Length; i++)
                a[i] -= b[i];
            return a;
        }

        private static Interval[] Sum(Interval[] a, Interval[] b)
        {
            for (var i = 0; i < a.Length; i++)
                a[i] += b[i];
            return a;
        }

        private static Interval[] Scale(Interval[] data, Interval factor)
        {
            for (var i = 0; i < data.Length; i++)
                data[i] *= factor;
            return data;
        }
    }
}
