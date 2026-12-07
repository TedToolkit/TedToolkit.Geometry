// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts derivative sweeps and chord bounds in ssi/src/trace2d.rs::contact_curve.

namespace TedToolkit.Geometry;

public sealed partial class SplineImplicitField
{
    private sealed partial class FieldTrace
    {
        private bool TryTraceHigherOrderContact(SplineImplicitField field)
        {
            if (field.Polynomial.DegreeU < 3 && field.Polynomial.DegreeV < 3)
                return false;
            var domain = field.Domain;
            var middle = domain.Midpoint;
            var jet = surface.EvaluateWithDerivatives(middle.X, middle.Y);
            return TryAcross(SurfaceParameterAxis.U, jet.DerivativeU.Length * domain.Width,
                field.Polynomial.DegreeU, field._continuesAfterU)
                || TryAcross(SurfaceParameterAxis.V, jet.DerivativeV.Length * domain.Height,
                    field.Polynomial.DegreeV, field._continuesAfterV);

            bool TryAcross(SurfaceParameterAxis across, double span, int degree, bool continuesAfter)
            {
                if (degree < 3 || !(span > 0 && double.IsFinite(span)))
                    return false;
                var radius = resolution / span;
                var clear = RoundingThreshold * field._coefficientScale;
                var derivatives = new BernsteinSurfacePolynomial[Math.Min(degree, 4) + 1];
                derivatives[0] = field.Polynomial;
                for (var n = 1; n < derivatives.Length; n++)
                    derivatives[n] = derivatives[n - 1].Differentiate(across);
                if (StrictDerivativeBounds(derivatives[2], clear, out _, out _))
                    return false;

                Span<double> bounds = stackalloc double[3];
                for (var order = 3; order < derivatives.Length; order++)
                {
                    if (!StrictDerivativeBounds(derivatives[order], clear, out var minimum, out var maximum))
                        continue;
                    var contact = derivatives[order - 1];
                    if (continuesAfter && MaximumAbsolute(contact.GetIsoparametricCoefficients(across, 1)) <= clear)
                    {
                        for (var j = 0; j < order - 1; j++)
                            bounds[j] = MaximumAbsolute(derivatives[j].GetIsoparametricCoefficients(across, 1));
                        if (IsWithinResolution(bounds[..(order - 1)], order, degree, clear, radius, minimum))
                            return true;
                        continue;
                    }

                    var derivativeField = new SplineImplicitField(contact, domain, true,
                        field._continuesAfterU, field._continuesAfterV, field._coefficientScale);
                    if (!derivativeField.TryGetMonotoneSections(across, out var sections) || sections.Length != 1)
                        continue;
                    var section = sections[0];
                    var sweep = section.SweepAxis == SurfaceParameterAxis.U ? domain.U : domain.V;
                    if (section.SweepInterval != sweep || !ProveContact(section, derivatives, order, degree, clear, radius, minimum, maximum))
                        continue;
                    _sections.Add(section.AsTangent());
                    return true;
                }
                return false;
            }

            bool ProveContact(SplineImplicitSection section, BernsteinSurfacePolynomial[] derivatives, int order,
                int degree, double clear, double radius, double minimum, double maximum)
            {
                var a = At(0);
                var b = At(1);
                var mid = At(.5);
                if (!CheckPoint(a) || !CheckPoint(mid) || !CheckPoint(b))
                    return false;
                var chords = new Stack<(double Low, Point2d A, double High, Point2d B)>();
                chords.Push((0, a, 1, b));
                var budget = 64;
                Span<double> along = stackalloc double[4];
                Span<double> bounds = stackalloc double[3];
                while (chords.TryPop(out var chord))
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    for (var i = 0; i < order; i++)
                        along[i] = MaximumAbsolute(derivatives[i].GetSegmentCoefficients(chord.A, chord.B));
                    // The lower derivative's residual bounds the distance from the chord to the contact root.
                    var delta = along[order - 1] / minimum;
                    for (var j = 0; j < order - 1; j++)
                    {
                        var estimate = maximum * Math.Pow(delta, order - j) / Factorial(order - j);
                        for (var i = j; i < order; i++)
                            estimate += along[i] * Math.Pow(delta, i - j) / Factorial(i - j);
                        bounds[j] = estimate;
                    }
                    if (IsWithinResolution(bounds[..(order - 1)], order, degree, clear, radius, minimum))
                        continue;
                    if (--budget == 0)
                        return false;
                    var station = double.Lerp(chord.Low, chord.High, .5);
                    var point = At(station);
                    chords.Push((station, point, chord.High, chord.B));
                    chords.Push((chord.Low, chord.A, station, point));
                }
                return true;

                Point2d At(double fraction)
                {
                    var point = section.Evaluate(section.SweepInterval.Evaluate(fraction));
                    return new(Math.Clamp((point.X - domain.Min.X) / domain.Width, 0, 1),
                        Math.Clamp((point.Y - domain.Min.Y) / domain.Height, 0, 1));
                }

                bool CheckPoint(Point2d point)
                {
                    Span<double> limits = stackalloc double[3];
                    for (var j = 0; j < order - 1; j++)
                        limits[j] = Math.Abs(derivatives[j].Evaluate(point.X, point.Y));
                    return IsWithinResolution(limits[..(order - 1)], order, degree, clear, radius, minimum);
                }
            }
        }

        private static bool StrictDerivativeBounds(BernsteinSurfacePolynomial field, double clear,
            out double minimum, out double maximum)
        {
            var (lo, hi) = field.CoefficientBounds;
            minimum = Math.Min(Math.Abs(lo), Math.Abs(hi));
            maximum = Math.Max(Math.Abs(lo), Math.Abs(hi));
            return lo > clear || hi < -clear;
        }

        private static double MaximumAbsolute(ReadOnlySpan<double> coefficients)
        {
            var bound = 0d;
            foreach (var coefficient in coefficients)
                bound = Math.Max(bound, Math.Abs(coefficient));
            return bound;
        }

        private static bool IsWithinResolution(ReadOnlySpan<double> bounds, int order, int degree,
            double clear, double radius, double minimum)
        {
            var fitsRoundoff = true;
            var sum = 0d;
            for (var j = 0; j < bounds.Length; j++)
            {
                fitsRoundoff &= bounds[j] <= clear * Math.Pow(2d * degree, j);
                sum += bounds[j] / (Factorial(j) * Math.Pow(radius, order - j));
            }
            return fitsRoundoff || sum < minimum / Factorial(order);
        }

        private static double Factorial(int value) => value switch
        {
            0 or 1 => 1,
            2 => 2,
            3 => 6,
            _ => 24,
        };
    }
}
