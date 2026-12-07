// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts kronrod_integrate_with and the embedded 15/7 rule in mass/integrator/properties.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed partial class FaceIntegration
    {
        private const int MaximumBoundaryDepth = 48;
        private const int MaximumBoundaryPieces = 100_000;

        private delegate void BoundaryDensity(double fraction, Span<double> values);

        private void IntegrateBoundarySpan(BoundaryDensity density, Span<double> result)
        {
            ReadOnlySpan<double> nodes = [.20778495500789847, .40584515137739717, .58608723546769113,
                .74153118559939444, .86486442335976907, .94910791234275852, .99145537112081264];
            ReadOnlySpan<double> fineWeights = [.20443294007529889, .19035057806478541, .16900472663926790,
                .14065325971552592, .10479001032225018, .06309209262997855, .02293532201052922];
            ReadOnlySpan<double> coarseWeights = [0, .38183005050511894, 0, .27970539148927667, 0, .12948496616886969, 0];
            Span<(double Low, double High, int Depth)> pending = stackalloc (double, double, int)[MaximumBoundaryDepth + 1];
            Span<CompensatedSum> total = stackalloc CompensatedSum[result.Length];
            Span<double> center = stackalloc double[result.Length];
            Span<double> sample = stackalloc double[result.Length];
            Span<double> fine = stackalloc double[result.Length];
            Span<double> coarse = stackalloc double[result.Length];
            total.Clear();
            pending[0] = (0, 1, 0);
            var count = 1;
            var pieces = 0;
            while (count > 0)
            {
                if (++pieces > MaximumBoundaryPieces)
                    throw new ArithmeticException("A face boundary integral exceeded its quadrature budget.");
                var (low, high, depth) = pending[--count];
                var mid = double.Lerp(low, high, .5);
                var half = (high - low) / 2;
                fine.Clear();
                coarse.Clear();
                ReadBoundaryDensity(density, mid, center);
                for (var node = 0; node < nodes.Length; node++)
                {
                    var offset = nodes[node] * half;
                    for (var side = -1; side <= 1; side += 2)
                    {
                        ReadBoundaryDensity(density, mid + side * offset, sample);
                        for (var component = 0; component < result.Length; component++)
                        {
                            // Integrating the constant part separately makes its contribution exact.
                            var difference = sample[component] - center[component];
                            fine[component] += fineWeights[node] * difference;
                            coarse[component] += coarseWeights[node] * difference;
                        }
                    }
                }
                var accepted = true;
                for (var component = 0; component < result.Length; component++)
                {
                    var value = (high - low) * center[component] + half * fine[component];
                    var error = half * Math.Abs(fine[component] - coarse[component]);
                    var scale = Math.Max(Math.Abs(value), _componentScale[component]);
                    accepted &= double.IsFinite(value) && error <= _accuracy * scale;
                    fine[component] = value;
                }
                if (accepted)
                {
                    for (var component = 0; component < result.Length; component++)
                        total[component].Add(fine[component]);
                    continue;
                }
                if (depth == MaximumBoundaryDepth || !(low < mid && mid < high))
                    throw new ArithmeticException("A face boundary integral could not reach the requested accuracy.");
                pending[count++] = (mid, high, depth + 1);
                pending[count++] = (low, mid, depth + 1);
            }
            for (var component = 0; component < result.Length; component++)
                result[component] = total[component].Value;
        }

        private static void ReadBoundaryDensity(BoundaryDensity density, double fraction, Span<double> values)
        {
            values.Clear();
            density(fraction, values);
            foreach (var value in values)
                if (!double.IsFinite(value))
                    throw new ArithmeticException("A face boundary density exceeds the finite double-precision range.");
        }
    }
}
