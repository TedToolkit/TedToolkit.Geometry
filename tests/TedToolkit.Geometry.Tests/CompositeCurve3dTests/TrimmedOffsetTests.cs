// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts my_test_cci_self in tests/prog_test/src/smCurveTest.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.CompositeCurve3dTests;

internal sealed class TrimmedOffsetTests
{
    private readonly record struct Origin(int Composite, int Source, int Other, bool IsLeft);
    private sealed class ObservationReader(double[] data)
    {
        private int _offset;

        public double Read() => data[_offset++];

        public Origin? ReadOrigin()
        {
            if (Read() != 1)
                return null;
            var composite = (int)Read();
            var source = (int)Read();
            var other = Read();
            var corner = Read() == 1;
            var left = Read() == 1;
            return new(composite, source, corner ? (int)other : -1, !corner && left);
        }

        public BSplineCurve ReadCurve()
        {
            var degree = (int)Read();
            var points = new Point3d[(int)Read()];
            var knots = new double[points.Length + degree + 1];
            var weights = new double[points.Length];
            for (var i = 0; i < knots.Length; i++)
                knots[i] = Read();
            for (var i = 0; i < points.Length; i++)
            {
                points[i] = new(Read(), Read(), Read());
                weights[i] = Read();
            }
            return new(degree, points, knots, weights.All(weight => weight == 1) ? [] : weights);
        }

        public void VerifyEnd()
        {
            if (_offset != data.Length)
                throw new InvalidDataException("The native observation has unread fields.");
        }
    }
}
