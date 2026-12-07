// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts TestSmCreateHelixInvalidInputs in tests/SM_API_test/src/TestSmCurves.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class FitHelixTests
{
    [Test]
    public async Task Should_reject_invalid_helix_arguments_and_clear_the_output()
    {
        var sentinel = BSplineCurve.CreateCubicFromControlPoints([new(0, 0, 0), new(1, 0, 0), new(2, 0, 0), new(3, 0, 0)]);
        var valid = new Input(default, 10, 2, 2, 5, 1e-3);
        var invalid = new List<Input>();
        foreach (var value in new[] { double.PositiveInfinity, double.NegativeInfinity, double.NaN })
        {
            invalid.Add(valid with { Origin = new(value, 0, 0) });
            invalid.Add(valid with { Origin = new(0, value, 0) });
            invalid.Add(valid with { Origin = new(0, 0, value) });
            invalid.Add(valid with { Height = value });
            invalid.Add(valid with { StartRadius = value });
            invalid.Add(valid with { EndRadius = value });
            invalid.Add(valid with { Turns = value });
            invalid.Add(valid with { Tolerance = value });
        }

        invalid.AddRange([
            valid with { Height = 0 },
            valid with { Height = -1 },
            valid with { Turns = 0 },
            valid with { Turns = -1 },
            valid with { StartRadius = 0 },
            valid with { EndRadius = 0 },
            valid with { StartRadius = 0, EndRadius = 0 },
            valid with { StartRadius = -1 },
            valid with { EndRadius = -1 },
            valid with { Height = double.Epsilon },
            valid with { StartRadius = double.Epsilon },
            valid with { Turns = double.Epsilon },
            valid with { Tolerance = double.Epsilon },
            valid with { Tolerance = 0 },
            valid with { Tolerance = -1 },
            valid with { Tolerance = Math.BitDecrement(1e-6) },
            valid with { Tolerance = 1e-9 },
            valid with { Turns = Math.BitDecrement(1e-7) },
            valid with { Turns = Math.BitIncrement(124.25) },
            valid with { Turns = 125 },
            valid with { Turns = 1e6 },
            valid with { Turns = double.MaxValue },
            valid with { Height = Math.BitIncrement(1e18) },
            valid with { Height = 1e19 },
            valid with { Height = double.MaxValue },
            valid with { StartRadius = 1e19 },
            valid with { StartRadius = double.MaxValue },
            valid with { Tolerance = double.MaxValue },
            valid with { Origin = new(1e19, 0, 0) },
            valid with { Origin = new(double.MaxValue, 0, 0) },
        ]);

        foreach (var input in invalid)
        {
            BSplineCurve? result = sentinel;
            var status = BSplineCurve.FitHelix(input.Origin, input.Height, input.StartRadius, input.EndRadius,
                input.Turns, rightHanded: true, input.Tolerance, out result);
            await Assert.That(status).IsEqualTo(HelixFitStatus.InvalidInput);
            await Assert.That(result).IsNull();
        }
    }

    private readonly record struct Input(Point3d Origin, double Height, double StartRadius, double EndRadius,
        double Turns, double Tolerance);
}
