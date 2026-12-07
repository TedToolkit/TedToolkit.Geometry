// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts my_test_reversed_line_join in tests/prog_test/src/smTopoTest.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.LineSegment3dTests;

internal sealed class ReversedLineJoinTests
{
    [Test]
    public async Task Should_preserve_join_endpoints_for_all_parameter_directions()
    {
        var line = new Line3d(default, new(2, 0, 0));
        var domain = new ParameterInterval(2, 7);
        var otherDomain = new ParameterInterval(0, 2);
        const double tolerance = 1e-7;
        for (var i = 0; i < 16; i++)
        {
            var reversed = (i & 1) != 0;
            var otherReversed = (i & 2) != 0;
            var atEnd = (i & 4) != 0;
            var atOtherEnd = (i & 8) != 0;
            var start = line.Evaluate(reversed ? domain.Max : domain.Min);
            var end = line.Evaluate(reversed ? domain.Min : domain.Max);
            var common = atEnd ? end : start;
            var far = new Point3d(common.X + (common.X > 9 ? 6 : -6), 0, 0);
            var otherStart = atOtherEnd ? far : common;
            var otherEnd = atOtherEnd ? common : far;
            var origin = otherReversed ? otherEnd : otherStart;
            var direction = (otherReversed ? otherStart.X : otherEnd.X) - origin.X;
            var other = new Line3d(origin, new(direction / otherDomain.Length, 0, 0));

            var result = line.JoinWith(other, domain, otherDomain,
                atEnd != reversed ? CurveEnd.End : CurveEnd.Start,
                atOtherEnd != otherReversed ? CurveEnd.End : CurveEnd.Start, tolerance);
            await Assert.That(result.HasValue).IsTrue();
            var joined = result.GetValueOrDefault();
            await Assert.That(line.Evaluate(reversed ? joined.Max : joined.Min)).IsEqualTo(atEnd ? start : far);
            await Assert.That(line.Evaluate(reversed ? joined.Min : joined.Max)).IsEqualTo(atEnd ? far : end);
            await Assert.That(other.Evaluate(otherReversed ? otherDomain.Max : otherDomain.Min)).IsEqualTo(otherStart);
            await Assert.That(other.Evaluate(otherReversed ? otherDomain.Min : otherDomain.Max)).IsEqualTo(otherEnd);
        }
    }
}
