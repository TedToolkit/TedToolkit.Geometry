// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts TestSmCreateLineSegment in tests/SM_API_test/src/TestSmCurves.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.LineSegment3dTests;

internal sealed class CreateTests
{
    [Test]
    public async Task Should_create_the_segment_and_validate_line_and_ellipse_inputs()
    {
        var end = new Point3d(10, 10, 0);
        await Assert.That(LineSegment3d.TryCreate(default, end, out var segment)).IsTrue();
        await Assert.That(segment.Evaluate(0)).IsEqualTo(default(Point3d));
        await Assert.That(segment.Evaluate(1)).IsEqualTo(end);

        var line = new Line3d(default, new(10, 10, 0));
        await Assert.That(Line3d.TryCreate(default, default, out line)).IsFalse();
        await Assert.That(line).IsEqualTo(default(Line3d));

        var ellipse = new Ellipse3d(default, 2, 1);
        await Assert.That(Ellipse3d.TryCreate(default, -2, 1, out ellipse)).IsFalse();
        await Assert.That(ellipse).IsEqualTo(default(Ellipse3d));

        var farCenter = new Point3d(0, 1e16, 0);
        await Assert.That(Ellipse3d.TryCreate(farCenter, 0.5, 1e10, out var far)).IsTrue();
        await Assert.That(far.XRadius).IsEqualTo(0.5);
        await Assert.That(far.YRadius).IsEqualTo(1e10);
        await Assert.That(far.Evaluate(Math.PI / 2).Y).IsEqualTo(1e16 + 1e10);
        await Assert.That(Ellipse3d.TryCreate(farCenter, 1e10, 0.5, out far)).IsFalse();
        await Assert.That(far).IsEqualTo(default(Ellipse3d));
    }
}
