// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Reproduces the two consecutive terminal spans of the WR-614 curved-strip cap.

namespace TedToolkit.Geometry.Tests;

internal sealed class EllipticTerminalContactTests
{
    [Test]
    public async Task Identical_elliptic_arcs_still_overlap()
    {
        var a = new BSplineCurve(2, [new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)],
            [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]).InsertKnot(.125);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var edge = new BrepEdge(a, new(0, 1), new(0), new(1)) { Tolerance = 4e-5 };
        var body = new Brep([new(a.Evaluate(0)), new(a.Evaluate(1))], [edge, edge],
            [new(new BrepEdgeUse[] { new(new(0), false, a), new(new(1), true, a) })],
            [new(plane, new(0, 0, 1, 1), [new(0)])], [new(new(0), [new(new(0), false), new(new(0), true)])],
            [new(true, [new(0)])], 4e-5);
        await Assert.That(body.CheckFaceBoundaryCoincidence(new(0)).OverlappingEdges).IsEqualTo((new BrepEdgeId(0), new BrepEdgeId(1)));
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).Findings.Any(f => f.Kind == BrepValidationKind.OverlappingFaceEdges)).IsTrue();
    }

    [Test]
    [Arguments(.02, false)]
    [Arguments(1e-5, true)]
    [Arguments(0d, true)]
    public async Task Should_require_a_second_terminal_or_shared_geometry_across_consecutive_spans(
        double farSeparation, bool hasOverlap)
    {
        const double zone = 4e-5;
        var range = new ParameterInterval(0, 1);
        var a = Quadratic(default, new(1, 0, 0), new(2, 0, 0)).InsertKnot(1d / 128).InsertKnot(1d / 64);
        var b = Quadratic(default, new(.5, 0, 0), new(1, farSeparation, 0)).InsertKnot(1d / 64).InsertKnot(1d / 32);
        var endA = a.Evaluate(1);
        var endB = b.Evaluate(1);
        var close = Quadratic(endA, new(2.5, 1, 0), endB);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        foreach (var reverse in new[] { false, true })
        {
            var side = reverse ? b.Reverse() : b;
            BrepEdgeUse[] uses = [new(new(0), false, a), new(new(2), false, close), new(new(1), !reverse, side)];
            var body = new Brep([new(default), new(endA), new(endB)],
                [new BrepEdge(a, range, new(0), new(1)) { Tolerance = zone },
                    new BrepEdge(side, range, new(reverse ? 2 : 0), new(reverse ? 0 : 2)) { Tolerance = zone },
                    new BrepEdge(close, range, new(1), new(2)) { Tolerance = zone }],
                [new(uses)], [new(plane, new(-1, -1, 3, 2), [new(0)])],
                [new(new(0), [new(new(0), false), new(new(0), true)])], [new(true, [new(0)])], zone);
            var raw = body.CheckFaceBoundaryCoincidence(new(0));
            await Assert.That(raw.OverlappingEdges).IsEqualTo((new BrepEdgeId(0), new BrepEdgeId(1)));
            var full = body.CheckBrep(BrepValidationLevel.Full);
            await Assert.That(full.GeometryChecked).IsTrue();
            await Assert.That(full.Findings.Any(f => f.Kind == BrepValidationKind.OverlappingFaceEdges)).IsEqualTo(hasOverlap);
        }

        static BSplineCurve Quadratic(Point3d start, Point3d handle, Point3d end) =>
            new(2, [start, handle, end], [0, 0, 0, 1, 1, 1]);
    }
}
