// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests;

internal sealed class FaceBoundarySharedTerminalTests
{
    private const double Zone = 4e-5;
    private static readonly ParameterInterval Range = new(0, 1);

    /// <summary>Separates a near terminal departure from a run with a second modeled anchor.</summary>
    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_require_a_second_modeled_anchor_for_a_shared_vertex_run(bool contained, bool reversed)
    {
        var height = contained ? 0 : .02;
        var farA = new Point3d(3, 0, 0);
        var farB = new Point3d(2, height, 0);
        var a = Quadratic(default, new(1.5, 0, 0), farA).InsertKnot(.04 / 3);
        var b = Quadratic(default, new(1, 0, 0), farB).InsertKnot(.02);
        await VerifyFace(a, b, reversed, shouldFailValidation: contained);
    }

    /// <summary>Keeps a common straight prefix even though both far terminals depart.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_report_a_shared_analytic_prefix_without_a_second_modeled_anchor(bool reversed)
    {
        double[] knots = [0, 0, .25, 1, 1];
        var a = new BSplineCurve(1, [default, new(1, 0, 0), new(3, .5, 0)], knots);
        var b = new BSplineCurve(1, [default, new(1, 0, 0), new(3, -.5, 0)], knots);
        await VerifyFace(a, b, reversed, shouldFailValidation: true);
    }

    private static async Task VerifyFace(BSplineCurve a, BSplineCurve b, bool reversed, bool shouldFailValidation)
    {
        var farA = a.Evaluate(1);
        var farB = b.Evaluate(1);
        var bridge = Quadratic(farA, new(Math.Max(farA.X, farB.X) + .5, 1, 0), farB);
        if (reversed)
            b = b.Reverse();
        var bEdge = new BrepEdge(b, Range, new(reversed ? 2 : 0), new(reversed ? 0 : 2)) { Tolerance = Zone };
        BrepEdgeUse[] loop = reversed
            ? [new(new(0), true, a), new(new(1), true, b), new(new(2), true, bridge)]
            : [new(new(1), true, b), new(new(0), false, a), new(new(2), false, bridge)];
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var body = new Brep([new(default), new(farA), new(farB)],
            [new BrepEdge(a, Range, new(0), new(1)) { Tolerance = Zone }, bEdge,
                new BrepEdge(bridge, Range, new(1), new(2)) { Tolerance = Zone }],
            [new(loop)], [new(plane, new(-1, -1, 4, 2), [new(0)])],
            [new(new(0), [new(new(0), false), new(new(0), true)])], [new(true, [new(0)])], Zone);

        var check = body.CheckFaceBoundaryCoincidence(new(0));
        await Assert.That(check.HasUnmeasuredEdges).IsFalse();
        await Assert.That(check.OverlappingEdges).IsEqualTo(reversed ? (new BrepEdgeId(0), new BrepEdgeId(1))
            : (new BrepEdgeId(1), new BrepEdgeId(0)));
        var full = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.GeometryChecked).IsTrue();
        await Assert.That(full.Findings.Any(finding => finding.Kind == BrepValidationKind.OverlappingFaceEdges))
            .IsEqualTo(shouldFailValidation);
    }

    private static BSplineCurve Quadratic(Point3d start, Point3d handle, Point3d end) =>
        new(2, [start, handle, end], [0, 0, 0, 1, 1, 1]);
}
