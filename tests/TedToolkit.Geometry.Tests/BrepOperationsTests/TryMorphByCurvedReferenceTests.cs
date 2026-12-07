// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Analytical witnesses for the single-quadratic branch of SolidCore's calculate_bounding_box_onto.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryMorphByCurvedReferenceTests
{
    private static readonly BrepFaceId Top = new(1);
    private static readonly BrepFaceId Control = new(0);

    /// <summary>Uses the positive rational quadratic's subdivided hull, including its interior maximum.</summary>
    [Test]
    public async Task Should_use_a_symmetric_rational_reference_hull()
    {
        // The original V handle is 10 and both ends are 4. The two retained midpoint handles project to 6.
        var control = RationalReference(1, new(10, 4));
        await CheckMorph(control, 10, 6);
    }

    /// <summary>Uses the pinned subdivided hull when its bound is greater than the curve's actual maximum.</summary>
    [Test]
    public async Task Should_keep_the_native_hull_for_a_nonsymmetric_quadratic()
    {
        // V(t) = 2 + 20t - 16t², so the true maximum is 33/4 at t = 5/8. The right midpoint handle is 9.
        var control = BuildReference(
            new SplineCurve2dRecord(2, [new(0, 2), new(5, 12), new(10, 6)], [0, 0, 0, 1, 1, 1]),
            new SplineCurveRecord(2, [new(0, 2, 5), new(5, 12, 5), new(10, 6, 5)], [0, 0, 0, 1, 1, 1], []),
            new(0, 2), new(10, 6));

        await CheckMorph(control, 10, 9);
    }

    /// <summary>Uses the bounded interval of a rational trim whose loop traversal reverses its edge.</summary>
    [Test]
    public async Task Should_extract_the_active_reversed_rational_trim_before_subdivision()
    {
        // Over [0, 1/4], U and V increase to the exact rational endpoint. The unused peak at 1/2 contributes nothing.
        const double u = 25d / 13;
        const double v = 70d / 13;
        var control = RationalReference(.25, new(u, v));
        await Assert.That(control.Loops[0].Trims[2].IsReversed).IsTrue();
        await Assert.That(control.Loops[0].Trims[2].ParameterInterval).IsEqualTo(new TrimIntervalRecord(0, .25));

        await CheckMorph(control, u, v);
    }

    /// <summary>Refuses a valid higher-degree nonlinear reference before publishing any morphed body.</summary>
    [Test]
    public async Task Should_refuse_a_cubic_reference_trim()
    {
        var control = BuildReference(
            new SplineCurve2dRecord(3, [new(0, 4), new(3, 8), new(7, 8), new(10, 4)], [0, 0, 0, 0, 1, 1, 1, 1]),
            new SplineCurveRecord(3, [new(0, 4, 5), new(3, 8, 5), new(7, 8, 5), new(10, 4, 5)],
                [0, 0, 0, 0, 1, 1, 1, 1], []), new(0, 4), new(10, 4));
        control.ValidateTopology(requireMatchingTrimParameters: true);

        await Assert.That(BrepOperations.TryMorphBySurface(Target(), Basis(), Top, control, Control, out var result)).IsFalse();
        await Assert.That(result).IsNull();
    }

    private static async Task CheckMorph(BrepRecord control, double uMax, double vMax)
    {
        control.ValidateTopology(requireMatchingTrimParameters: true);
        var target = Target();
        await Assert.That(BrepOperations.TryMorphBySurface(target, Basis(), Top, control, Control, out var result)).IsTrue();

        var morphed = result!;
        morphed.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(morphed.Vertices.Length).IsEqualTo(target.Vertices.Length);
        for (var i = 0; i < target.Vertices.Length; i++)
        {
            var original = target.Vertices[i].Point;
            var mapped = morphed.Vertices[i].Point;
            await Assert.That(mapped.X).IsEqualTo(original.X * uMax / 10).Within(1e-10);
            await Assert.That(mapped.Y).IsEqualTo(original.Y * vMax / 10).Within(1e-10);
            await Assert.That(mapped.Z).IsEqualTo(original.Z + 4).Within(1e-10);
        }

        var body = BrepConverter.ToKernel(morphed, validateTopology: true);
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetVolume()).IsEqualTo(6 * uMax * vMax / 100).Within(1e-8);
    }

    private static BrepRecord Target() =>
        BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 1).Translate(new(2, 3, 2)));

    private static BrepRecord Basis() =>
        BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 1));

    private static BrepRecord RationalReference(double end, Coordinate2 right) => BuildReference(
        new HomogeneousSplineCurve2dRecord(2, [new(new(0, 4), 1), new(new(2.5, 5), .5), new(new(10, 4), 1)],
            [0, 0, 0, 1, 1, 1]),
        new HomogeneousSplineCurveRecord(2, [new(new(0, 4, 5), 1), new(new(2.5, 5, 2.5), .5), new(new(10, 4, 5), 1)],
            [0, 0, 0, 1, 1, 1]), new(0, 4), right, end);

    private static BrepRecord BuildReference(UvCurveRecord top, CurveRecord spatialTop, Coordinate2 left,
        Coordinate2 right, double end = 1)
    {
        var bottomLeft = new Coordinate3(left.X, 0, 5);
        var bottomRight = new Coordinate3(right.X, 0, 5);
        var topLeft = new Coordinate3(left.X, left.Y, 5);
        var topRight = new Coordinate3(right.X, right.Y, 5);
        var face = FaceRecord.FromPlane(new PlaneSurfaceRecord(new(0, 0, 5), new(1, 0, 0), new(0, 1, 0)),
            new(-2, -2, 15, 15), [0]);
        return new BrepRecord(BrepRecord.CurrentVersion,
            [new(bottomLeft, null), new(bottomRight, null), new(topRight, null), new(topLeft, null)],
            [LineEdge(bottomLeft, bottomRight, 0, 1), LineEdge(bottomRight, topRight, 1, 2),
                new(spatialTop, 0, end, 3, 2, false, null), LineEdge(topLeft, bottomLeft, 3, 0)],
            [new([LineTrim(bottomLeft, bottomRight, 0), LineTrim(bottomRight, topRight, 1),
                new(2, null, true, top) { ParameterInterval = end == 1 ? null : new TrimIntervalRecord(0, end) },
                LineTrim(topLeft, bottomLeft, 3)])],
            [face], [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
    }

    private static EdgeRecord LineEdge(Coordinate3 start, Coordinate3 end, int first, int last) =>
        new(new SegmentRecord(start, end), 0, 1, first, last, false, null);

    private static TrimRecord LineTrim(Coordinate3 start, Coordinate3 end, int edge) =>
        new(edge, null, false, new SplineCurve2dRecord(1, [new(start.X, start.Y), new(end.X, end.Y)], [0, 0, 1, 1]));
}
