// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the cubic classification cases in SolidCore's solidcore-ops/src/curve.rs and SolidCraft's crates/io/src/svg.rs.

using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CubicClassificationTests
{
    /// <summary>Verifies the inclusive finite-chord tolerance and the unchanged controls of accepted cubics.</summary>
    [Test]
    [Arguments(0d, CubicStanding.Chord)]
    [Arguments(.9e-5, CubicStanding.Chord)]
    [Arguments(1e-5, CubicStanding.Chord)]
    [Arguments(1.1e-5, CubicStanding.Curve)]
    [Arguments(2d, CubicStanding.Curve)]
    public async Task Should_classify_the_cubic_by_its_controls_and_keep_accepted_spans(double offset, CubicStanding expected)
    {
        var span = new CubicFitSpan(default, new(3, offset, 0), new(7, 0, 0), new(10, 0, 0));

        await Assert.That(CurveOperations.ClassifyCubic(span)).IsEqualTo(expected);
        var pieces = CurveOperations.GetCubicPieces(span);
        await Assert.That(pieces.Length).IsEqualTo(1);
        await Assert.That(pieces[0]).IsEqualTo(new CubicPiece(span, expected));
    }

    /// <summary>Verifies that the chord-first rule accepts an entirely coincident control polygon.</summary>
    [Test]
    public async Task Should_keep_a_single_point_as_its_own_chord()
    {
        var point = new Coordinate3(1, 2, 3);
        var span = new CubicFitSpan(point, point, point, point);

        await Assert.That(CurveOperations.ClassifyCubic(span)).IsEqualTo(CubicStanding.Chord);
        var pieces = CurveOperations.GetCubicPieces(span);
        await Assert.That(pieces.Length).IsEqualTo(1);
        await Assert.That(pieces[0]).IsEqualTo(new CubicPiece(span, CubicStanding.Chord));
    }

    /// <summary>Verifies that equal endpoints do not discard a regular closed cubic outside chord tolerance.</summary>
    [Test]
    public async Task Should_keep_a_regular_closed_cubic()
    {
        var span = new CubicFitSpan(default, new(10, 10, 0), new(-10, 10, 0), default);

        await Assert.That(CurveOperations.ClassifyCubic(span)).IsEqualTo(CubicStanding.Curve);
        var pieces = CurveOperations.GetCubicPieces(span);
        await Assert.That(pieces.Length).IsEqualTo(1);
        await Assert.That(pieces[0]).IsEqualTo(new CubicPiece(span, CubicStanding.Curve));
    }

    /// <summary>Verifies that a point-sized box at the intersection tolerance bypasses the start-handle check.</summary>
    [Test]
    public async Task Should_keep_a_point_sized_nonlinear_control_polygon_at_the_box_tolerance()
    {
        var span = new CubicFitSpan(default, default, new(0, 2e-5, 0), default);
        var larger = span with { SecondControl = new(0, Math.BitIncrement(2e-5), 0) };

        await Assert.That(CurveOperations.ClassifyCubic(span)).IsEqualTo(CubicStanding.Curve);
        await Assert.That(CurveOperations.ClassifyCubic(larger)).IsEqualTo(CubicStanding.Refused);
    }

    /// <summary>Verifies that a model-scaled coincident handle is refused when it is at the authored start.</summary>
    [Test]
    public async Task Should_apply_the_coincidence_check_in_the_authored_direction()
    {
        const double origin = 900_000_000;
        var span = new CubicFitSpan(new(origin, 1, 0), new(origin, 0, 0), new(origin + 10 - .0005, 0, 0), new(origin + 10, 0, 0));
        var reversed = new CubicFitSpan(span.End, span.SecondControl, span.FirstControl, span.Start);

        await Assert.That(CurveOperations.ClassifyCubic(span)).IsEqualTo(CubicStanding.Curve);
        await Assert.That(CurveOperations.ClassifyCubic(reversed)).IsEqualTo(CubicStanding.Refused);
    }

    /// <summary>Verifies that each accepted subcurve reconstructs the rescued SVG cubic and preserves its exact area integral.</summary>
    [Test]
    public async Task Should_split_a_refused_cubic_and_reconstruct_its_original_polynomial()
    {
        // The translated f cubic in SolidCraft's imported_cubic_outlines_extrude_to_valid_solids.
        const double millimetersPerPixel = 25.4 / 96;
        var original = new CubicFitSpan(default, Scale(.001, .002), Scale(.002, .001), Scale(0, 100));
        var source = ToSpline(original);
        double[] stations = [0, 1 / 3d, 2 / 3d, 1];

        await Assert.That(CurveOperations.ClassifyCubic(original)).IsEqualTo(CubicStanding.Refused);
        var pieces = CurveOperations.GetCubicPieces(original);
        await Assert.That(pieces.Length).IsGreaterThan(1);

        var from = 0d;
        var nextStart = original.Start;
        var area = 0d;
        foreach (var piece in pieces)
        {
            await Assert.That(piece.Standing).IsNotEqualTo(CubicStanding.Refused);
            await Assert.That(piece.Standing).IsEqualTo(CurveOperations.ClassifyCubic(piece.Span));
            await Assert.That(piece.Span.Start).IsEqualTo(nextStart);

            // Y is strictly increasing on this fixture, so it identifies each split parameter independently.
            var to = ParameterAtHeight(source, piece.Span.End.Y);
            await Assert.That(to).IsGreaterThan(from);
            var subcurve = ToSpline(piece.Span);
            foreach (var station in stations)
            {
                var expected = source.Evaluate(double.Lerp(from, to, station));
                var actual = subcurve.Evaluate(station);
                await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(4e-12);
            }

            from = to;
            nextStart = piece.Span.End;
            area += SignedArea(piece.Span);
        }

        await Assert.That(nextStart).IsEqualTo(original.End);
        var expectedArea = .07499955 * millimetersPerPixel * millimetersPerPixel;
        await Assert.That(area).IsEqualTo(expectedArea).Within(1e-14);

        static Coordinate3 Scale(double x, double y) => new(x * millimetersPerPixel, y * millimetersPerPixel, 0);
    }

    /// <summary>Verifies atomic refusal when a split chord stops or turns back, including after an accepted prefix.</summary>
    [Test]
    [Arguments(2d, 1d)]
    [Arguments(4d, 3d)]
    public async Task Should_return_the_whole_original_when_a_child_chord_backtracks(double second, double end)
    {
        var span = new CubicFitSpan(default, new(3, 0, 0), new(second, 0, 0), new(end, 0, 0));

        await Assert.That(CurveOperations.ClassifyCubic(span)).IsEqualTo(CubicStanding.Refused);
        var pieces = CurveOperations.GetCubicPieces(span);
        await Assert.That(pieces.Length).IsEqualTo(1);
        await Assert.That(pieces[0]).IsEqualTo(new CubicPiece(span, CubicStanding.Refused));
    }

    /// <summary>Verifies that both portable entry points reject coordinates outside the native numeric admission limits.</summary>
    [Test]
    [Arguments(double.NaN)]
    [Arguments(double.PositiveInfinity)]
    [Arguments(1e9 + 1)]
    public async Task Should_reject_invalid_coordinates(double x)
    {
        var span = new CubicFitSpan(default, new(1, 1, 0), new(2, 1, 0), new(x, 0, 0));
        Action classify = () => CurveOperations.ClassifyCubic(span);
        Action split = () => CurveOperations.GetCubicPieces(span);

        await Assert.That(classify).Throws<ArgumentException>();
        await Assert.That(split).Throws<ArgumentException>();
    }

    private static BSplineCurve ToSpline(CubicFitSpan span) =>
        new(3, [Read(span.Start), Read(span.FirstControl), Read(span.SecondControl), Read(span.End)], [0, 0, 0, 0, 1, 1, 1, 1]);

    private static Point3d Read(Coordinate3 point) => new(point.X, point.Y, point.Z);

    private static double ParameterAtHeight(BSplineCurve source, double height)
    {
        var lower = 0d;
        var upper = 1d;
        for (var iteration = 0; iteration < 52; iteration++)
        {
            var midpoint = (lower + upper) * .5;
            if (source.Evaluate(midpoint).Y < height)
                lower = midpoint;
            else
                upper = midpoint;
        }
        return (lower + upper) * .5;
    }

    // Exact polynomial integral of (x dy - y dx) / 2 in the cubic Bernstein basis.
    private static double SignedArea(CubicFitSpan span)
    {
        var (a, b, c, d) = span;
        return (6 * Cross(a, b) + 3 * Cross(a, c) + Cross(a, d) + 3 * Cross(b, c) + 3 * Cross(b, d) + 6 * Cross(c, d)) / 20;

        static double Cross(Coordinate3 p, Coordinate3 q) => p.X * q.Y - p.Y * q.X;
    }
}
