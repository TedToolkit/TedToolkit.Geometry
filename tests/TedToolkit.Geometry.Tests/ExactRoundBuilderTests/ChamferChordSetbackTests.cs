// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the chord fixtures in solidcore/src/blend/fillet_section/setback_station.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class ChamferChordSetbackTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly PlanarSurface3d Flat = new(default, X, Y);
    private static readonly SphereSurface3d Ball = new(Frame3d.Identity, 5);

    /// <summary>Replays the pinned hemisphere chords at both stations and all four setbacks.</summary>
    [Test]
    [Arguments(0d, .3)]
    [Arguments(0d, 1d)]
    [Arguments(0d, 1.5)]
    [Arguments(0d, 3d)]
    [Arguments(.9, .3)]
    [Arguments(.9, 1d)]
    [Arguments(.9, 1.5)]
    [Arguments(.9, 3d)]
    public async Task Should_find_the_growing_hemisphere_chord_root(double station, double setback)
    {
        var (edge, radial, parameters) = Rim(station);
        var tangents = await GetRimTangents(edge, radial, parameters);
        var chord = Math.Sqrt(2 * setback * setback - setback * setback * setback / Ball.Radius);

        await Assert.That(ExactRoundBuilder.TrySolveChamferChordSetback(Flat, Ball, edge, parameters, tangents, chord,
            out var result)).IsTrue();
        await Assert.That(Math.Abs(result.Setback - setback)).IsLessThanOrEqualTo(1e-12 * (1 + setback));
        var expectedOnFlat = edge.Position.Along(radial, -setback);
        var (sin, cos) = Math.SinCos(Math.Asin(0.5 * setback / Ball.Radius));
        var expectedOnBall = edge.Position.Along(Z.Scale(cos).Subtract(radial.Scale(sin)), setback);
        await Assert.That(result.FirstFoot.Point.OffsetFrom(expectedOnFlat).Length).IsLessThanOrEqualTo(1e-11);
        await Assert.That(result.SecondFoot.Point.OffsetFrom(expectedOnBall).Length).IsLessThanOrEqualTo(1e-11);
        var gap = result.FirstFoot.Point.OffsetFrom(result.SecondFoot.Point);
        await Assert.That(Math.Abs(gap.Length - chord)).IsLessThanOrEqualTo(1e-11);
        await Assert.That(gap.Dot(result.FirstFoot.SetbackDerivative.Subtract(result.SecondFoot.SetbackDerivative)))
            .IsGreaterThan(0);
    }

    /// <summary>Replays the pinned unit chord on a sixty-degree wedge.</summary>
    [Test]
    public async Task Should_recover_the_unit_setback_on_a_sixty_degree_wedge()
    {
        var (sin, cos) = Math.SinCos(Math.PI / 3);
        var tiltedDirection = new Vector3d(0, cos, sin);
        var tilted = new PlanarSurface3d(default, X, tiltedDirection);
        var edge = new CurveDerivatives3d(new(1.5, 0, 0), new(2, 0, 0), default);
        var parameters = new Point2d(1.5, 0);

        await Assert.That(ExactRoundBuilder.TrySolveChamferChordSetback(Flat, tilted, edge, (parameters, parameters),
            (Y, tiltedDirection), 1, out var result)).IsTrue();
        await Assert.That(Math.Abs(result.Setback - 1)).IsLessThan(1e-14);
        await Assert.That(result.FirstFoot.Point.OffsetFrom(edge.Position.Along(Y, 1)).Length).IsLessThan(1e-13);
        await Assert.That(result.SecondFoot.Point.OffsetFrom(edge.Position.Along(tiltedDirection, 1)).Length)
            .IsLessThan(1e-13);
    }

    /// <summary>The largest pinned hemisphere chord is shorter than six on the growing branch.</summary>
    [Test]
    [Arguments(0d)]
    [Arguments(.9)]
    public async Task Should_refuse_a_chord_past_the_growing_branch(double station)
    {
        var (edge, radial, parameters) = Rim(station);
        var tangents = await GetRimTangents(edge, radial, parameters);
        await Assert.That(ExactRoundBuilder.TrySolveChamferChordSetback(Flat, Ball, edge, parameters, tangents, 6,
            out var result)).IsFalse();
        await Assert.That(result).IsEqualTo(default(ChamferChordSetback));
    }

    /// <summary>Refuses chord lengths outside the finite positive range.</summary>
    [Test]
    [Arguments(0d)]
    [Arguments(-1d)]
    [Arguments(double.NaN)]
    [Arguments(double.PositiveInfinity)]
    public async Task Should_refuse_invalid_chord_lengths(double chord)
    {
        var (edge, radial, parameters) = Rim(0);
        var tangents = await GetRimTangents(edge, radial, parameters);
        await Assert.That(ExactRoundBuilder.TrySolveChamferChordSetback(Flat, Ball, edge, parameters, tangents, chord,
            out var result)).IsFalse();
        await Assert.That(result).IsEqualTo(default(ChamferChordSetback));
    }

    private static (CurveDerivatives3d Edge, Vector3d Radial, (Point2d First, Point2d Second) Parameters) Rim(double station)
    {
        var (sin, cos) = Math.SinCos(station);
        var radial = new Vector3d(cos, sin, 0);
        var point = radial.Scale(Ball.Radius).AsPoint();
        var edge = new CurveDerivatives3d(point, new(-Ball.Radius * sin, Ball.Radius * cos, 0),
            radial.Scale(-Ball.Radius));
        return (edge, radial, (new(point.X, point.Y), new(station, 0)));
    }

    private static async Task<(Vector3d First, Vector3d Second)> GetRimTangents(CurveDerivatives3d edge, Vector3d radial,
        (Point2d First, Point2d Second) parameters)
    {
        await Assert.That(ExactRoundBuilder.TryGetChamferSetbackTangent(Flat, parameters.First, edge, radial.Scale(-1),
            out var first)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryGetChamferSetbackTangent(Ball, parameters.Second, edge, Z,
            out var second)).IsTrue();
        return (first, second);
    }
}
