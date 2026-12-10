// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the station fixtures in solidcore/src/blend/fillet_section/setback_station.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class ChamferSetbackStationTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly PlanarSurface3d Flat = new(default, X, Y);

    /// <summary>Replays the four pinned rim stations on the flat and spherical supports.</summary>
    [Test]
    [Arguments(0d)]
    [Arguments(.3)]
    [Arguments(.75)]
    [Arguments(1.2)]
    public async Task Should_find_both_hemisphere_feet_and_their_motion(double station)
    {
        var edge = Rim(station);
        var radial = new Vector3d(Math.Cos(station), Math.Sin(station), 0);
        var sphere = new SphereSurface3d(Frame3d.Identity, 5);
        var expectedOnSphere = radial.Scale(4.9).Add(Z.Scale(3 * Math.Sqrt(11) / 10));

        await CheckFoot(Flat, new(edge.Position.X, edge.Position.Y), edge, radial.Scale(-1), 2,
            radial.Scale(3).AsPoint(), 1e-12);
        await CheckFoot(sphere, new(station, 0), edge, Z, 1, expectedOnSphere.AsPoint(), 1e-12);
    }

    /// <summary>Replays the pinned sixty-degree wedge with distances 1.5 and 2.</summary>
    [Test]
    public async Task Should_find_straight_setbacks_on_both_planes()
    {
        var angle = Math.PI / 3;
        var tiltedDirection = new Vector3d(0, Math.Cos(angle), Math.Sin(angle));
        var tilted = new PlanarSurface3d(default, X, tiltedDirection);
        var edge = new CurveDerivatives3d(new(1.5, 0, 0), new(2, 0, 0), default);
        var edgeParameters = new Point2d(1.5, 0);

        await CheckFoot(Flat, edgeParameters, edge, Y, 1.5, edge.Position.Along(Y, 1.5), 1e-13);
        await CheckFoot(tilted, edgeParameters, edge, tiltedDirection, 2,
            edge.Position.Along(tiltedDirection, 2), 1e-13);
    }

    /// <summary>Keeps finite inverses for regularly parameterized surfaces with small chart scales.</summary>
    [Test]
    public async Task Should_accept_a_finite_inverse_below_an_absolute_determinant_cutoff()
    {
        const double chartScale = 1e-13;
        var support = new PlanarSurface3d(default, X.Scale(chartScale), Y.Scale(chartScale));
        var edge = new CurveDerivatives3d(new(1.5, 0, 0), new(2, 0, 0), default);
        await CheckFoot(support, new(1.5 / chartScale, 0), edge, Y, 2, new(1.5, 2, 0), 1e-13);
    }

    /// <summary>Keeps both outputs at their defaults for the pinned invalid setbacks.</summary>
    [Test]
    [Arguments(0d)]
    [Arguments(-1d)]
    [Arguments(double.NaN)]
    [Arguments(double.PositiveInfinity)]
    public async Task Should_refuse_invalid_setbacks(double setback)
    {
        var edge = Rim(0);
        var uv = new Point2d(5, 0);
        await Assert.That(ExactRoundBuilder.TryGetChamferSetbackSeed(Flat, uv, X.Scale(-1), setback, out var seed))
            .IsFalse();
        await Assert.That(seed).IsEqualTo(default(Point2d));
        await Assert.That(ExactRoundBuilder.TrySolveChamferSetbackFoot(Flat, edge, setback, uv, out var foot))
            .IsFalse();
        await Assert.That(foot).IsEqualTo(default(ChamferSetbackFoot));
    }

    /// <summary>Refuses a normal edge, an unoriented sense, and a singular foot seed.</summary>
    [Test]
    public async Task Should_refuse_undefined_tangents_and_singular_foot_steps()
    {
        var edge = Rim(0);
        var uv = new Point2d(5, 0);
        await Assert.That(ExactRoundBuilder.TryGetChamferSetbackTangent(Flat, uv, edge with { FirstDerivative = Z },
            X.Scale(-1), out var unsupported)).IsFalse();
        await Assert.That(unsupported).IsEqualTo(default(Vector3d));
        await Assert.That(ExactRoundBuilder.TryGetChamferSetbackTangent(Flat, uv, edge, Y, out var unoriented))
            .IsFalse();
        await Assert.That(unoriented).IsEqualTo(default(Vector3d));
        await Assert.That(ExactRoundBuilder.TrySolveChamferSetbackFoot(Flat, edge, 2, uv, out var foot)).IsFalse();
        await Assert.That(foot).IsEqualTo(default(ChamferSetbackFoot));
    }

    /// <summary>Replays the pinned setback beyond the diameter of the sphere.</summary>
    [Test]
    public async Task Should_refuse_a_spherical_foot_past_the_diameter()
    {
        var sphere = new SphereSurface3d(Frame3d.Identity, 5);
        var edge = Rim(0);
        await Assert.That(ExactRoundBuilder.TryGetChamferSetbackTangent(sphere, default, edge, Z, out var tangent))
            .IsTrue();
        await Assert.That(ExactRoundBuilder.TryGetChamferSetbackSeed(sphere, default, tangent, 11, out var seed))
            .IsTrue();
        await Assert.That(ExactRoundBuilder.TrySolveChamferSetbackFoot(sphere, edge, 11, seed, out var foot)).IsFalse();
        await Assert.That(foot).IsEqualTo(default(ChamferSetbackFoot));
    }

    private static CurveDerivatives3d Rim(double station)
    {
        var (sin, cos) = Math.SinCos(station);
        return new(new(5 * cos, 5 * sin, 0), new(-5 * sin, 5 * cos, 0), new(-5 * cos, -5 * sin, 0));
    }

    private static async Task CheckFoot(ISurface3d support, Point2d edgeParameters, CurveDerivatives3d edge,
        Vector3d intoFace, double setback, Point3d expected, double positionTolerance)
    {
        await Assert.That(ExactRoundBuilder.TryGetChamferSetbackTangent(support, edgeParameters, edge, intoFace,
            out var tangent)).IsTrue();
        await Assert.That(tangent.Subtract(intoFace).Length).IsLessThanOrEqualTo(1e-12);
        await Assert.That(ExactRoundBuilder.TryGetChamferSetbackSeed(support, edgeParameters, tangent, setback,
            out var seed)).IsTrue();
        await Assert.That(ExactRoundBuilder.TrySolveChamferSetbackFoot(support, edge, setback, seed, out var foot))
            .IsTrue();
        var delta = foot.Point.OffsetFrom(edge.Position);
        await Assert.That(foot.Point.OffsetFrom(expected).Length).IsLessThanOrEqualTo(positionTolerance);
        var lifted = support.Evaluate(foot.Parameters.X, foot.Parameters.Y);
        await Assert.That(lifted.OffsetFrom(foot.Point).Length).IsLessThanOrEqualTo(positionTolerance);
        await Assert.That(Math.Abs(delta.Dot(foot.SetbackDerivative) / setback - 1)).IsLessThanOrEqualTo(1e-10);
        await Assert.That(Math.Abs(foot.SetbackDerivative.Dot(edge.FirstDerivative))).IsLessThanOrEqualTo(1e-10);
    }
}
