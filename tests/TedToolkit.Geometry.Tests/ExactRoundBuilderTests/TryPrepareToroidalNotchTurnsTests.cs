// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the near-seam #19689 stock from solidcore-ops/tests/blend.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.ExactRoundBuilderTests;

internal sealed class TryPrepareToroidalNotchTurnsTests
{
    /// <summary>Certifies both section turns and both cap loops on their shared spatial and UV clocks.</summary>
    [Test]
    public async Task Should_prepare_both_turns_and_the_closed_inner_round_after_relocating_the_seam()
    {
        const double major = 1.8;
        const double minor = .6;
        const double notchRadius = .07;
        const double tolerance = 1e-8;
        var sharpRadius = major + minor;
        var angle = Math.Asin((9e-5 + notchRadius) / sharpRadius);
        var (sin, cos) = Math.SinCos(angle);
        var direction = new Vector3d(cos, sin, 0);
        var torus = BrepPrimitives.CreateTorus(Frame3d.Identity, major, minor);
        var below = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-3.4, -3.4, -1.6)), 6.8, 6.8, 1.6);
        var tool = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(direction.Scale(sharpRadius)), notchRadius, .3);
        var half = BrepOperations.Boolean(Record(torus), Record(below), BrepBooleanOperation.Difference);
        var sharp = BrepOperations.Boolean(half, Record(tool), BrepBooleanOperation.Difference);
        var stock = BrepConverter.ToKernel(sharp, validateTopology: true);
        var ids = Enumerable.Range(0, stock.Faces.Length).Select(i => new BrepFaceId(i)).ToArray();
        var wall = ids.Single(id => stock.GetFace(id).SurfaceLabel is TorusFaceLabel);
        var notch = ids.Single(id => stock.GetFace(id).SurfaceLabel is CylinderFaceLabel);
        var cap = ids.Single(id => stock.GetFace(id) is { Plane: not null, Loops.Length: 2 });

        await Assert.That(stock.TryMoveToroidalBandSeam(wall, direction, out var moved)).IsTrue();
        var prepared = ExactRoundBuilder.TryPrepareToroidalNotchTurns(moved, cap, wall, notch, .084, tolerance, out var turns);
        await Assert.That(prepared).IsTrue();
        var result = turns!;
        await Assert.That(result.First.HeldSide.Edge).IsNotEqualTo(result.Second.HeldSide.Edge);
        await Assert.That(result.Rims.OuterLoop).IsNotEqualTo(result.Rims.InnerLoop);
        foreach (var turn in new[] { result.First, result.Second })
        {
            var held = moved.GetEdge(turn.HeldSide.Edge);
            await Assert.That(held.Interval.Min).IsLessThan(turn.HeldSide.Parameter);
            await Assert.That(turn.HeldSide.Parameter).IsLessThan(held.Interval.Max);
            await Assert.That(turn.BetweenRounds.Curve.Evaluate(1)).IsEqualTo(turn.BetweenRoundAndWall.Curve.Evaluate(0));
            await Assert.That(turn.BetweenRounds.FirstTrim.Evaluate(1)).IsEqualTo(turn.BetweenRoundAndWall.FirstTrim.Evaluate(0));
            await Assert.That(turn.BetweenRoundAndWall.Curve.Evaluate(1)).IsEqualTo(turn.HeldSide.Point);
            await CheckTrace(turn.BetweenRounds);
            await CheckTrace(turn.BetweenRoundAndWall);
        }

        var rails = result.Rails;
        var inner = result.InnerRound.ActiveSurfaceBounds;
        await Assert.That(rails.InnerCap.Clock).IsEqualTo(inner.U);
        await Assert.That(rails.InnerWall.Clock).IsEqualTo(inner.U);
        await Assert.That(rails.InnerMeridian.Clock).IsEqualTo(inner.V);
        await Assert.That(rails.InnerMeridian.LowTrim.Evaluate(inner.V.Min).X).IsEqualTo(inner.U.Min);
        await Assert.That(rails.InnerMeridian.HighTrim.Evaluate(inner.V.Min).X).IsEqualTo(inner.U.Max);
        await Assert.That(rails.InnerMeridian.LowLift).IsLessThanOrEqualTo(tolerance);
        await Assert.That(rails.InnerMeridian.HighLift).IsLessThanOrEqualTo(tolerance);
        foreach (var rail in new[] { rails.OuterCap, rails.NotchCap, rails.OuterWall, rails.NotchWall, rails.InnerCap, rails.InnerWall })
        {
            await Assert.That(rail.Clock.HasSameBounds(rail.Curve.DomainStart, rail.Curve.DomainEnd)).IsTrue();
            await Assert.That(rail.Clock.HasSameBounds(rail.RetainedTrim.DomainStart, rail.RetainedTrim.DomainEnd)).IsTrue();
            await Assert.That(rail.Clock.HasSameBounds(rail.RoundTrim.DomainStart, rail.RoundTrim.DomainEnd)).IsTrue();
            await Assert.That(rail.RetainedLift).IsLessThanOrEqualTo(tolerance);
            await Assert.That(rail.RoundLift).IsLessThanOrEqualTo(tolerance);
        }
        await Assert.That(moved.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        static async Task CheckTrace(ExactRoundBuilder.ConicalNotchTurnTrace trace)
        {
            var clock = new ParameterInterval(trace.Curve.DomainStart, trace.Curve.DomainEnd);
            await Assert.That(clock.HasSameBounds(trace.FirstTrim.DomainStart, trace.FirstTrim.DomainEnd)).IsTrue();
            await Assert.That(clock.HasSameBounds(trace.SecondTrim.DomainStart, trace.SecondTrim.DomainEnd)).IsTrue();
            await Assert.That(trace.FirstLift).IsLessThanOrEqualTo(tolerance);
            await Assert.That(trace.SecondLift).IsLessThanOrEqualTo(tolerance);
        }
    }

    private static BrepRecord Record(Brep body) => BrepConverter.ToRecordWithRadialUses(body);
}