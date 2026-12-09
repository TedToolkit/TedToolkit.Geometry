// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the moved_faces_fill path in solidcore-ops/src/blend.rs with a constructed diagonal notch.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class MovedFaceBlendRunOutTests
{
    private const double Radius = 10;
    private const double HalfLength = 20;
    private const double Setback = 2;

    /// <summary>Fills a diagonal cylindrical notch whose two clipped backings both require a selected-face move.</summary>
    [Test]
    public async Task Should_fill_a_diagonal_notch_using_moved_faces()
    {
        var stock = CreateDiagonalNotch();
        var guide = FindNotchGuide(stock);
        var source = BrepConverter.ToRecordWithRadialUses(stock);
        var sourceSnapshot = JsonSerializer.Serialize(source);
        var sourceVolume = stock.GetVolume(1e-8);
        var expectedStock = HalfLength * Math.PI * Radius * Radius + 4 * Radius * Radius * Radius / 3;
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(sourceVolume).IsEqualTo(expectedStock).Within(1e-5);
        await Assert.That(stock.TryPlanBlendRunOut([guide], BrepBlendRunOutKind.Chamfer, [Setback], out var plans)).IsTrue();
        var plan = plans.Single();
        await Assert.That(plan.IsConcave).IsTrue();

        var backings = plan.GetBackingSlabs();
        await Assert.That(backings.Length).IsEqualTo(2);
        foreach (var slab in backings)
        {
            var clipped = Brep.Boolean(stock, CreateSlabTool(slab), BrepBooleanOperation.Intersection);
            await Assert.That(clipped.GetMaterialCensus().SolidCount).IsEqualTo(1);
            await Assert.That(clipped.IsBlendBackingSlabPrismatic(slab.Frame, slab.Levels.Min, slab.Levels.Max)).IsFalse();
        }

        var firstBack = FindBackFace(stock, plan.FirstBack, plan.Tolerance);
        var secondBack = FindBackFace(stock, plan.SecondBack, plan.Tolerance);
        await Assert.That(firstBack != secondBack).IsTrue();
        foreach (var face in new[] { firstBack, secondBack })
        {
            var moved = stock.OffsetFaces([face], plan.Reach);
            await Assert.That(moved.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await Assert.That(moved.GetVolume(1e-8) > sourceVolume).IsTrue();
        }

        var success = BrepOperations.TryBlendRunOut(source, [guide], BrepBlendRunOutKind.Chamfer, [Setback],
            out var completed, out var faces);

        await Assert.That(success).IsTrue();
        await Assert.That(completed).IsNotNull();
        await Assert.That(faces.Length).IsEqualTo(1);
        var result = BrepConverter.ToKernel(completed!, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(result.GetVolume(1e-8) - sourceVolume).IsEqualTo(ChamferGain()).Within(1e-5);

        var fillPoint = new Point3d(.5, .5, 0);
        await Assert.That(HoldsRegion(stock, fillPoint, isVoid: true)).IsTrue();
        await Assert.That(HoldsRegion(result, fillPoint, isVoid: false)).IsTrue();
        await Assert.That(HoldsRegion(result, new(-1, -1, 0), isVoid: false)).IsTrue();
        await Assert.That(HoldsRegion(result, new(1.5, 1.5, 0), isVoid: true)).IsTrue();
        await Assert.That(HoldsRegion(result, new(.5, .5, 10.1), isVoid: true)).IsTrue();

        var chamfer = faces.Single();
        await Assert.That(result.GetFace(chamfer).Surface.IsPlanar()).IsTrue();
        await Assert.That(result.TryGetFaceParametersAtPoint(chamfer, plan.FacePoint, plan.Tolerance, out _)).IsTrue();
        await Assert.That(result.TryGetFaceParametersAtPoint(chamfer, new(1, 1, -9.9), plan.Tolerance, out _)).IsTrue();
        await Assert.That(result.TryGetFaceParametersAtPoint(chamfer, new(1, 1, 9.9), plan.Tolerance, out _)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(sourceSnapshot);
    }

    /// <summary>Refuses a setback which reaches beyond the adjacent cylindrical trim on this same guide.</summary>
    [Test]
    public async Task Should_refuse_a_notch_setback_beyond_the_stock()
    {
        var stock = CreateDiagonalNotch();
        var guide = FindNotchGuide(stock);
        var source = BrepConverter.ToRecordWithRadialUses(stock);

        await Assert.That(stock.TryPlanBlendRunOut([guide], BrepBlendRunOutKind.Chamfer, [2 * Radius], out _)).IsFalse();

        var success = BrepOperations.TryBlendRunOut(source, [guide], BrepBlendRunOutKind.Chamfer, [2 * Radius],
            out var completed, out var faces);

        await Assert.That(success).IsFalse();
        await Assert.That(completed).IsNull();
        await Assert.That(faces.IsEmpty).IsTrue();
    }

    private static Brep CreateDiagonalNotch()
    {
        var diagonal = Math.Sqrt(.5);
        if (!Frame3d.TryCreate(new(-HalfLength * diagonal, -HalfLength * diagonal, 0),
                new(diagonal, -diagonal, 0), new(0, 0, -1), out var frame))
            throw new InvalidOperationException("The diagonal cylinder frame is invalid.");
        var cylinder = BrepPrimitives.CreateCylinder(frame, Radius, 2 * HalfLength);
        var tool = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(0, 0, -15)), 40, 40, 30);
        return Brep.Boolean(cylinder, tool, BrepBooleanOperation.Difference);
    }

    private static BrepEdgeId FindNotchGuide(Brep stock) =>
        Enumerable.Range(0, stock.Edges.Length).Select(index => new BrepEdgeId(index)).Single(edge =>
        {
            var data = stock.GetEdge(edge);
            var point = data.Curve.Evaluate(data.Interval.Midpoint);
            return double.Hypot(point.X, point.Y) < 1e-7 && Math.Abs(point.Z) < 1e-7 &&
                stock.GetRadialEdgeUses(edge).Length == 2;
        });

    private static BrepFaceId FindBackFace(Brep stock, Point3d witness, double tolerance) =>
        Enumerable.Range(0, stock.Faces.Length).Select(index => new BrepFaceId(index)).Single(face =>
            stock.TryGetFaceParametersAtPoint(face, witness, tolerance, out _));

    private static Brep CreateSlabTool(BrepBlendBackingSlab slab)
    {
        var a = slab.Rectangle.Min;
        var c = slab.Rectangle.Max;
        Point2d b = new(c.X, a.Y), d = new(a.X, c.Y);
        var loop = new PlanarProfileLoop([new ProfileLine(a, b), new ProfileLine(b, c),
            new ProfileLine(c, d), new ProfileLine(d, a)]);
        return BrepPrimitives.CreateProfilePrism(new(loop), slab.Frame, slab.Levels.Min, slab.Levels.Max);
    }

    private static bool HoldsRegion(Brep body, Point3d point, bool isVoid)
    {
        var location = body.ClassifyPoint(point, tolerance: body.Tolerance, bodyTolerance: body.Tolerance);
        return location.Region is { } region && body.GetRegion(region).IsVoid == isVoid;
    }

    private static double ChamferGain()
    {
        // In cylinder coordinates the triangle has axial width Setback / sqrt(2) - |local X|.
        var halfWidth = Setback / Math.Sqrt(2);
        var square = Radius * Radius - halfWidth * halfWidth;
        var circleIntegral = .5 * (halfWidth * Math.Sqrt(square) + Radius * Radius * Math.Asin(halfWidth / Radius));
        var moment = (Radius * Radius * Radius - square * Math.Sqrt(square)) / 3;
        return 4 * (halfWidth * circleIntegral - moment);
    }
}
