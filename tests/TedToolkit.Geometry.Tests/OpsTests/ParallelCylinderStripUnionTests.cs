// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/tests/boolean.rs::two_cylinders_overlapping_a_hair_past_the_contact_tolerance_join_as_one_solid.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class ParallelCylinderStripUnionTests
{
    private const double Radius = 5;
    private const double Base = -30;
    private const double Height = 60;
    private const double FirstX = 26;
    private const double SolidCraftSeam = .6131;
    private const double GuideTolerance = 1e-7;

    [Test]
    [Arguments(1.01e-5, false, 1e-5, SolidCraftSeam)]
    [Arguments(1.01e-5, true, 1e-5, SolidCraftSeam)]
    [Arguments(1.2e-5, false, 1e-5, SolidCraftSeam)]
    [Arguments(1.2e-5, true, 1e-5, SolidCraftSeam)]
    [Arguments(1.5e-5, false, 1e-5, SolidCraftSeam)]
    [Arguments(1.5e-5, true, 1e-5, SolidCraftSeam)]
    [Arguments(1.8e-5, false, 1e-5, SolidCraftSeam)]
    [Arguments(1.8e-5, true, 1e-5, SolidCraftSeam)]
    [Arguments(1.99e-5, false, 1e-5, SolidCraftSeam)]
    [Arguments(1.99e-5, true, 1e-5, SolidCraftSeam)]
    [Arguments(1.5e-5, true, 2e-5, SolidCraftSeam)]
    [Arguments(1.99e-5, false, 2e-5, SolidCraftSeam)]
    [Arguments(1.01e-5, false, 1e-5, 0d)]
    [Arguments(1.2e-5, false, 1e-5, 0d)]
    public async Task Should_join_the_cylinders_with_two_full_height_crossings(
        double overlap, bool reverseOperands, double tolerance, double seam)
    {
        var secondX = FirstX + 2 * Radius - overlap;
        var first = Cylinder(FirstX, seam);
        var second = Cylinder(secondX, seam);
        if (reverseOperands)
            (first, second) = (second, first);
        var result = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(first),
            BrepConverter.ToRecordWithRadialUses(second), BrepBooleanOperation.Union, tolerance);
        result.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(result, validateTopology: true);
        var report = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(report.IsValid).IsTrue().Because(string.Join(", ", report.Findings));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));

        var halfSpacing = (secondX - FirstX) / 2;
        var chordX = FirstX + halfSpacing;
        var chordY = Math.Sqrt((Radius - halfSpacing) * (Radius + halfSpacing));
        var lens = 2 * (Radius * Radius * Math.Atan2(chordY, halfSpacing) - halfSpacing * chordY);
        var expected = Height * (2 * Math.PI * Radius * Radius - lens);
        // The lens is smaller than the relative allowance in the source regression.
        await Assert.That(body.GetVolume(relativeTolerance: 1e-10)).IsEqualTo(expected).Within(1e-8);
        await CheckCrossing(body, secondX, chordX, -chordY);
        await CheckCrossing(body, secondX, chordX, chordY);
    }

    private static async Task CheckCrossing(Brep body, double secondX, double chordX, double chordY)
    {
        var spans = new List<ParameterInterval>();
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var uses = body.GetRadialEdgeUses(id);
            if (uses is not [var first, var second] ||
                body.GetFace(first.Face).SurfaceLabel is not CylinderFaceLabel a ||
                body.GetFace(second.Face).SurfaceLabel is not CylinderFaceLabel b ||
                Math.Abs(Math.Min(a.Frame.Origin.X, b.Frame.Origin.X) - FirstX) > GuideTolerance ||
                Math.Abs(Math.Max(a.Frame.Origin.X, b.Frame.Origin.X) - secondX) > GuideTolerance)
                continue;
            var edge = body.GetEdge(id);
            var from = edge.Curve.Evaluate(edge.Interval.Min);
            var to = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
            if (Matches(from) && Matches(edge.Curve.Evaluate(edge.Interval.Midpoint)) && Matches(to) &&
                Math.Abs(from.Z - to.Z) > GuideTolerance)
                spans.Add(new(from.Z, to.Z));
        }

        await Assert.That(spans.Count).IsGreaterThan(0);
        var station = Base;
        foreach (var span in spans.OrderBy(span => span.Min))
        {
            await Assert.That(span.Min).IsEqualTo(station).Within(GuideTolerance);
            station = span.Max;
        }
        await Assert.That(station).IsEqualTo(Base + Height).Within(GuideTolerance);

        bool Matches(Point3d point) => double.Hypot(point.X - chordX, point.Y - chordY) <= GuideTolerance;
    }

    private static Brep Cylinder(double x, double seam)
    {
        var (sin, cos) = Math.SinCos(seam);
        if (!Frame3d.TryCreateOrthonormal(new(x, 0, Base), new(cos, sin, 0), new(-sin, cos, 0), out var frame))
            throw new InvalidOperationException("The pinned cylinder frame could not be represented.");
        var body = BrepPrimitives.CreateCylinder(frame, Radius, Height);
        return seam == 0 ? body : BrepConverter.ToKernel(BrepConverter.ToRecord(body), validateTopology: true);
    }
}
