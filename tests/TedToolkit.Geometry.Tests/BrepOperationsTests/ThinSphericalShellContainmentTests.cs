// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Native issue_32157_thin_spherical_shell_passes_inner_shell_check, commit 35b1ecc.

using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class ThinSphericalShellContainmentTests
{
    [Test]
    [Arguments(40000d, 10000d, 0d, 0d, 0d)]
    [Arguments(40000d, 10000d, 100000d, -200000d, 50000d)]
    [Arguments(40d, 10d, 0d, 0d, 0d)]
    [Arguments(.4d, .1d, 0d, 0d, 0d)]
    public async Task Should_preserve_distinct_crossings_of_concentric_thin_shells(
        double boxSide, double radius, double x, double y, double z)
    {
        const double wall = .00002;
        var (hollow, outerBall) = MakeOperands(boxSide, radius, wall, new(x, y, z));
        var shell = Brep.Boolean(hollow, outerBall, BrepBooleanOperation.Intersection);
        await Assert.That(shell.IsManifoldSolid).IsTrue();
        await Assert.That(shell.GetMaterialCensus()).IsEqualTo((1, 1));
        var validation = shell.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validation.IsValid).IsTrue();

        // Subtracting the two radius cubes directly loses the thin shell's volume
        // at large radii. This factors their difference by the specified wall.
        var outer = radius + wall;
        var volume = 4d / 3 * Math.PI * wall * (outer * outer + outer * radius + radius * radius);
        var measured = shell.GetVolume(relativeTolerance: 1e-7);
        await Assert.That(double.IsFinite(measured)).IsTrue();
        await Assert.That(measured).IsEqualTo(volume).Within(1e-3 * Math.Max(volume, 1e-6));
    }

    [Test]
    public async Task Should_refuse_a_spherical_shell_within_a_single_face_tolerance()
    {
        var (hollow, outerBall) = MakeOperands(40000, 10000, .000005, default);
        await Assert.That(hollow.IsManifoldSolid).IsTrue();
        await Assert.That(hollow.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        Brep shell;
        try
        {
            shell = Brep.Boolean(hollow, outerBall, BrepBooleanOperation.Intersection);
        }
        catch (Exception error) when (error is ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            // A geometric refusal before the shell is published is allowed by the native control.
            return;
        }
        await Assert.That(shell.Faces.IsEmpty || !shell.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
    }

    private static (Brep Hollow, Brep OuterBall) MakeOperands(double boxSide, double radius, double wall, Vector3d shift)
    {
        var stockFrame = Frame3d.Identity.Translate(shift);
        var center = stockFrame.Translate(new(boxSide / 2, boxSide / 2, boxSide / 2));
        var box = WithNativeFaceZones(BrepPrimitives.CreateBox(stockFrame, boxSide, boxSide, boxSide));
        var cavity = WithNativeFaceZones(BrepPrimitives.CreateSphere(center, radius));
        var hollow = Brep.Boolean(box, cavity, BrepBooleanOperation.Difference);
        var outer = WithNativeFaceZones(BrepPrimitives.CreateSphere(center, radius + wall));
        return (hollow, outer);

        static Brep WithNativeFaceZones(Brep body)
        {
            // Managed exact primitives can have zero entity zones. The native thin
            // containment regression uses two stored face tolerances of 1e-5.
            var record = BrepConverter.ToRecord(body);
            return BrepConverter.ToKernel(record with { Faces = [.. record.Faces.Select(face =>
                face with { Tolerance = 1e-5 })] }, validateTopology: true);
        }
    }
}
