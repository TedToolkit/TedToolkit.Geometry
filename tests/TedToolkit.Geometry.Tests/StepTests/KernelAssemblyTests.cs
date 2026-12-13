// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Covers assembly list ownership and the saved SolidCore rigid-product assembly.

using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class KernelAssemblyTests
{
    [Test]
    public async Task Should_preserve_the_head_and_unlink_occurrences_without_destroying_shared_components()
    {
        var root = new BrepAssembly { UserKey = 42 };
        var shared = new BrepAssembly("Shared");
        var box = BrepPrimitives.CreateBox(default, 2, 3, 4);
        var inside = shared.AddBody(box);
        var a = root.AddAssembly(shared, "first");
        var b = root.AddBody(null, "empty");
        var c = root.AddAssembly(shared, scale: new(2, 3, 4), mirrored: true);
        var d = root.AddBody(box);
        var original = root.Instances;
        root.ReverseInstances();
        await Assert.That(root.Instances.SequenceEqual([a, d, c, b])).IsTrue();
        await Assert.That(original.SequenceEqual([a, b, c, d])).IsTrue();
        await Assert.That(shared.Remove(d)).IsFalse();
        await Assert.That(root.Remove(a)).IsTrue();
        await Assert.That(a.Parent).IsNull();
        await Assert.That(a.Assembly == c.Assembly && c.Parent == root).IsTrue();
        await Assert.That(c.Mirrored && c.Scale == new Vector3d(2, 3, 4)).IsTrue();
        b.Detach();
        await Assert.That(root.Instances.SequenceEqual([d, c])).IsTrue();
        root.ClearInstances();
        await Assert.That(c.Parent).IsNull();
        await Assert.That(d.Parent).IsNull();
        await Assert.That(inside.Parent == shared && inside.Body == box).IsTrue();
        await Assert.That(root.UserKey).IsEqualTo(42UL);
        await Assert.That(() => root.ReverseInstances()).Throws<InvalidOperationException>();
        await Assert.That(shared.Remove(inside)).IsTrue();
        await Assert.That(shared.Instances.Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_export_shared_bodies_once_and_read_back_each_placement()
    {
        var fixtures = await SolidCoreReference.ReadObservations("step_assembly", "TEDTOOLKIT_STEP_ASSEMBLY_SOLIDCORE_REFERENCE");
        var box = BrepPrimitives.CreateBox(default, 10, 10, 10);
        var mount = new BrepAssembly("Mount");
        var root = new BrepAssembly("Root");
        mount.AddBody(box, "Seat", Placement(new(2, 0, 0)));
        root.AddAssembly(mount, "Left", Placement(new(50, -3, 7), true));
        root.AddAssembly(mount, "Right", Placement(new(-5, 3, 0)));
        root.AddBody(box, placement: Placement(new(-3, 4, 1)));
        var export = StepAssemblyWriter.Write(root);
        var exchange = StepPart21.Parse(export.Text);
        var native = fixtures["assembly-products"];
        await Assert.That(export.Products.Length).IsEqualTo((int)native[0]);
        await Assert.That(export.Products.SelectMany(p => p!.Bodies).Count()).IsEqualTo((int)native[1]);
        await Assert.That(export.Products[2]!.Bodies.Single().Faces.Length).IsEqualTo((int)native[5]);
        var placed = StepAssemblyOperations.GetPlacedBodies(StepProductStructure.Read(exchange));
        await Assert.That(placed.Select(body => body.EntityId).Distinct().Count()).IsEqualTo(1);
        var sample = new Point3d(1, 2, 3);
        var positions = placed.Select(body => body.Placement.Transform(sample)).ToArray();
        Point3d[] expected = [new(48, 0, 10), new(-2, 5, 3), new(-2, 6, 4)];
        await Assert.That(positions.Length).IsEqualTo(expected.Length);
        await Assert.That(expected.All(positions.Contains)).IsTrue();
    }

    [Test]
    public async Task Should_reject_an_unrepresentable_occurrence_and_reuse_the_assembly_after_removal()
    {
        var assembly = new BrepAssembly();
        var body = BrepPrimitives.CreateBox(default, 1, 1, 1);
        assembly.AddBody(body);
        foreach (var item in new Func<BrepAssemblyInstance>[]
        {
            () => assembly.AddBody(null), () => assembly.AddBody(body, mirrored: true),
            () => assembly.AddBody(body, scale: new(1, 2, 1)), () => assembly.AddAssembly(assembly),
        })
        {
            var invalid = item();
            await Assert.That(() => StepAssemblyWriter.Write(assembly)).Throws<ArgumentException>();
            invalid.Detach();
        }
        await Assert.That(StepAssemblyWriter.Write(assembly).Products.Length).IsEqualTo(2);
    }

    private static Frame3d Placement(Point3d origin, bool rotated = false)
    {
        if (!Frame3d.TryCreate(origin, rotated ? new(0, 1, 0) : new(1, 0, 0),
            rotated ? new(-1, 0, 0) : new(0, 1, 0), out var frame))
            throw new InvalidOperationException("Invalid fixture placement.");
        return frame;
    }
}
