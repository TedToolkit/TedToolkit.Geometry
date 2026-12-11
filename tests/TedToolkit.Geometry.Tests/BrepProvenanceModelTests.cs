// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays shared users after face removal from issue_1462_boolean_family_attributes.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepProvenanceModelTests
{
    private sealed record Tag(int Value) : IBrepProvenance<Tag>
    {
        public static ulong Id => 0x53434d001;
        public Tag Split(Tag? child) => this;
        public Tag Merge(Tag? survivor) => survivor ?? this;
        public Tag Coincident(Tag? survivor) => survivor ?? this;
    }

    private sealed record AuxiliaryTag(int Value) : IBrepProvenance<AuxiliaryTag>
    {
        public static ulong Id => 0x53434d002;
        public AuxiliaryTag Split(AuxiliaryTag? child) => this;
        public AuxiliaryTag Merge(AuxiliaryTag? survivor) => survivor ?? this;
        public AuxiliaryTag Coincident(AuxiliaryTag? survivor) => survivor ?? this;
    }

    [Test]
    public async Task Should_adopt_shared_references_and_release_only_deleted_or_departing_users()
    {
        var shared = new Tag(7);
        var equalCopy = new Tag(7);
        var removedWithFace = new AuxiliaryTag(2);
        var source = new BrepProvenance(BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1))
            .WithFace(new(0), shared).WithFace(new(1), shared).WithEdge(new(0), shared).WithVertex(new(0), shared)
            .WithFace(new(0), removedWithFace);
        var other = new BrepProvenance(BrepPrimitives.CreateBox(Frame3d.Identity, 2, 2, 2))
            .WithFace(new(0), shared).WithFace(new(1), equalCopy);
        var main = BrepProvenanceModel.Main;
        var model = new BrepProvenanceModel(source);
        var next = model.Add(other);
        var before = model.GetUsers(shared);
        await Assert.That(before.Length).IsEqualTo(5);
        await Assert.That(before.Select(user => user.Identity).SequenceEqual([
            new KernelObjectReference(16002, 283467841536), new(16002, 283467841537),
            new(16016, 287762808832), new(16021, 292057776128), new(16002, 420906795008)])).IsTrue();
        await Assert.That(model.GetUsers(equalCopy).Single().Body).IsEqualTo(next);
        await Assert.That(model.GetUsers(removedWithFace).Single().Identity).IsEqualTo(before[0].Identity);

        model.RemoveFaces(main, [new(0)]);
        var after = model.GetUsers(shared);
        await Assert.That(after.Select(user => user.Identity).SequenceEqual(before.Skip(1).Select(user => user.Identity))).IsTrue();
        var localFace = after.Single(user => user.Body == main && user.Entity == BrepTopologyEntity.Face);
        await Assert.That(localFace.Index).IsEqualTo(0);
        await Assert.That(model.GetUsers(removedWithFace).IsEmpty).IsTrue();
        var opened = model.GetBody(main);
        await Assert.That(opened.Body.Faces.Length).IsEqualTo(5);
        await Assert.That(opened.Body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(ReferenceEquals(opened.GetFace<Tag>(new(localFace.Index)), shared)).IsTrue();
        var localEdge = after.Single(user => user.Entity == BrepTopologyEntity.Edge);
        var localVertex = after.Single(user => user.Entity == BrepTopologyEntity.Vertex);
        await Assert.That((localEdge.Index, localVertex.Index)).IsEqualTo((6, 4));
        await Assert.That(ReferenceEquals(opened.GetEdge<Tag>(new(localEdge.Index)), shared)).IsTrue();
        await Assert.That(ReferenceEquals(opened.GetVertex<Tag>(new(localVertex.Index)), shared)).IsTrue();
        await Assert.That(source.Body.Faces.Length).IsEqualTo(6);
        await Assert.That(ReferenceEquals(source.GetFace<Tag>(new(0)), shared)).IsTrue();
        await Assert.That(ReferenceEquals(source.GetFace<AuxiliaryTag>(new(0)), removedWithFace)).IsTrue();

        var detached = model.Take(next);
        await Assert.That(model.GetUsers(equalCopy).IsEmpty).IsTrue();
        await Assert.That(model.GetUsers(shared).Length).IsEqualTo(3);
        await Assert.That(ReferenceEquals(detached.GetFace<Tag>(new(0)), shared)).IsTrue();
        await Assert.That(ReferenceEquals(detached.GetFace<Tag>(new(1)), equalCopy)).IsTrue();
        var third = model.Add(detached);
        await Assert.That(third.Index).IsEqualTo(2);
        await Assert.That(model.GetUsers(shared).Single(user => user.Body == third).Identity.Key).IsEqualTo(558345748480UL);
        await Assert.That(() => model.GetBody(next)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_keep_the_current_geometry_and_reference_sites_after_a_refused_edit()
    {
        var reference = new Tag(1);
        var source = new BrepProvenance(BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1)).WithFace(new(1), reference);
        var model = new BrepProvenanceModel(source);
        var id = BrepProvenanceModel.Main;
        var before = model.GetUsers(reference);
        await Assert.That(() => model.RemoveFaces(id, [new(1), new(1)])).Throws<ArgumentException>();
        await Assert.That(() => model.RemoveFaces(id, [new(1)], new CancellationToken(true))).Throws<OperationCanceledException>();
        await Assert.That(model.GetUsers(reference).SequenceEqual(before)).IsTrue();
        await Assert.That(ReferenceEquals(model.Take(id), source)).IsTrue();
        await Assert.That(model.GetUsers(reference).IsEmpty).IsTrue();
        await Assert.That(() => model.Take(id)).Throws<ArgumentOutOfRangeException>();
    }
}
