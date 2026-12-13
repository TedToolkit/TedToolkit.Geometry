// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Covers the surviving face identities used by primitive_creation/model/merge.rs::StageMaps.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class MergePiecewiseWithFaceSourcesTests
{
    /// <summary>Tracks source faces through splits and identifies the retained copy of a coincident face.</summary>
    [Test]
    [Arguments("cross", 2, 2)]
    [Arguments("same", 1, 0)]
    [Arguments("disk-cross", 2, 1)]
    [Arguments("boxes-overlap", 9, 9)]
    public async Task Should_identify_the_original_faces_of_retained_and_imprinted_fragments(string name, int firstCount,
        int secondCount)
    {
        var (first, second) = Operands(name);
        var a = BrepConverter.ToRecordWithRadialUses(first);
        var b = BrepConverter.ToRecordWithRadialUses(second);
        var (result, imprinted, mergedFaces, imprintedFaces) = BrepOperations.MergePiecewiseWithFaceSources(a, b, mergeAsSheets: true);
        var native = await SolidCoreReference.ReadObservations("piecewise_merge", "TEDTOOLKIT_PIECEWISE_MERGE_SOLIDCORE_REFERENCE");
        var expectedResult = native[$"{name}-sheets-result"];
        var expectedImprint = native[$"{name}-sheets-imprinted"];
        var mergedBody = BrepConverter.ToKernel(result, validateTopology: expectedResult[7] == 1);
        var imprintedBody = BrepConverter.ToKernel(imprinted, validateTopology: expectedImprint[7] == 1);
        await Assert.That(mergedFaces.Length).IsEqualTo(mergedBody.Faces.Length);
        await Assert.That(imprintedFaces.Length).IsEqualTo(imprintedBody.Faces.Length);
        await Assert.That(mergedBody.Faces.Length).IsEqualTo((int)expectedResult[0]);
        await Assert.That(imprintedBody.Faces.Length).IsEqualTo((int)expectedImprint[0]);
        await Assert.That(mergedFaces.Count(source => !source.FromSecond)).IsEqualTo(firstCount);
        await Assert.That(mergedFaces.Count(source => source.FromSecond)).IsEqualTo(secondCount);
        for (var index = 0; index < mergedFaces.Length; index++)
        {
            var (fromSecond, face) = mergedFaces[index];
            await CheckSource(mergedBody, new(index), fromSecond ? second : first, face);
        }
        for (var index = 0; index < imprintedFaces.Length; index++)
            await CheckSource(imprintedBody, new(index), second, imprintedFaces[index]);
    }

    private static async Task CheckSource(Brep output, BrepFaceId fragment, Brep input, BrepFaceId source)
    {
        await Assert.That(source.Index).IsGreaterThanOrEqualTo(0);
        await Assert.That(source.Index).IsLessThan(input.Faces.Length);
        await Assert.That(output.TryGetFaceInteriorPoint(fragment, out var interior)).IsTrue();
        var surface = input.GetFace(source).Surface;
        await Assert.That(surface.TryDropPoint(interior.Point, out var drop, mode: SurfacePointDropMode.OnSurface,
            distanceTolerance: 1e-7)).IsTrue();
        await Assert.That(input.ClassifyFaceUv(source, drop.Parameters, 1e-7).Location).IsEqualTo(BrepFacePointLocation.Interior);
    }

    private static (Brep First, Brep Second) Operands(string name)
    {
        var x = new Vector3d(4, 0, 0);
        var y = new Vector3d(0, 4, 0);
        var z = new Vector3d(0, 0, 4);
        return name switch
        {
            "cross" => (Sheet(default, x, y), Sheet(new(2, 0, -2), y, z)),
            "same" => (Sheet(default, x, y), Sheet(default, x, y)),
            "disk-cross" => (BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 1.5), Sheet(new(-2, .5, -2), x, z)),
            "boxes-overlap" => (BrepPrimitives.CreateBox(Frame3d.Identity, 4, 4, 4),
                BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(2, 2, 2)), 4, 4, 4)),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
    }

    private static Brep Sheet(Point3d origin, Vector3d x, Vector3d y)
    {
        if (!Frame3d.TryCreateFromStep(origin, x.Cross(y), x, out var frame))
            throw new ArgumentException("The fixture requires orthogonal sheet axes.");
        return BrepPrimitives.CreatePlanarRectangle(frame, x.Length, y.Length);
    }
}
