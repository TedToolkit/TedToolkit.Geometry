// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class ShellShoulderCutTests
{
    private static Transform3d Placement => new(new(17, -8, 5), new(.6, .8, 0), new(-.48, .36, .8), new(.64, -.48, .6));

    [Test]
    [Arguments("meeting", .5)]
    [Arguments("crossed", 1)]
    [Arguments("thicker", 2)]
    [Arguments("closed", 1)]
    [Arguments("sharp", 1)]
    [Arguments("tilted", 1)]
    [Arguments("below-half", .4)]
    [Arguments("open-persistent", .5)]
    [Arguments("open-seed", .5)]
    [Arguments("planar-multi", 1)]
    public async Task Should_match_the_rib_shell_on_each_side_of_the_collapse(string key, double wall)
    {
        var observations = await SolidCoreReference.ReadObservations("shell_shoulder_cuts", "TEDTOOLKIT_SHELL_SHOULDER_CUTS_REFERENCE");
        var expected = observations[key];
        var (source, opening, taggedFace) = CreateRib(key);
        var attribute = new BrepFaceMassAttribute(2, .7);
        source = source.WithFaceMassAttribute(taggedFace, attribute);
        var record = BrepConverter.ToRecordWithRadialUses(source);
        var answer = BrepOperations.ShellWithHistory(record, -wall, opening);
        var ordinary = BrepOperations.Shell(record, -wall, opening);
        answer.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(answer.Body, validateTopology: true);

        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.CheckSoundness().IsSoundResult(inputWasManifoldSolid: true)).IsEqualTo(expected[0] == 1);
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length, result.Regions.Length))
            .IsEqualTo(((int)expected[1], (int)expected[2], (int)expected[3], (int)expected[4]));
        await Assert.That(result.GetSurfaceArea(1e-8)).IsEqualTo(expected[5]).Within(1e-6);
        var width = 20 - 2 * wall;
        var cavity = key switch
        {
            "open-persistent" or "open-seed" => SideOpeningCavity(key, wall, width),
            "below-half" => width * (width * (14 - wall) + (1 - 2 * wall) * (5.5 + (1 - Math.Sqrt(2)) * wall)),
            "planar-multi" => (20 - wall) * width * (14 - wall),
            _ => width * width * (14 - (opening.Length == 0 ? 2 : 1) * wall),
        };
        var inputVolume = key == "sharp" ? 5720d : 5710d;
        var actualVolume = result.GetVolume(1e-8);
        await Assert.That(source.GetVolume(1e-8)).IsEqualTo(inputVolume).Within(1e-6);
        await Assert.That(actualVolume).IsEqualTo(inputVolume - cavity).Within(1e-6);
        await Assert.That(actualVolume).IsEqualTo(expected[6]).Within(1e-6);
        await Assert.That(JsonSerializer.Serialize(ordinary)).IsEqualTo(JsonSerializer.Serialize(answer.Body));

        var outerFace = Enumerable.Range(0, result.Faces.Length)
            .Single(i => answer.History.Faces[i].Origins.Contains(BrepHistoryFaceOrigin.Face(0, taggedFace.Index)));
        var innerFace = Enumerable.Range(0, result.Faces.Length)
            .Single(i => answer.History.Faces[i].Origins.Contains(BrepHistoryFaceOrigin.Offset(0, taggedFace.Index)));
        await Assert.That(result.GetFace(new(outerFace)).MassAttribute).IsEqualTo(attribute);
        await Assert.That(result.GetFace(new(innerFace)).MassAttribute).IsEqualTo(attribute);
        await Assert.That(result.Faces.ToArray().Count(face => face.MassAttribute.HasValue)).IsEqualTo(2);
    }

    private static double SideOpeningCavity(string key, double wall, double sweepLength)
    {
        var left = key == "open-persistent" ? 0 : wall;
        var right = key == "open-seed" ? 1 : 1 - wall;
        var lowPart = (20 - wall - left) * (14 - 2 * wall);
        var ribHeight = 19 + (left + right) / 2 - Math.Sqrt(2) * wall - (14 - wall);
        return sweepLength * (lowPart + (right - left) * ribHeight);
    }

    private static (Brep Body, BrepFaceId[] Opening, BrepFaceId Tagged) CreateRib(string key)
    {
        var peak = key == "sharp" ? 20 : 19;
        Point3d[] points = [new(0, 0, 0), new(20, 0, 0), new(20, 0, 14), new(1, 0, 14), new(1, 0, 20), new(0, 0, peak)];
        var edges = Enumerable.Range(0, points.Length)
            .Select(i => (ICurve3d)new LineSegment3d(points[i], points[(i + 1) % points.Length])).ToArray();
        var body = BrepPrimitives.CreateExtrusion(edges, new(0, 1, 0), 20);
        var right = Enumerable.Range(0, body.Faces.Length).Single(i => body.GetFace(new(i)).Surface.ControlPoints.ToArray()
            .All(point => Math.Abs(point.X - 20) < 1e-9));
        BrepFaceId[] opening = key switch
        {
            "closed" => [],
            "open-persistent" => [FindOpening(point => Math.Abs(point.X) < 1e-9)],
            "open-seed" => [FindOpening(point => Math.Abs(point.X - 1) < 1e-9)],
            "planar-multi" => [FindOpening(point => Math.Abs(point.Z) < 1e-9), new(right)],
            _ => [FindOpening(point => Math.Abs(point.Z) < 1e-9)],
        };
        var placed = key == "tilted" ? body.Transform(Placement) : body;
        return (placed, opening, key == "planar-multi" ? FindOpening(point => Math.Abs(point.Y) < 1e-9) : new(right));

        BrepFaceId FindOpening(Func<Point3d, bool> onPlane) =>
            new(Enumerable.Range(0, body.Faces.Length).Single(i => body.GetFace(new(i)).Surface.ControlPoints.ToArray().All(onPlane)));
    }
}
