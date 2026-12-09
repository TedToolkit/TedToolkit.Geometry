// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays both drilled half-torus cases in solidcore-ops/src/offset/tests.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class DrilledHalfTorusShellTests
{
    /// <summary>Shortens or removes the inner meridian as the offset drill meets the annular opening.</summary>
    [Test]
    [Arguments(37.04998, .8, 3607.14296142514, false)]
    [Arguments(37, .01, 47.4980209984037, true)]
    public async Task Should_shell_the_drilled_half_torus_through_its_equatorial_opening(double center, double wall,
        double expectedVolume, bool retainedSeam)
    {
        var source = MakeStock(center);
        var opening = Enumerable.Range(0, source.Faces.Length).Select(i => new BrepFaceId(i)).Single(id =>
            source.GetFace(id).Loops.Length == 3);
        var exteriorTorus = Enumerable.Range(0, source.Faces.Length).Select(i => new BrepFaceId(i)).Single(id =>
            source.GetFace(id).Surface is { DegreeU: 2, DegreeV: 2 });
        var sourceSurface = source.GetFace(exteriorTorus).Surface;
        var originalVolume = source.GetVolume(1e-8);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        var shell = source.Shell(-wall, [opening]);

        await Assert.That(shell.IsManifoldSolid).IsTrue();
        await Assert.That(shell.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(shell.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(shell.GetVolume(1e-8)).IsEqualTo(expectedVolume).Within(1e-5);
        await Assert.That(shell.Faces.Length).IsEqualTo(retainedSeam ? 9 : 8);
        await Assert.That(shell.Faces.ToArray().Any(face => ReferenceEquals(face.Surface, sourceSurface))).IsTrue();
        await Assert.That(source.GetVolume(1e-8)).IsEqualTo(originalVolume).Within(1e-9);

        var seam = Enumerable.Range(0, shell.Edges.Length).Select(i => new BrepEdgeId(i)).Where(id =>
        {
            var edge = shell.GetEdge(id);
            var a = shell.GetVertex(edge.StartVertex!.Value).Point;
            var b = shell.GetVertex(edge.EndVertex!.Value).Point;
            return Near(a, new(37.99, 0, 0)) && Near(b, new(37.96, 0, Math.Sqrt(.4785))) ||
                   Near(b, new(37.99, 0, 0)) && Near(a, new(37.96, 0, Math.Sqrt(.4785)));
        }).ToArray();
        if (retainedSeam)
        {
            await Assert.That(seam.Length).IsEqualTo(1);
            var radial = shell.GetRadialEdgeUses(seam[0]).ToArray();
            await Assert.That(radial.Length).IsEqualTo(2);
            await Assert.That(radial[0].Face == radial[1].Face && radial[0].IsUpper != radial[1].IsUpper).IsTrue();

            var portable = BrepOperations.Shell(BrepConverter.ToRecordWithRadialUses(source), -wall, [opening]);
            portable.ValidateTopology(requireMatchingTrimParameters: true);
            var inset = portable.Faces.Select(face => face.SurfaceLabel).OfType<TorusSurfaceRecord>()
                .Single(torus => torus.MinorRadius < 8);
            await Assert.That(inset.MajorRadius).IsEqualTo(30).Within(1e-8);
            await Assert.That(inset.MinorRadius).IsEqualTo(8 - wall).Within(1e-8);
            await Assert.That(inset.TubeStartRadians).IsEqualTo(0);
            await Assert.That(BrepConverter.ToKernel(portable, validateTopology: true).CheckBrep(BrepValidationLevel.Full).IsValid)
                .IsTrue();
        }
        else
        {
            // The enlarged drill crosses the inset rim. Both exact floor intersections replace
            // the end of the obsolete inner meridian. The exterior keeps its original cut.
            await Assert.That(shell.Vertices.ToArray().Any(vertex => Near(vertex.Point, new(37.2, 0, 0)))).IsFalse();
            await Assert.That(shell.Vertices.ToArray().Any(vertex => Near(vertex.Point, new(38, 0, 0)))).IsTrue();
            await Assert.That(shell.Vertices.ToArray().Any(vertex => Near(vertex.Point,
                new(37.15897441780535, 1.746602478209416, 0)))).IsTrue();
            await Assert.That(shell.Vertices.ToArray().Any(vertex => Near(vertex.Point,
                new(37.15897441780535, -1.746602478209416, 0)))).IsTrue();
        }
    }

    private static Brep MakeStock(double center)
    {
        if (!Frame3d.TryCreateOrthonormal(new(30, 0, 0), new(1, 0, 0), new(0, 0, 1), out var meridian))
            throw new InvalidOperationException("The torus meridian frame cannot be created.");
        var arc = new CircularArc3d(new(meridian, 8), 0, Math.PI).ToBSplineCurve();
        var radial = new LineSegment3d(arc.Evaluate(arc.DomainEnd), arc.Evaluate(arc.DomainStart)).ToBSplineCurve();
        var half = BrepPrimitives.CreateRotationalSweep([arc, radial], default, new(0, 0, 1), 360);
        var drill = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(center, 0, 0)), .95, 4);
        return Brep.Boolean(half, drill, BrepBooleanOperation.Difference);
    }

    private static bool Near(Point3d a, Point3d b) => a.OffsetFrom(b).Length < 1e-7;
}
