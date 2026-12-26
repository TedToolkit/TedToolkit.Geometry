// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/p8.rs::a_vertex_loop_point_goes_to_the_piece_it_lies_on and
// a_surface_creased_in_u_and_v_is_split_in_both, with the rectangle sides lifted to spatial isocurves.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CreasedSurfaceVertexLoopTests
{
    [Test]
    [Arguments(true, false)]
    [Arguments(false, true)]
    [Arguments(true, true)]
    public async Task Should_attach_each_spatial_vertex_once_to_its_first_occupied_patch(bool creaseU, bool creaseV)
    {
        var support = CreateSupport(creaseU, creaseV);
        Point2d[] stations = [new(.2, .5), new(.8, .5), new(.5, .2), new(.5, .8)];
        var points = stations.Select(uv => support.Evaluate(uv.X, uv.Y)).ToArray();
        var loop = Rectangle(support, 0, 0, 1, 1);
        var sheet = BrepPrimitives.CreateTrimmedSurfaceSheetWithVertexLoops(support, [loop], points);
        await CheckSheet(sheet, creaseU && creaseV ? 4 : 2);
        await Assert.That(sheet.Loops.ToArray().Count(loop => loop.Vertex.HasValue)).IsEqualTo(points.Length);
        for (var i = 0; i < points.Length; i++)
        {
            var patch = Owner(sheet, points[i]);
            var uv = stations[i];
            await Assert.That(patch.DomainU.Start).IsEqualTo(creaseU && uv.X > .5 ? .5 : 0d);
            await Assert.That(patch.DomainV.Start).IsEqualTo(creaseV && uv.Y > .5 ? .5 : 0d);
            await Assert.That(patch.ActiveSurfaceBounds.Contains(uv)).IsTrue();
            await Assert.That(patch.Evaluate(uv.X, uv.Y).OffsetFrom(points[i]).Length).IsLessThanOrEqualTo(1e-12);
        }
    }

    [Test]
    public async Task Should_keep_the_input_location_on_the_surface_record_within_the_zone()
    {
        var support = CreateSupport(true, false);
        var foot = support.Evaluate(.8, .5);
        var point = new Coordinate3(foot.X, foot.Y, foot.Z + 1e-7);
        var loop = Rectangle(support, 0, 0, 1, 1).Select(CurveConverter.ToRecord).ToImmutableArray();
        var record = BrepOperations.CreateTrimmedSurfaceSheetWithVertexLoops(
            (SplineSurfaceRecord)SurfaceConverter.ToRecord(support), [loop], [point], 1e-5);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var sheet = BrepConverter.ToKernel(record, validateTopology: true);
        var patch = Owner(sheet, new(point.X, point.Y, point.Z));
        await Assert.That(patch.DomainU.Start).IsEqualTo(.5);
        await CheckSheet(sheet, 2);
    }

    [Test]
    public async Task Should_refuse_the_point_above_the_surface_or_in_a_patch_without_a_loop()
    {
        var support = CreateSupport(true, false);
        var on = support.Evaluate(.8, .5);
        var off = new Point3d(on.X, on.Y, on.Z + 1);
        var loop = Rectangle(support, 0, 0, 1, 1);
        await Assert.That(() => BrepPrimitives.CreateTrimmedSurfaceSheetWithVertexLoops(support, [loop], [on, off]))
            .Throws<ArgumentException>().WithMessageMatching("*lies on no piece of the creased surface that bounds a face*");

        var both = CreateSupport(true, true);
        var quarter = Rectangle(both, .1, .1, .4, .4);
        var unused = both.Evaluate(.2, .8);
        await Assert.That(() => BrepPrimitives.CreateTrimmedSurfaceSheetWithVertexLoops(both, [quarter], [unused]))
            .Throws<ArgumentException>().WithMessageMatching("*lies on no piece of the creased surface that bounds a face*");
        await Assert.That(() => BrepPrimitives.CreateTrimmedSurfaceSheetWithVertexLoops(both, [quarter],
            [new(double.NaN, 0, 0)])).Throws<ArgumentException>();
        await Assert.That(() => BrepPrimitives.CreateTrimmedSurfaceSheetWithVertexLoops(both, [quarter],
            [unused], cancellationToken: new(canceled: true))).Throws<OperationCanceledException>();
    }

    [Test]
    [Arguments(0d, 0d, 1d, 1d, 4)]
    [Arguments(.1, .2, .9, .8, 4)]
    [Arguments(.1, .1, .4, .9, 2)]
    public async Task Should_split_both_crease_directions_without_vertex_loops(double u0, double v0, double u1, double v1,
        int count)
    {
        var support = CreateSupport(true, true);
        var sheet = BrepPrimitives.CreateTrimmedSurfaceSheet(support, [Rectangle(support, u0, v0, u1, v1)]);
        await CheckSheet(sheet, count);
        await Assert.That(sheet.Loops.ToArray().Any(loop => loop.Vertex.HasValue)).IsFalse();
    }

    private static BSplineSurface Owner(Brep sheet, Point3d point) =>
        sheet.Faces.ToArray().Single(face => face.Loops.ToArray().Any(id =>
            sheet.GetLoop(id).Vertex is { } vertex && sheet.GetVertex(vertex).Point == point)).Surface;

    private static async Task CheckSheet(Brep sheet, int count)
    {
        await Assert.That(sheet.Faces.Length).IsEqualTo(count);
        var validity = sheet.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validity.IsValid).IsTrue().Because(string.Join(", ", validity.Findings.ToArray()));
        foreach (var face in sheet.Faces.ToArray())
        {
            var (u, v) = face.Surface.FindKnotsByMaxContinuity(SurfaceContinuityLevel.C0);
            await Assert.That(u).IsEmpty();
            await Assert.That(v).IsEmpty();
        }
    }

    private static ImmutableArray<ICurve3d> Rectangle(BSplineSurface support, double u0, double v0, double u1, double v1) =>
    [
        support.CreateIsoCurveAtV(v0, new(u0, u1)),
        support.CreateIsoCurveAtU(u1, new(v0, v1)),
        support.CreateIsoCurveAtV(v1, new(u0, u1)).Reverse(),
        support.CreateIsoCurveAtU(u0, new(v0, v1)).Reverse(),
    ];

    internal static BSplineSurface CreateSupport(bool creaseU, bool creaseV)
    {
        double[] plain = [0, 0, 0, .25, .5, .75, 1, 1, 1];
        double[] creased = [0, 0, 0, .25, .5, .5, .75, 1, 1, 1];
        var u = creaseU ? creased : plain;
        var v = creaseV ? creased : plain;
        var nu = u.Length - 3;
        var nv = v.Length - 3;
        var net = new Point3d[nu * nv];
        for (var i = 0; i < nu; i++)
        for (var j = 0; j < nv; j++)
            net[i * nv + j] = new((double)i / (nu - 1), (double)j / (nv - 1), .1 * ((i * 7 + j * 3) % 5) - .2);
        return new(2, 2, net, u, v);
    }
}
