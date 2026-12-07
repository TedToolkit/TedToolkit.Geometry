using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class PeriodicSeamTests
{
    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, true)]
    public async Task Should_mesh_a_winding_wall_without_enabling_interior_refinement(bool structured, bool sized)
    {
        var (record, wall) = CylinderWithoutSeam(swapAxes: false);
        var options = new BrepTessellationOptions(.018, maximumEdgeLength: sized ? 1.25 : null)
        {
            UseStructuredFaceGrids = structured,
        };

        var mesh = BrepTessellator.TessellateAll(record, options);

        var measure = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(measure.OpenEdges).IsEqualTo(0);
        await Assert.That(measure.InvalidEdges).IsEqualTo(0);
        await Assert.That(measure.Euler).IsEqualTo(2);
        var seamNodes = mesh.Triangles.Where(triangle => triangle.Face == wall)
            .SelectMany(triangle => new[] { triangle.A, triangle.B, triangle.C }).Distinct()
            .Select(index => mesh.Vertices[index]).Where(point => point.Z is > 1e-10 and < 5 - 1e-10)
            .OrderBy(point => point.Z).ToArray();
        await Assert.That(seamNodes.Length).IsEqualTo(sized ? 3 : 0);
        for (var i = 0; i < seamNodes.Length; i++)
        {
            await Assert.That(seamNodes[i].Z).IsEqualTo(1.25 * (i + 1)).Within(1e-10);
            await Assert.That(seamNodes[i].X).IsEqualTo(seamNodes[0].X).Within(1e-10);
            await Assert.That(seamNodes[i].Y).IsEqualTo(seamNodes[0].Y).Within(1e-10);
        }
        foreach (var edge in mesh.EdgeVertices)
            for (var i = 1; i < edge.Length; i++)
            {
                var (a, b) = (edge[i - 1], edge[i]);
                var owners = mesh.Triangles.Where(t => Contains(t, a) && Contains(t, b)).ToArray();
                await Assert.That(owners.Length).IsEqualTo(2);
                await Assert.That(owners.Count(t => t.Face == wall)).IsEqualTo(1);
            }

        static bool Contains(MeshTriangle t, int id) => t.A == id || t.B == id || t.C == id;
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    public async Task Should_cut_a_wall_with_two_winding_rims_and_weld_it_to_its_caps(bool swapAxes, bool shiftRim)
    {
        var (record, wall) = CylinderWithoutSeam(swapAxes, shiftRim);
        var options = new BrepTessellationOptions(.018, maximumEdgeLength: 1.25)
        {
            MinimumTriangleAngleRadians = 4 * Math.PI / 180,
        };
        var mesh = BrepTessellator.TessellateAll(record, options);
        var measured = HollowCylinderTests.MeasureMesh(mesh);
        var native = (await SolidCoreReference.ReadObservations("mesh_refinement", "TEDTOOLKIT_MESH_REFINEMENT_SOLIDCORE_REFERENCE"))["periodic-cut"];
        await Assert.That(measured.Area).IsEqualTo(native[5]).Within(.55);
        await Assert.That(measured.Volume).IsEqualTo(native[6]).Within(.65);
        await Assert.That(measured.OpenEdges).IsEqualTo(0);
        await Assert.That(measured.InvalidEdges).IsEqualTo(0);
        await Assert.That(measured.Euler).IsEqualTo(2);
        await Assert.That(mesh.EdgeVertices.Length).IsEqualTo(2);
        foreach (var rim in mesh.EdgeVertices)
        {
            await Assert.That(rim[0]).IsEqualTo(rim[^1]);
            for (var i = 1; i < rim.Length; i++)
            {
                var a = rim[i - 1];
                var b = rim[i];
                var owners = mesh.Triangles.Where(t => Contains(t, a) && Contains(t, b)).Select(t => t.Face).ToArray();
                await Assert.That(owners.Length).IsEqualTo(2);
                await Assert.That(owners.Count(f => f == wall)).IsEqualTo(1);
            }
        }

        foreach (var triangle in mesh.Triangles.Where(t => t.Face == wall))
        {
            var (a, b, c) = (Point(triangle.A), Point(triangle.B), Point(triangle.C));
            var nx = (b.Y - a.Y) * (c.Z - a.Z) - (b.Z - a.Z) * (c.Y - a.Y);
            var ny = (b.Z - a.Z) * (c.X - a.X) - (b.X - a.X) * (c.Z - a.Z);
            await Assert.That(nx * (a.X + b.X + c.X) + ny * (a.Y + b.Y + c.Y)).IsGreaterThan(0);
            var centerRadius = double.Hypot((a.X + b.X + c.X) / 3, (a.Y + b.Y + c.Y) / 3);
            await Assert.That(3 - centerRadius).IsLessThanOrEqualTo(options.ChordTolerance + 1e-10);
        }

        static bool Contains(MeshTriangle t, int i) => t.A == i || t.B == i || t.C == i;
        Point3d Point(int i) => new(mesh.Vertices[i].X, mesh.Vertices[i].Y, mesh.Vertices[i].Z);
    }

    [Test]
    public async Task Should_clip_a_hole_across_the_cut_and_leave_its_interior_empty()
    {
        var (cylinder, wall) = CylinderWithoutSeam(swapAxes: false);
        var face = cylinder.Faces[wall];
        var body = BrepConverter.ToKernel(cylinder);
        var surface = body.GetFace(new(wall)).Surface;
        var u0 = double.Lerp(surface.DomainU.Start, surface.DomainU.End, 1d / 512);
        var u1 = double.Lerp(surface.DomainU.Start, surface.DomainU.End, 511d / 512);
        Point2d[] chart = [new(u0, 1), new(u0, 2), new(u1, 2), new(u1, 1)];
        var hole = chart.Select(p => At(surface.Evaluate(p.X, p.Y))).ToArray();
        var vertex = cylinder.Vertices.Length;
        var edge = cylinder.Edges.Length;
        var top = surface.CreateIsoCurveAtV(2, new(u0, u1));
        var bottom = surface.CreateIsoCurveAtV(1, new(u0, u1));
        var upperLength = Angle(hole[1]);
        var lowerLength = Angle(hole[2]);
        var sheet = cylinder with
        {
            Vertices = [.. cylinder.Vertices, .. hole.Select(p => new VertexRecord(p, null))],
            Edges = [.. cylinder.Edges,
                new(new SegmentRecord(hole[0], hole[1]), 0, 1, vertex, vertex + 1, false, null),
                new(Spline(top), u0, u1, vertex + 1, vertex + 2, false, null),
                new(new SegmentRecord(hole[2], hole[3]), 0, 1, vertex + 2, vertex + 3, false, null),
                new(Spline(bottom), u0, u1, vertex, vertex + 3, false, null)],
            Loops = [.. face.Loops.Select(id => cylinder.Loops[id]),
                new([Trim(0, 1, edge), Trim(1, 2, edge + 1), Trim(2, 3, edge + 2), Trim(0, 3, edge + 3, true)])],
            Faces = [face with { Loops = [0, 1, 2] }],
            Shells = [new([new(0, false)], [])],
            Regions = [new(true, false, [new(0, false)])],
        };
        sheet.ValidateTopology();
        var settings = new BrepTessellationOptions(.04) { RefineSurfaceInterior = true };
        var mesh = BrepTessellator.TessellateAll(sheet, settings);
        var geometry = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(geometry.OpenEdges).IsEqualTo(mesh.EdgeVertices.Sum(rim => rim.Length - 1));
        await Assert.That(geometry.InvalidEdges).IsEqualTo(0);
        await Assert.That(geometry.Euler).IsEqualTo(-1);
        await Assert.That(geometry.Area).IsEqualTo(3 * (5 * Math.Tau - (lowerLength - upperLength))).Within(1.2);
        var holeEdge = BrepConverter.ToKernel(sheet).GetEdge(new(edge + 1));
        var uncut = AdaptiveEdgeSampling.Sample(holeEdge, settings, null, null, double.PositiveInfinity, edge + 1, false, out _);
        await Assert.That(mesh.EdgeVertices[edge + 1].Length).IsEqualTo(uncut.Length + 1);
        foreach (var t in mesh.Triangles)
        {
            var (a, b, c) = (mesh.Vertices[t.A], mesh.Vertices[t.B], mesh.Vertices[t.C]);
            var z = (a.Z + b.Z + c.Z) / 3;
            var azimuth = Angle(new(a.X + b.X + c.X, a.Y + b.Y + c.Y, 0));
            await Assert.That(z > 1 && z < 2 && azimuth > upperLength + 1e-10 && azimuth < lowerLength - 1e-10).IsFalse();
        }

        TrimRecord Trim(int a, int b, int id, bool reverse = false) => new(id, null, reverse,
            new SplineCurve2dRecord(1, [new(chart[a].X, chart[a].Y), new(chart[b].X, chart[b].Y)], [0, 0, 1, 1]));

        static Coordinate3 At(Point3d p) => new(p.X, p.Y, p.Z);
        static SplineCurveRecord Spline(BSplineCurve c) => new(c.Degree, [.. c.ControlPoints.ToArray().Select(At)], [.. c.Knots], [.. c.Weights]);
        static double Angle(Coordinate3 p)
        {
            var angle = Math.Atan2(p.Y, p.X);
            return angle < 0 ? angle + Math.Tau : angle;
        }
    }

    /// <summary>Checks native normal resolution and the one-sided normal probe on a generated seam between winding rims.</summary>
    [Test]
    [Arguments(1d, false, 59, 1d / 64)]
    [Arguments(16_777_216d, false, 15, 1d / 16)]
    [Arguments(1d, true, 57, 1d / 32)]
    public async Task Should_sample_the_periodic_cut_with_native_normal_resolution(double scale, bool stationaryStart,
        int seamCount, double firstParameter)
    {
        var (record, surface) = SeamlessRevolution(scale, stationaryStart);
        record.ValidateTopology(requireMatchingTrimParameters: true);

        var (_, du, dv) = surface.EvaluateWithDerivatives(.17 * scale, .23 * scale);
        await Assert.That(du.Cross(dv).Length > 1e-9).IsEqualTo(scale == 1);
        if (stationaryStart)
        {
            var (_, startU, startV) = surface.EvaluateWithDerivatives(.17, 0);
            await Assert.That(startU.Cross(startV).Length).IsEqualTo(0);
        }

        var settings = new BrepTessellationOptions(.01, .02, maximumEdgeLength: 20);
        var mesh = BrepTessellator.TessellateAll(record, settings);
        var seam = mesh.Vertices.Select((point, index) => (Point: point, Index: index))
            .Where(site => site.Point.Z is > 1e-12 and < 7 - 1e-12)
            .OrderBy(site => site.Point.Z).ToArray();
        await Assert.That(seam.Length).IsEqualTo(seamCount);
        await Assert.That(seam[0].Point.Z).IsEqualTo(Height(firstParameter)).Within(1e-12);
        var fixedVertices = mesh.EdgeVertices.SelectMany(edge => edge).ToHashSet();
        await Assert.That(seam.All(site => !fixedVertices.Contains(site.Index))).IsTrue();
        if (scale != 1)
        {
            // The captured curved meridian uses the same 15 chord-only stations.
            for (var i = 0; i < seam.Length; i++)
                await Assert.That(seam[i].Point.Z).IsEqualTo(Height((i + 1) / 16d)).Within(1e-12);
        }

        var measure = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(measure.InvalidEdges).IsEqualTo(0);
        await Assert.That(measure.OpenEdges).IsEqualTo(mesh.EdgeVertices.Sum(edge => edge.Length - 1));
        foreach (var rim in mesh.EdgeVertices)
        {
            await Assert.That(rim[0]).IsEqualTo(rim[^1]);
            for (var i = 1; i < rim.Length; i++)
                await Assert.That(Incidence(rim[i - 1], rim[i])).IsEqualTo(1);
        }
        for (var i = 1; i < seam.Length; i++)
            await Assert.That(Incidence(seam[i - 1].Index, seam[i].Index)).IsEqualTo(2);

        double Height(double t) => stationaryStart ? t * t * (9 - 2 * t) : t * (6 + t);
        int Incidence(int a, int b) => mesh.Triangles.Count(triangle => Contains(triangle, a) && Contains(triangle, b));
        static bool Contains(MeshTriangle triangle, int id) => triangle.A == id || triangle.B == id || triangle.C == id;
    }

    private static (BrepRecord Record, BSplineSurface Surface) SeamlessRevolution(double scale, bool stationaryStart)
    {
        // Same quadratic profile as the saved curved-meridian observations. Repeating its first
        // control in a cubic leaves the rim at the same point but makes its profile derivative zero.
        var start = new Point3d(3, 0, 0);
        var guide = new Point3d(4.3, 0, 3);
        var end = new Point3d(2.3, 0, 7);
        var profile = stationaryStart
            ? new BSplineCurve(3, [start, start, guide, end], [0, 0, 0, 0, 1, 1, 1, 1])
            : new BSplineCurve(2, [start, guide, end], [0, 0, 0, 1, 1, 1]);
        var surface = BSplineSurface.CreateRevolution(profile, default, new(0, 0, 1), Math.Tau)
            .Reparameterize(new(0, 0, scale, scale));
        var rims = new[] { surface.CreateIsoCurveAtV(0), surface.CreateIsoCurveAtV(scale) };
        var vertices = rims.Select(rim => rim.Evaluate(rim.DomainStart))
            .Select(p => new VertexRecord(new(p.X, p.Y, p.Z), null)).ToImmutableArray();
        var edges = rims.Select((rim, id) => new EdgeRecord(CurveConverter.ToRecord(rim), 0, scale, id, id, false, null)).ToImmutableArray();
        var loops = edges.Select((_, id) =>
        {
            var v = id == 0 ? 0 : scale;
            return new LoopRecord([new(id, null, id == 1,
                new SplineCurve2dRecord(1, [new(0, v), new(scale, v)], [0, 0, scale, scale]))]);
        }).ToImmutableArray();
        var face = new FaceRecord((SplineSurfaceRecord)SurfaceConverter.ToRecord(surface), [0, 1], false, null);
        return (new(BrepRecord.CurrentVersion, vertices, edges, loops, [face],
            [new([new(0, false)], [])], [new(true, false, [new(0, false)])]), surface);
    }

    private static (BrepRecord Record, int Wall) CylinderWithoutSeam(bool swapAxes, bool shiftRim = false)
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 5);
        var record = BrepConverter.ToRecord(cylinder);
        var wall = Array.FindIndex(record.Faces.ToArray(), f => f.SurfaceLabel is CylinderSurfaceRecord);
        var oldFace = record.Faces[wall];
        var oldLoop = oldFace.Loops.Single();
        var seam = Array.FindIndex(record.Edges.ToArray(), e => e.Curve is SegmentRecord);
        var rims = record.Loops[oldLoop].Trims.Where(trim => trim.Edge != seam).Select(Remap).ToArray();
        if (shiftRim)
        {
            var (start, end) = cylinder.GetFace(new(wall)).Surface.DomainU;
            var shift = 2 * (end - start);
            rims[1] = rims[1] with
            {
                ParameterCurve = MapRimCurve(rims[1].ParameterCurve, point => point with { X = point.X + shift }),
            };
        }
        var loops = record.Loops.Select((loop, i) => i == oldLoop ? new LoopRecord([rims[0]]) : loop with
        {
            Trims = [.. loop.Trims.Select(trim => trim with { Edge = RemappedEdge(trim.Edge!.Value) })],
        }).ToImmutableArray().Add(new([rims[1]]));
        var face = oldFace with { Loops = [oldLoop, loops.Length - 1] };
        var shells = record.Shells;
        if (swapAxes)
        {
            face = face with { Surface = (SplineSurfaceRecord)SurfaceConverter.ToRecord(cylinder.GetFace(new(wall)).Surface.SwapUV()) };
            shells = [.. shells.Select(shell => shell with
            {
                Faces = [.. shell.Faces.Select(use => use.Face == wall ? use with { IsReversed = !use.IsReversed } : use)],
            })];
        }
        var output = record with
        {
            Edges = record.Edges.RemoveAt(seam), Loops = loops, Faces = record.Faces.SetItem(wall, face), Shells = shells,
        };
        output.ValidateTopology();
        return (output, wall);

        TrimRecord Remap(TrimRecord trim)
        {
            trim = trim with { Edge = RemappedEdge(trim.Edge!.Value) };
            if (!swapAxes)
                return trim;
            return trim with
            {
                IsReversed = !trim.IsReversed,
                ParameterCurve = MapRimCurve(trim.ParameterCurve, point => new(point.Y, point.X, 0)),
            };
        }

        int RemappedEdge(int i) => i > seam ? i - 1 : i;
    }

    private static CurveRecord MapRimCurve(CurveRecord curve, Func<Coordinate3, Coordinate3> transform) => curve switch
    {
        SegmentRecord segment => segment with { Start = transform(segment.Start), End = transform(segment.End) },
        SplineCurveRecord spline => spline with { Controls = [.. spline.Controls.Select(transform)] },
        _ => throw new ArgumentException("The cylindrical rim requires a segment or spline.", nameof(curve)),
    };
}
