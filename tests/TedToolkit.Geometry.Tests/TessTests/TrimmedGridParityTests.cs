// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-tess/src/mesher/tests.rs and division.rs at 374713f.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class TrimmedGridParityTests
{
    // mesher/tests.rs::a_threads_crest_cut_off_obliquely_is_not_cut_into_patches.
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_oblique_thread_crest_within_its_triangle_and_sag_bounds(bool display)
    {
        var size = 90 * Math.Sqrt(2);
        var tolerance = display ? MeshTolerance.ForDisplaySize(size) : new MeshTolerance(.05);
        var (surface, contour) = ThreadCrest();
        var (plan, mesh) = await Prepare(surface, [contour], size, tolerance);
        await Assert.That(plan.FixedVertexCount).IsEqualTo(688);
        await Assert.That(plan.Triangles.Length).IsLessThanOrEqualTo(20 * plan.FixedVertexCount);
        await Assert.That(mesh.FaceRefinementLimits.All(limit => limit.IsWithinChordTolerance == true)).IsTrue();
        var error = WorstNormalGap(surface, plan, mesh);
        await Assert.That(double.IsFinite(error)).IsTrue();
        await Assert.That(error).IsLessThanOrEqualTo(tolerance.Chord);
    }

    // mesher/tests.rs::dense_trimmed_periodic_bspline_face_plans_at_display_tolerance.
    [Test]
    public async Task Should_keep_the_boundary_and_twelve_holes_of_the_rippled_wall()
    {
        var (surface, loops) = RippledWall();
        var (plan, _) = await Prepare(surface, loops, 40, MeshTolerance.ForDisplaySize(40));
        // The public edge sampler bisects four long end spans of the supplied 1,056-node boundary.
        await Assert.That(plan.EdgeVertices.Length).IsEqualTo(1056);
        await Assert.That(plan.FixedVertexCount).IsEqualTo(1060);
        await Assert.That(plan.EdgeVertices.Count(e => e.Length == 3)).IsEqualTo(4);
    }

    [Test]
    public async Task Should_evaluate_the_dense_cubic_trim_at_its_closed_form_coordinates()
    {
        // Marsden's identity represents the same quadratic on all 358 spans.
        var knots = CubicKnots(361);
        var points = new Point2d[361];
        for (var i = 0; i < points.Length; i++)
        {
            var (a, b, c) = (knots[i + 1], knots[i + 2], knots[i + 3]);
            var quadratic = (a * b + a * c + b * c) / 3;
            points[i] = new((a + b + c) / 3, .25 + .5 * quadratic);
        }
        var curve = new BSplineCurve2d(3, points, knots);
        for (var k = 0; k <= 20; k++)
        {
            var t = k / 20d;
            var point = curve.EvaluateWithDerivative(t).Point;
            await Assert.That(point).IsEqualTo(curve.Evaluate(t));
            await Assert.That(Math.Abs(point.X - t)).IsLessThan(1e-12);
            await Assert.That(Math.Abs(point.Y - (.25 + .5 * t * t))).IsLessThan(1e-12);
        }
    }

    // mesher/tests.rs::a_face_is_divided_only_along_the_directions_its_layout_reads.
    [Test]
    public async Task Should_take_the_mitred_quarter_cylinder_grid_from_the_four_sides()
    {
        const double q = Math.PI / 2;
        var loop = FourSides([new(0, 0), new(1, .3), new(1, q), new(0, 1.2)], 4, 12);
        var cylinder = new PlacedRevolutionSurface3d(new LineSegment3d(new(3, 0, 0), new(3, 0, 4)),
            default, new(0, 0, 1), Transform3d.Identity, profileParameterFirst: true);
        var spatial = Array.ConvertAll(loop, p => cylinder.Evaluate(p.X, p.Y));
        var counted = new CountingSurface(cylinder);
        var division = new FaceGridDivision(counted, new(0, 0, 1, q), new(.01), 2, loop);
        await Assert.That(StructuredFaceGrid.TryCreate(loop)).IsNull();
        await Assert.That(division.Thinning).IsNull();
        await Assert.That(division.Lines(SurfaceParameterAxis.U)!.SequenceEqual([0d, .5, 1])).IsTrue();
        var grid = CoonsFaceGrid.TryCreate(loop, spatial, new(4, 3), 150_000, 2,
            (a, b) => SurfaceGridSubdivision.IsSegmentFine(cylinder, a, b, new(.01), 2));
        await Assert.That(grid!.Interior.Length).IsEqualTo(3 * 11);
        // One whole U division, three lines and two accepted intervals. No V division.
        await Assert.That(counted.Calls).IsEqualTo(5 * 3 + 15 * 2);

        // The portable face uses rational parameters. Map the same angular samples onto its exact quarter arc.
        var w = Math.Sqrt(.5);
        var patch = new BSplineSurface(1, 2,
            [new(3, 0, 0), new(3, 3, 0), new(0, 3, 0), new(3, 0, 4), new(3, 3, 4), new(0, 3, 4)],
            [0, 0, 1, 1], [0, 0, 0, 1, 1, 1], [1, w, 1, 1, w, 1]);
        var rim = Array.ConvertAll(loop, p =>
        {
            var s = Math.Sin(.5 * p.Y);
            return new Point2d(p.X, s / (s + Math.Sin(.5 * (q - p.Y))));
        });
        var (plan, mesh) = await Prepare(patch, [rim], 40, new(.01));
        await Assert.That(plan.FixedVertexCount).IsEqualTo(32);
        await Assert.That(plan.VertexCount).IsGreaterThan(plan.FixedVertexCount);
        await Assert.That(mesh.FaceRefinementLimits).IsEmpty();
        await Assert.That(WorstNormalGap(patch, plan, mesh)).IsLessThanOrEqualTo(.01);
    }

    // mesher/division.rs::a_division_is_as_both_directions_divided_and_thinned.
    [Test]
    [Arguments(.5, false)]
    [Arguments(.01, false)]
    [Arguments(2e-5, true)]
    public async Task Should_keep_the_same_torus_lines_whichever_axis_is_read_first(double chord, bool capped)
    {
        var w = Math.Sqrt(.5);
        var profile = new BSplineCurve(2,
            [new(7.5, 0, 0), new(7.5, 0, 1.5), new(6, 0, 1.5), new(4.5, 0, 1.5), new(4.5, 0, 0),
                new(4.5, 0, -1.5), new(6, 0, -1.5), new(7.5, 0, -1.5), new(7.5, 0, 0)],
            [0, 0, 0, .25, .25, .5, .5, .75, .75, 1, 1, 1], [1, w, 1, w, 1, w, 1, w, 1]);
        var torus = new PlacedRevolutionSurface3d(profile, default, new(0, 0, 1),
            Transform3d.Identity, profileParameterFirst: true);
        var domain = new Bounds2d(0, 0, 1, Math.Tau);
        double[] Lines(SurfaceParameterAxis axis) =>
            SurfaceGridSubdivision.Divide(torus, axis, domain, new(chord), maximumLines: 8193).Parameters.ToArray();
        var u = Lines(SurfaceParameterAxis.U);
        var v = Lines(SurfaceParameterAxis.V);
        var expected = NurbsMeshGrid.ThinFaceGrid(ref u, ref v);
        await Assert.That(expected.HasValue).IsEqualTo(capped);
        foreach (var byU in new[] { true, false })
        {
            Point2d[] boundary = byU ? [new(0, 0), new(.5, 0), new(1, 0)] : [new(0, 0), new(0, 3), new(0, 6)];
            var counted = new CountingSurface(torus);
            var division = new FaceGridDivision(counted, domain, new(chord), null, boundary);
            await Assert.That(counted.FirstEnd).IsEqualTo(byU ? new Point2d(0, Math.Tau) : new Point2d(1, 0));
            if (expected is { } thinning)
                await Assert.That(division.Thinning.GetValueOrDefault()).IsEqualTo(thinning);
            else
                await Assert.That(division.Thinning).IsNull();
            await Assert.That(division.Lines(SurfaceParameterAxis.U)!.SequenceEqual(u)).IsTrue();
            await Assert.That(division.Lines(SurfaceParameterAxis.V)!.SequenceEqual(v)).IsTrue();
        }
    }

    private sealed class CountingSurface(ISurface3d surface) : ISurface3d
    {
        internal int Calls { get; private set; }
        internal Point2d FirstEnd { get; private set; }

        public Point3d Evaluate(double u, double v) => surface.Evaluate(u, v);

        public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v)
        {
            if (++Calls == 2)
                FirstEnd = new(u, v);
            return surface.EvaluateWithDerivatives(u, v);
        }
    }

    private static async Task<(BrepTessellationPlan Plan, BrepMesh Mesh)> Prepare(
        BSplineSurface surface, Point2d[][] loops, double size, MeshTolerance tolerance)
    {
        var record = SampledSheet(surface, loops);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        // These three charts reach the minimum side in mesher/size.rs::Rules::for_curvature.
        var options = new BrepTessellationOptions(tolerance.Chord, tolerance.FacetAngleRadians, size * .2 * .25)
        {
            UseStructuredFaceGrids = true,
        };
        var plan = BrepTessellator.Prepare(record, options, includeOpenGeometry: true);
        var mesh = plan.Evaluate();
        await Assert.That(mesh.LenientFaces).IsEmpty();
        await Assert.That(mesh.UnmeshedFaces).IsEmpty();
        await Assert.That(mesh.Triangles.Length).IsGreaterThan(0);
        await Assert.That(mesh.EdgeVertices.Length).IsEqualTo(record.Edges.Length);
        await Assert.That(CoversBoundary(record, mesh)).IsTrue();
        return (plan, mesh);
    }

    private static bool CoversBoundary(BrepRecord record, BrepMesh mesh)
    {
        var sides = new HashSet<(int From, int To)>();
        foreach (var triangle in mesh.Triangles)
        {
            if (!sides.Add((triangle.A, triangle.B)) || !sides.Add((triangle.B, triangle.C)) ||
                !sides.Add((triangle.C, triangle.A)))
                return false;
        }
        for (var i = 0; i < mesh.EdgeVertices.Length; i++)
        {
            var chain = mesh.EdgeVertices[i];
            var segment = (SegmentRecord)record.Edges[i].Curve;
            if (chain.Length < 2 || mesh.Vertices[chain[0]] != segment.Start || mesh.Vertices[chain[^1]] != segment.End)
                return false;
            for (var j = 1; j < chain.Length; j++)
            {
                var (a, b) = (chain[j - 1], chain[j]);
                if (sides.Remove((a, b)) == sides.Remove((b, a)))
                    return false;
            }
        }
        return sides.All(side => sides.Contains((side.To, side.From)));
    }

    // Independent mesher/sag.rs::worst measurement using the evaluated mesh's held points.
    private static double WorstNormalGap(BSplineSurface support, BrepTessellationPlan plan, BrepMesh mesh)
    {
        var worst = 0d;
        for (var i = 0; i < mesh.Triangles.Length; i++)
        {
            var (a, b, c) = plan.GetCornerParameters(i);
            var triangle = mesh.Triangles[i];
            var p = mesh.Vertices[triangle.A];
            var q = mesh.Vertices[triangle.B];
            var r = mesh.Vertices[triangle.C];
            Measure((a.X + b.X + c.X) / 3, (a.Y + b.Y + c.Y) / 3,
                new((p.X + q.X + r.X) / 3, (p.Y + q.Y + r.Y) / 3, (p.Z + q.Z + r.Z) / 3));
            Midpoint(a, b, p, q);
            Midpoint(b, c, q, r);
            Midpoint(c, a, r, p);
        }
        return worst;

        void Midpoint(Point2d a, Point2d b, Coordinate3 p, Coordinate3 q) =>
            Measure((a.X + b.X) / 2, (a.Y + b.Y) / 2, new((p.X + q.X) / 2, (p.Y + q.Y) / 2, (p.Z + q.Z) / 2));

        void Measure(double u, double v, Point3d chord)
        {
            var (point, du, dv) = support.EvaluateWithDerivatives(u, v);
            var normal = du.Cross(dv);
            var distance = Math.Abs(point.GetSignedProjection(chord, normal)) / normal.Length;
            worst = Math.Max(worst, distance);
        }
    }

    private static (BSplineSurface Surface, Point2d[] Loop) ThreadCrest()
    {
        const int nv = 129;
        var net = new Point3d[3 * nv];
        for (var j = 0; j < nv; j++)
        {
            var t = j / (nv - 1d);
            var angle = Math.Tau * 2 * t;
            for (var i = 0; i < 3; i++)
            {
                var radius = i == 1 ? 45.25 : 45;
                net[i * nv + j] = new(radius * Math.Cos(angle), radius * Math.Sin(angle), 10 * t + .3 * (i - 1));
            }
        }
        const double cut = 45 / (360 * 2d);
        var boundary = FourSides([new(0, .02), new(1, .02 + cut), new(1, .98), new(0, .98 - cut)], 24, 320);
        return (new BSplineSurface(2, 3, net, [0, 0, 0, 1, 1, 1], CubicKnots(nv)), boundary);
    }

    private static (BSplineSurface Surface, Point2d[][] Loops) RippledWall()
    {
        const int nu = 361, nv = 12;
        var net = new Point3d[nu * nv];
        for (var i = 0; i < nu; i++)
        for (var j = 0; j < nv; j++)
        {
            var t = Math.Tau * (i / (nu - 1d));
            var s = j / (nv - 1d);
            var r = 10 + .4 * Math.Sin(24 * t + .6 * s) + .3 * Math.Sin(3 * t + .2 * s);
            net[i * nv + j] = new(r * Math.Cos(t), r * Math.Sin(t), 30 * s);
        }

        var loops = new Point2d[13][];
        var outer = new List<Point2d>();
        for (var i = 0; i < 360; i++) outer.Add(new(i / 360d, 0));
        for (var j = 0; j < 24; j++) outer.Add(new(1, j / 24d));
        for (var i = 360; i > 0; i--) outer.Add(new(i / 360d, 1));
        for (var j = 24; j > 0; j--) outer.Add(new(0, j / 24d));
        loops[0] = [.. outer];
        for (var h = 0; h < 12; h++)
        {
            var cu = (h + .5) / 12;
            var cv = h % 2 == 0 ? .35 : .65;
            var hole = loops[h + 1] = new Point2d[24];
            for (var k = 0; k < hole.Length; k++)
            {
                var angle = -Math.Tau * (k / 24d);
                hole[k] = new(cu + .022 * Math.Cos(angle), cv + .05 * Math.Sin(angle));
            }
        }
        return (new BSplineSurface(3, 3, net, CubicKnots(nu), CubicKnots(nv)), loops);
    }

    private static Point2d[] FourSides(Point2d[] corners, int across, int along)
    {
        var loop = new List<Point2d>();
        for (var i = 0; i < 4; i++)
        {
            var a = corners[i];
            var b = corners[(i + 1) % 4];
            var n = i % 2 == 0 ? across : along;
            for (var k = 0; k < n; k++)
            {
                var t = (double)k / n;
                loop.Add(new(a.X + t * (b.X - a.X), a.Y + t * (b.Y - a.Y)));
            }
        }
        return [.. loop];
    }

    private static double[] CubicKnots(int count) =>
        [0, 0, 0, 0, .. Enumerable.Range(1, count - 4).Select(i => (double)i / (count - 3)), 1, 1, 1, 1];

    // Each chord carries one consecutive pair of the native loop's held samples and their trim coordinates.
    private static BrepRecord SampledSheet(BSplineSurface surface, params Point2d[][] contours)
    {
        var vertices = new List<VertexRecord>();
        var edges = new List<EdgeRecord>();
        var loops = new List<LoopRecord>();
        foreach (var contour in contours)
        {
            var offset = vertices.Count;
            var points = Array.ConvertAll(contour, uv =>
            {
                var p = surface.EvaluateWithDerivatives(uv.X, uv.Y).Point;
                return new Coordinate3(p.X, p.Y, p.Z);
            });
            var trims = new TrimRecord[contour.Length];
            for (var i = 0; i < contour.Length; i++)
            {
                var j = (i + 1) % contour.Length;
                vertices.Add(new(points[i], null));
                edges.Add(new(new SegmentRecord(points[i], points[j]), 0, 1, offset + i, offset + j, false, null));
                trims[i] = new(offset + i, null, false, new SplineCurve2dRecord(1,
                    [new(contour[i].X, contour[i].Y), new(contour[j].X, contour[j].Y)], [0, 0, 1, 1]));
            }
            loops.Add(new([.. trims]));
        }
        var support = (SplineSurfaceRecord)SurfaceConverter.ToRecord(surface);
        return new(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [.. loops],
            [new FaceRecord(support, [.. Enumerable.Range(0, loops.Count)], false, null)],
            [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
    }
}
