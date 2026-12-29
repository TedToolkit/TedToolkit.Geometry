// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the split and joined-face covers in heal/stitch/p1.rs and topology/edgeuse/p3.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class SplitStitchTests
{
    // Shorten the second square from solidcore-ops/tests/stitch.rs (#17295).
    // At y=0 one endpoint cuts the long side. At y=.5 both endpoints cut it.
    [Test]
    [Arguments(0d, 0d, false)]
    [Arguments(0d, 0d, true)]
    [Arguments(0d, .5, false)]
    [Arguments(0d, .5, true)]
    [Arguments(.019, 0d, false)]
    [Arguments(.019, 0d, true)]
    [Arguments(.019, .5, false)]
    [Arguments(.019, .5, true)]
    public async Task Should_keep_the_split_windows_and_cover_the_join_in_both_orders(double gap, double y, bool reverse)
    {
        var left = Sheet(0, 0, 2);
        var right = Sheet(2 + gap, y, 1);
        BrepRecord[] sheets = reverse ? [right, left] : [left, right];
        var gathered = BrepOperations.Gather(sheets);
        await Assert.That((gathered.Edges.Length, gathered.Vertices.Length)).IsEqualTo((8, 8));
        var before = JsonSerializer.Serialize(gathered);
        foreach (var sewn in new[] { BrepOperations.Sew(sheets, .02), BrepOperations.Stitch(gathered, .02) })
        {
            var body = await CheckSheet(sewn, 2, y == 0 ? 8 : 9, y == 0 ? 7 : 8, y == 0 ? 7 : 8);
            var seam = body.Edges.Single(e => e.Uses!.Value.Length == 2);
            var distance = (2 + gap) - 2;
            await Assert.That(seam.Tolerance).IsGreaterThanOrEqualTo(distance);
            await Assert.That(seam.Tolerance).IsLessThan(distance + 1e-12);
            var lo = body.Vertices[seam.StartVertex!.Value];
            var hi = body.Vertices[seam.EndVertex!.Value];
            await Assert.That(Math.Min(lo.Point.Y, hi.Point.Y)).IsEqualTo(y);
            await Assert.That(Math.Max(lo.Point.Y, hi.Point.Y)).IsEqualTo(y + 1);
            await Assert.That(Math.Min(lo.Tolerance, hi.Tolerance)).IsGreaterThanOrEqualTo(seam.Tolerance);
            if (gap > 0)
                await Assert.That(body.Tolerance ?? Brep.DefaultTolerance).IsEqualTo(distance * 1.01 / 1000).Within(1e-15);

            var windows = sewn.OpenEdges.Select(id => body.Edges[id.Index])
                .Where(e => e.Start != 0 || e.End != 1).Select(e => (e.Start, e.End)).Order().ToArray();
            (double, double)[] expected = y == 0 ? [(.5, 1)] : [(0, .25), (.75, 1)];
            await Assert.That(windows.SequenceEqual(expected)).IsTrue();
        }
        await Assert.That(JsonSerializer.Serialize(gathered)).IsEqualTo(before);
    }

    [Test]
    public async Task Should_cover_each_join_of_the_split_side()
    {
        var sewn = BrepOperations.Sew([Sheet(0, 0, 2), Sheet(2.019, 0, 1), Sheet(2.019, 1, 1)], .02);
        var body = await CheckSheet(sewn, 3, 10, 8, 7);
        var seams = body.Edges.Where(e => e.Uses!.Value.Length == 2).OrderBy(e => e.Tolerance).ToArray();
        await Assert.That(seams[0].Tolerance).IsEqualTo(body.Tolerance ?? Brep.DefaultTolerance);
        foreach (var seam in seams.Skip(1))
            await Assert.That(seam.Tolerance).IsEqualTo(.019).Within(1e-12);
    }

    [Test]
    public async Task Should_respect_the_gap_and_decline_a_loose_bound_on_an_overlap()
    {
        var left = Sheet(0, 0, 2);
        var apart = BrepOperations.Sew([left, Sheet(2.021, .5, 1)], .02);
        await CheckSheet(apart, 2, 8, 8, 8);

        // The retained edge lies inside the opposite chart. A bound of .019
        // cannot pass the over-limit convergence check against a zero distance.
        var overlap = BrepOperations.Sew([left, Sheet(1.981, .5, 1)], .02).Body;
        var seam = overlap.Edges.Single(e => e.Uses!.Value.Length == 2);
        await Assert.That(seam.Tolerance).IsEqualTo(overlap.Tolerance ?? Brep.DefaultTolerance);
        await Assert.That(seam.Tolerance).IsLessThan(.019);
    }

    [Test]
    public async Task Should_keep_the_clocks_on_the_bilinear_T_junction()
    {
        // Raw pin input. The counts below follow from three quadrilaterals,
        // one split and three joins through the public Sew operation.
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "heal.stitch_p2.coverage.json");
        using var document = JsonDocument.Parse(File.ReadAllText(path));
        var input = document.RootElement.GetProperty("cases").EnumerateArray()
            .Single(c => c.GetProperty("name").GetString() == "cov_tjunc0_do_sf").GetProperty("inputs");
        var sheets = input.GetProperty("brep").GetProperty("faces").EnumerateArray().Select(face =>
        {
            var spline = face.GetProperty("surface").GetProperty("bspline");
            var net = spline.GetProperty("net").EnumerateArray().SelectMany(row => row.EnumerateArray()).ToArray();
            if (net.Any(p => p[3].GetDouble() != 1))
                throw new InvalidDataException("The bilinear fixture requires unit weights.");
            var domain = face.GetProperty("dom");
            var patch = new BSplineSurface(spline.GetProperty("p").GetInt32(), spline.GetProperty("q").GetInt32(),
                [.. net.Select(p => new Point3d(p[0].GetDouble(), p[1].GetDouble(), p[2].GetDouble()))],
                spline.GetProperty("u").Deserialize<double[]>()!, spline.GetProperty("v").Deserialize<double[]>()!);
            return BrepConverter.ToRecord(BrepPrimitives.CreateSurfaceSheet(patch,
                new Bounds2d(domain[0].GetDouble(), domain[1].GetDouble(), domain[2].GetDouble(), domain[3].GetDouble())));
        }).ToArray();
        var sewn = BrepOperations.Sew(sheets, input.GetProperty("op").GetProperty("tol").GetDouble());
        await CheckSheet(sewn, 3, 10, 8, 7);
    }

    private static BrepRecord Sheet(double x, double y, double height) =>
        BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(
            new PlanarSurface3d(new(x, y, 0), new(1, 0, 0), new(0, 1, 0)), new(0, 0, 2, height)));

    private static async Task<BrepRecord> CheckSheet(BrepSewResult sewn, int faces, int edges, int vertices, int open)
    {
        var body = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(sewn.Body))!;
        body.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(sewn.IsClosed).IsFalse();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((faces, edges, vertices));
        await Assert.That(sewn.OpenEdges.Length).IsEqualTo(open);
        await Assert.That(sewn.OpenEdges.SequenceEqual(BrepOperations.GetOpenEdges(body))).IsTrue();
        var report = BrepOperations.Check(body, BrepValidationLevel.Full, BrepToleranceScope.Stitched);
        await Assert.That(report.IsValid).IsTrue().Because(string.Join(", ", report.Findings));
        await Assert.That(TrimsFollowEdges(BrepConverter.ToKernel(body))).IsTrue();
        return body;
    }

    private static bool TrimsFollowEdges(Brep body)
    {
        foreach (var face in body.Faces)
        foreach (var loop in face.Loops)
        foreach (var use in body.GetLoop(loop).Edges)
        {
            var edge = body.GetEdge(use.Edge);
            var range = edge.Interval;
            var trim = use.ParameterCurve;
            if (trim.DomainStart != range.Min || trim.DomainEnd != range.Max)
                return false;
            foreach (var parameter in new[] { range.Min, range.Midpoint, range.Max })
            {
                var side = parameter == range.Max ? SplineKnotSide.Left : SplineKnotSide.Right;
                var uv = trim.Evaluate(parameter, side);
                var lifted = face.NurbsForm.Evaluate(uv.X, uv.Y);
                if (!lifted.TryGetDistance(edge.Curve.Evaluate(parameter, side), out var gap) || gap.Value > edge.Tolerance + 1e-12)
                    return false;
            }
        }
        return true;
    }
}
