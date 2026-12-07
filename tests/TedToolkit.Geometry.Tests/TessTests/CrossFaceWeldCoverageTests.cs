using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class CrossFaceWeldCoverageTests
{
    private static BrepTessellationOptions Options(bool structured) => new(10)
    {
        UseStructuredFaceGrids = structured,
        MaximumInteriorPointsPerFace = 0,
        IncludeCornerNormals = true,
    };

    /// <summary>Refuses the earlier spline face when a later healthy face aliases its coincident boundary corners.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_refuse_an_earlier_face_that_loses_coverage_after_a_later_weld(bool structured)
    {
        var record = CreateBody(shortcutEligible: !structured);
        await Assert.That(record.Edges[0].StartVertex).IsNotEqualTo(record.Edges[1].EndVertex);
        await Assert.That(record.Vertices[0].Point).IsEqualTo(record.Vertices[2].Point);
        await Assert.That(() => BrepTessellator.TessellateAll(record, Options(structured))).Throws<NotSupportedException>()
            .WithMessageMatching("*face 0*boundary after welding coincident face samples*");
    }

    /// <summary>Keeps both touching holes and the source edge slots in either face order.</summary>
    [Test]
    [Arguments(false, true)]
    [Arguments(true, true)]
    [Arguments(false, false)]
    [Arguments(true, false)]
    public async Task Should_keep_the_healthy_aliasing_face_in_either_order(bool healthyFirst, bool structured)
    {
        var record = CreateBody(healthyFirst: healthyFirst, shortcutEligible: !structured);
        var mesh = BrepTessellator.TessellateAvailable(record, Options(structured));
        var healthy = healthyFirst ? 0 : 1;
        var refused = mesh.UnmeshedFaces.Single();

        await Assert.That(refused.Face).IsEqualTo(1 - healthy);
        await Assert.That(refused.Edge).IsNull();
        await Assert.That(mesh.UnsampledEdges.IsEmpty).IsTrue();
        await Assert.That(mesh.EdgeVertices.Length).IsEqualTo(record.Edges.Length);
        await Assert.That(mesh.TopologicalVertices[0]).IsNotNull();
        await Assert.That(mesh.TopologicalVertices[0]).IsEqualTo(mesh.TopologicalVertices[2]);
        if (!structured)
            await Assert.That(mesh.EdgeVertices.Take(4).All(samples => samples.Length == 2)).IsTrue();
        for (var i = 0; i < 4; i++)
        {
            var edge = record.Edges[i];
            var samples = mesh.EdgeVertices[i];
            await Assert.That(samples.Length).IsGreaterThanOrEqualTo(2);
            await Assert.That(mesh.Vertices[samples[0]]).IsEqualTo(record.Vertices[edge.StartVertex!.Value].Point);
            await Assert.That(mesh.Vertices[samples[^1]]).IsEqualTo(record.Vertices[edge.EndVertex!.Value].Point);
        }
        await Assert.That(mesh.CountFacesWithTriangles()).IsEqualTo(1);
        await Assert.That(mesh.Triangles.All(t => t.Face == healthy && t.A != t.B && t.B != t.C && t.C != t.A)).IsTrue();
        await Assert.That(mesh.CornerNormals.Length).IsEqualTo(mesh.Triangles.Length);
        await CheckHoleSideCoverage(mesh, healthy);
        var measures = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(measures.Area).IsEqualTo(14d).Within(1e-12);
        await Assert.That(measures.OpenEdges).IsEqualTo(10);
        await Assert.That(measures.InvalidEdges).IsEqualTo(0);
    }

    /// <summary>Allows a healthy planar alias without dropping the separately lifted spline face.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_keep_both_faces_when_the_spline_corners_are_separate_in_space(bool structured)
    {
        var record = CreateBody(separateSplineCorners: true, shortcutEligible: !structured);
        var mesh = BrepTessellator.TessellateAvailable(record, Options(structured));
        await Assert.That(mesh.UnmeshedFaces.IsEmpty).IsTrue();
        await Assert.That(mesh.CountFacesWithTriangles()).IsEqualTo(2);
        await Assert.That(mesh.TopologicalVertices[0]).IsNotEqualTo(mesh.TopologicalVertices[2]);
        await Assert.That(mesh.TopologicalVertices[0]).IsEqualTo(mesh.TopologicalVertices[^1]);
        await Assert.That(mesh.Triangles.All(t => t.A != t.B && t.B != t.C && t.C != t.A)).IsTrue();
        await Assert.That(mesh.CornerNormals.Length).IsEqualTo(mesh.Triangles.Length);
        if (!structured)
        {
            await Assert.That(mesh.EdgeVertices.Take(4).All(samples => samples.Length == 2)).IsTrue();
            await Assert.That(mesh.Triangles.Count(triangle => triangle.Face == 0)).IsEqualTo(2);
        }
        await CheckHoleSideCoverage(mesh, 1);
    }

    private static async Task CheckHoleSideCoverage(BrepMesh mesh, int face)
    {
        foreach (var samples in mesh.EdgeVertices.Skip(4))
        {
            await Assert.That(samples.Length).IsGreaterThanOrEqualTo(2);
            for (var i = 1; i < samples.Length; i++)
            {
                var a = samples[i - 1];
                var b = samples[i];
                await Assert.That(mesh.Triangles.Count(t => t.Face == face && Contains(t, a) && Contains(t, b))).IsEqualTo(1);
            }
        }

        static bool Contains(MeshTriangle triangle, int index) => triangle.A == index || triangle.B == index || triangle.C == index;
    }

    private static BrepRecord CreateBody(bool healthyFirst = false, bool separateSplineCorners = false, bool shortcutEligible = false)
    {
        // Same forced diagonal as the local reduction regression, with separate authored IDs at A and C.
        // The planar face's touching holes provide the later equal-UV alias for those two IDs.
        // The shortcut fixture has exactly two samples on every side at the test chord tolerance.
        var c = shortcutEligible ? .375 : .25;
        var linear = shortcutEligible ? 3d : 1d;
        var cross = shortcutEligible ? 8d : 4d;
        var rise = separateSplineCorners ? 1d : 0d;
        var form = new SplineSurfaceRecord(2, 1,
        [
            new(0, 0, 0), new(0, linear, 0),
            new(.5 * linear, 0, .5 * (rise - c)), new(.5 * (linear - cross), linear - .5 * cross, .5 * (rise - c)),
            new(linear, 0, rise + (1 - c)), new(linear - cross, linear - cross, rise + (1 - c)),
        ], [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], []);
        Coordinate2[] splineRing = [new(0, 0), new(1, 0), new(c, c), new(0, 1)];
        var vertices = splineRing.Select(uv => new VertexRecord(Lift(uv), null)).ToList();
        var edges = new List<EdgeRecord>();
        var loops = new List<LoopRecord>
        {
            AddLoop(splineRing, [0, 1, 2, 3], quadratic: true),
            AddPlanarLoop([new(0, 0), new(4, 0), new(4, 4), new(0, 4)]),
            AddPlanarLoop([new(1, 1), new(1, 3), new(2, 2)], 2, 0),
        };
        var right = AddPlanarLoop([new(3, 3), new(3, 1), new(2, 2)], 2, separateSplineCorners ? null : 2);
        loops.Add(right);
        var spline = new FaceRecord(form, [0], false, null);
        var healthy = FaceRecord.FromPlane(new PlaneSurfaceRecord(new(-2, -2, 0), new(1, 0, 0), new(0, 1, 0)),
            new(0, 0, 4, 4), [1, 2, 3]);
        var record = new BrepRecord(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [.. loops],
            healthyFirst ? [healthy, spline] : [spline, healthy],
            [new([new(0, false)], []), new([new(1, false)], [])], [new(true, false, [new(0, false), new(1, false)])]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;

        Coordinate3 Lift(Coordinate2 uv) =>
            new(uv.X * (linear - cross * uv.Y), uv.Y * (linear - cross * uv.X), uv.X * (uv.X - c + rise));

        LoopRecord AddPlanarLoop(Coordinate2[] chart, int aliasCorner = -1, int? aliasVertex = null)
        {
            var indices = new int[chart.Length];
            for (var i = 0; i < chart.Length; i++)
            {
                if (i == aliasCorner && aliasVertex is { } shared)
                {
                    indices[i] = shared;
                    continue;
                }
                indices[i] = vertices.Count;
                vertices.Add(new(new(chart[i].X - 2, chart[i].Y - 2, 0), null));
            }
            return AddLoop(chart, indices);
        }

        LoopRecord AddLoop(Coordinate2[] chart, int[] indices, bool quadratic = false)
        {
            var trims = new TrimRecord[chart.Length];
            for (var i = 0; i < chart.Length; i++)
            {
                var next = (i + 1) % chart.Length;
                var from = chart[i];
                var to = chart[next];
                var a = vertices[indices[i]].Point;
                var b = vertices[indices[next]].Point;
                CurveRecord curve = new SegmentRecord(a, b);
                if (quadratic)
                {
                    var mid = Lift(new((from.X + to.X) * .5, (from.Y + to.Y) * .5));
                    Coordinate3 control = new(2 * mid.X - (a.X + b.X) * .5, 2 * mid.Y - (a.Y + b.Y) * .5,
                        2 * mid.Z - (a.Z + b.Z) * .5);
                    curve = new SplineCurveRecord(2, [a, control, b], [0, 0, 0, 1, 1, 1], []);
                }
                trims[i] = new(edges.Count, null, false, new SplineCurve2dRecord(1, [from, to], [0, 0, 1, 1]));
                edges.Add(new(curve, 0, 1, indices[i], indices[next], false, null));
            }
            return new([.. trims]);
        }
    }
}
