using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class AnalyticConePlanNormalsTests
{
    /// <summary>Uses each triangle's angular approach for the cone apex and keeps the result under rigid placement.</summary>
    [Test]
    [Arguments(false, false, false)]
    [Arguments(true, true, false)]
    [Arguments(false, false, true)]
    public async Task Should_evaluate_directional_apex_normals_on_an_authored_cone(bool nonzeroApex,
        bool reverse, bool oppositeNappe)
    {
        var face = ConeFace(nonzeroApex, reverse, oppositeNappe);
        var cone = (ConeSurface3d)face.Surface!;
        var apex = face.Nodes[0].FixedPosition!.Value;
        var rim = cone.Evaluate(face.Nodes[2].Parameters.X, face.Nodes[2].Parameters.Y);
        var plan = new SurfaceTessellationPlan([face, SeparateFace()], [new([apex, rim], [7])]);
        var serial = plan.Evaluate();
        var parallel = plan.EvaluateParallel(2);
        await Assert.That(serial.UnmeshedFaces.IsEmpty).IsTrue();
        await Assert.That(serial.Triangles.Select(t => t.Face).SequenceEqual([7, 7, 10])).IsTrue();
        await Assert.That(serial.Triangles.SequenceEqual(parallel.Triangles)).IsTrue();
        await Assert.That(serial.Vertices.SequenceEqual(parallel.Vertices)).IsTrue();
        await Assert.That(serial.CornerNormals.SequenceEqual(parallel.CornerNormals)).IsTrue();
        await Assert.That(parallel.UnmeshedFaces.IsEmpty).IsTrue();

        var placement = Transform3d.Identity.Rotate(new(1, 0, 0), .47).Translate(new(5, -2, 7));
        var placed = plan.TransformRigid(placement).EvaluateParallel(2);
        await Assert.That(placed.Triangles.SequenceEqual(serial.Triangles)).IsTrue();
        await Assert.That(placed.EdgeVertices[0].SequenceEqual(serial.EdgeVertices[0])).IsTrue();
        var movedApex = placement.Transform(apex);
        var apexIndex = serial.Triangles[0].A;
        var actual = placed.Vertices[apexIndex];
        await Assert.That(new Point3d(actual.X, actual.Y, actual.Z)).IsEqualTo(movedApex);

        // #24803 uses an apex above a radius-10 rim by 20. For angular feet 0 and pi/3,
        // the closed-form normals are (2 cos U, 2 sin U, 1) / sqrt(5) on the positive-radius side.
        var sign = reverse ^ oppositeNappe ? -1 : 1;
        var scale = sign / Math.Sqrt(5);
        Vector3d[] expected = [new(2 * scale, 0, scale), new(scale, Math.Sqrt(3) * scale, scale)];
        for (var i = 0; i < expected.Length; i++)
        {
            await CheckDirection(serial.CornerNormals[i].A, expected[i]);
            await CheckDirection(placed.CornerNormals[i].A, placement.Transform(expected[i]));
        }

        var welded = plan.EvaluateWeldedParallel(2);
        await Assert.That(welded.UnmeshedFaces.IsEmpty).IsTrue();
        await Assert.That(welded.CornerNormals.IsEmpty).IsTrue();
        await Assert.That(welded.Triangles.Select(t => t.Face).SequenceEqual([7, 7, 10])).IsTrue();
        await Assert.That(welded.EdgeVertices[0][0]).IsEqualTo(welded.Triangles[0].A);
    }

    /// <summary>Keeps the authored nearest-copy choice when the two approach angles differ by half a turn.</summary>
    [Test]
    public async Task Should_use_the_authored_angular_branch_at_a_half_turn_tie()
    {
        var face = ConeFace(nonzeroApex: false, reverse: false, oppositeNappe: false);
        face = face with
        {
            Nodes = [face.Nodes[0], new(new(Math.Tau, -20)), new(new(Math.PI, -20))],
            Triangles = [(0, 1, 2)],
        };
        var mesh = new SurfaceTessellationPlan([face]).Evaluate();
        await Assert.That(mesh.UnmeshedFaces.IsEmpty).IsTrue();
        await Assert.That(mesh.Triangles.Length).IsEqualTo(1);
        var scale = 1 / Math.Sqrt(5);
        await CheckDirection(mesh.CornerNormals[0].A, new(0, 2 * scale, scale));
    }

    /// <summary>Refuses the face when the declared pole has the wrong axis, parameter, or held position.</summary>
    [Test]
    [Arguments("wrong-axis")]
    [Arguments("off-apex")]
    [Arguments("underflowing-off-apex")]
    [Arguments("wrong-position")]
    public async Task Should_refuse_an_unproved_conical_pole_locally(string failure)
    {
        var face = ConeFace(nonzeroApex: false, reverse: false, oppositeNappe: false);
        var node = face.Nodes[0];
        var cone = (ConeSurface3d)face.Surface!;
        node = failure switch
        {
            "wrong-axis" => node with { PoleRule = TessellationPoleRule.LimitAlongV },
            "off-apex" => node with { Parameters = new(0, -1), FixedPosition = cone.Evaluate(0, -1) },
            "underflowing-off-apex" => node with { Parameters = new(0, double.Epsilon), FixedPosition = cone.Evaluate(0, double.Epsilon) },
            _ => node with { FixedPosition = new Point3d(0, 0, 21) },
        };
        var plan = new SurfaceTessellationPlan([face with { Nodes = face.Nodes.SetItem(0, node) }, SeparateFace()]);
        var mesh = plan.EvaluateParallel(2);
        await Assert.That(mesh.Triangles.Select(t => t.Face).SequenceEqual([10])).IsTrue();
        await Assert.That(mesh.UnmeshedFaces.Length).IsEqualTo(1);
        await Assert.That(mesh.UnmeshedFaces[0].Face).IsEqualTo(7);
        await Assert.That(mesh.UnmeshedFaces[0].Reason.Contains("fixed apex", StringComparison.Ordinal)).IsTrue();
    }

    private static async Task CheckDirection(Vector3d? normal, Vector3d expected)
    {
        await Assert.That(normal.HasValue).IsTrue();
        var actual = normal.GetValueOrDefault();
        await Assert.That(actual.X).IsEqualTo(expected.X).Within(1e-12);
        await Assert.That(actual.Y).IsEqualTo(expected.Y).Within(1e-12);
        await Assert.That(actual.Z).IsEqualTo(expected.Z).Within(1e-12);
    }

    private static SurfaceTessellationFace ConeFace(bool nonzeroApex, bool reverse, bool oppositeNappe)
    {
        var apex = nonzeroApex ? 1d : 0d;
        var frame = Frame3d.Identity.Translate(new(0, 0, 20 - apex));
        var angle = -Math.Atan(.5);
        var cone = new ConeSurface3d(frame, nonzeroApex ? -Math.Tan(angle) : 0d, angle);
        var rim = apex + (oppositeNappe ? 20 : -20);
        return new(7, cone,
            [new(new(0, apex), new Point3d(0, 0, 20), PoleRule: TessellationPoleRule.LimitAlongU),
                new(new(Math.Tau - Math.PI / 6, rim)), new(new(Math.PI / 6, rim)), new(new(Math.PI / 2, rim))],
            reverse ^ oppositeNappe ? [(0, 2, 1), (0, 3, 2)] : [(0, 1, 2), (0, 2, 3)], reverse);
    }

    private static SurfaceTessellationFace SeparateFace() => new(10, null,
        [new(default, new(50, 0, 0)), new(default, new(51, 0, 0)), new(default, new(50, 1, 0))], [(0, 1, 2)]);
}
