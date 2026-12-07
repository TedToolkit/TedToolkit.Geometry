using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class RelocateProblemFaceSeamsTests
{
    private const string ReferenceVariable = "TEDTOOLKIT_HEALING_SEAMS_REFERENCE";

    /// <summary>Checks seam findings and physical seam placement against the native healer without splitting topology.</summary>
    [Test]
    [Arguments("planar")]
    [Arguments("crossed-cylinder")]
    [Arguments("crossed-hole")]
    [Arguments("crossed-v")]
    [Arguments("near-miss")]
    [Arguments("clear")]
    [Arguments("torus-both")]
    public async Task Should_match_native_relocation_and_keep_the_spatial_boundary(string name)
    {
        var reference = await SolidCoreReference.ReadObservations("healing_seams", ReferenceVariable);
        var source = Create(name);
        var face = new BrepFaceId(0);
        var before = reference[$"{name}-before"];
        var after = reference[$"{name}-after"];
        var positions = reference[$"{name}-position"];
        var report = source.RelocateProblemFaceSeams();
        var body = report.Body;
        await CompareFindings(report.Attempts.IsEmpty ? source.CheckFaceSeams(face) : report.Attempts[0].Before, before, "before");
        await CompareFindings(body.CheckFaceSeams(face), after, "after");
        await Assert.That(report.Attempts.Length).IsEqualTo(before.Any(value => value != 0) ? 1 : 0);
        var nativeMoved = !positions[..3].SequenceEqual(positions[3..6]);
        await Assert.That(source.TryRelocateFaceSeams(face, out var single, out var moved)).IsEqualTo(nativeMoved);
        await Assert.That(ReferenceEquals(source, single)).IsEqualTo(!nativeMoved);
        if (nativeMoved)
        {
            await Assert.That(report.Attempts[0].Moved).IsEqualTo(moved);
            await Assert.That(body.CheckTopology()).IsEmpty();
            var area = name switch
            {
                "crossed-hole" => 11 * Math.PI / 6,
                "torus-both" => Math.PI / 2 * (5 * Math.PI / 2 + Math.Sqrt(2)),
                _ => 2 * Math.PI,
            };
            await Assert.That(body.GetSurfaceArea(relativeTolerance: 1e-8)).IsEqualTo(area).Within(1e-6);
        }

        if (name != "planar")
        {
            await HealingTopologyCases.CompareNumbers(Corner(source), positions[..3], "source seam corner");
            await HealingTopologyCases.CompareNumbers(Corner(body), positions[3..6], "relocated seam corner");
        }
        await HealingTopologyCases.CompareNumbers([body.Faces.Length, body.Edges.Length, body.Vertices.Length],
            positions[6..], "native topology");
        await Assert.That(body.Edges.SequenceEqual(source.Edges)).IsTrue();
        await Assert.That(body.Vertices.SequenceEqual(source.Vertices)).IsTrue();
        var portable = BrepConverter.ToRecordWithRadialUses(source);
        var exported = BrepOperations.RelocateProblemFaceSeams(portable);
        if (nativeMoved)
        {
            exported.Body.ValidateTopology(requireMatchingTrimParameters: true);
            var restored = BrepConverter.ToKernel(exported.Body, validateTopology: true);
            await CompareFindings(restored.CheckFaceSeams(face), after, "record");
            await HealingTopologyCases.CompareNumbers(Corner(restored), positions[3..6], "record seam corner");
        }
        else
            await Assert.That(ReferenceEquals(portable, exported.Body)).IsTrue();
        await Assert.That(() => source.RelocateProblemFaceSeams(new(canceled: true))).Throws<OperationCanceledException>();
    }

    /// <summary>Checks reverse problem order and keeps nearby but independent chart edits isolated.</summary>
    [Test]
    public async Task Should_attempt_each_face_once_in_reverse_problem_order()
    {
        string[] names = ["crossed-cylinder", "near-miss", "torus-both"];
        var parts = names.Select((name, i) => Create(name).Translate(new(25 * i, 0, 0))).ToArray();
        var source = BrepStitcher.Compose(parts);
        var reference = await SolidCoreReference.ReadObservations("healing_seams", ReferenceVariable);
        var plan = names.Select((name, i) =>
        {
            var flags = reference[$"{name}-before"];
            return (Face: new BrepFaceId(i), Group: flags[1] != 0 ? 0 : flags[0] != 0 ? 1 : 2);
        }).OrderByDescending(item => item.Group).ThenByDescending(item => item.Face.Index).Select(item => item.Face).ToArray();

        var result = source.RelocateProblemFaceSeams();
        await HealingTopologyCases.CompareNumbers(result.Attempts.Select(attempt => (double)attempt.Face.Index),
            plan.Select(face => (double)face.Index).ToArray(), "reverse problem order");
        foreach (var attempt in result.Attempts)
        {
            var expected = reference[$"{names[attempt.Face.Index]}-after"];
            await CompareFindings(attempt.After, expected, "queued face");
        }
        await Assert.That(result.Body.CheckTopology()).IsEmpty();
    }

    internal static Brep Create(string name) => name switch
    {
        "planar" => BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4),
        "crossed-cylinder" => BrepCrossedFaceSeamTests.CylinderPatch(false),
        "crossed-hole" => BrepCrossedFaceSeamTests.CylinderPatch(false, "positive", lifted: true),
        "crossed-v" => BrepCrossedFaceSeamTests.CylinderPatch(true, lifted: true),
        "torus-both" => BrepDualAxisSeamTests.TorusPatch(false, false, false),
        "near-miss" => CylinderRectangle(.00001),
        "clear" => CylinderRectangle(.1),
        _ => throw new ArgumentOutOfRangeException(nameof(name)),
    };

    private static Brep CylinderRectangle(double angle)
    {
        var support = SurfaceOfRevolution3d.CreateBoundedCylinder(Frame3d.Identity, 2, 4).ToBSplineSurface();
        var chart = support.ActiveSurfaceBounds;
        var u = new ParameterInterval(chart.U.Min + chart.Width / 4 * ConicSplineForm.ParameterAtAngle(angle * Math.PI / 180),
            chart.U.Evaluate(.125));
        var v = new ParameterInterval(chart.V.Evaluate(.25), chart.V.Evaluate(.75));
        Point3d[] corners = [new(u.Min, v.Min, 0), new(u.Max, v.Min, 0), new(u.Max, v.Max, 0), new(u.Min, v.Max, 0)];
        var vertices = corners.Select(corner => new BrepVertex(support.Evaluate(corner.X, corner.Y))).ToArray();
        BrepEdge[] edges =
        [
            new(support.CreateIsoCurveAtV(v.Min).Extract(u), u, new(0), new(1)),
            new(support.CreateIsoCurveAtU(u.Max).Extract(v), v, new(1), new(2)),
            new(support.CreateIsoCurveAtV(v.Max).Extract(u), u, new(3), new(2)),
            new(support.CreateIsoCurveAtU(u.Min).Extract(v), v, new(0), new(3)),
        ];
        var uses = edges.Select((edge, i) => new BrepEdgeUse(new(i), i >= 2,
            new LineSegment3d(corners[edge.StartVertex!.Value.Index], corners[edge.EndVertex!.Value.Index]).ToBSplineCurve(edge.Interval))).ToArray();
        return new(vertices, edges, [new(uses)], [new(support, [new(0)])],
            [new(new(0), [new(new(0), false), new(new(0), true)])], [new(true, [new(0)])]);
    }

    private static double[] Corner(Brep body)
    {
        var surface = body.Faces[0].NurbsForm;
        var corner = surface.Evaluate(surface.DomainU.Start, surface.DomainV.Start);
        return [corner.X, corner.Y, corner.Z];
    }

    private static Task CompareFindings(BrepFaceSeamCheck actual, double[] expected, string label) =>
        HealingTopologyCases.CompareNumbers([(double)actual.Crossed, (double)actual.Missing, (double)actual.NearMiss], expected, label);
}
