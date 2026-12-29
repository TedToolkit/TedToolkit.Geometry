// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/src/assembly/seams.rs::complete_sphere_outside and sphere_patch.
// Uses the shared cap in step_poles.stp and the retraced meridian guard in assembly/seams.rs::complete_sphere_outside.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepSphereSharedSupportSeamParityTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_existing_meridian_when_the_shared_cap_turns_back_at_the_south_pole(bool wrap)
    {
        // On #313 the sphere axis is +Y. The large face goes from the common
        // rim at (4,3,0) down to (0,-5,0) and back along the same great circle.
        const string meridian = """
            #8001=DIRECTION('',(0.,0.,-1.));
            #8002=DIRECTION('',(0.8,0.6,0.));
            #8003=AXIS2_PLACEMENT_3D('',#1,#8001,#8002);
            #8004=CIRCLE('',#8003,5.);
            #8005=CARTESIAN_POINT('',(0.,-5.,0.));
            #8006=VERTEX_POINT('',#8005);
            #8007=EDGE_CURVE('',#302,#8006,#8004,.T.);
            #8008=ORIENTED_EDGE('',*,*,#8007,.T.);
            #8009=ORIENTED_EDGE('',*,*,#8007,.F.);
            """;
        var uses = wrap ? "#8009,#307,#8008" : "#307,#8008,#8009";
        var body = Read(meridian, uses, 313);
        await CheckSides(body);
        var seam = body.Edges.Single(e => e.StartVertex != e.EndVertex &&
            body.Vertices[e.EndVertex!.Value].Point == new Coordinate3(0, -5, 0));
        await Assert.That(body.Vertices[seam.StartVertex!.Value].Point).IsEqualTo(new Coordinate3(4, 3, 0));
    }

    [Test]
    public async Task Should_complete_the_complement_when_the_original_pole_lies_inside_the_shared_circular_edge()
    {
        // The north pole (0,3,4) is an ordinary point of #305, not the end
        // of a retraced seam. Its undefined longitude cannot choose a side.
        const string axis = """
            #8001=DIRECTION('',(0.,0.6,0.8));
            #8002=AXIS2_PLACEMENT_3D('',#1,#8001,#2);
            #8003=SPHERICAL_SURFACE('',#8002,5.);
            """;
        await CheckSides(Read(axis, "#307", 8003));
    }

    private static async Task CheckSides(BrepRecord record)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Faces.Length).IsEqualTo(2);
        var trims = record.Faces.Select(face => record.Loops[face.Loops.Single()].Trims).ToArray();
        var shared = trims[0].Single(use => use.Edge.HasValue && trims[1].Any(other => other.Edge == use.Edge));
        await Assert.That(trims[1].Single(use => use.Edge == shared.Edge).IsReversed).IsNotEqualTo(shared.IsReversed);
        for (var i = 0; i < trims.Length; i++)
        {
            var pair = trims[i].Where(use => use.Edge is not null && use.Edge != shared.Edge).ToArray();
            await Assert.That(pair.Length).IsEqualTo(2);
            await Assert.That(pair[0].Edge).IsEqualTo(pair[1].Edge);
            await Assert.That(pair[0].IsReversed).IsNotEqualTo(pair[1].IsReversed);
            var vertex = trims[i].Single(use => use.SingularVertex.HasValue).SingularVertex!.Value;
            await Assert.That(record.Vertices[vertex].Point.Y).IsEqualTo(i == 0 ? 5d : -5d).Within(1e-10);
        }

        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetFaceArea(new(0), 1e-7)).IsEqualTo(20 * Math.PI).Within(20e-6 * Math.PI);
        await Assert.That(body.GetFaceArea(new(1), 1e-7)).IsEqualTo(80 * Math.PI).Within(80e-6 * Math.PI);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(500 * Math.PI / 3).Within(5e-4);
    }

    private static BrepRecord Read(string entities, string uses, int support)
    {
        var source = File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_poles.stp"));
        source = source.Replace("#309=EDGE_LOOP('',(#307));", $"{entities}\n#309=EDGE_LOOP('',({uses}));", StringComparison.Ordinal)
            .Replace("#315=ADVANCED_FACE('',(#311),#10,.T.);", $"#315=ADVANCED_FACE('',(#311),#{support},.T.);", StringComparison.Ordinal);
        return new StepGeometryReader(StepPart21.Parse(source)).ReadSolid(317);
    }
}
