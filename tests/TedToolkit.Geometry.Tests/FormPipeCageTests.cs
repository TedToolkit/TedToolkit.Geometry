using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FormPipeCageTests
{
    private static readonly Point3d[] Straight = [default, new(0, 0, 5)];
    private static readonly Point3d[] Bent = [default, new(2, 1, 4), new(3, 5, 6), new(5, 6, 2)];
    private static readonly Point3d[] Twisted =
    [
        default, new(5, 0, 0), new(6, 4, 1), new(4, 6, 4), new(0, 4, 2), new(-1, 2, -1), default,
    ];

    [Test]
    [Arguments("capped-straight", 1.25, 2, false, true)]
    [Arguments("one-cap", .75, 1, false, false)]
    [Arguments("closed-twist", .4, 1, true, true)]
    public async Task Should_match_native_swept_cage_controls_caps_and_transported_rings(string name, double radius,
        int density, bool closed, bool capStart)
    {
        var native = await ReadNative();
        var points = name switch { "capped-straight" => Straight, "one-cap" => Bent, _ => Twisted };
        var portable = points.Select(Record).ToArray();
        await Assert.That(FormPipePathOperations.TrySweep(portable, radius, density, out var sweep, closed, capStart)).IsTrue();
        var cage = FormCageConverter.ToKernel(sweep!.Cage);
        await SplineSpaceTests.Match([
            cage.Controls.Length, cage.Faces.Length, .. cage.Controls.ToArray().SelectMany(Values), .. FaceValues(cage.Faces),
            sweep.StartRing.Length, sweep.EndRing.Length, .. sweep.StartRing.Select(i => (double)i), .. sweep.EndRing.Select(i => (double)i),
            .. Values(sweep.StartTangent), .. Values(sweep.EndTangent),
        ], native[name], name);
        var (edges, boundary, balanced) = FormControlCageTests.InspectEdges(cage);
        await Assert.That(balanced).IsTrue();
        await Assert.That(boundary).IsEqualTo(!closed && !capStart ? 8 * density : 0);
        await Assert.That(cage.Controls.Length - edges + cage.Faces.Length).IsEqualTo(closed ? 0 : capStart ? 2 : 1);
        var maxDistanceError = 0d;
        for (var i = 0; i < points.Length - (closed ? 1 : 0); i++)
            for (var j = 0; j < 8 * density; j++)
                maxDistanceError = Math.Max(maxDistanceError, Math.Abs(cage.Controls[i * 8 * density + j].OffsetFrom(points[i]).Length - radius));
        await Assert.That(maxDistanceError).IsLessThan(1e-13);
    }

    [Test]
    [Arguments("junction-three", 3, 1)]
    [Arguments("junction-six", 6, 2)]
    public async Task Should_join_native_branch_ring_indices_without_renumbering_and_produce_a_closed_quad_cage(string key, int count, int density)
    {
        var native = await ReadNative();
        var directions = count == 3
            ? new Vector3d[] { new(1, 0, 0), new(0, 1, 0), new(0, 0, 1) }
            : [new(0, 0, 1), new(-1, 0, 0), new(0, 1, 0), new(0, 0, -1), new(1, 0, 0), new(0, -1, 0)];
        var center = new Point3d(.5, -1, 2);
        var points = new List<Point3d>();
        var faces = new List<CageQuad>();
        var ports = new FormPipeJunctionPort3d[count];
        var portablePorts = new FormPipeJunctionPortRecord[count];
        for (var i = 0; i < count; i++)
        {
            var radius = .75 + i * .125;
            var near = center.Along(directions[i], 4);
            var far = center.Along(directions[i], 8);
            var reverse = i % 2 != 0;
            Point3d[] path = reverse ? [far, near] : [near, far];
            await Assert.That(FormPipeCage3d.TrySweep(path, radius, density, out var sweep, capStart: reverse, capEnd: !reverse)).IsTrue();
            var ring = reverse ? sweep!.EndRing : sweep!.StartRing;
            var tangent = reverse ? sweep.EndTangent : sweep.StartTangent;
            var end = reverse ? FormPipePathEnd.End : FormPipePathEnd.Start;
            await Assert.That(FormPipePaths3d.TryOrientPortTangent(tangent, end, out var direction)).IsTrue();
            var offset = points.Count;
            ports[i] = new(direction, [.. ring.Select(index => index + offset)], radius, reverse);
            portablePorts[i] = new(new(direction.X, direction.Y, direction.Z), ports[i].Ring, radius, reverse);
            points.AddRange(sweep.Cage.Controls.ToArray());
            foreach (var face in sweep.Cage.Faces)
                faces.Add(new(face.A + offset, face.B + offset, face.C + offset, face.D + offset));
        }
        var controls = points.ToArray();
        var original = new FormControlCage3d(controls, faces.ToArray());
        await Assert.That(FormPipePathOperations.TryBuildJunction(controls.Select(Record).ToArray(), faces.Count, Record(center),
            portablePorts, density, out var patch)).IsTrue();
        await SplineSpaceTests.Match([
            points.Count, faces.Count, patch!.AddedControls.Length, patch.AddedFaces.Length,
            .. patch.AddedControls.SelectMany(Values),
            .. patch.AddedFaces.SelectMany(face => new double[] { face.A, face.B, face.C, face.D }),
        ], native[key], key);
        await Assert.That(FormPipeCage3d.TryAttachJunction(original, center, ports, density, out var joined)).IsTrue();
        await Assert.That(joined!.Controls[..points.Count].SequenceEqual(original.Controls)).IsTrue();
        await Assert.That(joined.Faces[..faces.Count].SequenceEqual(original.Faces)).IsTrue();
        var (edges, boundary, balanced) = FormControlCageTests.InspectEdges(joined);
        await Assert.That(boundary).IsEqualTo(0);
        await Assert.That(balanced).IsTrue();
        await Assert.That(joined.Controls.Length - edges + joined.Faces.Length).IsEqualTo(2);
        await Assert.That(CatmullClarkSubdivision3d.TryRefine(joined, out _)).IsTrue();

        var shifted = ports.ToArray();
        shifted[0] = shifted[0] with { Ring = [.. shifted[0].Ring.Skip(2), .. shifted[0].Ring.Take(2)] };
        await Assert.That(FormPipeCage3d.TryBuildJunction(controls, faces.Count, center, shifted, density, out var rotated)).IsTrue();
        await SplineSpaceTests.Match(FaceValues(rotated!.AddedFaces.AsSpan()),
            patch.AddedFaces.SelectMany(face => new double[] { face.A, face.B, face.C, face.D }).ToArray(), "cyclic collar indices");

        if (count == 3)
        {
            var duplicate = ports.ToArray();
            duplicate[1] = duplicate[1] with { Ring = duplicate[0].Ring };
            var invalid = duplicate.ToArray();
            invalid[1] = invalid[1] with { Ring = invalid[1].Ring.SetItem(0, controls.Length) };
            await SplineSpaceTests.Match([
                Flag(!FormPipeCage3d.TryBuildJunction(controls, FormControlCage3d.MaximumFaces, center, ports, density, out _)),
                Flag(!FormPipeCage3d.TryBuildJunction(controls, faces.Count, center, ports, density + 1, out _)),
                Flag(!FormPipeCage3d.TryBuildJunction(controls, faces.Count, center, ports.AsSpan(0, 2), density, out _)),
                Flag(!FormPipeCage3d.TryBuildJunction(controls, faces.Count, center, duplicate, density, out _)),
                Flag(!FormPipeCage3d.TryBuildJunction(controls, faces.Count, center, invalid, density, out _)),
            ], native["junction-refusals"], "invalid collar geometry");
        }
    }

    [Test]
    public async Task Should_refuse_native_sweep_degeneracies_and_budgets()
    {
        var native = await ReadNative();
        var longPath = Enumerable.Range(0, 321).Select(i => new Point3d(0, 0, i)).ToArray();
        await SplineSpaceTests.Match([
            Flag(!FormPipeCage3d.TrySweep([default, default], 1, 1, out _)),
            Flag(!FormPipeCage3d.TrySweep([default, new(1, 0, 0), default], 1, 1, out _)),
            Flag(!FormPipeCage3d.TrySweep(Bent, 1, 1, out _, closed: true)),
            Flag(!FormPipeCage3d.TrySweep([default, new(1, 0, 0), default], 1, 1, out _, closed: true)),
            Flag(!FormPipeCage3d.TrySweep(Straight, .04, 1, out _)),
            Flag(!FormPipeCage3d.TrySweep(Straight, 1, 13, out _)),
            Flag(!FormPipeCage3d.TrySweep(longPath, 1, 12, out _)),
        ], native["sweep-refusals"], "invalid sweep inputs");
    }

    private static Coordinate3 Record(Point3d point) => new(point.X, point.Y, point.Z);
    private static double[] Values(Point3d point) => [point.X, point.Y, point.Z];
    private static double[] Values(Coordinate3 point) => [point.X, point.Y, point.Z];
    private static double[] FaceValues(ReadOnlySpan<CageQuad> faces) =>
        faces.ToArray().SelectMany(face => new double[] { face.A, face.B, face.C, face.D }).ToArray();
    private static double Flag(bool condition) => condition ? 1 : 0;

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("form_pipe_cages", "TEDTOOLKIT_FORM_PIPE_CAGES_REFERENCE");
}
