namespace TedToolkit.Geometry.Tests.PreparedBrepRayQueriesTests;

internal sealed class FindFirstFaceHitTests
{
    private static readonly BrepFaceId Face = new(0);
    private static readonly Vector3d Down = new(0, 0, -1);

    /// <summary>Matches the native reused query on both sides of a face when all UV trims start missing.</summary>
    [Test]
    public async Task Should_recover_and_reuse_trims_and_keep_holes_excluded()
    {
        var reference = await SolidCoreReference.ReadObservations("prepared_face_queries",
            "TEDTOOLKIT_PREPARED_FACE_QUERIES_REFERENCE");
        var authored = BrepFaceLoopValidationTests.MakeFace(0);
        var missing = WithoutParameterCurves(authored, open: false);
        var query = missing.PrepareRayQueries();
        var cases = new (string Key, Point3d Origin, Vector3d Direction)[]
        {
            ("ray-land", new(4, 3, 2), Down),
            ("ray-hole", new(2, 3, 2), Down),
            ("ray-rim", new(1, 3, 2), Down),
            ("ray-outside", new(11, 4, 2), Down),
            ("ray-return", new(4, 3, -3), new(0, 0, 1)),
        };
        foreach (var (key, origin, direction) in cases)
        {
            var expected = reference[key];
            var hit = query.FindFirstFaceHit(origin, direction);
            await Assert.That(hit).IsEqualTo(missing.FindFirstFaceHit(origin, direction)).Because(key);
            await Assert.That(hit.HasValue).IsEqualTo(expected.Length != 0).Because(key);
            if (hit is not { } witness)
                continue;
            await Assert.That(witness.Face.Index).IsEqualTo((int)expected[0]).Because(key);
            await Assert.That(witness.Distance).IsEqualTo(expected[1]).Within(1e-8).Because(key);
            await Assert.That(witness.Point.OffsetFrom(new(expected[2], expected[3], expected[4])).Length).IsLessThan(1e-8);
            await Assert.That(witness.SurfaceParameters.OffsetFrom(new(expected[5], expected[6])).Length).IsLessThan(1e-8);
        }

        await Assert.That(ReferenceEquals(query.ReadRegion(Face), query.ReadRegion(Face))).IsTrue();
        await Assert.That(ReferenceEquals(query.ReadRegion(Face), missing.PrepareRayQueries().ReadRegion(Face))).IsFalse();
        await Assert.That(missing.GetLoop(new(0)).Edges[0].ParameterCurve).IsNull();
    }

    /// <summary>Keeps the ray and point witnesses on the same trimmed face across all snapshot entry points.</summary>
    [Test]
    public async Task Should_reuse_recovery_for_ray_fire_and_point_classification()
    {
        var authored = BrepFaceLoopValidationTests.MakeFace(0);
        var missing = WithoutParameterCurves(authored, open: false);
        foreach (var point in new Point3d[] { new(4, 3, 0), new(2, 3, 0), new(1, 3, 0) })
        {
            var origin = point.Along(new(0, 0, 1), 2);
            await Assert.That(missing.RayFire(origin, Down).Hit?.Kind).IsEqualTo(authored.RayFire(origin, Down).Hit?.Kind);
            await Assert.That(missing.RayIntersection(origin, Down).Select(witness => witness.Face))
                .IsEquivalentTo(authored.RayIntersection(origin, Down).Select(witness => witness.Face));
            await Assert.That(missing.ClassifyPoint(point).Location).IsEqualTo(authored.ClassifyPoint(point).Location);
        }
    }

    /// <summary>Checks closure on demand and refuses the hit when there is no closed boundary to recover.</summary>
    [Test]
    public async Task Should_skip_unvisited_trims_and_refuse_an_open_loop_when_it_is_hit()
    {
        var open = WithoutParameterCurves(BrepFaceLoopValidationTests.MakeFace(0), open: true);
        var query = open.PrepareRayQueries();
        await Assert.That(query.FindFirstFaceHit(new(14, 3, 2), Down)).IsNull();
        await Assert.That(() => query.FindFirstFaceHit(new(4, 3, 2), Down)).Throws<ArithmeticException>();
        await Assert.That(() => query.FindFirstFaceHit(new(4, 3, -2), new(0, 0, 1))).Throws<ArithmeticException>();
        await Assert.That(query.FindFirstFaceHit(new(14, 3, 2), Down)).IsNull();
    }

    [Test]
    public async Task Should_share_recovered_trims_between_first_and_all_hit_queries()
    {
        var body = WithoutParameterCurves(BrepFaceLoopValidationTests.MakeFace(0), open: false);
        var prepared = body.PrepareRayQueries();
        var first = prepared.FindFirstFaceHit(new(1, 3, 2), Down);
        var region = prepared.ReadRegion(Face);
        var all = prepared.FindFaceHits(new(1, 3, 2), Down);
        var reverse = prepared.FindFaceHits(new(1, 3, -2), new(0, 0, 1));
        await Assert.That(first.HasValue).IsTrue();
        await Assert.That(all.Length).IsEqualTo(1);
        await Assert.That(reverse.Length).IsEqualTo(1);
        await Assert.That(all[0].Face).IsEqualTo(first!.Value.Face);
        await Assert.That(reverse[0].Face).IsEqualTo(all[0].Face);
        await Assert.That(all[0].Point.OffsetFrom(first.Value.Point).Length).IsLessThan(1e-9);
        await Assert.That(prepared.FindFaceHits(new(2, 3, 2), Down).Length).IsEqualTo(0);
        await Assert.That(ReferenceEquals(region, prepared.ReadRegion(Face))).IsTrue();
        await Assert.That(body.GetLoop(new(0)).Edges[0].ParameterCurve).IsNull();
    }

    private static Brep WithoutParameterCurves(Brep body, bool open)
    {
        var loops = new BrepLoop[body.Loops.Length];
        for (var i = 0; i < loops.Length; i++)
        {
            var uses = body.Loops[i].Edges.ToArray();
            for (var j = 0; j < uses.Length; j++)
                uses[j] = uses[j] with { ParameterCurve = null! };
            loops[i] = new(open && i == 0 ? uses[..^1] : uses);
        }
        return new(body.Vertices.ToArray(), body.Edges.ToArray(), loops, body.Faces.ToArray(),
            body.Shells.ToArray(), body.Regions.ToArray(), body.Tolerance);
    }
}
