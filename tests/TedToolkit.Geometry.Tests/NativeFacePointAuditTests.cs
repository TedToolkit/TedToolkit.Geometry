using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using Site = TedToolkit.Geometry.BrepFacePointLocation;

namespace TedToolkit.Geometry.Tests;

// #32291 crates/goldens/src/units/surface_trim_srf_cache/native_face.rs
// point_tests_on_faces_with_loops_are_the_face_classification
// fixtures/surface.trim_srf_cache/native_faces.json. The pinned test skips
// native_face_holed_plane_modified_skips_only_point_test before counting witnesses.
// Thirteen rows: 51 chart sites and 40 first-trim sites, each queried twice.
internal sealed class NativeFacePointAuditTests
{
    private static readonly BrepFaceId Face = new(0);

    [Test]
    [Arguments("native_face_holed_plane_live_build_and_trim_boundaries", true, false, 0, true, 5)]
    [Arguments("native_face_holed_plane_face_default_tolerance", true, false, 0, false, 3)]
    [Arguments("native_face_holed_plane_editing_keeps_standalone_flags", true, true, 0, true, 3)]
    [Arguments("native_face_holed_plane_unbuilt_classification", false, false, 0, true, 3)]
    [Arguments("native_face_bspline_real_nonplanar_subdivision", true, false, 0, true, 4)]
    [Arguments("native_face_bspline_editing_does_not_implant_trims", true, true, 0, true, 2)]
    [Arguments("native_face_bspline_get_tree_editing_rebuilds_standalone", true, true, 1, true, 4)]
    [Arguments("native_face_bspline_get_tree_after_editing_implants_trims", true, true, 2, true, 4)]
    [Arguments("native_face_bspline_get_tree_trimmed_no_rebuild", true, false, 1, true, 4)]
    [Arguments("native_face_bspline_get_tree_builds_unbuilt", false, false, 1, true, 4)]
    [Arguments("native_face_holed_plane_get_tree_editing_rebuilds_standalone", true, true, 1, true, 5)]
    [Arguments("native_face_holed_plane_get_tree_after_editing_implants_trims", true, true, 2, true, 5)]
    [Arguments("native_face_holed_plane_get_tree_unbuilt_editing", false, true, 1, true, 5)]
    public async Task Should_keep_the_face_point_decision_and_owner_across_both_query_paths(
        string name, bool build, bool editing, int getTree, bool testTolerance, int samples)
    {
        var plane = name.StartsWith("native_face_holed_plane_", StringComparison.Ordinal);
        var body = plane ? HoleFace() : MouseFace();
        var face = body.GetFace(Face);
        var retained = body.PrepareFaceQueries(Face);
        await Assert.That(face.Loops.Length).IsEqualTo(plane ? 2 : 1);
        await Assert.That(retained.Face).IsEqualTo(Face);
        await Assert.That(retained.ZoneTolerance).IsEqualTo(plane ? PlaneZone : MouseZone);

        // The public chart snapshots are immutable. Exercise a standalone
        // subdivision while editing and the trimmed tree for a bound face.
        // The audit checks the point decisions, not the native tree flags.
        if (build)
            BuildTree(editing);
        if (getTree == 2 || getTree == 1 && (!build || editing))
            BuildTree(getTree == 1 && editing);

        var probes = Stations(plane, samples);
        var outside = 0;
        foreach (var station in probes)
        {
            var tolerance = testTolerance ? 1e-5 : retained.ZoneTolerance;
            var uv = station.Uv;
            if (station.Loop is { } loop)
            {
                // The natural pcurve minimum need not be the start of
                // traversal. Reversal belongs to the use, not the clock.
                var source = body.GetLoop(face.Loops[loop]).Edges[0].ParameterCurve;
                var t = station.Expected == Site.Vertex ? source.DomainStart :
                    (source.DomainStart + source.DomainEnd) * .5;
                var p = source.Evaluate(t);
                await Assert.That(p.X).IsEqualTo(uv.X).Within(1e-11);
                await Assert.That(p.Y).IsEqualTo(uv.Y).Within(1e-11);
                uv = new(p.X, p.Y);
            }

            // Native probe fields 5..8 and 13..16 retain the same point
            // and entity. Check both against independent chart witnesses.
            await Check(station, body.ClassifyFaceUv(Face, uv, tolerance));
            await Check(station, retained.ClassifyUv(uv, tolerance));
            if (station.Expected == Site.Outside)
                outside++;
        }

        await Assert.That(probes.Length).IsEqualTo(samples + (plane ? 4 : 2));
        // All seven editing cases in MOVED contain an independently
        // rejected site. The unchanged cases also exercise a rejection.
        await Assert.That(outside).IsGreaterThan(0);

        void BuildTree(bool standalone)
        {
            if (standalone)
                _ = face.Surface.CreateSubdivisionTree();
            else
                _ = retained.CreateSubdivisionTree();
        }
    }

    private readonly record struct Probe(Point2d Uv, Site Expected, int? Loop = null, int? LocalId = null);

    private static async Task Check(Probe station, BrepFaceUvClassification actual)
    {
        await Assert.That(actual.Location).IsEqualTo(station.Expected);
        await Assert.That(actual.Edge?.Index).IsEqualTo(station.Expected == Site.Edge ? station.LocalId : null);
        await Assert.That(actual.Vertex?.Index).IsEqualTo(station.Expected == Site.Vertex ? station.LocalId : null);
    }

    // The trim witnesses are the first pcurve on each loop at its natural
    // midpoint and minimum. These fixed UV coordinates use the authored knots,
    // independently of the runtime chart evaluation.
    private static Probe[] Stations(bool plane, int samples)
    {
        if (plane)
        {
            // The hole is centered at (.941465752206855, -.25), radius √2.
            // The outer left cubic is left of u=-2.47 at v=0 and to the
            // right of u=-3.95 at v=-3.4. The lower sample clears the hole.
            Probe[] common = [At(.5, .5, Site.Outside), At(.25, .5, Site.Interior)];
            Probe[] rest = samples == 5
                ? [At(.5, .25, Site.Interior), At(.1, .1, Site.Outside), At(-.25, .5, Site.Outside)]
                : [At(.1, .1, Site.Outside)];
            return
            [
                .. common, .. rest,
                new(new(3.0765774114718867, 3.167981219998539), Site.Edge, 0, 0),
                // The loop walks edge 0 backwards from vertex 0. At the natural minimum,
                // (u, v) lifts to (7.5, 2.5, 0), the carrier's first pole and vertex 5.
                new(new(-.058534247793145, 3.25), Site.Vertex, 0, 5),
                new(new(.941465752206855, -1.6642135623730958), Site.Edge, 1, 6),
                new(new(.941465752206855, 1.1642135623730931), Site.Vertex, 1, 6),
            ];
        }

        // At half height the strip spans approximately .802..5.253 in U.
        // Its upper trim has V >= 1.486, strictly above both accepted sites.
        Probe[] middle = samples == 4 ? [At(.25, .5, Site.Interior)] : [];
        Probe[] far = samples == 4 ? [At(1.25, .5, Site.Outside)] : [];
        return
        [
            At(.5, .5, Site.Interior), .. middle, At(-.25, .5, Site.Outside), .. far,
            new(new(3.075229988845715, 2.0744829229719857), Site.Edge, 0, 0),
            new(new(5.252869264884515, 1.486165223792908), Site.Vertex, 0, 1),
        ];

        Probe At(double u, double v, Site location) => new(plane
            ? new(PlaneMinU + u * (PlaneMaxU - PlaneMinU), -4.25 + 8.5 * v)
            : new(u * MouseMaxU, v * MouseMaxV), location);
    }

    private const double PlaneMinU = -4.9414657522068568;
    private const double PlaneMaxU = 4.9414657522068559;
    private const double PlaneZone = .0001;
    private const double MouseMaxU = 6.044749683231338;
    private const double MouseMaxV = 2.566025062287801;
    private const double MouseZone = .000165560407190;

    // Only the two selected charts are needed, with each carrier retained
    // separately from its pcurve. Mesh and display data do not participate.
    // Local IDs follow trim order, with the original edge number at each row.
    private sealed record Use(UvCurveRecord Chart, SplineCurveRecord Rail, int Start, int End, bool Backwards,
        double Low, double High, double Tolerance);

    private static Brep MakeSheet(FaceRecord face, ImmutableArray<VertexRecord> vertices, Use[] uses)
    {
        var edges = new EdgeRecord[uses.Length];
        var trims = new TrimRecord[uses.Length];
        for (var i = 0; i < uses.Length; i++)
        {
            var use = uses[i];
            edges[i] = new(use.Rail, use.Low, use.High, use.Start, use.End, use.Backwards, null)
                { Tolerance = use.Tolerance };
            trims[i] = new(i, null, use.Backwards, use.Chart);
        }

        LoopRecord[] loops = face.Loops.Length == 1
            ? [new([.. trims])]
            : [new([.. trims[..6]]), new([trims[6]])];
        var record = new BrepRecord(BrepRecord.CurrentVersion, vertices, [.. edges], [.. loops], [face],
            [new([new(0, false)], [])], [new(true, false, [new(0, false)])]) { Tolerance = face.Tolerance };
        return BrepConverter.ToKernel(record, validateTopology: true);
    }

    private static SplineCurveRecord Weighted(int degree, HomogeneousCoordinate3[] poles, ImmutableArray<double> knots)
    {
        var cartesian = new Coordinate3[poles.Length];
        var weights = new double[poles.Length];
        for (var i = 0; i < poles.Length; i++)
        {
            var p = poles[i].Numerator;
            var w = poles[i].Weight;
            cartesian[i] = new(p.X / w, p.Y / w, p.Z / w);
            weights[i] = w;
        }
        return new(degree, [.. cartesian], knots, [.. weights]);
    }

    // Fillet/ext_w_hole, face 0, loops 0 and 1, authored uses 0..6.
    private static Brep HoleFace()
    {
        // The old bilinear plane has X = 4.25 + v and Y = 2.558534247793144 + u.
        var face = FaceRecord.FromPlane(new PlaneSurfaceRecord(new(4.25, 2.558534247793144, 0),
            new(0, 1, 0), new(1, 0, 0)), new(PlaneMinU, -4.25, PlaneMaxU, 4.25), [0, 1])
            with { Tolerance = PlaneZone };

        // Trim 0 uses UV 0 on source edge 16.
        var uv0 = new HomogeneousSplineCurve2dRecord(3,
            [new(new(-0.058534247793145, 3.25), 1), new(new(0.774799085540189, 3.25), 1),
             new(new(1.608132418873522, 3.25), 1), new(new(2.441465752206856, 3.25), 1),
             new(new(3.1432512123266525, 2.6153980259041867), 0.8047378541243649),
             new(new(3.976584545659986, 1.7820646925708534), 0.8047378541243649),
             new(new(4.941465752206855, 0.7500000000000009), 1)],
            [0, 0, 0, 0, 2.5, 2.5, 2.5, 6.326834323650898, 6.326834323650898, 6.326834323650898, 6.326834323650898]);
        var rail0 = Weighted(3,
            [new(new(7.5, 2.5, 0), 1), new(new(7.5, 3.333333333333334, 0), 1), new(new(7.5, 4.166666666666667, 0), 1),
             new(new(7.5, 5.000000000000001, 0), 1), new(new(6.035533905932738, 5.202200572599405, 0), 0.8047378541243649),
             new(new(5.202200572599405, 6.035533905932738, 0), 0.8047378541243649), new(new(5.000000000000001, 7.5, 0), 1)],
            uv0.Knots);

        // Trim 1 uses UV 1 on source edge 14.
        var uv1 = new SplineCurve2dRecord(3,
            [new(-1.558534247793145, 4.25), new(-1.058534247793145, 3.916666666666666),
             new(-0.558534247793145, 3.583333333333333), new(-0.058534247793145, 3.25)],
            [0, 0, 0, 0, 1.802775637731995, 1.802775637731995, 1.802775637731995, 1.802775637731995]);
        var rail1 = new SplineCurveRecord(3,
            [new(8.5, 1, 0), new(8.166666666666666, 1.5, 0), new(7.833333333333333, 2, 0), new(7.5, 2.5, 0)],
            uv1.Knots, []);

        // Trim 2 uses UV 2 on source edge 12.
        var uv2 = new SplineCurve2dRecord(3,
            [new(-2.558534247793145, -4.25), new(-1.9853837188906112, -3.55930902222897),
             new(-0.5226996256432761, -1.4580374755629202), new(-4.941465752206857, 0.4802284607571137),
             new(-2.5985558229931303, 3.3991705936710366), new(-1.558534247793145, 4.25)],
            [0, 0, 0, 0, 1.640909017455646, 3.430199971637336, 5.437967108072555, 5.437967108072555, 5.437967108072555,
             5.437967108072555]);
        var rail2 = new SplineCurveRecord(3,
            [new(0, 0, 0), new(0.69069097777103, 0.5731505289025339, 0), new(2.79196252443708, 2.035834622149869, 0),
             new(4.730228460757114, -2.382931504413712, 0), new(7.649170593671037, -0.0400215751999855, 0),
             new(8.5, 1, 0)],
            uv2.Knots, []);

        // Trim 3 uses UV 3 on source edge 10.
        var uv3 = new SplineCurve2dRecord(3,
            [new(2.441465752206855, -4.25), new(0.774799085540189, -4.25), new(-0.891867581126478, -4.25),
             new(-2.558534247793145, -4.25)],
            [0, 0, 0, 0, 5, 5, 5, 5]);
        var rail3 = new SplineCurveRecord(3,
            [new(0, 5, 0), new(0, 3.333333333333334, 0), new(0, 1.666666666666667, 0), new(0, 0, 0)],
            uv3.Knots, []);

        // Trim 4 uses UV 4 on source edge 8.
        var uv4 = new SplineCurve2dRecord(3,
            [new(4.941465752206855, -1.75), new(4.108132418873522, -2.583333333333333),
             new(3.274799085540188, -3.4166666666666665), new(2.441465752206855, -4.25)],
            [0, 0, 0, 0, 3.535533905932738, 3.535533905932738, 3.535533905932738, 3.535533905932738]);
        var rail4 = new SplineCurveRecord(3,
            [new(2.5, 7.5, 0), new(1.666666666666667, 6.666666666666667, 0),
             new(0.8333333333333334, 5.833333333333333, 0), new(0, 5, 0)],
            uv4.Knots, []);

        // Trim 5 uses UV 5 on source edge 6.
        var uv5 = new SplineCurve2dRecord(3,
            [new(4.941465752206855, 0.7500000000000009), new(4.941465752206855, -0.083333333333333),
             new(4.941465752206855, -0.9166666666666661), new(4.941465752206855, -1.75)],
            [0, 0, 0, 0, 2.5, 2.5, 2.5, 2.5]);
        var rail5 = new SplineCurveRecord(3,
            [new(5.000000000000001, 7.5, 0), new(4.166666666666667, 7.5, 0), new(3.333333333333334, 7.5, 0),
             new(2.5, 7.5, 0)],
            uv5.Knots, []);

        // Trim 6 uses UV 6 on source edge 19.
        var uv6 = new HomogeneousSplineCurve2dRecord(2,
            [new(new(0.941465752206855, 1.1642135623730931), 1),
             new(new(-0.1090411441107354, 0.8834274236953551), 0.7588190451025206),
             new(new(-0.448300950641225, -0.0605152212180755), 0.9482877360840269),
             new(new(-0.4727478101662399, -0.2500000000000009), 1),
             new(new(-0.4483009506412249, -0.41362864682394), 0.9482877360840267),
             new(new(-0.1090411441107347, -1.2628369462466162), 0.7588190451025207),
             new(new(0.941465752206855, -1.6642135623730958), 1),
             new(new(1.5378454302833993, -1.262836946246617), 0.7588190451025207),
             new(new(2.2338618041629927, -0.4136286468239409), 0.9482877360840267),
             new(new(2.35567931457995, -0.2500000000000009), 1),
             new(new(2.233861804162993, -0.0605152212180755), 0.9482877360840269),
             new(new(1.5378454302833995, 0.8834274236953549), 0.7588190451025205),
             new(new(0.941465752206855, 1.1642135623730931), 1)],
            [0, 0, 0, 1.782577182890472, 2.164784400584788, 2.164784400584788, 2.546991618279105, 4.329568801169575,
             4.329568801169575, 6.112145984060046, 6.494353201754363, 6.494353201754363, 6.876560419448679,
             8.65913760233915, 8.65913760233915, 8.65913760233915]);
        var rail6 = Weighted(2,
            [new(new(5.414213562373093, 3.5, 0), 1), new(new(4.1084083653810675, 1.8324233706617548, 0), 0.7588190451025206),
             new(new(3.969707657139039, 1.9779256988919853, 0), 0.9482877360840269),
             new(new(3.999999999999999, 2.085786437626905, 0), 1),
             new(new(3.6165942315331736, 1.9779256988919849, 0), 0.9482877360840267),
             new(new(1.962143995439097, 1.8324233706617556, 0), 0.7588190451025207), new(new(2.585786437626904, 3.5, 0), 1),
             new(new(1.9621439954390962, 3.4793099450558898, 0), 0.7588190451025207),
             new(new(3.6165942315331727, 4.660088453696202, 0), 0.9482877360840267),
             new(new(3.999999999999999, 4.914213562373095, 0), 1),
             new(new(3.969707657139039, 4.660088453696203, 0), 0.9482877360840269),
             new(new(4.1084083653810675, 3.4793099450558893, 0), 0.7588190451025205), new(new(5.414213562373093, 3.5, 0), 1)],
            uv6.Knots);

        return MakeSheet(face,
            [
                new(new(5.000000000000001, 7.5, 0), null) { Tolerance = PlaneZone },
                new(new(2.5, 7.5, 0), null) { Tolerance = PlaneZone },
                new(new(0, 5, 0), null) { Tolerance = PlaneZone },
                new(new(0, 0, 0), null) { Tolerance = PlaneZone },
                new(new(8.5, 1, 0), null) { Tolerance = PlaneZone },
                new(new(7.5, 2.5, 0), null) { Tolerance = PlaneZone },
                new(new(5.414213562373093, 3.5, 0), null) { Tolerance = PlaneZone },
            ],
            [
                new(uv0, rail0, 5, 0, true, 0, 6.326834323650898, PlaneZone),
                new(uv1, rail1, 4, 5, true, 0, 1.802775637731995, PlaneZone),
                new(uv2, rail2, 3, 4, true, 0, 5.437967108072555, PlaneZone),
                new(uv3, rail3, 2, 3, true, 0, 5, PlaneZone),
                new(uv4, rail4, 1, 2, true, 0, 3.535533905932738, PlaneZone),
                new(uv5, rail5, 0, 1, true, 0, 2.5, PlaneZone),
                new(uv6, rail6, 6, 6, true, 0, 8.65913760233915, PlaneZone),
            ]);
    }

    // Mouse, first faceuse: face/surface 1, loop 1, authored uses 2..5.
    private static Brep MouseFace()
    {
        var support = new SplineSurfaceRecord(2, 1,
            [new(3, 4.8, 0), new(3, 4.8, MouseMaxV), new(0, 5.25, 0), new(0, 5.25, MouseMaxV),
                new(-3, 4.8, 0), new(-3, 4.8, MouseMaxV)],
            [0, 0, 0, MouseMaxU, MouseMaxU, MouseMaxU], [0, 0, MouseMaxV, MouseMaxV], []);
        var face = new FaceRecord(support, [0], false, null) { Tolerance = MouseZone };

        // Trim 0 uses UV 2 on source edge 1.
        var uv0 = new SplineCurve2dRecord(3,
            [new(5.252869264884515, 1.486165223792908), new(5.251931028423719, 1.48668299744805),
             new(5.250982782985037, 1.487184419284678), new(5.250033353419815, 1.48768621219085),
             new(5.193760242273077, 1.517427700149497), new(5.140969702108485, 1.544440906084543),
             new(5.083850626573396, 1.572628379925111), new(5.026715962258304, 1.600823546613023),
             new(4.973190522880302, 1.626281460668623), new(4.915183782568761, 1.652747422431776),
             new(4.857166899959347, 1.679218011685911), new(4.802858486225412, 1.702965408443613),
             new(4.743952388981473, 1.727512583126555), new(4.68504433899089, 1.752060571552305),
             new(4.629901604819695, 1.773927868652247), new(4.570101470199762, 1.796343018826056),
             new(4.510310965359983, 1.818754559426582), new(4.454281578159184, 1.838561220259966),
             new(4.393616681039653, 1.858623478060502), new(4.332976836710029, 1.878677450748006),
             new(4.276011565308628, 1.896238858439381), new(4.214542026914358, 1.913734281686669),
             new(4.153116733859812, 1.931217111851831), new(4.095175811189844, 1.946356385396223),
             new(4.032997429090255, 1.96109982038428), new(3.970885284339979, 1.975827549494821),
             new(3.911946920345934, 1.988393602743125), new(3.849191080022683, 2.000257132119166),
             new(3.786524141197116, 2.012103855321886), new(3.726593764591841, 2.021995876550487),
             new(3.663419650715443, 2.030940038805296), new(3.568553808685893, 2.044371101490424),
             new(3.478328099164711, 2.053976172138681), new(3.382742081766968, 2.061142300212499),
             new(3.239819734079592, 2.071857254930998), new(3.101359096780772, 2.075672307347526),
             new(2.95800926904187, 2.074986164704749), new(2.816069708230077, 2.074306772291754),
             new(2.670536724041281, 2.068395206190559), new(2.529226714329544, 2.055566773855579),
             new(2.435443318393875, 2.047052911664502), new(2.33696932145749, 2.034792577429021),
             new(2.244049575169554, 2.019830925115094), new(2.182075906060611, 2.00985211515415),
             new(2.117270825871527, 1.997830884827619), new(2.055871916141423, 1.984925823347745),
             new(1.994556356692644, 1.972038280753949), new(1.929982904013976, 1.956854553590048),
             new(1.869373785424445, 1.941118538418198), new(1.808826571648059, 1.925398595664187),
             new(1.744728408316952, 1.907168800028411), new(1.684988035898659, 1.88875483811522),
             new(1.625288708831836, 1.87035352773914), new(1.561870175313915, 1.849276863114512),
             new(1.503043681197332, 1.828381422354699), new(1.444240027232977, 1.807494094521807),
             new(1.381654268565385, 1.783815488161686), new(1.323757997824409, 1.76065280055857),
             new(1.265869972874864, 1.737493411867257), new(1.20421874741316, 1.711472642355505),
             new(1.147247391866, 1.686256361996421), new(1.090273374597153, 1.661038903523886),
             new(1.029614095385543, 1.632929071614258), new(0.9735477233715, 1.605860948524713),
             new(0.917471034474736, 1.578787844576921), new(0.857826676213319, 1.548822761666606),
             new(0.80263656768429, 1.520086774724653), new(0.802385221938687, 1.519955905837889),
             new(0.802133805135315, 1.519824977507867), new(0.801873359584509, 1.519711141793538)],
            [0.952300085795971, 0.952300085795971, 0.952300085795971, 0.952300085795971, 0.955518305849438,
             0.955518305849438, 0.955518305849438, 1.146263634831043, 1.146263634831043, 1.146263634831043,
             1.337061021499894, 1.337061021499894, 1.337061021499894, 1.527891768497537, 1.527891768497537,
             1.527891768497537, 1.718728841565285, 1.718728841565285, 1.718728841565285, 1.909535183614271,
             1.909535183614271, 1.909535183614271, 2.100262728345085, 2.100262728345085, 2.100262728345085,
             2.290852988735856, 2.290852988735856, 2.290852988735856, 2.481240217249196, 2.481240217249196,
             2.481240217249196, 2.671357738438602, 2.671357738438602, 2.671357738438602, 2.956849020001984,
             2.956849020001984, 2.956849020001984, 3.38372195933087, 3.38372195933087, 3.38372195933087,
             3.806395348524892, 3.806395348524892, 3.806395348524892, 4.086911540485505, 4.086911540485505,
             4.086911540485505, 4.274004363644934, 4.274004363644934, 4.274004363644934, 4.460843204453328,
             4.460843204453328, 4.460843204453328, 4.647491212202314, 4.647491212202314, 4.647491212202314,
             4.834010981161195, 4.834010981161195, 4.834010981161195, 5.020458331391392, 5.020458331391392,
             5.020458331391392, 5.20687912713124, 5.20687912713124, 5.20687912713124, 5.393308632515966,
             5.393308632515966, 5.393308632515966, 5.579772443158441, 5.579772443158441, 5.579772443158441,
             5.580621633108653, 5.580621633108653, 5.580621633108653, 5.580621633108653]);
        var rail0 = new SplineCurveRecord(3,
            [new(-2.213990722149702, 4.902456143864094, 1.48618192743076),
             new(-2.21305063496447, 4.902560200069059, 1.48668299744805),
             new(-2.212109408816339, 4.902664321288642, 1.487184419284678),
             new(-2.211167007941223, 4.902768511574807, 1.48768621219085),
             new(-2.15531049037242, 4.908943916016138, 1.517427700149497),
             new(-2.102910762081663, 4.914524519699892, 1.544440906084543),
             new(-2.046214542855041, 4.920325151115213, 1.572628379925111),
             new(-1.98950285025319, 4.926127365622804, 1.600823546613024),
             new(-1.936373663256595, 4.931344304579203, 1.626281460668623),
             new(-1.878796350694795, 4.936753106815399, 1.652747422431776),
             new(-1.821208970919227, 4.942162854763819, 1.679218011685911),
             new(-1.767302605977839, 4.947001506028705, 1.702965408443614),
             new(-1.708832594482724, 4.951997279100836, 1.727512583126555),
             new(-1.650360644697277, 4.956993217783652, 1.752060571552305),
             new(-1.595626135848219, 4.961437513478109, 1.773927868652246),
             new(-1.536268705595161, 4.965996961605225, 1.796343018826056),
             new(-1.476920833832355, 4.970555675511869, 1.818754559426582),
             new(-1.421306235904937, 4.974587863131161, 1.838561220259966),
             new(-1.36109044504648, 4.978685820010079, 1.858623478060502),
             new(-1.300899521510462, 4.982782084555248, 1.878677450748005),
             new(-1.244355967795316, 4.986382524790271, 1.896238858439381),
             new(-1.183341492474899, 4.989992572804683, 1.913734281686669),
             new(-1.122370934943018, 4.993600022332023, 1.931217111851831),
             new(-1.064858952770422, 4.996747113276078, 1.946356385396224),
             new(-1.003140881361697, 4.999842709303522, 1.96109982038428),
             new(-0.941488556942791, 5.0029350076563, 1.975827549494821),
             new(-0.882986517570463, 5.005605375254931, 1.988393602743126),
             new(-0.820695262899645, 5.008161482136352, 2.000257132119166),
             new(-0.758492251582822, 5.010713967972643, 2.012103855321886),
             new(-0.699005543534487, 5.012883083667167, 2.021995876550488),
             new(-0.636299111817407, 5.014878086007508, 2.030940038805297),
             new(-0.542135567914787, 5.017873894975049, 2.044371101490425),
             new(-0.452577805311506, 5.020104380965107, 2.053976172138682),
             new(-0.357699417546758, 5.021801278167168, 2.0611423002125),
             new(-0.215835133488291, 5.024338516756088, 2.071857254930999),
             new(-0.07839952948015, 5.025352488982746, 2.075672307347526),
             new(0.06388906996664, 5.02489795466847, 2.074986164704749),
             new(0.204777842786013, 5.024447892035261, 2.074306772291754),
             new(0.349233436630552, 5.022442749085625, 2.068395206190559),
             new(0.489497318958461, 5.019009809368313, 2.055566773855579),
             new(0.582586430187499, 5.016731465849771, 2.047052911664502),
             new(0.680331417586624, 5.013641396934125, 2.034792577429021),
             new(0.77256327282361, 5.010078649737102, 2.019830925115094),
             new(0.83407814674555, 5.007702443120878, 2.00985211515415),
             new(0.898403470623419, 5.004914635503713, 1.997830884827619),
             new(0.959347840148361, 5.001991293040065, 1.984925823347745),
             new(1.020209476439643, 4.999071919073868, 1.972038280753949),
             new(1.084304887560935, 4.995697554689475, 1.956854553590049),
             new(1.144465312821553, 4.992254978693707, 1.941118538418198),
             new(1.204564291554469, 4.988815918868915, 1.925398595664187),
             new(1.268187931926794, 4.984880390880528, 1.907168800028411),
             new(1.327486042401759, 4.980944520180712, 1.88875483811522),
             new(1.386743411386716, 4.977011353668863, 1.87035352773914),
             new(1.449692453290485, 4.972545032487053, 1.849276863114513),
             new(1.508083450965482, 4.968142107623102, 1.828381422354699),
             new(1.566451777575413, 4.963740892252052, 1.807494094521808),
             new(1.628574209716362, 4.958776214387127, 1.783815488161687),
             new(1.686041870521161, 4.953931570271237, 1.760652800558571),
             new(1.743501346578672, 4.949087616146679, 1.737493411867258),
             new(1.8046961639251, 4.943656740309052, 1.711472642355505),
             new(1.861245756744669, 4.938394105824999, 1.686256361996422),
             new(1.917797991581025, 4.933131225468819, 1.661038903523886),
             new(1.978008206121307, 4.927264515117588, 1.632929071614258),
             new(2.03365951506094, 4.921605724420054, 1.605860948524713),
             new(2.089321064506727, 4.915945892437382, 1.578787844576921),
             new(2.148523871623993, 4.9096711547341, 1.548822761666606),
             new(2.20330540411537, 4.903636132404901, 1.520086774724653),
             new(2.203554889131731, 4.903608647820661, 1.519955905837889),
             new(2.203804444631897, 4.903581150363108, 1.519824977507867),
             new(2.204054069893637, 4.903553640115827, 1.519693990134695)],
            uv0.Knots, []);

        // Trim 1 uses UV 3 on source edge 3.
        var uv1 = new SplineCurve2dRecord(1,
            [new(0.801871609846126, 0), new(0.801873359584509, 1.519711141793538)],
            [0, 0, 0.592243296501011, 0.592243296501011]);
        var rail1 = new SplineCurveRecord(1,
            [new(2.204064698919869, 4.903552470074381, 0), new(2.204064698919869, 4.903552470074381, 2.566025062287801)],
            [0, 0, 1, 1], []);

        // Trim 2 uses UV 4 on source edge 4.
        var uv2 = new SplineCurve2dRecord(1,
            [new(0.801871609846126, 0), new(5.252856497109955, 0)],
            [0.801871609846127, 0.801871609846127, 5.252856497109956, 5.252856497109956]);
        var rail2 = new SplineCurveRecord(2,
            [new(3, 4.8, 0), new(0, 5.25, 0), new(-3, 4.8, 0)],
            [0, 0, 0, 6.044749683231338, 6.044749683231338, 6.044749683231338], []);

        // Trim 3 uses UV 5 on source edge 5.
        var uv3 = new SplineCurve2dRecord(1,
            [new(5.252856497109955, 0), new(5.252869264884515, 1.486165223792908)],
            [0, 0, 0.579170190359669, 0.579170190359669]);
        var rail3 = new SplineCurveRecord(1,
            [new(-2.213969251711287, 4.902458503811924, 0),
             new(-2.213969251711287, 4.902458503811924, 2.566025062287801)],
            [0, 0, 1, 1], []);

        return MakeSheet(face,
            [
                new(new(2.204062939604457, 4.903552457034769, 1.519711141793538), null) { Tolerance = 0.003952628812154 },
                new(new(-2.213982067873708, 4.902458391862159, 1.486165223792908), null) { Tolerance = 0.003952628812154 },
                new(new(2.204064698919869, 4.903552470074381, 0), null) { Tolerance = MouseZone },
                new(new(-2.213969251711287, 4.902458503811923, 0), null) { Tolerance = MouseZone },
            ],
            [
                new(uv0, rail0, 1, 0, false, 0.952300085795971, 5.580621633108653, 0.001217308347173),
                new(uv1, rail1, 2, 0, true, 0, 0.592243296501011, MouseZone),
                new(uv2, rail2, 2, 3, false, 0.801871609846127, 5.252856497109956, MouseZone),
                new(uv3, rail3, 3, 1, false, 0, 0.579170190359669, MouseZone),
            ]);
    }
}
