using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class TorusShellSeamPlacementTests
{
    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    public async Task Should_choose_a_torus_meridian_clear_of_a_rim_feature_and_an_occupied_chart(bool swap, bool occupied)
    {
        var body = CreateBand(swap, withNotch: true, occupied);
        var choice = body.GetShellSeamPlacement(new(0));
        var angle = occupied ? 11 * Math.PI / 8 : 7 * Math.PI / 4;
        var (sin, cos) = Math.SinCos(angle);

        await Assert.That(choice.Status).IsEqualTo(ShellSeamPlacementStatus.Turn);
        await Assert.That(choice.FreeAngularWindow.GetValueOrDefault().Length).IsEqualTo(1.5 * Math.PI).Within(1e-9);
        await Assert.That(choice.Direction.GetValueOrDefault().Subtract(new(cos, sin, 0)).Length).IsLessThan(1e-9);
    }

    [Test]
    public async Task Should_skip_an_unfeatured_band_and_a_torus_closed_in_both_directions()
    {
        var plain = CreateBand(swap: false, withNotch: false, occupied: false);
        var whole = BrepPrimitives.CreateTorus(Frame3d.Identity, 5, 1);

        await Assert.That(plain.GetShellSeamPlacement(new(0)).Status).IsEqualTo(ShellSeamPlacementStatus.NoFeature);
        await Assert.That(whole.GetShellSeamPlacement(new(0)).Status).IsEqualTo(ShellSeamPlacementStatus.MissingSeam);
    }

    [Test]
    [Arguments(.2)]
    [Arguments(-.2)]
    public async Task Should_leave_an_offset_equivalent_torus_chart_available_for_the_other_band(double distance)
    {
        var body = CreateBand(swap: false, withNotch: true, occupied: true, reservedMinorRadius: 1.2);
        var face = new BrepFaceId(0);
        var unoffset = body.GetShellSeamPlacement(face);
        var prepare = body.GetShellSeamPlacement(face, includeRimFeatures: true, distance, CancellationToken.None);

        await Assert.That(unoffset.Status).IsEqualTo(ShellSeamPlacementStatus.Turn);
        await Assert.That(prepare.Status).IsEqualTo(ShellSeamPlacementStatus.Turn);
        await Assert.That(prepare.FreeAngularWindow).IsEqualTo(unoffset.FreeAngularWindow);
        await Assert.That(unoffset.Direction.GetValueOrDefault().Subtract(DirectionAt(7 * Math.PI / 4)).Length).IsLessThan(1e-9);
        await Assert.That(prepare.Direction.GetValueOrDefault().Subtract(DirectionAt(11 * Math.PI / 8)).Length).IsLessThan(1e-9);

        static Vector3d DirectionAt(double radians)
        {
            var (sin, cos) = Math.SinCos(radians);
            return new(cos, sin, 0);
        }
    }

    [Test]
    public async Task Should_move_and_restore_one_meridian_of_a_manifold_torus_with_a_notched_band()
    {
        var source = CreateSplitTorus();
        var face = new BrepFaceId(0);
        var plan = source.GetShellSeamPlacement(face);
        var meridian = plan.Direction.GetValueOrDefault();

        await Assert.That(source.IsManifoldSolid).IsTrue();
        await Assert.That(source.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(plan.Status).IsEqualTo(ShellSeamPlacementStatus.Turn);
        await Assert.That(source.TryMoveToroidalBandSeam(face, meridian, out var moved)).IsTrue();
        await Assert.That(moved.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(moved.IsManifoldSolid).IsTrue();
        BrepConverter.ToRecordWithRadialUses(moved).ValidateTopology(requireMatchingTrimParameters: true);
        var movedSupport = (TorusFaceLabel)moved.GetFace(face).SurfaceLabel!;
        await Assert.That(movedSupport.Frame.XAxis.Subtract(meridian).Length).IsLessThan(1e-9);
        await Assert.That(moved.GetVolume(1e-7)).IsEqualTo(10 * Math.PI * Math.PI).Within(1e-5);
        var portable = BrepConverter.ToRecordWithRadialUses(moved);
        await Assert.That(BrepOperations.TryMoveToroidalBandSeam(portable, face, Frame3d.Identity.XAxis, out var restoredRecord))
            .IsTrue();
        var restored = BrepConverter.ToKernel(restoredRecord);
        await Assert.That(restored.CheckTopology().Length).IsEqualTo(0);
        restoredRecord.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(restored.GetVolume(1e-7)).IsEqualTo(10 * Math.PI * Math.PI).Within(1e-5);
    }

    [Test]
    public async Task Should_prepare_only_nonopening_ring_torus_bands_and_restore_the_retained_chart()
    {
        var source = CreateSplitTorus();
        var face = new BrepFaceId(0);
        var other = new BrepFaceId(1);
        var skipped = source.PrepareToroidalShellSeams([face, other], .25, CancellationToken.None);
        var prepared = source.PrepareToroidalShellSeams([other], .25, CancellationToken.None);

        await Assert.That(ReferenceEquals(skipped.Body, source)).IsTrue();
        await Assert.That(skipped.Turns.Length).IsEqualTo(0);
        await Assert.That(prepared.FailedFaces.Length).IsEqualTo(0);
        await Assert.That(prepared.Turns.Select(turn => turn.Source).ToArray()).IsEquivalentTo([face]);
        await Assert.That(prepared.Body.GetFace(other).SurfaceLabel).IsEqualTo(source.GetFace(other).SurfaceLabel);
        await Assert.That(prepared.Body.GetShellSeamPlacement(face).Status).IsEqualTo(ShellSeamPlacementStatus.AlreadyClear);
        var restored = prepared.Body.RestoreAnalyticBandShellSeams(prepared.Turns, CancellationToken.None);
        await Assert.That(restored.FailedFaces.Length).IsEqualTo(0);
        await Assert.That(restored.Body.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(restored.Body.GetShellSeamPlacement(face).Status).IsEqualTo(ShellSeamPlacementStatus.Turn);
    }

    [Test]
    [Arguments(.25, false)]
    [Arguments(-.25, true)]
    public async Task Should_offset_and_shell_a_partitioned_ring_torus_with_matching_trims(double distance, bool turn)
    {
        var source = CreateSplitTorus();
        if (turn)
        {
            var face = new BrepFaceId(0);
            var direction = source.GetShellSeamPlacement(face).Direction.GetValueOrDefault();
            await Assert.That(source.TryMoveToroidalBandSeam(face, direction, out var edited)).IsTrue();
            source = edited;
        }
        var moved = source.OffsetSolid(distance);
        var exchanged = BrepConverter.ToRecordWithRadialUses(moved);
        exchanged.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(exchanged);

        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length))
            .IsEqualTo((source.Faces.Length, source.Edges.Length, source.Vertices.Length));
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(10 * Math.PI * Math.PI * (1 + distance) * (1 + distance)).Within(1e-5);
        for (var i = 0; i < body.Faces.Length; i++)
        {
            var before = (TorusFaceLabel)source.GetFace(new(i)).SurfaceLabel!;
            await Assert.That(body.GetFace(new(i)).SurfaceLabel).IsEqualTo(before with { MinorRadius = 1 + distance });
        }

        var sourceRecord = BrepConverter.ToRecordWithRadialUses(source);
        var result = BrepOperations.ShellWithHistory(sourceRecord, distance);
        var wall = BrepConverter.ToKernel(result.Body);
        result.Body.ValidateTopology(requireMatchingTrimParameters: true);
        result.History.ValidateCounts(new(2 * source.Faces.Length, 2 * source.Edges.Length),
            [new(source.Faces.Length, source.Edges.Length)]);
        await Assert.That(wall.IsManifoldSolid).IsTrue();
        await Assert.That(wall.GetMaterialCensus()).IsEqualTo((1, 1));
        var expectedWall = 10 * Math.PI * Math.PI * Math.Abs((1 + distance) * (1 + distance) - 1);
        await Assert.That(wall.GetVolume(1e-8)).IsEqualTo(expectedWall).Within(1e-5);
        for (var i = 0; i < result.History.Faces.Length; i++)
        {
            var origin = i % source.Faces.Length;
            var offset = (i < source.Faces.Length) == (distance > 0);
            await Assert.That(result.History.Faces[i].Origins.Single()).IsEqualTo(
                offset ? BrepHistoryFaceOrigin.Offset(0, origin) : BrepHistoryFaceOrigin.Face(0, origin));
        }
    }

    [Test]
    public async Task Should_refuse_partitioned_ring_torus_offsets_when_the_exterior_side_is_inward()
    {
        var solid = CreateSplitTorus();
        var reversed = solid.Shells.ToArray().Select(shell =>
            new BrepShell(shell.Region, shell.Faces.ToArray().Select(use => use with { IsReversed = !use.IsReversed }).ToArray())).ToArray();
        var inward = new Brep(solid.Vertices.ToArray(), solid.Edges.ToArray(), solid.Loops.ToArray(), solid.Faces.ToArray(),
            reversed, solid.Regions.ToArray());
        await Assert.That(inward.IsManifoldSolid).IsTrue();
        await Assert.That(() => inward.OffsetSolid(.25)).Throws<ArgumentException>();
        await Assert.That(() => inward.Shell(-.25)).Throws<ArgumentException>();
    }

    private static Brep CreateSplitTorus()
    {
        var support = SurfaceOfRevolution3d.CreateTorus(Frame3d.Identity, 5, 1).ToBSplineSurface();
        var domain = support.ActiveSurfaceBounds;
        var u = domain.U;
        var v = domain.V;
        var left = u.Evaluate(.25);
        var right = u.Evaluate(.5);
        var station = v.Evaluate(.5);
        var notch = v.Evaluate(.35);
        var vertices = new List<BrepVertex>();
        var vertexIds = new Dictionary<Point2d, BrepVertexId>();
        var edges = new List<BrepEdge>();
        var edgeIds = new Dictionary<(bool Angular, double Fixed, double Start, double End), BrepEdgeId>();
        var lower = ReadLoop([new(u.Min, v.Min), new(u.Max, v.Min), new(u.Max, station), new(right, station), new(right, notch),
            new(left, notch), new(left, station), new(u.Min, station)]);
        var upper = ReadLoop([new(u.Min, station), new(left, station), new(left, notch), new(right, notch), new(right, station),
            new(u.Max, station), new(u.Max, v.Max), new(u.Min, v.Max)]);
        var label = new TorusFaceLabel(Frame3d.Identity, 5, 1, 0);
        var first = new BrepFace(support, [new(0)], firstSideIsReversed: false,
            modeledDomain: new(u.Min, v.Min, u.Max, station), surfaceLabel: label);
        var second = new BrepFace(support, [new(1)], firstSideIsReversed: false,
            modeledDomain: new(u.Min, notch, u.Max, v.Max), surfaceLabel: label);
        return new([.. vertices], [.. edges], [lower, upper], [first, second],
            [new(new(0), [new(new(0), false), new(new(1), false)]), new(new(1), [new(new(0), true), new(new(1), true)])],
            [new(true, [new(0)]), new(false, [new(1)])]);

        BrepLoop ReadLoop(Point2d[] outline)
        {
            var uses = new BrepEdgeUse[outline.Length];
            for (var i = 0; i < outline.Length; i++)
            {
                var a = outline[i];
                var b = outline[(i + 1) % outline.Length];
                var angular = a.Y == b.Y;
                var reversed = angular ? a.X > b.X : a.Y > b.Y;
                var (start, end) = reversed ? (b, a) : (a, b);
                var fixedAt = angular ? WrapEnd(start.Y, v) : WrapEnd(start.X, u);
                var range = angular ? new ParameterInterval(start.X, end.X) : new ParameterInterval(start.Y, end.Y);
                var key = (angular, fixedAt, range.Min, range.Max);
                if (!edgeIds.TryGetValue(key, out var edge))
                {
                    edge = new(edges.Count);
                    edgeIds.Add(key, edge);
                    var curve = angular ? support.CreateIsoCurveAtV(fixedAt) : support.CreateIsoCurveAtU(fixedAt);
                    edges.Add(new(curve.Extract(range), range, ReadVertex(start), ReadVertex(end)));
                }
                uses[i] = new(edge, reversed, BrepPrimitives.RingIsoTrim(new(start.X, start.Y, 0), new(end.X, end.Y, 0), range));
            }
            return new(uses);
        }

        BrepVertexId ReadVertex(Point2d parameter)
        {
            var point = new Point2d(WrapEnd(parameter.X, u), WrapEnd(parameter.Y, v));
            if (vertexIds.TryGetValue(point, out var id))
                return id;
            id = new(vertices.Count);
            vertexIds.Add(point, id);
            vertices.Add(new(support.Evaluate(point.X, point.Y)));
            return id;
        }

        static double WrapEnd(double value, ParameterInterval interval) => value == interval.Max ? interval.Min : value;
    }

    private static Brep CreateBand(bool swap, bool withNotch, bool occupied, double reservedMinorRadius = 1)
    {
        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        var loops = new List<BrepLoop>();
        var faces = new List<BrepFace>();
        var shells = new List<BrepShell>();
        AddBand(Frame3d.Identity, .125, .375, withNotch);
        if (occupied)
        {
            var component = Math.Sqrt(.5);
            if (!Frame3d.TryReadOrthonormalAxes(default, new(component, -component, 0), new(component, component, 0), out var frame))
                throw new InvalidOperationException("The reserved torus chart could not be formed.");
            AddBand(frame, .6, .8, withNotch: false, reservedMinorRadius);
        }
        return new([.. vertices], [.. edges], [.. loops], [.. faces], [.. shells],
            [new(true, Enumerable.Range(0, shells.Count).Select(i => new BrepShellId(i)).ToArray())]);

        void AddBand(Frame3d frame, double fromV, double toV, bool withNotch, double minorRadius = 1)
        {
            var surface = SurfaceOfRevolution3d.CreateTorus(frame, 5, minorRadius).ToBSplineSurface();
            var domain = surface.ActiveSurfaceBounds;
            var u = domain.U;
            var v = new ParameterInterval(domain.V.Evaluate(fromV), domain.V.Evaluate(toV));
            var inner = v.Evaluate(.5);
            var left = u.Evaluate(.25);
            var right = u.Evaluate(.5);
            Point2d[] outline = withNotch
                ? [new(u.Min, v.Min), new(u.Max, v.Min), new(u.Max, v.Max), new(right, v.Max), new(right, inner),
                    new(left, inner), new(left, v.Max), new(u.Min, v.Max)]
                : [new(u.Min, v.Min), new(u.Max, v.Min), new(u.Max, v.Max), new(u.Min, v.Max)];
            var vertexIds = new Dictionary<Point2d, BrepVertexId>();
            var uses = new BrepEdgeUse[outline.Length];
            BrepEdgeId? seam = null;
            for (var i = 0; i < outline.Length; i++)
            {
                var a = outline[i];
                var b = outline[(i + 1) % outline.Length];
                var angular = a.Y == b.Y;
                var reversed = angular ? a.X > b.X : a.Y > b.Y;
                var (start, end) = reversed ? (b, a) : (a, b);
                var meridian = !angular && (start.X == u.Min || start.X == u.Max);
                var interval = angular ? new ParameterInterval(start.X, end.X) : new ParameterInterval(start.Y, end.Y);
                var edge = meridian ? seam : null;
                if (edge is null)
                {
                    edge = new BrepEdgeId(edges.Count);
                    var space = angular ? surface.CreateIsoCurveAtV(start.Y) : surface.CreateIsoCurveAtU(meridian ? u.Min : start.X);
                    edges.Add(new(space.Extract(interval), interval, ReadVertex(start), ReadVertex(end)));
                    if (meridian)
                        seam = edge;
                }
                uses[i] = new(edge.Value, reversed, new LineSegment3d(UvPoint(start), UvPoint(end)));
            }
            var id = new BrepFaceId(faces.Count);
            var loop = new BrepLoopId(loops.Count);
            var band = new Bounds2d(u.Min, v.Min, u.Max, v.Max);
            loops.Add(new(uses));
            faces.Add(new(swap ? surface.SwapUV() : surface, [loop], firstSideIsReversed: swap,
                modeledDomain: swap ? band.Transpose() : band, surfaceLabel: new TorusFaceLabel(frame, 5, minorRadius, 0)));
            shells.Add(new(new(0), [new(id, false), new(id, true)]));

            BrepVertexId ReadVertex(Point2d point)
            {
                if (point.X == u.Max)
                    point = point with { X = u.Min };
                if (vertexIds.TryGetValue(point, out var index))
                    return index;
                index = new(vertices.Count);
                vertexIds.Add(point, index);
                vertices.Add(new(surface.Evaluate(point.X, point.Y)));
                return index;
            }
        }

        Point3d UvPoint(Point2d point) => swap ? new(point.Y, point.X, 0) : new(point.X, point.Y, 0);
    }
}
