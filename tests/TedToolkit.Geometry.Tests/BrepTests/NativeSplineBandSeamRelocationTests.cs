using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class NativeSplineBandSeamRelocationTests
{
    private const string ArchiveName = "19691-chamfer-notch-beside-a-spline-s-seam-0-4-by-0-2.bodies.json.gz";
    private const string ArchiveHash = "D2CDA0E8DBDE146697A7D7C75FCF6AEA01E3BF3023384A04B0CBDA3E94F52685";
    private const double Tolerance = 1e-6;

    /// <summary>Moves the notch seam only over material and certifies the held top rim's chamfer at the former seam.</summary>
    [Test]
    public async Task Should_move_the_native_notch_seam_only_over_material()
    {
        var (stock, cutter) = await ReadFixture();
        var difference = BrepOperations.Boolean(stock, cutter, BrepBooleanOperation.Difference);
        var before = ReadStrict(difference);
        var wall = FindWall(before);
        var sourceSurface = before.GetFace(wall).Surface;
        var guides = TopRims(before, wall);
        await Assert.That(guides.Length).IsEqualTo(2);
        if (!before.TryPlanSplineSeamInGap(wall, guides, SurfaceParameterAxis.U, out var gap) || gap is null)
            throw new InvalidOperationException("The native notch must leave its recorded profile-clock gap.");
        var parameter = gap.Gap.Midpoint;
        await Assert.That(parameter).IsEqualTo(.0032508821030466485).Within(1e-10);
        var start = sourceSurface.Evaluate(parameter, 0);
        var stop = sourceSurface.Evaluate(parameter, .5);

        var changed = before.TryMovePeriodicBandSeam(wall, parameter, out var moved);
        await Assert.That(changed).IsTrue();
        await Compare(before, moved, wall, (5, 11, 8), 160562.1986601);
        await CheckSeam(moved, wall, start, stop);
        var top = TopRims(moved, wall).Single();
        await CheckHeldTopRim(moved, top);
        var oldClock = sourceSurface.ActiveSurfaceBounds.U.Max;
        var guide = moved.GetEdge(top);
        var left = guide.Curve.EvaluateJet(oldClock, SplineKnotSide.Left).FirstDerivative;
        var right = guide.Curve.EvaluateJet(oldClock, SplineKnotSide.Right).FirstDerivative;
        if (!left.TryGetLengthAndDirection(out _, out var incoming) || !right.TryGetLengthAndDirection(out _, out var outgoing))
            throw new InvalidOperationException("The held top rim must have two regular tangents at the former seam.");
        await Assert.That(incoming.Dot(outgoing)).IsGreaterThan(0);
        await Assert.That(incoming.Cross(outgoing).Length).IsLessThan(1e-10);
        var bottomRim = moved.GetFaceEdgeIds(wall).Select(moved.GetEdge).Single(edge =>
            edge.StartVertex is { } vertex && edge.EndVertex == vertex && At(moved.GetVertex(vertex).Point, start));
        await Assert.That(bottomRim.Interval).IsEqualTo(moved.GetFace(wall).Surface.ActiveSurfaceBounds.U);
        await Assert.That(moved.Vertices.ToArray().Any(vertex => At(vertex.Point, new(500, 0, 0)) ||
            At(vertex.Point, new(500, 0, 1)))).IsFalse();
        await CheckSeam(before, wall, new(500, 0, 0), new(500, 0, 1));

        var portableChanged = BrepOperations.TryMovePeriodicBandSeam(difference, wall, parameter, out var portable);
        await Assert.That(portableChanged).IsTrue();
        var readback = ReadStrict(portable);
        await CheckSolid(readback, (5, 11, 8), 160562.1986601);
        await CheckSeam(readback, wall, start, stop);
        await CheckHeldTopRim(readback, TopRims(readback, wall).Single());
        await Assert.That(readback.ClassifyPoint(new(0, 0, .75), includeBoundary: false).Region)
            .IsEqualTo(new BrepRegionId(1));
        await Assert.That(readback.ClassifyPoint(new(499.90, .20, .75), includeBoundary: false).Region)
            .IsEqualTo(new BrepRegionId(0));
        await Assert.That(readback.ClassifyPoint(new(499.90, .20, .25), includeBoundary: false).Region)
            .IsEqualTo(new BrepRegionId(1));
        await CheckChamferInterval(readback, wall);
        await CheckJoinedNotchGuide(readback, TopRims(readback, wall).Single());

        var cap = before.GetRadialEdgeUses(guides[0]).ToArray().Single(use => use.Face != wall).Face;
        var size = ChamferSize.FromSetbacks(.4, .2);
        // Pinned native picks 5/7/3 map to the two exterior rails and the middle portable notch arc.
        BrepChamferRequest[] picks = [new(new(4), cap, size), new(new(7), cap, size), new(new(1), cap, size)];
        if (!BrepOperations.TryChamferSplineNotchRim(difference, picks, out var chamfered, out var created))
            throw new InvalidOperationException("The native chamfer selection must prepare and sew both mitres.");

        await Assert.That(created.Select(id => id.Index).SequenceEqual([5, 6])).IsTrue();
        var closed = ReadStrict(chamfered);
        var shared = closed.GetFaceEdgeIds(created[0]).Intersect(closed.GetFaceEdgeIds(created[1])).ToArray();
        await Assert.That(shared.Length).IsEqualTo(2);
        foreach (var edgeId in shared)
        {
            var mitre = closed.GetEdge(edgeId);
            await Assert.That(mitre.Interval).IsEqualTo(new ParameterInterval(0, 1));
            await Assert.That(mitre.Curve.Evaluate(1).Z).IsEqualTo(.8).Within(1e-12);
        }
        await CheckSolid(closed, (7, 13, 8), 160478.0419587);
    }

    [Test]
    public async Task Should_move_the_spline_seam_across_a_divided_cap_and_keep_authored_breaks()
    {
        var (stockRecord, _) = await ReadFixture();
        var stock = ReadStrict(stockRecord);
        var wall = FindWall(stock);
        var sourceSurface = stock.GetFace(wall).Surface;
        var topV = sourceSurface.ActiveSurfaceBounds.V.Max;
        const double parameter = 1;
        var bottom = sourceSurface.Evaluate(parameter, 0);
        var top = sourceSurface.Evaluate(parameter, topV);
        await Assert.That(stock.TryMovePeriodicBandSeam(wall, parameter, out var plain)).IsTrue();
        await CheckSolid(plain, (3, 3, 2), 160562.24375198814);
        await CheckSeam(plain, wall, bottom, top);

        var sourceRim = TopRims(stock, wall).Single();
        var cap = stock.GetRadialEdgeUses(sourceRim).ToArray().Single(use => use.Face != wall).Face;
        var chord = new LineSegment3d(sourceSurface.Evaluate(sourceSurface.KnotsU[7], topV),
            sourceSurface.Evaluate(sourceSurface.KnotsU[19], topV));
        var divided = (stock.SplitFaceByCurves(cap, [chord], Tolerance) ??
            throw new InvalidOperationException("The independent top chord must divide the cap.")).Body;
        wall = FindWall(divided);
        await Assert.That(divided.TryMovePeriodicBandSeam(wall, parameter, out var moved)).IsTrue();
        await Compare(divided, moved, wall, (4, 6, 4), 160562.24375198814);
        await CheckSeam(moved, wall, bottom, top);
        await CheckDivider(moved);
        await Assert.That(moved.Vertices.ToArray().Any(vertex => At(vertex.Point, new(500, 0, 0)) ||
            At(vertex.Point, new(500, 0, 1)))).IsFalse();

        var record = BrepConverter.ToRecordWithRadialUses(divided);
        var oldBottom = Enumerable.Range(0, divided.Vertices.Length)
            .Single(index => At(divided.GetVertex(new(index)).Point, new(500, 0, 0)));
        var vertexMass = new MassAttributeRecord(2, 1);
        var faceMass = new MassAttributeRecord(3, .1);
        var tagged = record with
        {
            Vertices = record.Vertices.SetItem(oldBottom, record.Vertices[oldBottom] with { MassAttribute = vertexMass }),
            Faces = record.Faces.SetItem(wall.Index, record.Faces[wall.Index] with { MassAttribute = faceMass }),
        };
        await Assert.That(BrepOperations.TryMovePeriodicBandSeam(tagged, wall, parameter, out var retained)).IsTrue();
        var retainedKernel = ReadStrict(retained);
        await CheckSolid(retainedKernel, (4, 7, 5), 160562.24375198814);
        await CheckSeam(retainedKernel, wall, bottom, top);
        await CheckDivider(retainedKernel);
        await Assert.That(retained.Faces[wall.Index].MassAttribute == faceMass).IsTrue();
        var preserved = Enumerable.Range(0, retainedKernel.Vertices.Length)
            .Single(index => At(retainedKernel.GetVertex(new(index)).Point, new(500, 0, 0)));
        await Assert.That(retained.Vertices[preserved].MassAttribute == vertexMass).IsTrue();

        async Task CheckDivider(Brep body)
        {
            var hit = body.ClosestEdgeTo(chord.Evaluate(.5));
            if (hit is not { Distance: < Tolerance, Edge: { } edge })
                throw new InvalidOperationException("The divided cap chord must remain an exact edge.");
            var (start, end) = Ends(body, edge);
            await Assert.That(At(start, chord.Start) && At(end, chord.End) ||
                At(start, chord.End) && At(end, chord.Start)).IsTrue();
            var owners = body.GetRadialEdgeUses(edge).ToArray();
            await Assert.That(owners.Length).IsEqualTo(2);
            await Assert.That(owners.All(use => use.Face != wall && body.GetFace(use.Face).Plane is not null)).IsTrue();
        }
    }

    private static async Task CheckJoinedNotchGuide(Brep moved, BrepEdgeId exterior)
    {
        var cap = moved.GetRadialEdgeUses(exterior).ToArray().Single(use => moved.GetFace(use.Face).Plane is not null).Face;
        var pieces = moved.GetFaceEdgeIds(cap).Where(id => moved.GetEdge(id).CurveLabel is Circle3d)
            .OrderBy(id => moved.GetEdge(id).Interval.Min).ToArray();
        var clocks = pieces.Select(id => moved.GetEdge(id).Interval).ToArray();
        ParameterInterval[] expected = [new(.25594287616638883, .37699111843080224),
            new(.37699111843080224, .7539822368615702), new(.7539822368615702, 1.006368365383733)];
        await Assert.That(clocks.SequenceEqual(expected)).IsTrue();
        var breaks = pieces[..^1].Select(id => moved.GetEdge(id).EndVertex!.Value).ToHashSet();
        var retained = moved.Vertices.ToArray().Where((_, i) => !breaks.Contains(new(i))).ToHashSet();
        var source = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(moved));
        if (!moved.TryPrepareChamferNotchGuide(exterior, cap, pieces, Tolerance, out var prepared))
            throw new InvalidOperationException("The three held notch clocks must form one certified carrier.");

        await Assert.That(prepared.PieceClocks.SequenceEqual(clocks)).IsTrue();
        await Assert.That(retained.SetEquals(prepared.Body.Vertices.ToArray())).IsTrue();
        var joined = prepared.Body.GetEdge(prepared.Notch);
        await Assert.That(joined.Interval).IsEqualTo(new ParameterInterval(clocks[0].Min, clocks[^1].Max));
        await CheckSolid(ReadStrict(BrepConverter.ToRecordWithRadialUses(prepared.Body)), (5, 9, 6), 160562.1986601);

        if (!prepared.Body.TryCreateChamferSurface(prepared.Notch, prepared.Cap, ChamferSize.FromSetbacks(.4, .2), out var blend, Tolerance))
            throw new InvalidOperationException("The ordinary detached chamfer must accept the common guide.");
        await Assert.That(blend.Domain.U).IsEqualTo(joined.Interval);
        await Assert.That(ReferenceEquals(blend.Leader, joined.Curve)).IsTrue();
        await CheckRetainedChamferWalls(prepared, blend);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(moved))).IsEqualTo(source);
    }

    private static async Task CheckRetainedChamferWalls(Brep.PreparedChamferNotchGuide guide, ChamferSurface3d notch)
    {
        var stock = guide.Body;
        var source = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock));
        if (!stock.TryPrepareChamferRetainedWalls(guide, .2, Tolerance, out var walls) ||
            !stock.TryCreateChamferSurface(guide.Exterior, guide.Cap, ChamferSize.FromSetbacks(.4, .2), out var exterior, Tolerance))
            throw new InvalidOperationException("Both authored notch-mouth rulings must shorten on their original clocks.");

        await Assert.That((walls.Exterior.Index, guide.Cap.Index, guide.Wall.Index)).IsEqualTo((0, 1, 4));
        await CheckMouth(walls.First, true, (4, 4, 5), (4, 3));
        await CheckMouth(walls.Last, false, (2, 3, 2), (2, 1));
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(source);

        async Task CheckMouth(Brep.ChamferRetainedMouth mouth, bool first, (int, int, int) ids, (int, int) slots)
        {
            await Assert.That((mouth.Ruling.Index, mouth.Mouth.Index, mouth.Remote.Index)).IsEqualTo(ids);
            var authored = stock.GetEdge(mouth.Ruling);
            await Assert.That(authored.Curve is BSplineCurve { Degree: 12, Weights.Length: 13 }).IsTrue();
            await Assert.That(ReferenceEquals(mouth.Edge.Curve, authored.Curve)).IsTrue();
            await Assert.That((authored.Interval.Min, authored.Interval.Max)).IsEqualTo((0d, 1d));
            await Assert.That((mouth.Edge.Interval.Min, mouth.Edge.Interval.Max)).IsEqualTo((0d, mouth.Parameter));
            await Assert.That(mouth.Parameter).IsEqualTo(.6).Within(1e-12);
            await Assert.That((mouth.Edge.StartVertex, mouth.Edge.EndVertex)).IsEqualTo((authored.StartVertex, authored.EndVertex));
            await Assert.That(mouth.Edge.Tolerance).IsEqualTo(authored.Tolerance);
            await Assert.That(mouth.Edge.Curve.Evaluate(0)).IsEqualTo(authored.Curve.Evaluate(0));
            await Assert.That(mouth.Vertex.Point.Z).IsEqualTo(.8).Within(1e-12);
            await Assert.That(mouth.Vertex.Point).IsEqualTo(authored.Curve.Evaluate(mouth.Parameter));

            var side = first ? SplineKnotSide.Right : SplineKnotSide.Left;
            foreach (var blend in new[] { exterior, notch })
            {
                var end = first ? blend.Domain.U.Min : blend.Domain.U.Max;
                await Assert.That(blend.Evaluate(end, 1, side).OffsetFrom(mouth.Vertex.Point).Length).IsLessThan(1e-11);
            }

            var zone = new[] { Tolerance, stock.Tolerance, authored.Tolerance, stock.GetFace(walls.Exterior).Tolerance,
                stock.GetFace(guide.Wall).Tolerance }.Where(value => value > 0).Min() / 4;
            await CheckTrim(mouth.Exterior, walls.Exterior, slots.Item1);
            await CheckTrim(mouth.Notch, guide.Wall, slots.Item2);

            async Task CheckTrim(Brep.ChamferRetainedWallUse use, BrepFaceId face, int slot)
            {
                await Assert.That((use.Source.Face, use.Source.LoopIndex, use.Source.TrimIndex)).IsEqualTo((face, 0, slot));
                var prior = stock.GetLoop(stock.GetFace(face).Loops[0]).GetTrim(slot);
                var basis = prior.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : prior.ParameterCurve;
                await Assert.That(use.Trim.ParameterCurve is BoundedUvCurve clipped &&
                    ReferenceEquals(clipped.Source, basis) && clipped.Interval == mouth.Edge.Interval).IsTrue();
                await Assert.That(use.Trim.IsReversed).IsEqualTo(prior.IsReversed);
                await Assert.That(use.LiftBound).IsLessThanOrEqualTo(zone);
            }
        }
    }
    private static async Task CheckChamferInterval(Brep body, BrepFaceId wall)
    {
        var rim = TopRims(body, wall).Single();
        var cap = body.GetRadialEdgeUses(rim).ToArray().Single(use => use.Face != wall).Face;
        var size = ChamferSize.FromSetbacks(.4, .2);
        if (!body.TryCreateChamferSurface(rim, cap, size, out var chamfer, Tolerance) ||
            chamfer.Second.Surface is not BSplineSurface wallSupport)
            throw new InvalidOperationException("The native top rim must supply the unequal chamfer's two supports.");
        var offsets = chamfer.Sizes.GetNormalOffsets();
        await Assert.That(offsets.First).IsEqualTo(.2).Within(1e-12);
        await Assert.That(offsets.Second).IsEqualTo(.4).Within(1e-12);

        // The complete former failing station interval. A point or either half
        // already certifies on its own, even before the single-cell retry.
        var station = new ParameterInterval(14.532600970017441, 14.53291431546484);
        var chart = RoundSpanChart.ReadContinuousSpans(chamfer, chamfer.Domain.U)
            .Single(span => station.IsContainedBy(span.Domain)).Chart as SplineSupportRoundChart
            ?? throw new InvalidOperationException("The former seam needs the spline-support certificate.");
        if (!ExactRoundBuilder.TryFindCertificateContacts(chamfer, station.Min, SplineKnotSide.Right, out _, out var start) ||
            !ExactRoundBuilder.TryFindCertificateContacts(chamfer, station.Max, SplineKnotSide.Left, out _, out var end))
            throw new InvalidOperationException("Both in-range station endpoints must resolve on the named supports.");

        var knot = BlendSupportPatch.ReadStationKnots(wallSupport, 0, 1)
            .Where(item => item.AlongU && item.Knot > end.X).Min(item => item.Knot);
        await Assert.That(start.X).IsLessThan(end.X);
        await Assert.That(knot - end.X).IsEqualTo(.04057354).Within(1e-6);

        var certified = chart.TryReadDefinitionPartials(new(station.Min, station.Max), .5, 1, out var bounds);
        await Assert.That(certified).IsTrue();
        await Assert.That(bounds.V.Z.Low).IsLessThanOrEqualTo(-.2 + 1e-12);
        await Assert.That(bounds.V.Z.High).IsGreaterThanOrEqualTo(-.2 - 1e-12);
        await Assert.That(bounds.V.Z.High).IsLessThan(0);

        // This successor ends exactly on the authored low-continuity wall knot.
        // Both one-sided contact solves must remain covered at the terminal station.
        var endpoint = new ParameterInterval(station.Max, 14.53322766091224);
        await Assert.That(ExactRoundBuilder.TryFindCertificateContacts(chamfer, endpoint.Max, SplineKnotSide.Left,
            out _, out var terminal)).IsTrue();
        await Assert.That(terminal.X).IsEqualTo(knot);
        await Assert.That(chart.TryPatch(endpoint.Min, endpoint.Max, .2 * Tolerance, out var patch)).IsTrue();
        await Assert.That(patch.Primary.Error).IsLessThanOrEqualTo(.2 * Tolerance);
        await Assert.That(chart.TryReadDefinitionPartials(new(endpoint.Min, endpoint.Max), .5, 1, out var terminalBounds)).IsTrue();
        await Assert.That(terminalBounds.V.Z.Low).IsLessThanOrEqualTo(-.2 + 1e-12);
        await Assert.That(terminalBounds.V.Z.High).IsGreaterThanOrEqualTo(-.2 - 1e-12);
        await Assert.That(terminalBounds.V.Z.High).IsLessThan(0);
    }

    private static async Task CheckHeldTopRim(Brep body, BrepEdgeId rim)
    {
        var edge = body.GetEdge(rim);
        await Assert.That(edge.Curve is BSplineCurve).IsTrue();
        await Assert.That(edge.Curve.DomainStart).IsLessThan(edge.Interval.Min);
        await Assert.That(edge.Curve.DomainEnd).IsGreaterThan(edge.Interval.Max);
    }

    private static async Task Compare(Brep original, Brep result, BrepFaceId wall, (int, int, int) topology, double volume)
    {
        await CheckSolid(result, topology, volume);
        await Assert.That(result.GetSurfaceArea()).IsEqualTo(original.GetSurfaceArea()).Within(.002);
        for (var index = 0; index < original.Faces.Length; index++)
        {
            var id = new BrepFaceId(index);
            var before = original.GetFace(id);
            var after = result.GetFace(id);
            await Assert.That(after.FirstSideIsReversed).IsEqualTo(before.FirstSideIsReversed);
            await Assert.That(after.Tolerance).IsEqualTo(before.Tolerance);
            await Assert.That(after.MassAttribute == before.MassAttribute).IsTrue();
            if (id != wall)
                await Assert.That(ReferenceEquals(after.NurbsForm, before.NurbsForm)).IsTrue();
        }
        _ = ReadStrict(BrepConverter.ToRecordWithRadialUses(result));
    }

    private static async Task CheckSolid(Brep body, (int, int, int) topology, double volume)
    {
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo(topology);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().Status).IsEqualTo(BrepSolidCheckStatus.Outward);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(volume).Within(.002);
    }

    private static async Task CheckSeam(Brep body, BrepFaceId wall, Point3d targetStart, Point3d targetEnd)
    {
        var seam = body.GetFaceEdgeIds(wall).Single(edge =>
        {
            var uses = body.GetRadialEdgeUses(edge).ToArray();
            return uses.Length == 2 && uses.All(use => use.Face == wall);
        });
        var (start, end) = Ends(body, seam);
        await Assert.That(At(start, targetStart) && At(end, targetEnd) ||
            At(start, targetEnd) && At(end, targetStart)).IsTrue();
        var face = body.GetFace(wall);
        var radial = body.GetRadialEdgeUses(seam).ToArray();
        var first = body.GetLoop(face.Loops[radial[0].LoopIndex]).GetTrim(radial[0].TrimIndex);
        var second = body.GetLoop(face.Loops[radial[1].LoopIndex]).GetTrim(radial[1].TrimIndex);
        await Assert.That(first.IsReversed != second.IsReversed).IsTrue();
    }

    private static BrepEdgeId[] TopRims(Brep body, BrepFaceId wall) => body.GetFaceEdgeIds(wall).Where(id =>
    {
        var edge = body.GetEdge(id);
        return Math.Abs(edge.Curve.Evaluate(edge.Interval.Midpoint).Z - 1) < Tolerance;
    }).ToArray();

    private static (Point3d Start, Point3d End) Ends(Brep body, BrepEdgeId edge)
    {
        var item = body.GetEdge(edge);
        return (body.GetVertex(item.StartVertex!.Value).Point, body.GetVertex(item.EndVertex!.Value).Point);
    }

    private static bool At(Point3d first, Point3d second) => first.OffsetFrom(second).Length < Tolerance;

    private static BrepFaceId FindWall(Brep body) => Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
        .Single(id => body.GetFace(id) is
            { Plane: null, SurfaceLabel: null, NurbsForm: { DegreeU: 3, ControlPointCountU: 25, ControlPointCountV: 2 } });

    private static Brep ReadStrict(BrepRecord record)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(record, validateTopology: true);
    }

    private static async Task<(BrepRecord Stock, BrepRecord Cutter)> ReadFixture()
    {
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", ArchiveName));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes))).IsEqualTo(ArchiveHash);
        using var memory = new MemoryStream(bytes);
        using var gzip = new GZipStream(memory, CompressionMode.Decompress);
        using var json = await JsonDocument.ParseAsync(gzip);
        return (BrepConverter.FromSolidCoreRecord(json.RootElement.GetProperty("b4")),
            BrepConverter.FromSolidCoreRecord(json.RootElement.GetProperty("b3")));
    }
}
