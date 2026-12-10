using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class TryMoveConicalBandSeamTests
{
    private const string Archive = "23648-cone-rim-notched-beside-its-seam-r0-1.bodies.json.gz";
    private const string ArchiveHash = "2AA8175C52C5CE76379FA8F3A5C054A931C389533F34DDFFAFB12B3DB5C24146";
    private const double NotchedVolume = 7.4196205894602585;
    private const double Tolerance = 1e-7;
    private const double NotchContactTolerance = 5e-7;
    private const double TurnTolerance = 1e-8;

    /// <summary>Relocates the seam through the clipped notch and rejoins the old rims while retaining the three notch spans.</summary>
    [Test]
    public async Task Should_keep_the_material_ruling_when_the_notch_and_clipping_plane_cut_the_cone_seam()
    {
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", Archive));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes))).IsEqualTo(ArchiveHash);
        using var memory = new MemoryStream(bytes);
        using var gzip = new GZipStream(memory, CompressionMode.Decompress);
        using var fixture = await JsonDocument.ParseAsync(gzip);
        var stock = Read("b5");
        var cutter = Read("b4");
        var outerClip = Read("b10");
        var notched = BrepOperations.Boolean(stock, cutter, BrepBooleanOperation.Difference);
        var clipped = BrepOperations.Boolean(notched, outerClip, BrepBooleanOperation.Intersection);
        var source = ToStrictKernel(clipped);
        var wall = Enumerable.Range(0, source.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => source.GetFace(id).SurfaceLabel is ConeFaceLabel);
        var cylinder = ToStrictKernel(cutter).Faces.ToArray().Select(face => face.SurfaceLabel).OfType<CylinderFaceLabel>().Single();
        var center = cylinder.Frame.Origin;
        var angle = Math.Atan2(center.Y, center.X);
        var (sin, cos) = Math.SinCos(angle);
        var direction = new Vector3d(cos, sin, 0);
        var top = FindCap(3);
        var clippedCap = FindCap(1.5);
        var originalLower = source.GetEdge(SharedRims(source, wall, clippedCap).Single());
        var lowerOldSeamPoint = source.GetVertex(originalLower.StartVertex!.Value).Point;
        var notchWall = Enumerable.Range(0, source.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => source.GetFace(id).SurfaceLabel is CylinderFaceLabel);
        var originalTop = SharedRims(source, wall, top);
        var originalNotch = SharedRims(source, notchWall, top);
        await Assert.That(originalTop.Length).IsEqualTo(2);
        await Assert.That(originalNotch.Length).IsEqualTo(3);
        var topEndpoints = originalTop.SelectMany(id =>
        {
            var edge = source.GetEdge(id);
            return new[] { edge.StartVertex!.Value, edge.EndVertex!.Value };
        }).ToArray();
        var obsolete = topEndpoints.GroupBy(id => id).Single(group => group.Count() == 2).Key;
        var oldSeamPoint = source.GetVertex(obsolete).Point;
        var mouth = topEndpoints.Where(id => id != obsolete).Select(id => source.GetVertex(id).Point).ToArray();

        await Assert.That((source.Faces.Length, source.Edges.Length, source.Vertices.Length)).IsEqualTo((5, 11, 8));
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(source.GetVolume(1e-8)).IsEqualTo(NotchedVolume).Within(Tolerance);
        var sameDirection = ((ConeFaceLabel)source.GetFace(wall).SurfaceLabel!).Frame.XAxis;
        await Assert.That(source.TryMoveConicalBandSeam(wall, sameDirection, out var same)).IsFalse();
        await Assert.That(ReferenceEquals(same, source)).IsTrue();
        await Assert.That(source.TryMoveConicalBandSeam(wall, direction, out var moved)).IsTrue();

        var movedWall = moved.GetFace(wall);
        var label = (ConeFaceLabel)movedWall.SurfaceLabel!;
        await Assert.That(label.Frame.XAxis.Subtract(direction).Length).IsLessThan(Tolerance);
        await Assert.That(movedWall.Loops.Length).IsEqualTo(1);
        await Assert.That((moved.Faces.Length, moved.Edges.Length, moved.Vertices.Length)).IsEqualTo((5, 11, 8));
        await Assert.That(moved.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(moved.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(moved.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(moved.GetVolume(1e-8)).IsEqualTo(source.GetVolume(1e-8)).Within(Tolerance);

        var seamEdgeId = moved.GetFaceEdgeIds(wall).Single(edge =>
        {
            var uses = moved.GetRadialEdgeUses(edge).ToArray();
            return uses.Length == 2 && uses.All(use => use.Face == wall);
        });
        var seam = moved.GetEdge(seamEdgeId);
        var radial = moved.GetRadialEdgeUses(seamEdgeId).ToArray();
        await Assert.That(radial[0].IsUpper != radial[1].IsUpper).IsTrue();
        // The fitted source notch trim stays within the fixture's bound at the analytic cutter contact.
        var notchRadius = double.Hypot(center.X, center.Y) + cylinder.Radius;
        var notchV = 3 * (notchRadius - 1);
        await Assert.That(seam.Interval.Min).IsEqualTo(notchV).Within(NotchContactTolerance);
        await Assert.That(seam.Interval.Max).IsEqualTo(1.5d).Within(Tolerance);
        var bottom = new Point3d(1.5 * cos, 1.5 * sin, 1.5);
        var notch = new Point3d(notchRadius * cos, notchRadius * sin, 3 - notchV);
        var middle = seam.Curve.Evaluate(seam.Interval.Midpoint);
        var retainedNotch = moved.GetVertex(seam.StartVertex!.Value).Point;
        var retainedBottom = moved.GetVertex(seam.EndVertex!.Value).Point;
        await Assert.That(retainedNotch.OffsetFrom(notch).Length).IsLessThan(NotchContactTolerance);
        await Assert.That(retainedBottom.OffsetFrom(bottom).Length).IsLessThan(Tolerance);
        await Assert.That(middle.OffsetFrom(retainedNotch.Along(retainedBottom.OffsetFrom(retainedNotch), .5)).Length)
            .IsLessThan(Tolerance);

        await Assert.That(moved.Vertices.ToArray().Any(vertex => vertex.Point.OffsetFrom(oldSeamPoint).Length < Tolerance)).IsFalse();
        await Assert.That(source.GetVertex(obsolete).Point).IsEqualTo(oldSeamPoint);
        await Assert.That(moved.Vertices.ToArray().Any(vertex => vertex.Point.OffsetFrom(lowerOldSeamPoint).Length < Tolerance))
            .IsFalse();
        var lower = moved.GetEdge(SharedRims(moved, wall, clippedCap).Single());
        await Assert.That(lower.StartVertex).IsEqualTo(seam.EndVertex);
        await Assert.That(lower.EndVertex).IsEqualTo(seam.EndVertex);
        const double lowerRadius = 1.5;
        var axis = label.Frame.ZAxis;
        var lowerFrame = label.Frame.Translate(axis.Scale(retainedBottom.OffsetFrom(label.Frame.Origin).Dot(axis)));
        if (BrepCurveGeometry.ReadExactAffineSpline(lower.Curve, lower.Interval) is not { } lowerCurve ||
            !(HomogeneousBSplineCurve.TryMeasureConicSweep(lowerCurve, lowerFrame, lowerRadius, lowerRadius, out var sweep) ||
              HomogeneousBSplineCurve.TryMeasureConicSweep(lowerCurve.Reverse(), lowerFrame, lowerRadius, lowerRadius, out sweep)))
            throw new InvalidOperationException("The clipped cap must retain one complete circular rim at its moved seam.");
        await Assert.That(sweep).IsEqualTo(Math.Tau).Within(Tolerance);
        var mergedId = SharedRims(moved, wall, top).Single();
        var merged = moved.GetEdge(mergedId);
        var firstMouth = moved.GetVertex(merged.StartVertex!.Value).Point;
        var secondMouth = moved.GetVertex(merged.EndVertex!.Value).Point;
        await Assert.That(MatchesMouth(firstMouth, secondMouth) || MatchesMouth(secondMouth, firstMouth)).IsTrue();
        if (merged.CurveLabel is not Circle3d circle ||
            BrepCurveGeometry.ReadExactAffineSpline(merged.Curve, merged.Interval) is not { } active ||
            ConicSectionForm.FromSpline(circle, active) is not { } exact)
            throw new InvalidOperationException("The joined rim must retain an exact circular guide between the two mouth vertices.");
        await Assert.That(circle.Radius).IsEqualTo(1d).Within(Tolerance);
        await Assert.That(exact.Angles.Length).IsEqualTo(6.043041073398473).Within(Tolerance);
        var materialSides = moved.GetRegion(new BrepRegionId(1)).Shells.ToArray()
            .SelectMany(shell => moved.GetShell(shell).Faces.ToArray()).ToArray();
        var traversal = moved.GetRadialEdgeUses(mergedId).ToArray().Select(use =>
            use.IsUpper ^ materialSides.Single(side => side.Face == use.Face).IsReversed).ToArray();
        await Assert.That(traversal[0] != traversal[1]).IsTrue();
        var movedNotch = SharedRims(moved, notchWall, top).Select(moved.GetEdge).ToArray();
        await Assert.That(movedNotch.Length).IsEqualTo(3);
        foreach (var span in originalNotch.Select(source.GetEdge))
            await Assert.That(movedNotch.Count(piece => ReferenceEquals(piece.Curve, span.Curve) && piece.Interval == span.Interval))
                .IsEqualTo(1);

        for (var index = 0; index < source.Faces.Length; index++)
        {
            var face = new BrepFaceId(index);
            if (face != wall)
                await Assert.That(ReferenceEquals(source.GetFace(face).NurbsForm, moved.GetFace(face).NurbsForm)).IsTrue();
        }
        var readback = ToStrictKernel(BrepConverter.ToRecordWithRadialUses(moved));
        await Assert.That(readback.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(readback.CheckOutwardSolid().IsOutward).IsTrue();
        await CheckPreparedTurns(moved, top, wall, notchWall, mergedId);

        // The native notch arc is represented by three portable portions, with E6 carrying its selected interior.
        BrepEdgeRound[] nativePicks = [new(new(1), .1), new(new(6), .1), new(new(4), .1)];
        var original = BrepConverter.ToRecordWithRadialUses(source);
        if (!BrepOperations.TryRoundSelectedEdges(original, nativePicks, out var roundedRecord, out var addedFaces))
            throw new InvalidOperationException("The original native rim selection must accept both seam pieces and the notch witness.");

        await Assert.That(addedFaces.Select(id => id.Index).SequenceEqual([5, 6])).IsTrue();
        var rounded = ToStrictKernel(roundedRecord);
        await Assert.That((rounded.Faces.Length, rounded.Edges.Length, rounded.Vertices.Length)).IsEqualTo((7, 15, 10));
        await Assert.That(rounded.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(rounded.CheckOutwardSolid().IsOutward).IsTrue();
        var roundedVolume = rounded.GetVolume(1e-6);
        await Assert.That(roundedVolume >= 7.4117001 && roundedVolume <= 7.4141868).IsTrue();

        var mesh = BrepTessellator.Tessellate(roundedRecord, new BrepTessellationOptions(.01));
        await Assert.That(mesh.GetFacesWithTriangles(rounded.Faces.Length).All(covered => covered)).IsTrue();
        var measured = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That((measured.OpenEdges, measured.InvalidEdges, measured.Euler)).IsEqualTo((0, 0, 2));
        await Assert.That(measured.Volume).IsEqualTo(roundedVolume).Within(.25);

        BrepRecord Read(string key) => BrepConverter.FromSolidCoreRecord(fixture.RootElement.GetProperty(key));
        BrepFaceId FindCap(double height) => Enumerable.Range(0, source.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => source.GetFace(id) is { Plane: not null } face &&
                face.NurbsForm.ControlPoints.ToArray().All(point => Math.Abs(point.Z - height) < Tolerance));
        bool MatchesMouth(Point3d start, Point3d end) => start.OffsetFrom(mouth[0]).Length < Tolerance &&
            end.OffsetFrom(mouth[1]).Length < Tolerance;
    }

    private static async Task CheckPreparedTurns(Brep moved, BrepFaceId cap, BrepFaceId cone, BrepFaceId notch,
        BrepEdgeId coneGuide)
    {
        const double radius = .1;
        var guide = moved.GetEdge(coneGuide);
        var sides = SharedRims(moved, cone, notch);
        var near = sides.Single(id => MeetsMouth(id, guide.StartVertex!.Value));
        var far = sides.Single(id => MeetsMouth(id, guide.EndVertex!.Value));
        var notchMiddle = SharedRims(moved, notch, cap).OrderBy(id => moved.GetEdge(id).Interval.Min).ElementAt(1);
        if (!ExactRoundBuilder.TryPrepareConicalNotchTurns(moved, cap, cone, notch, coneGuide, notchMiddle, near, far,
                radius, TurnTolerance, out var prepared))
            throw new InvalidOperationException("The clipped cone must prepare both bounded turn intersections.");

        await Assert.That(new[] { prepared.First.HeldSide.Edge, prepared.Second.HeldSide.Edge }.ToHashSet()
            .SetEquals([near, far])).IsTrue();
        foreach (var turn in new[] { prepared.First, prepared.Second })
        {
            var upper = turn.BetweenRounds;
            var lower = turn.BetweenConeAndNotchRound;
            var held = turn.HeldSide;
            await Assert.That(upper.Curve.ControlPoints[0].Z).IsEqualTo(3d).Within(TurnTolerance);
            await Assert.That(upper.Curve.ControlPoints[^1]).IsEqualTo(lower.Curve.ControlPoints[0]);
            await Assert.That(lower.Curve.ControlPoints[^1]).IsEqualTo(held.Point);
            await Assert.That(upper.SecondTrim.Evaluate(upper.SecondTrim.DomainEnd, SplineKnotSide.Left))
                .IsEqualTo(lower.SecondTrim.Evaluate(lower.SecondTrim.DomainStart));
            await CheckTrace(upper, prepared.ConeRound, prepared.NotchRound);
            await CheckTrace(lower, moved.GetFace(cone).Surface, prepared.NotchRound);

            var original = moved.GetEdge(held.Edge);
            var limit = Math.Min(moved.Tolerance, original.Tolerance > 0 ? original.Tolerance : moved.Tolerance) / 2;
            await Assert.That(held.Parameter > original.Interval.Min && held.Parameter < original.Interval.Max).IsTrue();
            await Assert.That(new[] { held.SpatialGap, held.ConeLift, held.NotchLift }
                .All(gap => gap >= 0 && gap <= limit)).IsTrue();

            if (!moved.TryPrepareConicalNotchRetainedSide(cap, cone, notch, held, out var retained))
                throw new InvalidOperationException($"The held side {held.Edge} must preserve both original trims.");

            var station = new BrepVertexId(moved.Vertices.Length);
            var clipped = retained.EdgeAt(station);
            await Assert.That(retained.Parent).IsEqualTo(original);
            await Assert.That(ReferenceEquals(clipped.Curve, original.Curve)).IsTrue();
            await Assert.That(clipped.Interval.Min).IsEqualTo(retained.MouthAtStart ? held.Parameter : original.Interval.Min);
            await Assert.That(clipped.Interval.Max).IsEqualTo(retained.MouthAtStart ? original.Interval.Max : held.Parameter);
            await Assert.That(clipped.StartVertex!.Value).IsEqualTo(retained.MouthAtStart ? station : retained.Remote);
            await Assert.That(clipped.EndVertex!.Value).IsEqualTo(retained.MouthAtStart ? retained.Remote : station);
            await Assert.That(retained.Mouth).IsEqualTo(retained.MouthAtStart ? original.StartVertex!.Value : original.EndVertex!.Value);
            var wholeLiftLimit = 2 * limit;
            await Assert.That(retained.ConeLift >= 0 && retained.ConeLift <= wholeLiftLimit &&
                retained.NotchLift >= 0 && retained.NotchLift <= wholeLiftLimit).IsTrue();
            foreach (var trim in new[] { retained.ConeTrim, retained.NotchTrim })
            {
                await Assert.That(trim.Edge!.Value).IsEqualTo(held.Edge);
                await Assert.That(trim.ParameterCurve.DomainStart).IsEqualTo(clipped.Interval.Min);
                await Assert.That(trim.ParameterCurve.DomainEnd).IsEqualTo(clipped.Interval.Max);
            }
        }

        var notchGuides = SharedRims(moved, notch, cap);
        if (!moved.TryAssembleConicalNotchRound(cap, cone, notch, coneGuide, notchGuides, notchMiddle, near, far,
                radius, TurnTolerance, out var rounded))
            throw new InvalidOperationException("The two-piece turns must close the rounded conical notch.");

        await Assert.That((rounded.Faces.Length, rounded.Edges.Length, rounded.Vertices.Length)).IsEqualTo((7, 15, 10));
        var coneRound = new BrepFaceId(moved.Faces.Length);
        var notchRound = new BrepFaceId(moved.Faces.Length + 1);
        await Assert.That(SharedRims(rounded, coneRound, notchRound).Length).IsEqualTo(2);
        await Assert.That(SharedRims(rounded, cone, notchRound).Length).IsEqualTo(2);
        await Assert.That(SharedRims(rounded, cap, coneRound).Length).IsEqualTo(1);
        await Assert.That(SharedRims(rounded, cap, notchRound).Length).IsEqualTo(1);
        await Assert.That(ReferenceEquals(rounded.GetFace(cap).NurbsForm, moved.GetFace(cap).NurbsForm)).IsTrue();
        await Assert.That(ReferenceEquals(rounded.GetFace(cone).NurbsForm, moved.GetFace(cone).NurbsForm)).IsTrue();
        await Assert.That(ReferenceEquals(rounded.GetFace(notch).NurbsForm, moved.GetFace(notch).NurbsForm)).IsTrue();

        var record = BrepConverter.ToRecordWithRadialUses(rounded);
        var readback = ToStrictKernel(record);
        await Assert.That(readback.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(readback.CheckOutwardSolid().IsOutward).IsTrue();
        var volume = readback.GetVolume(1e-6);
        await Assert.That(volume >= 7.4117001 && volume <= 7.4141868).IsTrue();

        bool MeetsMouth(BrepEdgeId id, BrepVertexId mouth)
        {
            var edge = moved.GetEdge(id);
            return edge.StartVertex == mouth || edge.EndVertex == mouth;
        }

        static async Task CheckTrace(ExactRoundBuilder.ConicalNotchTurnTrace trace, BSplineSurface first, BSplineSurface second)
        {
            await Assert.That(trace.FirstLift is >= 0 and <= TurnTolerance && trace.SecondLift is >= 0 and <= TurnTolerance)
                .IsTrue();
            await Assert.That(trace.Curve.Knots.SequenceEqual(trace.FirstTrim.Knots) &&
                trace.Curve.Knots.SequenceEqual(trace.SecondTrim.Knots)).IsTrue();
            foreach (var atEnd in new[] { false, true })
            {
                var clock = atEnd ? trace.Curve.DomainEnd : trace.Curve.DomainStart;
                var side = atEnd ? SplineKnotSide.Left : SplineKnotSide.Right;
                var point = trace.Curve.Evaluate(clock, side);
                var a = trace.FirstTrim.Evaluate(clock, side);
                var b = trace.SecondTrim.Evaluate(clock, side);
                await Assert.That(first.Evaluate(a.X, a.Y).OffsetFrom(point).Length <= TurnTolerance &&
                    second.Evaluate(b.X, b.Y).OffsetFrom(point).Length <= TurnTolerance).IsTrue();
            }
        }
    }

    private static BrepEdgeId[] SharedRims(Brep body, BrepFaceId first, BrepFaceId second) =>
        body.GetFaceEdgeIds(first).Where(id =>
        {
            var uses = body.GetRadialEdgeUses(id).ToArray();
            return uses.Length == 2 && uses.Any(use => use.Face == first) && uses.Any(use => use.Face == second);
        }).ToArray();

    private static Brep ToStrictKernel(BrepRecord record)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(record, validateTopology: true);
    }
}
