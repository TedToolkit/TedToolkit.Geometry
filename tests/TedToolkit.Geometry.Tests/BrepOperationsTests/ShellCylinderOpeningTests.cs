// Adapts SolidCore gallery shell/4010-shell-open-at-through-hole-wall.
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class ShellCylinderOpeningTests
{
    private const double Height = 12.5;
    private const double Radius = 5;
    private const double Thickness = 2.5;

    /// <summary>Opens the bore into the inset rectangular cavity while retaining both exterior rims and their source ownership.</summary>
    [Test]
    public async Task Should_open_the_inward_shell_only_through_the_cylinder_wall()
    {
        var (record, stock, wall, _) = CreateStock();
        var snapshot = JsonSerializer.Serialize(record);
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var output = BrepOperations.Shell(record, -Thickness, [wall]);
        output.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(output, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((14, 30, 20));
        var initial = (40 * 30 - Math.PI * Radius * Radius) * Height;
        var cylindricalOpening = (35 * 25 - Math.PI * Radius * Radius) * (Height - 2 * Thickness);
        await Assert.That(result.GetVolume(1e-9)).IsEqualTo(initial - cylindricalOpening).Within(1e-6);
        await Assert.That(result.GetSurfaceArea(1e-8)).IsEqualTo(6800 - 50 * Math.PI).Within(1e-6);
        await Assert.That(Region(result, new(26, 16, .5), exterior: false)).IsTrue();
        await Assert.That(Region(result, new(1, 15, Height / 2), exterior: false)).IsTrue();
        await Assert.That(Region(result, new(26, 16, Height / 2), exterior: true)).IsTrue();
        await Assert.That(Region(result, new(20, 15, Height / 2), exterior: true)).IsTrue();

        var tracked = BrepOperations.ShellWithHistory(record, -Thickness, [wall]);
        await Assert.That(JsonSerializer.Serialize(tracked.Body)).IsEqualTo(JsonSerializer.Serialize(output));
        var history = tracked.History;
        history.ValidateCounts(new(output.Faces.Length, output.Edges.Length), [new(record.Faces.Length, record.Edges.Length)]);
        var stripIds = Enumerable.Range(0, result.Faces.Length).Where(i => IsCylinder(result.GetFace(new(i)), Radius)).ToArray();
        await Assert.That(stripIds.Length).IsEqualTo(2);
        var stripRanges = new List<(double Lower, double Upper)>();
        foreach (var index in stripIds)
        {
            var faceOrigin = history.Faces[index].Origins.Single();
            await Assert.That(faceOrigin.Kind).IsEqualTo(BrepHistoryFaceOriginKind.Face);
            await Assert.That(faceOrigin.Index).IsEqualTo(wall.Index);
            var rims = result.GetFaceEdgeIds(new(index)).Where(id => IsCircularRim(result.GetEdge(id))).ToArray();
            await Assert.That(rims.Length).IsEqualTo(2);
            var levels = rims.Select(id => EdgeLevel(result.GetEdge(id))).Order().ToArray();
            stripRanges.Add((levels[0], levels[1]));
            foreach (var rim in rims)
            {
                var level = EdgeLevel(result.GetEdge(rim));
                var origins = history.Edges[rim.Index].Origins;
                var uses = result.GetRadialEdgeUses(rim).ToArray();
                await Assert.That(uses.Length).IsEqualTo(2);
                await Assert.That(uses.Any(use => use.Face.Index == index)).IsTrue();
                if (Math.Abs(level) < 1e-8 || Math.Abs(level - Height) < 1e-8)
                {
                    var source = stock.GetFaceEdgeIds(wall).Single(id => IsCircularRim(stock.GetEdge(id)) &&
                        Math.Abs(EdgeLevel(stock.GetEdge(id)) - level) < 1e-8);
                    await Assert.That(result.GetEdge(rim).Interval).IsEqualTo(stock.GetEdge(source).Interval);
                    var origin = (BrepHistoryEdgeOrigin.Edge)origins.Single();
                    await Assert.That(origin.EdgeIndex).IsEqualTo(source.Index);
                }
                else
                {
                    await Assert.That(origins.Length).IsEqualTo(0);
                }
            }
        }
        var ordered = stripRanges.OrderBy(strip => strip.Lower).ToArray();
        await Assert.That(ordered[0].Lower).IsEqualTo(0).Within(1e-8);
        await Assert.That(ordered[0].Upper).IsEqualTo(Thickness).Within(1e-8);
        await Assert.That(ordered[1].Lower).IsEqualTo(Height - Thickness).Within(1e-8);
        await Assert.That(ordered[1].Upper).IsEqualTo(Height).Within(1e-8);
        var offsetFaces = history.Faces.SelectMany(face => face.Origins)
            .Where(origin => origin.Kind == BrepHistoryFaceOriginKind.Offset).Select(origin => origin.Index).Order().ToArray();
        await Assert.That(offsetFaces.SequenceEqual(Enumerable.Range(0, stock.Faces.Length).Where(i => i != wall.Index))).IsTrue();
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(snapshot);
    }

    /// <summary>Preserves the separate top-cap opening and its radially expanded inner bore.</summary>
    [Test]
    public async Task Should_keep_the_planar_opening_as_a_separate_shell_construction()
    {
        var (record, stock, _, top) = CreateStock();
        var opened = BrepOperations.Shell(record, -Thickness, [top]);
        var result = BrepConverter.ToKernel(opened, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var cavity = (35 * 25 - Math.PI * (Radius + Thickness) * (Radius + Thickness)) * (Height - Thickness);
        await Assert.That(result.GetVolume(1e-9)).IsEqualTo(stock.GetVolume(1e-9) - cavity).Within(1e-6);
        var faces = result.Faces.ToArray();
        await Assert.That(faces.Any(face => IsCylinder(face, Radius))).IsTrue();
        await Assert.That(faces.Any(face => IsCylinder(face, Radius + Thickness))).IsTrue();
    }

    /// <summary>Refuses when the circular opening touches the inset planar wall.</summary>
    [Test]
    public async Task Should_refuse_a_bore_tangent_to_the_inset_wall()
    {
        var (record, stock, wall, _) = CreateStock(centerX: Radius + Thickness);
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(() => BrepOperations.Shell(record, -Thickness, [wall])).Throws<BrepOffsetWallsTouchException>();
    }

    private static (BrepRecord Record, Brep Stock, BrepFaceId Wall, BrepFaceId Top) CreateStock(double centerX = 20)
    {
        var outer = new PlanarProfileLoop([
            new ProfileLine(new(0, 0), new(40, 0)), new ProfileLine(new(40, 0), new(40, 30)),
            new ProfileLine(new(40, 30), new(0, 30)), new ProfileLine(new(0, 30), new(0, 0))]);
        var bore = new PlanarProfileLoop([new ProfileArc(new(centerX, 15), Radius, .37, -Math.Tau)]);
        var stock = BrepPrimitives.CreateProfilePrism(new(outer, [bore]), Frame3d.Identity, 0, Height);
        var wall = Enumerable.Range(0, stock.Faces.Length).Single(i => IsCylinder(stock.GetFace(new(i)), Radius));
        var top = Enumerable.Range(0, stock.Faces.Length).Single(i =>
            stock.GetFace(new(i)).Surface.ControlPoints.ToArray().All(point => Math.Abs(point.Z - Height) < 1e-8));
        return (BrepConverter.ToRecordWithRadialUses(stock), stock, new(wall), new(top));
    }

    private static bool IsCylinder(BrepFace face, double radius) =>
        face.SurfaceLabel is CylinderFaceLabel label && Math.Abs(label.Radius - radius) < 1e-8;

    private static bool IsCircularRim(BrepEdge edge) => edge.StartVertex.HasValue && edge.StartVertex == edge.EndVertex;
    private static double EdgeLevel(BrepEdge edge) => edge.Curve.Evaluate(edge.Interval.Min).Z;

    private static bool Region(Brep body, Point3d point, bool exterior)
    {
        var hit = body.ClassifyPoint(point, includeBoundary: false);
        return hit.Region is { } id && body.GetRegion(id).IsExterior == exterior &&
            (exterior || !body.GetRegion(id).IsVoid);
    }
}
