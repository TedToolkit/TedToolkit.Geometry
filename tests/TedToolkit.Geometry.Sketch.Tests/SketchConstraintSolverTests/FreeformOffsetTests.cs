using System.Text.Json;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class FreeformOffsetTests
{
    [Test]
    public async Task Should_certify_ellipse_and_preserve_its_attached_addresses()
    {
        var native = NativeCase.Read("ellipse-refresh");
        var offset = new SketchFreeformOffset2d(new(new(SketchCurveKind2d.Ellipse, 0)));
        var before = Build(offset, Ellipse(10), -1);
        var oldFirst = before.Nodes[0];
        var constraints = new SketchSolveRequest2d
        {
            PointConstraints = [new(PointConstraintKind.Coincident, oldFirst, 2)],
        };
        if (!offset.TryRefresh(Ellipse(12), -1, before, constraints, out var after, out var solve))
            throw new InvalidOperationException("The offset update with a free attachment was refused.");

        await Match(before, native.Stages[0], closed: true);
        await Match(after, native.Stages[1], closed: true);
        var factor = after.DivisionsPerPiece / before.DivisionsPerPiece;
        await Assert.That(after.Output).IsEqualTo(before.Output);
        await Assert.That(factor).IsGreaterThanOrEqualTo(1);
        for (var index = 0; index < before.Nodes.Length; index++)
            await Assert.That(after.Nodes[index * factor]).IsEqualTo(before.Nodes[index]);
        await Assert.That(solve.Points[2].Position).IsEqualTo(after.Points[oldFirst].Position);
        await Assert.That(solve.Ellipses[0].IsFixed).IsFalse();
        await Assert.That(solve.DegreesOfFreedom).IsEqualTo(3);
    }

    [Test]
    [Arguments("reversed-conic", SketchCurveKind2d.Conic, false)]
    [Arguments("control-spline", SketchCurveKind2d.ControlSpline, true)]
    [Arguments("fit-spline", SketchCurveKind2d.FitSpline, true)]
    public async Task Should_certify_open_sources(string name, SketchCurveKind2d kind, bool forward)
    {
        var native = NativeCase.Read(name);
        var association = new SketchFreeformOffset2d(new(new(kind, 0), forward));
        var geometry = Build(association, Open(), forward ? -.5 : .5);
        await Match(geometry, native.Stages[0], closed: false);
    }

    [Test]
    public async Task Should_refuse_a_cusp_and_a_failed_attachment_without_replacing_the_accepted_snapshot()
    {
        var native = NativeCase.Read("refuses-cusp");
        var offset = new SketchFreeformOffset2d(new(new(SketchCurveKind2d.Ellipse, 0)));
        var previous = Build(offset, Ellipse(10, fixedAttachment: true), -1);
        var first = previous.Nodes[0];
        var constraints = new SketchSolveRequest2d
        {
            PointConstraints = [new(PointConstraintKind.Coincident, first, 2)],
        };
        var cusp = offset.TryBuild(Ellipse(10), 3, out var rejected);
        var accepted = offset.TryRefresh(Ellipse(12, fixedAttachment: true), -1, previous, constraints, out var updated, out var solve);
        await Assert.That(cusp).IsEqualTo(native.Accepted);
        await Assert.That(rejected is null && updated is null && solve is null).IsTrue();
        await Assert.That(accepted).IsFalse();
        await Assert.That(previous.Points[first].Position).IsEqualTo(new Point2d(11, 0));
        await Assert.That(previous.SolveAttachments(new()
        {
            PointConstraints = [new(PointConstraintKind.Coincident, first, 2)],
        }).Succeeded).IsTrue();
    }

    [Test]
    public async Task Should_refuse_nonsmooth_sources()
    {
        var association = new SketchFreeformOffset2d(new(new(SketchCurveKind2d.ControlSpline, 0)));
        var request = new SketchSolveRequest2d([new(new(0, 0)), new(new(4, 0)), new(new(4, 4))])
        {
            ControlSplines = [new([0, 1, 2], 1)],
        };
        var accepted = association.TryBuild(request, .5, out var geometry);
        await Assert.That(accepted).IsFalse();
        await Assert.That(geometry is null).IsTrue();
    }

    [Test]
    public async Task Should_append_new_fit_sites_during_refinement_and_keep_all_old_indices()
    {
        var offset = new SketchFreeformOffset2d(new(new(SketchCurveKind2d.Conic, 0)));
        var original = Build(offset, Open(), -1);
        SketchFreeformOffsetGeometry2d? refined = null;
        foreach (var major in new[] { 12d, 16d, 20d, 24d, 32d })
        {
            if (offset.TryRefresh(Open(major), -1, original, default, out var candidate, out _) &&
                candidate.DivisionsPerPiece > original.DivisionsPerPiece)
            {
                refined = candidate;
                break;
            }
        }

        var after = refined ?? throw new InvalidOperationException("The fixture did not cause dyadic refinement.");
        var factor = after.DivisionsPerPiece / original.DivisionsPerPiece;
        await Assert.That(after.Nodes.Length).IsEqualTo(1 + (original.Nodes.Length - 1) * factor);
        await Assert.That(after.Nodes.Where((_, index) => index % factor == 0).SequenceEqual(original.Nodes)).IsTrue();
        await Assert.That(after.Nodes.Where((_, index) => index % factor != 0).All(point => point >= original.Points.Length)).IsTrue();
    }

    [Test]
    public async Task Should_rebind_downstream_attachments_when_the_source_offset_gains_pieces()
    {
        var native = NativeCase.Read("downstream-refinement");
        var first = new SketchFreeformOffset2d(new(new(SketchCurveKind2d.Conic, 0)));
        var parent = Build(first, Open(attachment: true), -1);
        var second = new SketchFreeformOffset2d(new(parent.Output));
        if (!second.TryBuildFromUpstream(parent, -1, out var child))
            throw new InvalidOperationException("The offset of an offset was refused.");

        var role = (child.Nodes.Length - 1) / 2;
        var constraints = new SketchSolveRequest2d
        {
            PointConstraints = [new(PointConstraintKind.Coincident, child.Nodes[role], 3)],
            ConstraintOrder = [new(SketchConstraintFamily2d.Point, 0)],
        };
        SketchFreeformOffsetGeometry2d? grownParent = null;
        foreach (var major in new[] { native.Major, 16d, 20d, 24d, 32d })
        {
            if (first.TryRefresh(Open(major, attachment: true), -1, parent, default, out var grown, out _) &&
                grown.Nodes.Length > parent.Nodes.Length)
            {
                grownParent = grown;
                break;
            }
        }
        var newParent = grownParent ?? throw new InvalidOperationException("The upstream fixture did not gain pieces.");
        if (!second.TryRefreshFromUpstream(newParent, -1, child, constraints, out var updated, out var solved, out var rebound))
            throw new InvalidOperationException("The downstream update with an attachment was refused.");
        var factor = (updated.Nodes.Length - 1) / (child.Nodes.Length - 1);
        var map = rebound.PointConstraints[0];
        var order = rebound.ConstraintOrder[0];
        var incompatible = new SketchSolveRequest2d
        {
            PointConstraints = [new(PointConstraintKind.Coincident, child.Nodes[role], 0)],
        };
        var refused = !second.TryRefreshFromUpstream(newParent, -1, child, incompatible,
            out var abandoned, out var failed, out var abandonedRequest);
        var discarded = abandoned is null && failed is null && abandonedRequest.Points.IsEmpty;

        await Assert.That(native.Accepted).IsTrue();
        await Assert.That(native.SourcePieces[1]).IsGreaterThan(native.SourcePieces[0]);
        await Assert.That(updated.SourcePieceCount).IsGreaterThan(child.SourcePieceCount);
        await Assert.That(updated.Output).IsEqualTo(child.Output);
        await Assert.That(map.First).IsEqualTo(updated.Nodes[role * factor]);
        await Assert.That(map.First).IsNotEqualTo(child.Nodes[role]);
        await Assert.That(map.Second).IsEqualTo(3);
        await Assert.That(order).IsEqualTo(new SketchConstraintRef2d(SketchConstraintFamily2d.Point, 0));
        await Assert.That(solved.Points[3].Position).IsEqualTo(updated.Points[map.First].Position);
        await Assert.That(refused && discarded).IsTrue();
    }

    private static SketchSolveRequest2d Ellipse(double major, bool fixedAttachment = false) =>
        new(new SketchPoint2d[] { new(new(0, 0), true), new(new(major, 0)), new(new(11, 0), fixedAttachment) })
        {
            Ellipses = new SketchEllipse2d[] { new(0, 1, 5) },
        };

    private static SketchSolveRequest2d Open(double major = 10, bool attachment = false)
    {
        var w = Math.Sqrt(.5);
        SketchPoint2d[] points = [new(new(major, 0)), new(new(major, 5)), new(new(0, 5))];
        if (attachment)
            points = [.. points, new(new(10, 12))];
        return new(points)
        {
            Conics = new SketchConic2d[] { new(0, 1, 2, w / (1 + w)) },
            ControlSplines = new SketchControlSpline2d[] { new([0, 1, 2], 2) },
            FitSplines = new SketchFitSpline2d[] { new([0, 1, 2]) },
        };
    }

    private static SketchFreeformOffsetGeometry2d Build(SketchFreeformOffset2d association, SketchSolveRequest2d source,
        double distance) => association.TryBuild(source, distance, out var result)
        ? result
        : throw new InvalidOperationException($"The free-form offset of {association.Source} was refused.");

    private static async Task Match(SketchFreeformOffsetGeometry2d geometry, NativeStage native, bool closed)
    {
        var solved = geometry.SolveAttachments();
        await Assert.That(solved.Succeeded).IsTrue();
        await Assert.That(geometry.IsClosed).IsEqualTo(closed);
        await Assert.That(geometry.SourcePieceCount).IsEqualTo(native.Pieces);
        var curve = solved.GetFitSpline(geometry.Output.Index);
        await Assert.That(Distance(curve.Evaluate(curve.DomainStart), new(native.Start[0], native.Start[1], 0))).IsLessThan(1e-9);
        await Assert.That(Distance(curve.Evaluate(curve.DomainEnd), new(native.End[0], native.End[1], 0))).IsLessThan(1e-9);
        await Assert.That(geometry.Nodes.All(index => geometry.Points[index].IsFixed)).IsTrue();
        var maximumNormalError = 0d;
        var maximumNativeError = 0d;
        foreach (var witness in native.Witnesses)
        {
            maximumNormalError = Math.Max(maximumNormalError, Error(curve, new(witness[0], witness[1], 0)));
            maximumNativeError = Math.Max(maximumNativeError, Error(curve, new(witness[2], witness[3], 0)));
        }
        await Assert.That(maximumNormalError).IsLessThanOrEqualTo(SketchFreeformOffset2d.Tolerance);
        await Assert.That(maximumNativeError).IsLessThanOrEqualTo(2 * SketchFreeformOffset2d.Tolerance);

        static double Error(BSplineCurve curve, Point3d witness) =>
            curve.DropPoint(witness).Solution is { } foot ? Distance(foot.Point, witness) : double.PositiveInfinity;

        static double Distance(Point3d first, Point3d second) => double.Hypot(first.X - second.X, first.Y - second.Y);
    }

    private sealed record NativeStage(int Pieces, int Divisions, double[] Start, double[] End, double[][] Witnesses);

    private sealed record NativeCase(string Name, bool Accepted, NativeStage[] Stages)
    {
        public double Major { get; init; }

        [JsonPropertyName("source_pieces")]
        public int[] SourcePieces { get; init; } = [];

        public static NativeCase Read(string name)
        {
            var path = Path.Combine(AppContext.BaseDirectory, "Reference", "freeform_offsets.solidcraft.json");
            using var document = JsonDocument.Parse(File.ReadAllText(path));
            var cases = document.RootElement.GetProperty("cases").Deserialize<NativeCase[]>(
                new JsonSerializerOptions { PropertyNameCaseInsensitive = true })!;
            return cases.Single(item => item.Name == name);
        }
    }
}
