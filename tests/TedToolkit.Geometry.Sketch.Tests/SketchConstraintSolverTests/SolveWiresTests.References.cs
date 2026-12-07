using Kind = TedToolkit.Geometry.Sketch.WireConstraintKind;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed partial class SolveWiresTests
{
    /// <summary>Uses an included edge's endpoint, supporting line and a circular edge without adding movable points.</summary>
    [Test]
    public async Task Should_bind_spatial_constraints_to_included_model_geometry()
    {
        var native = Read("included-edge-end-line-and-circle");
        Point3d[] points = [new(1, 2, 12), new(30, 5, 15), new(3, 25, 31)];
        var start = new Point3d(0, 0, 10);
        var end = new Point3d(50, 0, 10);
        var circle = new Circle3d(default(Frame3d).Translate(new(0, 0, 30)), 20);
        WireReference3d[] references =
        [
            WireReference3d.FromPoint(start), WireReference3d.FromLine(start, end),
            WireReference3d.FromCircle(circle), WireReference3d.FromPoint(end),
        ];
        var result = SketchConstraintSolver.SolveWires(new WireSolveRequest3d(points)
        {
            Segments = [new(0, 1)],
            References = references,
            Constraints =
            [
                new(Kind.Coincident, 0, 0) { SecondIsReference = true },
                new(Kind.PointOnLine, 1, 1) { SecondIsReference = true },
                new(Kind.PointOnArc, 2, 2) { SecondIsReference = true },
                new(Kind.Distance, 3, 1) { FirstIsReference = true, Value = 10 },
            ],
        });

        await MatchReport(result, native);
        await MatchPoints(result, native);
        await MatchDimensions(result, native);
        await Assert.That(result.Points.Length).IsEqualTo(points.Length);
        await Assert.That(points[0]).IsEqualTo(new Point3d(1, 2, 12));
    }

    /// <summary>Maps the current planar geometry through a tilted frame and reports missing placement on the same slots.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_bind_placed_planar_points_and_curves(bool placed)
    {
        var native = Read(placed ? "fixed-planar-point-line-circle-and-arc" : "unplaced-planar-references");
        SketchPoint2d[] flatPoints =
        [
            new(new(5, 5)), new(new(0, 20)), new(new(10, 20)), new(new(40, 0)),
            new(new(70, 0)), new(new(76, 0)), new(new(70, 6)),
        ];
        var planar = SketchConstraintSolver.Solve(new SketchSolveRequest2d(flatPoints)
        {
            Segments = [new(1, 2)], Circles = [new(3, 8)], Arcs = [new(4, 5, 6)],
        });
        if (!Frame3d.TryCreate(new(0, 0, 10), new(1, 0, 0), new(0, 0, 1), out var inclined))
            throw new InvalidOperationException("The test frame is orthonormal.");

        Frame3d? frame = placed ? inclined : null;
        WireReference3d[] references =
        [
            WireReference3d.FromPlanarPoint(planar.Points[0].Position, frame),
            WireReference3d.FromPlanarCurve(planar, new(SketchCurveKind2d.Segment, 0), frame),
            WireReference3d.FromPlanarCurve(planar, new(SketchCurveKind2d.Circle, 0), frame),
            WireReference3d.FromPlanarCurve(planar, new(SketchCurveKind2d.Arc, 0), frame),
        ];
        Point3d[] points = [new(4, 6, 30), new(3, 22, 31), new(45, 3, 14), new(62, 5, 9)];
        var result = SketchConstraintSolver.SolveWires(new WireSolveRequest3d(points)
        {
            Segments = [new(0, 1)],
            References = references,
            Constraints =
            [
                new(Kind.Coincident, 0, 0) { SecondIsReference = true },
                new(Kind.PointOnLine, 1, 1) { SecondIsReference = true },
                new(Kind.PointOnArc, 2, 2) { SecondIsReference = true },
                new(Kind.PointOnArc, 3, 3) { SecondIsReference = true },
            ],
        });

        await Assert.That(planar.Succeeded).IsTrue();
        await MatchReport(result, native);
        await MatchPoints(result, native);
        await Assert.That(planar.Points.SequenceEqual(flatPoints)).IsTrue();
    }

    /// <summary>Fits a model face only when the same stable reference slot has a resolved plane.</summary>
    [Test]
    public async Task Should_resolve_a_model_face_without_replacing_its_constraint()
    {
        var nativeMissing = Read("unresolved-component-face-plane");
        var nativeResolved = Read("resolved-component-face-plane");
        Point3d[] points = [new(10, 0, 10), new(3, 4, 20)];
        WireReference3d[] references = [WireReference3d.Unresolved(WireReferenceKind.ModelPlane)];
        WireConstraint3d[] constraints =
        [
            new(Kind.OnPlane, 0) { PlaneReference = 0 },
            new(Kind.OnPlane, 1) { Plane = new(default, new(0, 0, 1)) },
        ];
        var missing = SketchConstraintSolver.SolveWires(new WireSolveRequest3d(points) { References = references, Constraints = constraints });
        var normal = 1 / Math.Sqrt(2);
        references[0] = WireReference3d.FromModelPlane(new(new(0, 0, 5), new(normal, 0, normal)));
        var resolved = SketchConstraintSolver.SolveWires(new WireSolveRequest3d(points) { References = references, Constraints = constraints });

        await MatchReport(missing, nativeMissing);
        await MatchPoints(missing, nativeMissing);
        await MatchReport(resolved, nativeResolved);
        await MatchPoints(resolved, nativeResolved);
    }

    /// <summary>Rejects a component face plane for a world-space wire and still solves a separate world origin-plane relation.</summary>
    [Test]
    public async Task Should_report_an_incompatible_coordinate_space_for_a_model_plane()
    {
        var native = Read("world-wire-cannot-use-a-component-face-plane");
        var normal = 1 / Math.Sqrt(2);
        Point3d[] points = [new(10, 0, 10), new(3, 4, 20)];
        var result = SketchConstraintSolver.SolveWires(new WireSolveRequest3d(points)
        {
            PointSpaces = [WireSpace3d.World, WireSpace3d.World],
            References = [WireReference3d.FromModelPlane(new(new(0, 0, 5), new(normal, 0, normal)))],
            Constraints =
            [
                new(Kind.OnPlane, 0) { PlaneReference = 0 },
                new(Kind.OnPlane, 1) { Plane = new(default, new(0, 0, 1)) },
            ],
        });

        await MatchReport(result, native);
        await MatchPoints(result, native);
    }

    /// <summary>Leaves a reference measurement undefined while its model plane is unavailable.</summary>
    [Test]
    public async Task Should_leave_an_unavailable_driven_plane_distance_unmeasured()
    {
        var native = Read("unavailable-driven-plane-distance");
        Point3d[] points = [new(10, 0, 10)];
        var result = SketchConstraintSolver.SolveWires(new WireSolveRequest3d(points)
        {
            References = [WireReference3d.Unresolved(WireReferenceKind.ModelPlane)],
            Constraints = [new(Kind.PlaneDistance, 0) { PlaneReference = 0, IsDriven = true, Value = 9 }],
        });

        await MatchReport(result, native);
        await MatchPoints(result, native);
        await MatchDimensions(result, native);
    }

    /// <summary>Retains the prior fit points of a group that reads an anchor rejected after its external source moved.</summary>
    [Test]
    public async Task Should_rollback_motion_that_depends_on_a_rejected_external_anchor()
    {
        var native = Read("shifted-reference-conflicts-with-an-anchor");
        Point3d[] points = [new(0, 0, 0), new(5, 0, 0), new(3, 4, 20)];
        var result = SketchConstraintSolver.SolveWires(new WireSolveRequest3d(points)
        {
            References = [WireReference3d.FromPoint(new(10, 0, 0))],
            Constraints =
            [
                new(Kind.Coincident, 0, 0) { SecondIsReference = true }, Fix(0, default),
                new(Kind.AxisDistance, 0, 1) { Axis = WireAxis3d.X, Value = 5 },
                new(Kind.OnPlane, 2) { Plane = new(default, new(0, 0, 1)) },
            ],
        });

        await MatchReport(result, native);
        await MatchPoints(result, native);
    }
}
