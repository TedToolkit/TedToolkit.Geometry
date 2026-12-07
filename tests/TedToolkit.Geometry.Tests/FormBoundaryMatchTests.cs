using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FormBoundaryMatchTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly SurfaceDerivatives3d Flat = new(default, X, Y, default, default, default);
    private static readonly SurfaceDerivatives3d Tilted = Flat with { DerivativeV = new(0, 1, 1) };
    private static readonly SurfaceDerivatives3d Curved = Flat with
    {
        DerivativeUU = new(0, 0, .5), DerivativeUV = new(0, 0, .125), DerivativeVV = new(0, 0, .25),
    };
    private static readonly BoundaryMatchTarget Simple = new(new(9, 3, -2), X, Z, Flat);
    private static readonly BoundaryMatchStation Free = new(new(0, 1), false);
    private static readonly BoundaryMatchStation Locked = Free with { LocksPosition = true };
    private static readonly BoundaryMatchStation Differential = Locked with { HasDifferential = true };
    private static readonly BoundaryMatchInfluence Position = new(1);
    private static readonly BoundaryMatchInfluence V = new(0, V: 1);

    [Test]
    public async Task Should_match_native_periodic_stations_and_preserve_the_original_callback_exception()
    {
        var native = await ReadNative();
        await SplineSpaceTests.Match([Search(.3, .9, .5), Search(.8, .4, -.65), Search(.8, .1, .4)], native["closest"],
            "directed periodic station search");
        var failure = new InvalidOperationException("The support station is missing.");
        InvalidOperationException? intercepted = null;
        try
        {
            FormBoundaryMatch3d.FindClosestStation(default, 0, 1, _ => throw failure, (Point3d point) => point);
        }
        catch (InvalidOperationException caught)
        {
            intercepted = caught;
        }
        await Assert.That(ReferenceEquals(intercepted, failure)).IsTrue();
        await Assert.That(FormBoundaryMatch3d.TryContinueQuadraticRow(new(4, 0, 0), new(1, 0, 0), default, out var continued)).IsTrue();
        await SplineSpaceTests.Match([
            continued.X, continued.Y, continued.Z,
            Flag(FormBoundaryMatch3d.CanRetainStation(default, new(.001, 0, 0), .01)),
            Flag(FormBoundaryMatch3d.CanRetainStation(default, new(.0011, 0, 0), .01)),
            Flag(!FormBoundaryMatch3d.TryContinueQuadraticRow(new(double.NaN, 0, 0), default, default, out _)),
        ], native["continuation"], "quadratic extension and station retention");

        static double Search(double location, double start, double sweep) =>
            FormBoundaryMatch3d.FindClosestStation(new(location, 0, 0), start, sweep, t => t, t => new(t, 0, 0));
    }

    [Test]
    public async Task Should_measure_oriented_native_curvature_and_accept_corners_without_differentials()
    {
        var native = await ReadNative();
        var target = Simple with { Position = new(0, 0, 2) };
        await Assert.That(FormBoundaryMatchOperations.TryMeasureResidual(Portable(Curved), Portable(target), BoundaryMatchContinuity.Curvature,
            4, out var measured)).IsTrue();
        await SplineSpaceTests.Match(Values(measured), native["residual-curved"], "mixed curvature influences");
        await Assert.That(FormBoundaryMatch3d.TryMeasureResidual(Tilted, target, BoundaryMatchContinuity.TangentPlane, 4,
            out var angle)).IsTrue();
        await SplineSpaceTests.Match(Values(angle), native["residual-angle"], "tilted plane");
        var flipped = Curved with { DerivativeV = Y.Scale(-1), DerivativeUV = Curved.DerivativeUV.Scale(-1) };
        await Assert.That(FormBoundaryMatch3d.TryMeasureResidual(Curved, target with { Support = flipped }, BoundaryMatchContinuity.Curvature, 4,
            out var orientation)).IsTrue();
        await SplineSpaceTests.Match(Values(orientation), native["residual-flipped"], "opposite support parameter orientation");
        var singular = Flat with { DerivativeV = X };
        await Assert.That(FormBoundaryMatch3d.TryMeasureResidual(singular, target with { IsCorner = true }, BoundaryMatchContinuity.Curvature, 4,
            out var corner)).IsTrue();
        await SplineSpaceTests.Match(Values(corner), native["residual-corner"], "corner position only");
        await SplineSpaceTests.Match([
            Flag(!FormBoundaryMatch3d.TryMeasureResidual(singular, target, BoundaryMatchContinuity.TangentPlane, 4, out _)),
            Flag(!FormBoundaryMatch3d.TryMeasureResidual(Curved, target with { Support = singular }, BoundaryMatchContinuity.Curvature, 4, out _)),
            Flag(!FormBoundaryMatch3d.TryMeasureResidual(Curved, target, BoundaryMatchContinuity.TangentPlane, -1, out _)),
            Flag(!FormBoundaryMatch3d.TryMeasureResidual(Curved, target, (BoundaryMatchContinuity)3, 4, out _)),
        ], native["residual-refusals"], "invalid source and support differentials");
    }

    [Test]
    public async Task Should_slider_match_only_the_normal_plane_and_keep_locked_vertices_fixed_to_the_target()
    {
        var native = await ReadNative();
        var status = Solve(Free, Simple, Flat, [Position], BoundaryMatchContinuity.Position, 0, out var slide);
        await Assert.That(status).IsEqualTo(BoundaryMatchSolveStatus.Success);
        await SplineSpaceTests.Match(Values(slide[0]), native["slides"], "interior station slide");
        await Assert.That(slide[0].X).IsEqualTo(0);
        var station = new BoundaryMatchSampleRecord(Locked, Portable(Simple), Portable(Flat), Portable(Flat));
        status = FormBoundaryMatchOperations.SolveStep([station], [Position], 1, BoundaryMatchContinuity.Position, 0, 4, out var fixedControls);
        await Assert.That(status).IsEqualTo(BoundaryMatchSolveStatus.Success);
        var fixedControl = fixedControls[0];
        await SplineSpaceTests.Match([fixedControl.X, fixedControl.Y, fixedControl.Z], native["fixed"], "locked station in record coordinates");
        status = Solve(Free, Simple with { IsCorner = true }, Flat, [Position], BoundaryMatchContinuity.Curvature, 0, out var corner);
        await Assert.That(status).IsEqualTo(BoundaryMatchSolveStatus.Success);
        await SplineSpaceTests.Match(Values(corner[0]), native["fixed"], "corner locks all coordinates");
    }

    [Test]
    public async Task Should_reflect_paired_controls_and_distinguish_conflicting_constraints()
    {
        var native = await ReadNative();
        await Assert.That(BoundaryMatchMirror.TryCreate([1, 0], 0, out var mirror)).IsTrue();
        var status = Solve(Locked, Simple, Flat, [Position, default], BoundaryMatchContinuity.Position, 0, out var pair, mirror);
        await Assert.That(status).IsEqualTo(BoundaryMatchSolveStatus.Success);
        await SplineSpaceTests.Match(pair.SelectMany(Values).ToArray(), native["mirrored"], "reflected pair");
        await Assert.That(pair[1]).IsEqualTo(pair[0] with { X = -pair[0].X });
        await Assert.That(BoundaryMatchMirror.TryCreate([0], 0, out var fixedPlane)).IsTrue();
        var conflict = Solve(Locked, Simple, Flat, [Position], BoundaryMatchContinuity.Position, 0, out var absent, fixedPlane);
        var unreachable = Solve(Locked, Simple, Flat, [default], BoundaryMatchContinuity.Position, 0, out _);
        var noRows = Solve(Locked, Simple with { Position = default }, Flat, [default], BoundaryMatchContinuity.Position, 0, out _);
        var invalid = FormBoundaryMatch3d.SolveStep([new(Locked, Simple, Flat, Flat)], [Position], 1, BoundaryMatchContinuity.Position, 0,
            1e-7, out _);
        await Assert.That(conflict).IsEqualTo(BoundaryMatchSolveStatus.SymmetryConflict);
        await Assert.That(unreachable).IsEqualTo(BoundaryMatchSolveStatus.UnreachableConstraint);
        await Assert.That(noRows).IsEqualTo(BoundaryMatchSolveStatus.NoUsableConstraints);
        await Assert.That(invalid).IsEqualTo(BoundaryMatchSolveStatus.InvalidInput);
        await Assert.That(absent).IsEmpty();
        await SplineSpaceTests.Match([
            Flag(conflict != BoundaryMatchSolveStatus.Success), Flag(unreachable != BoundaryMatchSolveStatus.Success),
            Flag(noRows != BoundaryMatchSolveStatus.Success), Flag(invalid != BoundaryMatchSolveStatus.Success),
            Flag(!BoundaryMatchMirror.TryCreate([1, 1], 0, out _)), Flag(!BoundaryMatchMirror.TryCreate([0], 3, out _)),
        ], native["solve-refusals"], "solver and reciprocity checks");
    }

    [Test]
    [Arguments("tangent", 1)]
    [Arguments("tangent-reversed", -1)]
    public async Task Should_apply_native_geometric_tangency_and_transverse_direction_preferences(string name, int sign)
    {
        var native = await ReadNative();
        var target = Simple with { Position = default };
        var station = Differential with { DirectionSign = sign };
        var status = Solve(station, target, Tilted, [Position, V], BoundaryMatchContinuity.TangentPlane, 0, out var step);
        await Assert.That(status).IsEqualTo(BoundaryMatchSolveStatus.Success);
        await SplineSpaceTests.Match(step.SelectMany(Values).ToArray(), native[name], name);
        var updated = Tilted.DerivativeV.Add(step[1]);
        await Assert.That(Math.Abs(updated.Z)).IsLessThan(1e-9);
        await Assert.That(sign * updated.Y).IsGreaterThan(.99);
    }

    [Test]
    public async Task Should_match_each_native_curvature_component_and_skip_qualified_inactive_directions()
    {
        var native = await ReadNative();
        var support = Flat with { DerivativeUU = Z.Scale(2), DerivativeUV = Z.Scale(.25), DerivativeVV = Z.Scale(-.5) };
        var target = Simple with { Position = default, Support = support };
        var status = Solve(Differential, target, Flat, [Position, V, new(0, UU: 1), new(0, UV: 1), new(0, VV: 1)],
            BoundaryMatchContinuity.Curvature, 0, out var step);
        await Assert.That(status).IsEqualTo(BoundaryMatchSolveStatus.Success);
        await SplineSpaceTests.Match(step.SelectMany(Values).ToArray(), native["curvature"], "three curvature tensor terms");
        var source = Flat with { DerivativeUU = step[2], DerivativeUV = step[3], DerivativeVV = step[4] };
        await Assert.That(FormBoundaryMatch3d.TryMeasureResidual(source, target, BoundaryMatchContinuity.Curvature, 4, out var measured)).IsTrue();
        await Assert.That(measured.RelativeCurvature).IsLessThan(1e-9);
        status = Solve(Differential, target, support with { DerivativeUU = Z.Scale(2.0001) }, [Position, V],
            BoundaryMatchContinuity.Curvature, .05, out var tiny);
        await Assert.That(status).IsEqualTo(BoundaryMatchSolveStatus.Success);
        await SplineSpaceTests.Match(tiny.SelectMany(Values).ToArray(), native["qualified"], "already qualified directions");
    }

    private static BoundaryMatchSolveStatus Solve(BoundaryMatchStation station, BoundaryMatchTarget target, SurfaceDerivatives3d current,
        ReadOnlySpan<BoundaryMatchInfluence> influences, BoundaryMatchContinuity continuity, double tolerance,
        out Vector3d[] displacements, BoundaryMatchMirror? mirror = null) =>
        FormBoundaryMatch3d.SolveStep([new(station, target, Flat, current)], influences, influences.Length, continuity, tolerance, 4,
            out displacements, mirror);

    private static SurfaceDerivativesRecord Portable(SurfaceDerivatives3d jet) =>
        new(new(jet.Position.X, jet.Position.Y, jet.Position.Z), Portable(jet.DerivativeU), Portable(jet.DerivativeV),
            Portable(jet.DerivativeUU), Portable(jet.DerivativeUV), Portable(jet.DerivativeVV));

    private static BoundaryMatchTargetRecord Portable(BoundaryMatchTarget target) => new(
        new(target.Position.X, target.Position.Y, target.Position.Z), Portable(target.Tangent), Portable(target.Normal),
        Portable(target.Support), target.IsCorner);

    private static Coordinate3 Portable(Vector3d vector) => new(vector.X, vector.Y, vector.Z);
    private static double[] Values(Vector3d vector) => [vector.X, vector.Y, vector.Z];
    private static double[] Values(BoundaryMatchResidual residual) => [residual.Position, residual.TangentAngleDegrees, residual.RelativeCurvature];
    private static double Flag(bool condition) => condition ? 1 : 0;

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("form_boundary_match", "TEDTOOLKIT_FORM_BOUNDARY_MATCH_REFERENCE");
}
