using System.Text.Json;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class CurveContinuityTests
{
    private static readonly SketchConstraintRef2d Relation = new(SketchConstraintFamily2d.CurvePair, 0);
    private static readonly SketchCurveRef2d Line = new(SketchCurveKind2d.Segment, 0);

    /// <summary>Compares endpoint tangency, curvature continuity, and rejected poses against the pinned solver.</summary>
    [Test]
    public async Task Should_match_pinned_curve_continuity()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "curve_continuity.solidcraft.json");
        using var stream = File.OpenRead(path);
        var options = new JsonSerializerOptions(JsonSerializerOptions.Web);
        options.Converters.Add(new JsonStringEnumConverter<SketchCurveKind2d>());
        var reference = JsonSerializer.Deserialize<NativeReference>(stream, options)
            ?? throw new InvalidDataException("The native continuity reference is empty.");
        await Assert.That(reference.Commit).IsEqualTo("13a6beea21ffc0b256c746c4d794a2e9fa572c89");
        await Assert.That(reference.Cases.Length).IsEqualTo(10);

        foreach (var test in reference.Cases)
        {
            var (result, residual) = Solve(test);
            await Assert.That(result.DegreesOfFreedom).IsEqualTo(test.DegreesOfFreedom).Because(test.Name);
            await Assert.That(result.Points.Length).IsEqualTo(test.Positions.Length).Because(test.Name);
            for (var index = 0; index < test.Positions.Length; index++)
            {
                var point = result.Points[index].Position;
                await Assert.That(point.X).IsEqualTo(test.Positions[index][0]).Within(1e-7).Because(test.Name);
                await Assert.That(point.Y).IsEqualTo(test.Positions[index][1]).Within(1e-7).Because(test.Name);
            }

            if (result.Succeeded)
                await Assert.That(residual ?? double.PositiveInfinity).IsLessThanOrEqualTo(1e-9).Because(test.Name);
            else
                await Assert.That(result.FailingConstraints.Single()).IsEqualTo(Relation).Because(test.Name);
        }
    }

    /// <summary>Uses the exact ellipse tangent at an authored contact between a segment end and the ellipse interior.</summary>
    [Test]
    public async Task Should_use_the_exact_tangent_at_an_attached_ellipse_contact()
    {
        var ellipse = new SketchCurveRef2d(SketchCurveKind2d.Ellipse, 0);
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(5, 0), true), new(new(0, 2), true),
            new(new(4, 3)), new(new(4, -5), true)];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Ellipses = [new(0, 1, 2, IsFixed: true)],
            Segments = [new(2, 3)],
            PointConstraints = [new(PointConstraintKind.Vertical, 3, 4)],
            PointCurveConstraints = [new(PointCurveConstraintKind.OnCurve, 2, ellipse)],
            CurvePairConstraints = [new(CurvePairConstraintKind.Tangent, Line, ellipse)],
        });

        await Assert.That(result.DegreesOfFreedom).IsEqualTo(0);
        await Assert.That(result.Points[3].Position.Y).IsEqualTo(2).Within(1e-9);
    }

    /// <summary>Rejects a transverse line at an authored point in the interior of a conic span.</summary>
    [Test]
    public async Task Should_reject_a_crossing_at_an_attached_interior_conic_contact()
    {
        var conic = new SketchCurveRef2d(SketchCurveKind2d.Conic, 0);
        SketchPoint2d[] points = [new(new(-4, 0), true), new(new(0, 8), true), new(new(4, 0), true),
            new(new(0, 4), true), new(new(0, 6), true)];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Conics = [new(0, 1, 2, 0.5)],
            Segments = [new(3, 4)],
            PointCurveConstraints = [new(PointCurveConstraintKind.OnCurve, 3, conic)],
            CurvePairConstraints = [new(CurvePairConstraintKind.Tangent, Line, conic)],
        });

        await Assert.That(result.Succeeded).IsFalse();
        await Assert.That(result.FailingConstraints.Single()).IsEqualTo(Relation);
        await Assert.That(result.Points.SequenceEqual(points)).IsTrue();
    }

    private static (SketchSolveResult2d Result, double? Residual) Solve(NativeCase test)
    {
        var points = Array.ConvertAll(test.Points, point => new SketchPoint2d(new(point.X, point.Y), point.IsFixed));
        var segments = new List<SketchSegment2d>();
        var circles = new List<SketchCircle2d>();
        var arcs = new List<SketchArc2d>();
        var conics = new List<SketchConic2d>();
        var controls = new List<SketchControlSpline2d>();
        var fits = new List<SketchFitSpline2d>();
        var curves = new SketchCurveRef2d[test.Curves.Length];
        for (var index = 0; index < curves.Length; index++)
        {
            var binding = test.Curves[index];
            var sites = binding.Indices;
            var address = binding.Kind switch
            {
                SketchCurveKind2d.Segment => Register(segments, new(sites[0], sites[1])),
                SketchCurveKind2d.Circle => Register(circles, new(sites[0], binding.Radius, true)),
                SketchCurveKind2d.Arc => Register(arcs, new(sites[0], sites[1], sites[2])),
                SketchCurveKind2d.Conic => Register(conics, new(sites[0], sites[1], sites[2], 0.5)),
                SketchCurveKind2d.ControlSpline => Register(controls, new([.. sites], 2)),
                SketchCurveKind2d.FitSpline => Register(fits, new([.. sites]) { TangentHandles = [.. binding.Handles] }),
                _ => throw new InvalidDataException($"Unsupported fixture operand {binding.Kind}."),
            };
            curves[index] = new(binding.Kind, address);
        }

        var relations = new List<PointConstraint2d>();
        AddPointConstraint(test.Vertical, PointConstraintKind.Vertical);
        AddPointConstraint(test.Horizontal, PointConstraintKind.Horizontal);
        AddPointConstraint(test.Coincidence, PointConstraintKind.Coincident);
        PointCurveConstraint2d[] attachments = test.Attachment is { } attachment
            ? [new(PointCurveConstraintKind.OnCurve, attachment[0], curves[attachment[1]])] : [];
        var request = new SketchSolveRequest2d(points)
        {
            Segments = segments.ToArray(), Circles = circles.ToArray(), Arcs = arcs.ToArray(),
            Conics = conics.ToArray(), ControlSplines = controls.ToArray(), FitSplines = fits.ToArray(),
            PointConstraints = relations.ToArray(), PointCurveConstraints = attachments,
            CurvePairConstraints = [new(test.Smooth ? CurvePairConstraintKind.Smooth : CurvePairConstraintKind.Tangent, curves[0], curves[1])],
        };
        var result = SketchConstraintSolver.Solve(request);
        var solved = new SketchSolveRequest2d(result.Points.AsSpan())
        {
            Segments = result.Segments.AsSpan(), Circles = result.Circles.AsSpan(), Arcs = result.Arcs.AsSpan(),
            Conics = result.Conics.AsSpan(), ControlSplines = result.ControlSplines.AsSpan(), FitSplines = result.FitSplines.AsSpan(),
            PointConstraints = request.PointConstraints, PointCurveConstraints = request.PointCurveConstraints,
            CurvePairConstraints = request.CurvePairConstraints,
        };
        return (result, SketchConstraintSolver.GetConstraintResidual(solved, Relation));

        void AddPointConstraint(int[]? pair, PointConstraintKind kind)
        {
            if (pair is not null)
                relations.Add(new(kind, pair[0], pair[1]));
        }

        static int Register<T>(List<T> bindings, T binding)
        {
            var index = bindings.Count;
            bindings.Add(binding);
            return index;
        }
    }

    private sealed record NativePoint(double X, double Y, bool IsFixed);
    private sealed record NativeCurve(SketchCurveKind2d Kind, int[] Indices, int[] Handles, double Radius);
    private sealed record NativeCase(string Name, NativePoint[] Points, NativeCurve[] Curves, int[]? Vertical, int[]? Horizontal,
        int[]? Coincidence, int[]? Attachment, bool Smooth, int? DegreesOfFreedom, double[][] Positions);
    private sealed record NativeReference(string Commit, NativeCase[] Cases);
}
