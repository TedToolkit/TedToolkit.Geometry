using System.Text.Json;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class FreeformTangencyTests
{
    private static readonly SketchConstraintRef2d Relation = new(SketchConstraintFamily2d.CurvePair, 0);

    /// <summary>Compares automatic tangency to pinned SolidCraft solve outcomes.</summary>
    [Test]
    public async Task Should_match_pinned_automatic_tangency()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "freeform_tangency.solidcraft.json");
        using var stream = File.OpenRead(path);
        var options = new JsonSerializerOptions(JsonSerializerOptions.Web);
        options.Converters.Add(new JsonStringEnumConverter<SketchCurveKind2d>());
        options.Converters.Add(new JsonStringEnumConverter<PointConstraintKind>());
        var reference = JsonSerializer.Deserialize<NativeReference>(stream, options)
            ?? throw new InvalidDataException("The native tangency reference is empty.");
        await Assert.That(reference.Commit).IsEqualTo("13a6beea21ffc0b256c746c4d794a2e9fa572c89");
        await Assert.That(reference.Cases.Length).IsEqualTo(16);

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

    private static (SketchSolveResult2d Result, double? Residual) Solve(NativeCase test)
    {
        var points = Array.ConvertAll(test.Points, point => new SketchPoint2d(new(point.X, point.Y), point.IsFixed));
        var segments = new List<SketchSegment2d>();
        var circles = new List<SketchCircle2d>();
        var dimensions = new List<CircleConstraint2d>();
        var arcs = new List<SketchArc2d>();
        var conics = new List<SketchConic2d>();
        var ellipses = new List<SketchEllipse2d>();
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
                SketchCurveKind2d.Circle => Register(circles, new(sites[0], binding.Radius, binding.IsFixed)),
                SketchCurveKind2d.Arc => Register(arcs, new(sites[0], sites[1], sites[2])),
                SketchCurveKind2d.Conic => Register(conics, new(sites[0], sites[1], sites[2], 0.5)),
                SketchCurveKind2d.Ellipse => Register(ellipses, new(sites[0], sites[1], binding.Radius, binding.IsFixed)),
                SketchCurveKind2d.ControlSpline => Register(controls, new([.. sites], 2)),
                SketchCurveKind2d.FitSpline => Register(fits, new([.. sites])),
                _ => throw new InvalidDataException($"Unsupported fixture operand {binding.Kind}."),
            };
            if (binding.Kind == SketchCurveKind2d.Circle && !binding.IsFixed)
                dimensions.Add(new(CircleConstraintKind.Radius, address) { Value = binding.Radius });

            curves[index] = new(binding.Kind, address);
        }

        var request = new SketchSolveRequest2d(points)
        {
            Segments = segments.ToArray(), Circles = circles.ToArray(), Arcs = arcs.ToArray(),
            Conics = conics.ToArray(), Ellipses = ellipses.ToArray(),
            ControlSplines = controls.ToArray(), FitSplines = fits.ToArray(),
            PointConstraints = test.Alignment, CircleConstraints = dimensions.ToArray(),
            CurvePairConstraints = [new(CurvePairConstraintKind.Tangent, curves[0], curves[1])],
        };
        var result = SketchConstraintSolver.Solve(request);
        var solved = new SketchSolveRequest2d(result.Points.AsSpan())
        {
            Segments = result.Segments.AsSpan(), Circles = result.Circles.AsSpan(), Arcs = result.Arcs.AsSpan(),
            Conics = result.Conics.AsSpan(), Ellipses = result.Ellipses.AsSpan(),
            ControlSplines = result.ControlSplines.AsSpan(), FitSplines = result.FitSplines.AsSpan(),
            PointConstraints = request.PointConstraints, CircleConstraints = request.CircleConstraints,
            CurvePairConstraints = request.CurvePairConstraints,
        };
        return (result, SketchConstraintSolver.GetConstraintResidual(solved, Relation));

        static int Register<T>(List<T> bindings, T binding)
        {
            var index = bindings.Count;
            bindings.Add(binding);
            return index;
        }
    }

    private sealed record NativePoint(double X, double Y, bool IsFixed);
    private sealed record NativeCurve(SketchCurveKind2d Kind, int[] Indices, double Radius, bool IsFixed);
    private sealed record NativeCase(string Name, NativePoint[] Points, NativeCurve[] Curves,
        PointConstraint2d[] Alignment, int? DegreesOfFreedom, double[][] Positions);
    private sealed record NativeReference(string Commit, NativeCase[] Cases);
}
