using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private static ImmutableArray<SketchCircle2d> SolveCircles(ImmutableArray<SketchCircle2d> circles,
        ReadOnlySpan<CircleConstraint2d> constraints, CoordinateGroups x, CoordinateGroups y, int pointCount,
        List<ExactRelation> exactRelations, SolveDiagnostics diagnostics, CancellationToken cancellationToken,
        out bool[]? fixedCenters, out int freedom,
        out CoordinateGroups? radiusGroups, out bool inconsistent, bool[]? heldRadii = null)
    {
        fixedCenters = null;
        radiusGroups = null;
        freedom = 0;
        inconsistent = false;
        if (circles.IsEmpty && constraints.IsEmpty)
            return circles;

        var radii = new CoordinateGroups(circles.Length);
        foreach (var circle in circles)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)circle.Center >= (uint)pointCount || !(circle.Radius >= ResidualTolerance && circle.Radius <= MaximumCoordinate))
                throw new ArgumentOutOfRangeException(nameof(SketchSolveRequest2d.Circles), "A circle needs a known center and a radius in the supported range.");

            if (circle.IsFixed)
                (fixedCenters ??= new bool[pointCount])[circle.Center] = true;
        }

        for (var index = 0; index < constraints.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var constraint = constraints[index];
            var owner = new SketchConstraintRef2d(SketchConstraintFamily2d.Circle, index);
            if ((uint)constraint.First >= (uint)circles.Length)
                throw new ArgumentOutOfRangeException(nameof(SketchSolveRequest2d.CircleConstraints), "A constraint refers to an unknown circle.");

            switch (constraint.Kind)
            {
                case CircleConstraintKind.Radius:
                case CircleConstraintKind.Diameter:
                    if (!(constraint.Value >= 0 && constraint.Value <= MaximumCoordinate))
                        throw new ArgumentOutOfRangeException(nameof(SketchSolveRequest2d.CircleConstraints), "A driving dimension is outside the supported range.");
                    exactRelations.Add(new(ExactAxis.Radius, constraint.First, -1, owner, constraint.Value, DimensionScale(constraint.Kind)));
                    continue;
                case CircleConstraintKind.Concentric:
                case CircleConstraintKind.EqualRadius:
                    if ((uint)constraint.Second >= (uint)circles.Length)
                        throw new ArgumentOutOfRangeException(nameof(SketchSolveRequest2d.CircleConstraints), "A constraint refers to an unknown second circle.");
                    break;
                default:
                    throw new ArgumentOutOfRangeException(nameof(SketchSolveRequest2d.CircleConstraints), "The circle constraint kind is unsupported.");
            }

            if (constraint.Kind == CircleConstraintKind.EqualRadius)
            {
                exactRelations.Add(new(ExactAxis.Radius, constraint.First, constraint.Second, owner));
                radii.Join(constraint.First, constraint.Second, owner);
            }
            else
            {
                var first = circles[constraint.First].Center;
                var second = circles[constraint.Second].Center;
                exactRelations.Add(new(ExactAxis.Position, first, second, owner));
                x.Join(first, second, owner);
                y.Join(first, second, owner);
            }
        }

        for (var index = 0; index < circles.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var circle = circles[index];
            radii.Include(index, circle.Radius, circle.IsFixed || heldRadii?[index] == true, ResidualTolerance);
        }

        var conflictingAnchors = radii.ReportAnchorConflicts(diagnostics, cancellationToken);
        // In each group, radius rows measure r and diameter rows measure 2r.
        // Minimizing their squared residuals gives a weighted mean for the shared radius.
        var weights = new double[circles.Length];
        var weightedValues = new double[circles.Length];
        foreach (var constraint in constraints)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var scale = DimensionScale(constraint.Kind);
            if (scale == 0)
                continue;

            var (root, _, _) = radii.GetCoordinate(constraint.First);
            weights[root] += scale * scale;
            weightedValues[root] += scale * constraint.Value;
        }

        var values = new double[circles.Length];
        for (var index = 0; index < circles.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var circle = circles[index];
            var (root, initial, freeMembers) = radii.GetCoordinate(index);
            if (circle.IsFixed || heldRadii?[index] == true)
            {
                values[index] = circle.Radius;
            }
            else if (freeMembers > 0 && weights[root] > 0)
            {
                values[index] = weightedValues[root] / weights[root];
            }
            else
            {
                values[index] = initial;
                if (freeMembers > 0 && root == index)
                    freedom++;
            }
        }

        inconsistent = conflictingAnchors;
        HashSet<int>? inconsistentDimensions = null;
        for (var index = 0; index < constraints.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var constraint = constraints[index];
            if (constraint.Kind == CircleConstraintKind.Concentric || radii.IsInconsistent(constraint.First))
                continue;

            var scale = DimensionScale(constraint.Kind);
            var error = constraint.Kind == CircleConstraintKind.EqualRadius
                ? values[constraint.First] - values[constraint.Second]
                : scale * values[constraint.First] - constraint.Value;
            if (Math.Abs(error) > ResidualTolerance)
            {
                diagnostics.Add(new(SketchConstraintFamily2d.Circle, index));
                (inconsistentDimensions ??= []).Add(constraint.First);
                inconsistent = true;
            }
        }

        if (inconsistentDimensions is not null)
            foreach (var index in inconsistentDimensions)
                radii.MarkInconsistent(index);

        var solution = ImmutableArray.CreateBuilder<SketchCircle2d>(circles.Length);
        for (var index = 0; index < circles.Length; index++)
        {
            var (root, _, freeMembers) = radii.GetCoordinate(index);
            if (freeMembers > 0 && weights[root] > 0)
                radii.SetFixedValue(root, values[index]);

            solution.Add(circles[index] with { Radius = Math.Max(ResidualTolerance, values[index]) });
        }

        radiusGroups = radii;

        return solution.MoveToImmutable();
    }

    private static double DimensionScale(CircleConstraintKind kind) => kind switch
    {
        CircleConstraintKind.Radius => 1,
        CircleConstraintKind.Diameter => 2,
        _ => 0,
    };
}
