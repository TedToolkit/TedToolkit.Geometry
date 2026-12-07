// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts spatial solve grouping and writeback from SolidCraft's crates/sketch/src/wire_solve.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private const double WireAcceptance = 1e-6;
    private const double WireMinimumSegmentLength = 1e-9;

    /// <summary>Solves spatial constraints on wire points and rebuilds straight, circular, and spline geometry.</summary>
    /// <param name="request">The points, curves, coordinate spaces, fixed references, and constraints in stable index order.</param>
    /// <param name="cancellationToken">The token to observe while grouping, solving, and counting freedoms.</param>
    /// <returns>The fitted points, dimension measurements, degrees of freedom and failure diagnostics.</returns>
    /// <remarks>
    /// Rejected components retain their original positions. Independent feasible components still contribute their solved
    /// positions. Fixed positions and coincidences are reduced before the numerical solve. Segment endpoints must be distinct
    /// and at least 10⁻⁹ model units apart. Coordinates are finite and strictly inside ±10⁹ model units.
    /// A connected group may have up to 1,500 free coordinates and 3,000 residual rows. Numerical work is also bounded.
    /// An unresolved or incompatible fixed operand is omitted and its driving constraint is reported as failing.
    /// A point target seeds its coincidence class. The numerical solve tries to keep that position and retries
    /// without the target preference when required by the driving constraints. The target does not reduce reported freedom.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">A point, wire, relation operand, plane, or dimension value is invalid.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public static WireSolveResult3d SolveWires(WireSolveRequest3d request, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        ValidateWireGeometry(request, cancellationToken);
        var originalSplines = ValidateWireSplines(request, cancellationToken);
        var coincident = new CoordinateGroups(request.Points.Length);
        var bindings = new WireRelation[request.Constraints.Length];
        var failing = new SortedSet<int>();
        for (var index = 0; index < bindings.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var binding = BindWireRelation(request, index);
            bindings[index] = binding;
            if (!binding.Available && !binding.Constraint.IsDriven)
                failing.Add(index);
            if (binding.Available && binding.Constraint.Kind == WireConstraintKind.Coincident &&
                binding.Operands[0].IsFitPoint && binding.Operands[1].IsFitPoint)
                coincident.Join(binding.Operands[0].Point, binding.Operands[1].Point);
        }

        var roots = new int[request.Points.Length];
        var starts = new Point3d[roots.Length];
        var seen = new bool[roots.Length];
        var anchored = new bool[roots.Length];
        var rejected = new bool[roots.Length];
        for (var index = 0; index < roots.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var root = coincident.GetCoordinate(index).Root;
            roots[index] = root;
            if (!seen[root])
                starts[root] = request.Points[index];
            seen[root] = true;
        }

        var targetRoot = -1;
        if (request.PointTarget is { } target)
        {
            targetRoot = roots[target.Point];
            starts[targetRoot] = target.Position;
        }

        foreach (var binding in bindings)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!binding.Available || !TryReadWireAnchor(binding, out var point, out var position))
                continue;

            var root = roots[point];
            if (!anchored[root])
            {
                anchored[root] = true;
                starts[root] = position;
            }
            else if (WireOffset(starts[root], position).Length > WireAcceptance)
            {
                failing.Add(binding.Index);
                rejected[root] = true;
            }
        }

        var equations = new List<WireRelation>();
        var connectivity = new CoordinateGroups(roots.Length);
        var participates = new bool[roots.Length];
        foreach (var binding in bindings)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!binding.Available || binding.Constraint.IsDriven ||
                binding.Constraint.Kind is WireConstraintKind.Coincident or WireConstraintKind.Fix)
                continue;

            // Bind numerical operands to their coincidence classes. The authored
            // point indices are retained for measurement and ordered diagnostics.
            var equation = binding with
            {
                Operands = binding.Operands.Select(operand => operand.IsFitPoint ? WireOperand.Fit(roots[operand.Point]) : operand).ToArray(),
            };
            var first = equation.FitPoints.FirstOrDefault(root => !anchored[root], -1);
            if (first >= 0)
            {
                foreach (var root in equation.FitPoints)
                    if (!anchored[root])
                    {
                        connectivity.Join(first, root);
                        participates[root] = true;
                    }
                equations.Add(equation);
            }
            else if (equation.FitPoints.Any(root => rejected[root]) || WireResidual(equation, starts, [], []) > WireAcceptance)
            {
                failing.Add(equation.Index);
                foreach (var root in equation.FitPoints)
                    rejected[root] = true;
            }
        }

        var groups = new SortedDictionary<int, WireGroup>();
        var slots = new int[roots.Length];
        Array.Fill(slots, -1);
        var free = 0;
        for (var root = 0; root < roots.Length; root++)
        {
            if (!seen[root] || anchored[root])
                continue;

            cancellationToken.ThrowIfCancellationRequested();
            free += 3;
            if (!participates[root])
                continue;

            var groupRoot = connectivity.GetCoordinate(root).Root;
            if (!groups.TryGetValue(groupRoot, out var group))
            {
                group = new();
                groups.Add(groupRoot, group);
            }
            slots[root] = group.FreeRoots.Count;
            group.FreeRoots.Add(root);
        }

        foreach (var equation in equations)
        {
            var freeRoot = equation.FitPoints.First(root => !anchored[root]);
            var group = groups[connectivity.GetCoordinate(freeRoot).Root];
            group.Equations.Add(equation);
            group.Rows += equation.RowCount;
        }

        var budget = new WireWorkBudget();
        var solvedPoints = (Point3d[])starts.Clone();
        int? oversizedCoordinates = null;
        int? oversizedRows = null;
        var budgetExceeded = false;
        foreach (var group in groups.Values)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var width = group.FreeRoots.Count * 3;
            if (width > 1500 || group.Rows > 3000)
            {
                if (oversizedCoordinates is null || width > oversizedCoordinates)
                    (oversizedCoordinates, oversizedRows) = (width, group.Rows);
                Reject(group, reportEquations: false);
                continue;
            }

            if (group.Equations.Any(equation => equation.FitPoints.Any(root => rejected[root])))
            {
                Reject(group, reportEquations: true);
                continue;
            }

            var preferredSlot = targetRoot >= 0 && group.FreeRoots.Contains(targetRoot) ? slots[targetRoot] : -1;
            var pose = FitWireGroup(group, starts, slots, budget, cancellationToken, out var outOfWork, preferredSlot);
            if (preferredSlot >= 0 && pose is not null &&
                group.Equations.Any(equation => WireResidual(equation, starts, pose, slots) > WireAcceptance))
                pose = FitWireGroup(group, starts, slots, budget, cancellationToken, out outOfWork);
            budgetExceeded |= outOfWork;
            if (pose is null)
            {
                Reject(group, reportEquations: false);
                continue;
            }

            if (group.FreeRoots.Any(root => !IsWirePosition(WirePositionAt(pose, slots[root]))))
            {
                Reject(group, reportEquations: true);
                continue;
            }

            foreach (var equation in group.Equations)
                if (WireResidual(equation, starts, pose, slots) > WireAcceptance)
                    failing.Add(equation.Index);

            if (group.Equations.Any(equation => failing.Contains(equation.Index)))
            {
                Reject(group, reportEquations: false);
                continue;
            }

            group.Solution = pose;
            foreach (var root in group.FreeRoots)
                solvedPoints[root] = WirePositionAt(pose, slots[root]);
        }

        var invalidGeometry = false;
        var rebuiltArcs = new CircularArc3d[request.Arcs.Length];
        var rebuiltSplines = (BSplineCurve[])originalSplines.Clone();
        Span<Point3d> splineSites = request.Splines.IsEmpty ? [] : stackalloc Point3d[MaximumWireSplinePoints];
        var changed = true;
        while (changed)
        {
            cancellationToken.ThrowIfCancellationRequested();
            changed = false;
            foreach (var segment in request.Segments)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (WireOffset(OutputPoint(segment.Start, request.Points), OutputPoint(segment.End, request.Points)).Length >= WireMinimumSegmentLength)
                    continue;

                invalidGeometry = true;
                changed |= RejectRoot(roots[segment.Start]);
                changed |= RejectRoot(roots[segment.End]);
            }

            for (var index = 0; index < request.Arcs.Length; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var arc = request.Arcs[index];
                if (TryBuildWireArc(OutputPoint(arc.Start, request.Points), OutputPoint(arc.Through, request.Points),
                    OutputPoint(arc.End, request.Points), out rebuiltArcs[index]))
                    continue;

                invalidGeometry = true;
                changed |= RejectRoot(roots[arc.Start]);
                changed |= RejectRoot(roots[arc.Through]);
                changed |= RejectRoot(roots[arc.End]);
            }

            for (var index = 0; index < request.Splines.Length; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var spline = request.Splines[index];
                var stillOriginal = true;
                for (var point = 0; point < spline.Points.Length; point++)
                {
                    var address = spline.Points[point];
                    splineSites[point] = OutputPoint(address, request.Points);
                    stillOriginal &= splineSites[point] == request.Points[address];
                }

                var rebuilt = stillOriginal ? originalSplines[index]
                    : BuildWireSpline(splineSites[..spline.Points.Length], spline.ControlDegree, cancellationToken);
                if (rebuilt is not null)
                {
                    rebuiltSplines[index] = rebuilt;
                    continue;
                }

                invalidGeometry = true;
                foreach (var point in spline.Points)
                    changed |= RejectRoot(roots[point]);
            }

            foreach (var group in groups.Values)
                if (group.Solution is not null && group.Equations.Any(equation => equation.FitPoints.Any(root => rejected[root])))
                {
                    Reject(group, reportEquations: true);
                    changed = true;
                }
        }

        var output = new Point3d[roots.Length];
        for (var index = 0; index < output.Length; index++)
            output[index] = OutputPoint(index, request.Points);

        var succeeded = failing.Count == 0 && !oversizedCoordinates.HasValue && !budgetExceeded && !invalidGeometry;
        var complete = succeeded;
        foreach (var group in groups.Values)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (group.Solution is not { } pose)
                continue;

            if (CountWireRank(group, starts, pose, slots, budget, cancellationToken) is { } rank)
                free -= rank;
            else
                complete = false;
        }

        var measures = ImmutableArray.CreateBuilder<double?>(bindings.Length);
        foreach (var binding in bindings)
        {
            cancellationToken.ThrowIfCancellationRequested();
            measures.Add(MeasureWireDimension(binding, output));
        }

        return new(ImmutableArray.Create(output), ImmutableArray.Create(rebuiltArcs), ImmutableArray.Create(rebuiltSplines),
            [.. failing], measures.MoveToImmutable(), free, succeeded, complete, oversizedCoordinates, oversizedRows, budgetExceeded);

        Point3d OutputPoint(int index, ReadOnlySpan<Point3d> original) =>
            rejected[roots[index]] ? original[index] : solvedPoints[roots[index]];

        bool RejectRoot(int root)
        {
            if (rejected[root])
                return false;

            if (participates[root] && groups[connectivity.GetCoordinate(root).Root] is { Solution: not null } group)
                Reject(group, reportEquations: true);
            else
                rejected[root] = true;
            return true;
        }

        void Reject(WireGroup group, bool reportEquations)
        {
            foreach (var root in group.FreeRoots)
                rejected[root] = true;
            if (reportEquations)
                foreach (var equation in group.Equations)
                    failing.Add(equation.Index);
            group.Solution = null;
        }
    }

    private static bool TryReadWireAnchor(WireRelation binding, out int point, out Point3d position)
    {
        point = -1;
        position = default;
        if (binding.Constraint.Kind == WireConstraintKind.Fix)
        {
            point = binding.Operands[0].Point;
            position = binding.Constraint.Position;
            return true;
        }

        if (binding.Constraint.Kind != WireConstraintKind.Coincident)
            return false;

        var first = binding.Operands[0];
        var second = binding.Operands[1];
        if (first.IsFitPoint == second.IsFitPoint)
            return false;

        (point, position) = first.IsFitPoint ? (first.Point, second.Position) : (second.Point, first.Position);
        return true;
    }

    private static void ValidateWireGeometry(WireSolveRequest3d request, CancellationToken cancellationToken)
    {
        if (request.PointTarget is { } target && ((uint)target.Point >= (uint)request.Points.Length || !IsWirePosition(target.Position)))
            throw new ArgumentOutOfRangeException(nameof(request), "A point target needs a valid fit point and a position inside the spatial coordinate range.");

        var spaces = request.PointSpaces;
        if (!spaces.IsEmpty && spaces.Length != request.Points.Length)
            throw new ArgumentOutOfRangeException(nameof(request), "The point spaces must be empty or match the point count.");
        foreach (var space in spaces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)space > (uint)WireSpace3d.World)
                throw new ArgumentOutOfRangeException(nameof(request), "A point space is invalid.");
        }

        foreach (var point in request.Points)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!IsWirePosition(point))
                throw new ArgumentOutOfRangeException(nameof(request), "A spatial point is outside the supported coordinate range.");
        }

        foreach (var segment in request.Segments)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)segment.Start >= (uint)request.Points.Length || (uint)segment.End >= (uint)request.Points.Length ||
                WirePointSpace(spaces, segment.Start) != WirePointSpace(spaces, segment.End) ||
                WireOffset(request.Points[segment.Start], request.Points[segment.End]).Length < WireMinimumSegmentLength)
                throw new ArgumentOutOfRangeException(nameof(request), "A straight wire needs two valid, distinct fit points.");
        }

        foreach (var arc in request.Arcs)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)arc.Start >= (uint)request.Points.Length || (uint)arc.Through >= (uint)request.Points.Length ||
                (uint)arc.End >= (uint)request.Points.Length ||
                WirePointSpace(spaces, arc.Start) != WirePointSpace(spaces, arc.Through) ||
                WirePointSpace(spaces, arc.Start) != WirePointSpace(spaces, arc.End) ||
                !TryBuildWireArc(request.Points[arc.Start], request.Points[arc.Through], request.Points[arc.End], out _))
                throw new ArgumentOutOfRangeException(nameof(request), "An arc needs three valid fit points defining a circle in range.");
        }
    }

    private static WireSpace3d WirePointSpace(ReadOnlySpan<WireSpace3d> spaces, int point) =>
        spaces.IsEmpty ? WireSpace3d.Component : spaces[point];

    private static bool TryBuildWireArc(Point3d start, Point3d through, Point3d end, out CircularArc3d arc)
    {
        var b = WireOffset(through, start);
        var c = WireOffset(end, start);
        var firstChord = b.LengthSquared;
        var secondChord = c.LengthSquared;
        // Match wire.rs's rebuild threshold before using Core's exact arc constructor.
        const double MinimumChordSquared = WireMinimumSegmentLength * WireMinimumSegmentLength;
        arc = default;
        return firstChord >= MinimumChordSquared && secondChord >= MinimumChordSquared &&
            b.Cross(c).LengthSquared >= MinimumChordSquared * firstChord * secondChord &&
            CircularArc3d.TryCreateThroughPoints(start, through, end, out arc) &&
            arc.Circle.Radius is > WireMinimumSegmentLength and < MaximumCoordinate;
    }

    private static bool IsWirePosition(Point3d point) => Math.Abs(point.X) < MaximumCoordinate &&
        Math.Abs(point.Y) < MaximumCoordinate && Math.Abs(point.Z) < MaximumCoordinate;

    private static Vector3d WireOffset(Point3d point, Point3d from) => new(point.X - from.X, point.Y - from.Y, point.Z - from.Z);

    private static Point3d WirePositionAt(ReadOnlySpan<double> coordinates, int slot) =>
        new(coordinates[3 * slot], coordinates[3 * slot + 1], coordinates[3 * slot + 2]);

    private sealed class WireGroup
    {
        public List<int> FreeRoots { get; } = [];
        public List<WireRelation> Equations { get; } = [];
        public int Rows { get; set; }
        public double[]? Solution { get; set; }
    }
}
