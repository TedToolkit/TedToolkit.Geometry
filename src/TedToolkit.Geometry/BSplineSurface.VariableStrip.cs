// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface_extend.rs::law_strip and surface_ruled.rs::affine, far_curves
// and Normal::solve with SolidCore's surface/ruled_strip.rs sample checks.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Extends one complete parameter side with straight rulings at a signed angle to the surface.</summary>
    /// <param name="side">One side of the active parameter rectangle.</param>
    /// <param name="distance">A positive ruling length below one million model units.</param>
    /// <param name="radians">Angle from the outward tangent toward the U × V normal, from −π/2 through π/2.</param>
    /// <param name="bodySize">Finite nonnegative model size for the displacement and fitting tolerances.</param>
    /// <param name="cancellationToken">Cancels ruling evaluation, fitting and refinement.</param>
    /// <returns>A separate strip following the increasing edge parameter in U, from the edge at V = 0 to the far curve at V = 1.</returns>
    /// <remarks>Sixteen stations identify translations and circular radial maps. Otherwise the far curve is fitted
    /// on the edge's spline basis. Deviation and folding are tested at 65 stations, without a between-sample guarantee.
    /// A closed rim keeps both ends of its chart and the transverse parameter stays linear.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The side, length, angle or size is invalid.</exception>
    /// <exception cref="NotSupportedException">A ruling frame is singular or the free fit exceeds its budget.</exception>
    /// <exception cref="ArithmeticException">Evaluation or fitting fails, or the strip folds.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BSplineSurface CreateExtensionStrip(SurfaceBoundarySides side, double distance, double radians, double bodySize,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!double.IsFinite(distance) || distance <= 0 || distance >= 1e6)
            throw new ArgumentOutOfRangeException(nameof(distance));
        var angle = RuledStripGeometry.GetRulingAngle(radians) ?? throw new ArgumentOutOfRangeException(nameof(radians));
        if (!double.IsFinite(bodySize) || bodySize < 0)
            throw new ArgumentOutOfRangeException(nameof(bodySize));

        var (fixedU, parameter, faceLeft) = side switch
        {
            SurfaceBoundarySides.MinimumU => (true, DomainU.Start, false),
            SurfaceBoundarySides.MaximumU => (true, DomainU.End, true),
            SurfaceBoundarySides.MinimumV => (false, DomainV.Start, true),
            SurfaceBoundarySides.MaximumV => (false, DomainV.End, false),
            _ => throw new ArgumentOutOfRangeException(nameof(side)),
        };
        var edge = fixedU ? CreateIsoCurveAtU(parameter) : CreateIsoCurveAtV(parameter);
        var (sine, cosine) = Math.SinCos(angle);
        var epsilon = 1e-9 * (1 + bodySize + distance);
        var readings = new StripReading[16];
        var translation = true;
        for (var i = 0; i < readings.Length; i++)
        {
            var sample = Read(Station((double)i / (readings.Length - 1)));
            readings[i] = sample;
            translation &= Math.Sqrt(sample.Direction.Subtract(readings[0].Direction).LengthSquared) * distance <= epsilon;
        }

        BSplineCurve far;
        if (translation)
        {
            var shift = readings[0].Direction.Scale(distance);
            return CheckFold(CreateCrossBoundaryDerivativeStrip(edge, shift, SurfaceBoundarySides.MinimumV));
        }
        if (TryMapRadialStrip(edge, readings, distance, epsilon, cancellationToken) is { } exact)
            far = exact;
        else
        {
            var first = EndAt(edge.DomainStart);
            var last = EndAt(edge.DomainEnd);
            edge = PrepareStripBoundary(edge, epsilon, cancellationToken);
            var tolerance = RuledStripGeometry.GetFarEdgeTolerance(bodySize, distance);
            for (var round = 0; ; round++)
            {
                far = FitStripEnd(edge, first, last, EndAt, cancellationToken);
                var strays = RuledStripGeometry.HasSampledDeviation(tolerance, fraction =>
                {
                    var t = Station(fraction);
                    return (far.Evaluate(t), EndAt(t));
                });
                if (strays is false)
                    break;
                if (strays is null)
                    throw new ArithmeticException("The ruling ends cannot be compared with the fitted edge.");
                if (round >= RuledStripGeometry.MaximumRefinements || 2L * edge.ControlPoints.Length > MaximumStripUnknowns)
                    throw new NotSupportedException("The far edge cannot follow the rulings within the fitting budget.");
                edge = BisectStripSpans(edge);
            }
        }

        // Keep both weighted rows in Cartesian form. Subtracting first and
        // adding back a displacement would lose small far coordinates.
        var count = edge.ControlPoints.Length;
        var net = new Point3d[checked(2 * count)];
        var weights = edge.Weights.IsEmpty ? [] : new double[net.Length];
        for (var i = 0; i < count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            net[2 * i] = edge.ControlPoints[i];
            net[2 * i + 1] = far.ControlPoints[i];
            if (weights.Length != 0)
                weights[2 * i] = weights[2 * i + 1] = edge.Weights[i];
        }
        return CheckFold(FromControlNet(edge.Degree, 1, net, edge.Knots, [0, 0, 1, 1], weights));

        BSplineSurface CheckFold(BSplineSurface strip)
        {
            var top = strip.CreateIsoCurveAtV(1);
            if (RuledStripGeometry.HasSampledFold(fraction =>
            {
                cancellationToken.ThrowIfCancellationRequested();
                var t = Station(fraction);
                return (edge.EvaluateWithDerivative(t).Derivative, top.EvaluateWithDerivative(t).Derivative);
            }) != false)
                throw new ArithmeticException("The far edge stops or turns back along the source edge.");
            return strip;
        }

        double Station(double fraction) => edge.DomainStart + (edge.DomainEnd - edge.DomainStart) * fraction;

        Point3d EndAt(double t)
        {
            var reading = Read(t);
            return reading.Position.Along(reading.Direction, distance);
        }

        StripReading Read(double t)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (point, derivative) = edge.EvaluateWithDerivative(t);
            var (_, du, dv) = fixedU ? EvaluateWithDerivatives(parameter, t) : EvaluateWithDerivatives(t, parameter);
            if (!TryStripUnit(derivative, out var tangent) || !TryStripUnit(du.Cross(dv), out var normal) ||
                !TryStripUnit(faceLeft ? tangent.Cross(normal) : normal.Cross(tangent), out var outward) ||
                !TryStripUnit(normal.Subtract(tangent.Scale(normal.Dot(tangent))), out var reference))
                throw new NotSupportedException("A ruling requires a regular tangent, face normal and outward direction.");
            var turn = tangent.Cross(reference);
            if (turn.Dot(outward.Add(normal)) < 0)
                turn = turn.Scale(-1);
            var direction = reference.Scale(cosine).Add(turn.Scale(sine));
            if (Math.Sqrt(direction.Cross(tangent).LengthSquared) < 1e-6)
                throw new NotSupportedException("The ruling runs along the boundary.");
            return new(point, tangent, direction);
        }
    }

    private readonly record struct StripReading(Point3d Position, Vector3d Tangent, Vector3d Direction);

    private static BSplineCurve? TryMapRadialStrip(BSplineCurve edge, StripReading[] samples, double distance,
        double epsilon, CancellationToken cancellationToken)
    {
        // The three interior stations avoid coinciding ends on a complete circle.
        var a = samples[samples.Length / 6].Position;
        var u = samples[samples.Length / 2].Position.OffsetFrom(a);
        var v = samples[samples.Length - 1 - samples.Length / 6].Position.OffsetFrom(a);
        var w = u.Cross(v);
        if (!(w.LengthSquared > 1e-24) || !TryStripUnit(w, out var axis))
            return null;
        var delta = v.Cross(w).Scale(u.LengthSquared).Add(w.Cross(u).Scale(v.LengthSquared));
        var center = a.Along(delta, 1 / (2 * w.LengthSquared));
        var radius = Math.Sqrt(a.OffsetFrom(center).LengthSquared);
        var radial = 0d;
        var axial = 0d;
        for (var i = 0; i < samples.Length; i++)
        {
            var (point, tangent, direction) = samples[i];
            var q = point.OffsetFrom(center);
            if (Math.Abs(q.Dot(axis)) > epsilon || Math.Abs(Math.Sqrt(q.LengthSquared) - radius) > epsilon ||
                !TryStripUnit(q, out var rho) || Math.Abs(direction.Dot(tangent) * distance) > epsilon)
                return null;
            var x = direction.Dot(rho) * distance;
            var y = direction.Dot(axis) * distance;
            if (i == 0)
                (radial, axial) = (x, y);
            else if (Math.Abs(x - radial) > epsilon || Math.Abs(y - axial) > epsilon)
                return null;
        }

        var scale = 1 + radial / radius;
        var points = new Point3d[edge.ControlPoints.Length];
        for (var i = 0; i < points.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var q = edge.ControlPoints[i].OffsetFrom(center);
            var along = axis.Scale(q.Dot(axis));
            points[i] = center.Along(q.Subtract(along), scale).Along(along, 1).Along(axis, axial);
        }
        return BSplineCurve.FromControlNet(edge.Degree, points, edge.Knots, edge.Weights);
    }

    private const int MaximumStripUnknowns = 1200;

    private static BSplineCurve PrepareStripBoundary(BSplineCurve edge, double epsilon, CancellationToken token)
    {
        if (!edge.IsClamped)
            edge = edge.Extract(new ParameterInterval(edge.DomainStart, edge.DomainEnd));
        if (edge.Degree == 1 && edge.ControlPoints.Length == 2)
            return edge.ElevateDegree(3);

        // A polynomial run can contain a redundant full-degree joint.
        // Remove just one copy if its whole-curve deviation is certified.
        // Do not relax rational knots, or a corner for which the proof fails.
        if (edge.Weights.IsEmpty && edge.Degree <= 17 && double.IsFinite(epsilon))
        {
            foreach (var knot in edge.GetJointParameters(edge.DomainStart, edge.DomainEnd))
            {
                token.ThrowIfCancellationRequested();
                if (edge.TryRemoveKnotCertified(knot, epsilon, out var reduced, out _))
                    edge = reduced;
            }
        }
        return edge;
    }

    private static BSplineCurve BisectStripSpans(BSplineCurve edge)
    {
        var knots = edge.Knots;
        var midpoints = new List<double>();
        for (var i = edge.Degree; i < edge.ControlPoints.Length; i++)
        {
            var a = knots[i];
            var b = knots[i + 1];
            if (a == b)
                continue;
            var middle = .5 * a + .5 * b;
            if (!(a < middle && middle < b))
                throw new ArithmeticException("A strip span is too narrow to halve.");
            midpoints.Add(middle);
        }
        return edge.InsertKnots(System.Runtime.InteropServices.CollectionsMarshal.AsSpan(midpoints));
    }

    // The close fit in surface_ruled.rs uses neither the bending nor
    // end-tangent rows of the editable ruled-surface handle solver.
    private static BSplineCurve FitStripEnd(BSplineCurve edge, Point3d first, Point3d last,
        Func<double, Point3d> rulingEnd, CancellationToken token)
    {
        var count = edge.ControlPoints.Length;
        var unknowns = count - 2;
        if (unknowns > MaximumStripUnknowns)
            throw new NotSupportedException("A strip fit supports at most 1200 free control points.");

        var points = new Point3d[count];
        points[0] = first;
        points[^1] = last;
        var normal = new double[unknowns][];
        for (var i = 0; i < unknowns; i++)
            normal[i] = new double[unknowns];
        var rhs = new Vector3d[unknowns];
        var row = new double[edge.Degree + 1];
        for (var i = 0; i < count; i++)
            AddStation(edge.GetGrevilleAbscissa(i));
        const int perSpan = 6;
        for (var i = edge.Degree; i < count; i++)
        {
            var a = edge.Knots[i];
            var b = edge.Knots[i + 1];
            if (b > a)
                for (var q = 0; q < perSpan; q++)
                    AddStation(a + (b - a) * (q + .5) / perSpan);
        }
        SolveStripNormal(normal, rhs, token);
        for (var i = 0; i < unknowns; i++)
            points[i + 1] = rhs[i].AsPoint();
        return BSplineCurve.FromControlNet(edge.Degree, points, edge.Knots, edge.Weights);

        void AddStation(double t)
        {
            token.ThrowIfCancellationRequested();
            var start = SplineKnots.EvaluateBasisDerivatives(edge.Knots, edge.Degree, t, row);
            if (!edge.Weights.IsEmpty)
            {
                var weight = 0d;
                for (var i = 0; i < row.Length; i++)
                {
                    row[i] *= edge.Weights[start + i];
                    weight += row[i];
                }
                if (!(weight > 1e-300 && double.IsFinite(weight)))
                    throw new ArithmeticException("The strip's rational basis cannot be resolved.");
                for (var i = 0; i < row.Length; i++)
                    row[i] /= weight;
            }

            // Fix the two homogeneous end stations by moving their Cartesian
            // terms to the right-hand side before accumulating this row.
            var target = rulingEnd(t).OffsetFrom(default);
            if (start == 0)
                target = target.Subtract(first.OffsetFrom(default).Scale(row[0]));
            if (start + row.Length == count)
                target = target.Subtract(last.OffsetFrom(default).Scale(row[^1]));
            var from = Math.Max(0, 1 - start);
            var to = Math.Min(row.Length, count - 1 - start);
            for (var i = from; i < to; i++)
            {
                var index = start + i - 1;
                for (var j = from; j < to; j++)
                    normal[index][start + j - 1] += row[i] * row[j];
                rhs[index] = rhs[index].Add(target.Scale(row[i]));
            }
        }
    }

    // Partial pivoting on the normal equations with the same row choices
    // for all three coordinates. The pin uses the last largest pivot on ties.
    private static void SolveStripNormal(double[][] matrix, Vector3d[] coordinates, CancellationToken token)
    {
        for (var column = 0; column < coordinates.Length; column++)
        {
            token.ThrowIfCancellationRequested();
            var pivot = column;
            for (var i = column + 1; i < coordinates.Length; i++)
                if (Math.Abs(matrix[i][column]) >= Math.Abs(matrix[pivot][column]))
                    pivot = i;
            if (!(Math.Abs(matrix[pivot][column]) > 1e-300))
                throw new ArithmeticException("The strip's far-edge system is singular.");
            if (pivot != column)
            {
                (matrix[column], matrix[pivot]) = (matrix[pivot], matrix[column]);
                (coordinates[column], coordinates[pivot]) = (coordinates[pivot], coordinates[column]);
            }
            for (var i = column + 1; i < coordinates.Length; i++)
            {
                var factor = matrix[i][column] / matrix[column][column];
                if (factor == 0)
                    continue;
                for (var j = column; j < coordinates.Length; j++)
                    matrix[i][j] -= factor * matrix[column][j];
                coordinates[i] = coordinates[i].Subtract(coordinates[column].Scale(factor));
            }
        }
        for (var row = coordinates.Length - 1; row >= 0; row--)
        {
            token.ThrowIfCancellationRequested();
            var value = coordinates[row];
            for (var column = row + 1; column < coordinates.Length; column++)
                value = value.Subtract(coordinates[column].Scale(matrix[row][column]));
            coordinates[row] = value.Divide(matrix[row][row]);
            if (!coordinates[row].IsFinite)
                throw new ArithmeticException("The fitted far edge has a nonfinite control point.");
        }
    }
}
