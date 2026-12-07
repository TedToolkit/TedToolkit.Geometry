// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/form_match.rs.

using System.Diagnostics.CodeAnalysis;
using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

/// <summary>The original and current source derivatives and the target at a match station.</summary>
/// <param name="Station">The station's constraint selection and chart direction.</param>
/// <param name="Target">The exact target and support differential.</param>
/// <param name="Original">The source differential before it was moved.</param>
/// <param name="Current">The source differential at this iteration.</param>
public readonly record struct BoundaryMatchSample(BoundaryMatchStation Station, BoundaryMatchTarget Target,
    SurfaceDerivatives3d Original, SurfaceDerivatives3d Current);

/// <summary>The response of a station to one control displacement.</summary>
/// <param name="Position">The position coefficient.</param>
/// <param name="U">The first U derivative coefficient.</param>
/// <param name="V">The first V derivative coefficient.</param>
/// <param name="UU">The second U derivative coefficient.</param>
/// <param name="UV">The mixed derivative coefficient.</param>
/// <param name="VV">The second V derivative coefficient.</param>
public readonly record struct BoundaryMatchInfluence(double Position, double U = 0, double V = 0, double UU = 0,
    double UV = 0, double VV = 0);

/// <summary>The outcome of a damped boundary match adjustment.</summary>
public enum BoundaryMatchSolveStatus
{
    /// <summary>The correction was calculated.</summary>
    Success,
    /// <summary>The input shape, differential data, or tolerances are invalid.</summary>
    InvalidInput,
    /// <summary>A required condition is unavailable under the mirror constraint.</summary>
    SymmetryConflict,
    /// <summary>The supplied controls cannot produce a required condition.</summary>
    UnreachableConstraint,
    /// <summary>All assembled conditions vanished.</summary>
    NoUsableConstraints,
    /// <summary>The numeric range or solver budget was exceeded.</summary>
    NumericalFailure,
}

/// <summary>Pairs ordered control columns reflected across a coordinate plane.</summary>
public sealed class BoundaryMatchMirror
{
    private readonly int[] _partners;

    private BoundaryMatchMirror(int[] partners, int axis)
    {
        _partners = partners;
        Axis = axis;
    }

    /// <summary>The world coordinate axis reversed by the reflection.</summary>
    public int Axis { get; }

    /// <summary>Pairs each control with itself or another control in a two-way mapping.</summary>
    /// <param name="partners">One reciprocal partner index per control, with at most 256 controls.</param>
    /// <param name="axis">The reflected coordinate index, from zero through two.</param>
    /// <param name="mirror">The checked mapping on success.</param>
    public static bool TryCreate(ReadOnlySpan<int> partners, int axis, [NotNullWhen(true)] out BoundaryMatchMirror? mirror)
    {
        mirror = null;
        if ((uint)axis > 2 || partners.Length > 256)
            return false;
        for (var i = 0; i < partners.Length; i++)
        {
            var partner = partners[i];
            if ((uint)partner >= (uint)partners.Length || partners[partner] != i)
                return false;
        }
        mirror = new(partners.ToArray(), axis);
        return true;
    }

    internal int Count => _partners.Length;

    internal void Project(Span<double> values)
    {
        for (var i = 0; i < _partners.Length; i++)
        {
            var partner = _partners[i];
            if (i > partner)
                continue;
            for (var axis = 0; axis < 3; axis++)
            {
                var a = 3 * i + axis;
                var b = 3 * partner + axis;
                var sign = axis == Axis ? -1 : 1;
                var average = (values[a] + sign * values[b]) * .5;
                values[a] = average;
                values[b] = sign * average;
            }
        }
    }
}

public static partial class FormBoundaryMatch3d
{
    private const int MaximumMatchSamples = 256;
    private const int MaximumMatchRows = 2_304;

    /// <summary>Solves one ordered geometric match adjustment with diagonal damping.</summary>
    /// <param name="samples">The boundary stations to match, from one through 256.</param>
    /// <param name="influences">One row per station with one entry per control in stable order.</param>
    /// <param name="controlCount">The number of controls, from one through 256.</param>
    /// <param name="continuity">The requested boundary match order.</param>
    /// <param name="curvatureTolerance">The finite nonnegative relative curvature tolerance used to omit qualified terms.</param>
    /// <param name="diagonal">The finite model extent, at least 1e-6.</param>
    /// <param name="displacements">One displacement per control on success, or an empty array.</param>
    /// <param name="mirror">Optional reciprocal reflection partners.</param>
    /// <remarks>An interior station slides along its tangent. A locked vertex or true corner fixes all three coordinates.</remarks>
    public static BoundaryMatchSolveStatus SolveStep(ReadOnlySpan<BoundaryMatchSample> samples,
        ReadOnlySpan<BoundaryMatchInfluence> influences, int controlCount, BoundaryMatchContinuity continuity,
        double curvatureTolerance, double diagonal, out Vector3d[] displacements, BoundaryMatchMirror? mirror = null)
    {
        displacements = [];
        if (samples.Length is < 1 or > MaximumMatchSamples || controlCount is < 1 or > 256 ||
            influences.Length != samples.Length * controlCount || (mirror is not null && mirror.Count != controlCount) ||
            !IsOrder(continuity) || !(curvatureTolerance >= 0 && double.IsFinite(curvatureTolerance)) ||
            !(diagonal >= 1e-6 && double.IsFinite(diagonal)))
            return BoundaryMatchSolveStatus.InvalidInput;
        var columns = 3 * controlCount;
        var rows = new MatchRows(columns, samples.Length, mirror);
        Span<double> coefficients = stackalloc double[controlCount];
        for (var i = 0; i < samples.Length; i++)
        {
            var sample = samples[i];
            var response = influences.Slice(i * controlCount, controlCount);
            var status = AddStation(rows, sample, response, coefficients, continuity, curvatureTolerance, diagonal);
            if (status != BoundaryMatchSolveStatus.Success)
                return status;
        }
        return rows.Solve(out displacements);
    }

    private static BoundaryMatchSolveStatus AddStation(MatchRows rows, BoundaryMatchSample sample,
        ReadOnlySpan<BoundaryMatchInfluence> response, Span<double> coefficients, BoundaryMatchContinuity continuity,
        double tolerance, double diagonal)
    {
        var (station, target, original, current) = sample;
        for (var i = 0; i < response.Length; i++)
            coefficients[i] = response[i].Position;
        var difference = target.Position.OffsetFrom(current.Position);
        BoundaryMatchSolveStatus status;
        if (station.LocksPosition || target.IsCorner)
            status = rows.AddXyz(coefficients, difference, 10);
        else
        {
            if (!FormCurveGeometry3d.TryGetSegmentDirection(target.Tangent, out var axis))
                return BoundaryMatchSolveStatus.InvalidInput;
            var basis = Math.Abs(axis.X) < .9 ? new Vector3d(1, 0, 0) : new Vector3d(0, 1, 0);
            if (!FormCurveGeometry3d.TryGetSegmentDirection(axis.Cross(basis), out var a))
                a = new(0, 0, 1);
            var b = axis.Cross(a);
            status = rows.AddDirectional(coefficients, a, difference.Dot(a), 10);
            if (status == BoundaryMatchSolveStatus.Success)
                status = rows.AddDirectional(coefficients, b, difference.Dot(b), 10);
        }
        if (status != BoundaryMatchSolveStatus.Success || continuity == BoundaryMatchContinuity.Position ||
            !station.HasDifferential || target.IsCorner)
            return status;
        if (!FormCurveGeometry3d.TryGetSegmentDirection(target.Normal, out var normal) ||
            !FormCurveGeometry3d.TryGetSegmentDirection(target.Tangent.Scale(station.DirectionSign), out var tangent) ||
            !FormCurveGeometry3d.TryGetSegmentDirection(normal.Cross(tangent), out var leave))
            return BoundaryMatchSolveStatus.InvalidInput;
        var (u, v) = station.Across;
        var before = original.DerivativeU.Scale(u).Add(original.DerivativeV.Scale(v));
        var scale = Math.Sqrt(before.LengthSquared);
        if (!(scale >= 1e-8 && double.IsFinite(scale)))
            return BoundaryMatchSolveStatus.InvalidInput;
        var inPlane = before.Subtract(normal.Scale(before.Dot(normal)));
        var desired = inPlane.Dot(leave) < scale * .25 ? leave.Scale(scale) : inPlane;
        var across = current.DerivativeU.Scale(u).Add(current.DerivativeV.Scale(v));
        for (var i = 0; i < response.Length; i++)
            coefficients[i] = response[i].U * u + response[i].V * v;
        status = rows.AddDirectional(coefficients, normal, -normal.Dot(across), 1);
        if (status == BoundaryMatchSolveStatus.Success)
            status = rows.AddXyz(coefficients, desired.Subtract(across), .01);
        if (status != BoundaryMatchSolveStatus.Success || continuity != BoundaryMatchContinuity.Curvature)
            return status;
        return AddCurvature(rows, target.Support, current, normal, tangent, leave, response, coefficients, tolerance, diagonal);
    }

    private static BoundaryMatchSolveStatus AddCurvature(MatchRows rows, SurfaceDerivatives3d support, SurfaceDerivatives3d current,
        Vector3d normal, Vector3d tangent, Vector3d transverse, ReadOnlySpan<BoundaryMatchInfluence> response,
        Span<double> coefficients, double tolerance, double diagonal)
    {
        if (!TryGetMatchNormal(support, out var orientation))
            return BoundaryMatchSolveStatus.InvalidInput;
        var sign = orientation.Dot(normal) < 0 ? -1 : 1;
        var curvatureScale = 1 / Math.Max(diagonal, 1e-6);
        ReadOnlySpan<(Vector3d First, Vector3d Second)> targets = [(tangent, tangent), (tangent, transverse), (transverse, transverse)];
        foreach (var (first, second) in targets)
            if (TryGetMatchCurvature(support, orientation, first, second, out var value))
                curvatureScale = Math.Max(curvatureScale, Math.Abs(value));
        var du = current.DerivativeU;
        var dv = current.DerivativeV;
        ReadOnlySpan<(Vector3d First, Vector3d Second, Vector3d Actual)> fields =
            [(du, du, current.DerivativeUU), (du, dv, current.DerivativeUV), (dv, dv, current.DerivativeVV)];
        for (var field = 0; field < fields.Length; field++)
        {
            var (a, b, actual) = fields[field];
            if (!TryGetMatchCurvature(support, orientation, a, b, out var desired))
                return BoundaryMatchSolveStatus.InvalidInput;
            var difference = desired * sign - normal.Dot(actual);
            if (Math.Abs(difference) <= tolerance * .25 * curvatureScale * Math.Max(Math.Sqrt(a.LengthSquared) * Math.Sqrt(b.LengthSquared), 1e-12))
                continue;
            for (var i = 0; i < response.Length; i++)
                coefficients[i] = field switch { 0 => response[i].UU, 1 => response[i].UV, _ => response[i].VV };
            var status = rows.AddDirectional(coefficients, normal, difference, 1);
            if (status != BoundaryMatchSolveStatus.Success)
                return status;
        }
        return BoundaryMatchSolveStatus.Success;
    }

    private sealed class MatchRows(int columns, int sampleCount, BoundaryMatchMirror? mirror)
    {
        private readonly double[] _row = new double[columns];
        private readonly List<double> _coefficients = new(2 * columns * sampleCount);
        private readonly List<double> _rhs = new(2 * sampleCount);

        internal BoundaryMatchSolveStatus AddDirectional(ReadOnlySpan<double> coefficients, Vector3d direction, double rhs, double weight)
        {
            for (var i = 0; i < coefficients.Length; i++)
            {
                var value = coefficients[i];
                _row[3 * i] = direction.X * value;
                _row[3 * i + 1] = direction.Y * value;
                _row[3 * i + 2] = direction.Z * value;
            }
            return Add(rhs, weight);
        }

        internal BoundaryMatchSolveStatus AddXyz(ReadOnlySpan<double> coefficients, Vector3d rhs, double weight)
        {
            ReadOnlySpan<double> components = [rhs.X, rhs.Y, rhs.Z];
            for (var axis = 0; axis < 3; axis++)
            {
                Array.Clear(_row);
                for (var i = 0; i < coefficients.Length; i++)
                    _row[3 * i + axis] = coefficients[i];
                var status = Add(components[axis], weight);
                if (status != BoundaryMatchSolveStatus.Success)
                    return status;
            }
            return BoundaryMatchSolveStatus.Success;
        }

        private BoundaryMatchSolveStatus Add(double rhs, double weight)
        {
            if (!double.IsFinite(rhs) || _rhs.Count >= MaximumMatchRows || !Array.TrueForAll(_row, double.IsFinite))
                return BoundaryMatchSolveStatus.NumericalFailure;
            mirror?.Project(_row);
            var squared = 0d;
            foreach (var x in _row)
                squared += x * x;
            var norm = Math.Sqrt(squared);
            if (!double.IsFinite(norm))
                return BoundaryMatchSolveStatus.NumericalFailure;
            if (norm < 1e-14)
            {
                if (Math.Abs(rhs) <= 1e-9)
                    return BoundaryMatchSolveStatus.Success;
                return mirror is null ? BoundaryMatchSolveStatus.UnreachableConstraint : BoundaryMatchSolveStatus.SymmetryConflict;
            }
            var scale = weight / norm;
            for (var i = 0; i < _row.Length; i++)
                _row[i] *= scale;
            _coefficients.AddRange(_row);
            _rhs.Add(rhs * scale);
            return BoundaryMatchSolveStatus.Success;
        }

        internal BoundaryMatchSolveStatus Solve(out Vector3d[] displacements)
        {
            displacements = [];
            if (_rhs.Count == 0)
                return BoundaryMatchSolveStatus.NoUsableConstraints;
            Span<double> solution = stackalloc double[columns];
            if (!RegularizedLeastSquares.TrySolve(CollectionsMarshal.AsSpan(_coefficients), columns, CollectionsMarshal.AsSpan(_rhs),
                    1e-10, solution))
                return BoundaryMatchSolveStatus.NumericalFailure;
            mirror?.Project(solution);
            var result = new Vector3d[columns / 3];
            for (var i = 0; i < result.Length; i++)
            {
                result[i] = new(solution[3 * i], solution[3 * i + 1], solution[3 * i + 2]);
                if (!result[i].IsFinite)
                    return BoundaryMatchSolveStatus.NumericalFailure;
            }
            displacements = result;
            return BoundaryMatchSolveStatus.Success;
        }
    }
}
