// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the edge outline classification in solidcore/src/eval/outline.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>An interval of a spatial edge on a directional B-rep outline.</summary>
/// <param name="Edge">The owning edge in the source body.</param>
/// <param name="Interval">The retained interval in the intrinsic edge parameterization.</param>
/// <param name="Start">The model-space point at the lower parameter.</param>
/// <param name="End">The model-space point at the higher parameter.</param>
/// <param name="IsWholeEdge">Whether both original endpoints are retained.</param>
public readonly record struct BrepOutlineStretch(BrepEdgeId Edge, ParameterInterval Interval, Point3d Start, Point3d End,
    bool IsWholeEdge);

public sealed partial class Brep
{
    private const int OutlineSamples = 32;
    private const double OutlineFacing = 1e-9;
    private const double OutlineEdgeOn = 1e-6;

    /// <summary>Finds edge intervals where incident faces differ in facing direction.</summary>
    /// <param name="viewDirection">A unit direction pointing toward the observer.</param>
    /// <param name="modelSize">A positive finite size in model units, used for projection acceptance and grazing steps.</param>
    /// <param name="cancellationToken">Cancels edge sampling and transition bisection.</param>
    /// <returns>Intervals in edge-index order and increasing intrinsic parameter order.</returns>
    /// <remarks>Open-sheet borders contribute where their face faces the view. Wires and single-face seams are skipped.
    /// Sampling can miss a change and reversal within one sample interval. This query uses local facing at the edge.</remarks>
    /// <exception cref="ArgumentException">The view direction is not a finite unit vector.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The model size is outside its allowed range.</exception>
    /// <exception cref="NotSupportedException">An edge has more than two distinct incident faces or its geometry cannot be read.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public ImmutableArray<BrepOutlineStretch> GetOutlineStretches(Vector3d viewDirection, double modelSize,
        CancellationToken cancellationToken = default)
    {
        if (!viewDirection.IsFinite || Math.Abs(viewDirection.Length - 1) > 1e-9)
            throw new ArgumentException("The view direction must have unit length.", nameof(viewDirection));
        if (!(modelSize > 0 && double.IsFinite(modelSize)))
            throw new ArgumentOutOfRangeException(nameof(modelSize));
        cancellationToken.ThrowIfCancellationRequested();

        var uses = WalkEdgeUses();
        var sides = ReadOutlineFaceSides();
        var result = ImmutableArray.CreateBuilder<BrepOutlineStretch>();
        for (var index = 0; index < uses.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (uses[index] is not { Count: > 0 } occurrences)
                continue;
            var faces = occurrences.DistinctBy(use => use.Face).OrderBy(use => use.Face.Index).ToArray();
            if (faces.Length == 1 && occurrences.Count > 1)
                continue;
            if (faces.Length > 2)
                throw new NotSupportedException($"Outline edge {index} bounds more than two distinct faces.");

            var edge = _edges[index];
            var first = ReadOutlineFace(faces[0], sides);
            var second = faces.Length == 2 ? ReadOutlineFace(faces[1], sides) : null;
            var sizeTolerance = 4 * double.MaxNumber(edge.Tolerance, 1e-7) + modelSize * 1e-7;
            CollectOutlineEdge(result, new(index), edge, first, second, viewDirection, modelSize, sizeTolerance, cancellationToken);
        }
        return result.ToImmutable();
    }

    private bool?[] ReadOutlineFaceSides()
    {
        var outward = ReadOutwardSides();
        var shellUse = new bool?[_faces.Length];
        var material = new bool[_faces.Length];
        foreach (var shell in _shells)
            foreach (var use in shell.Faces)
                shellUse[use.Face.Index] = use.IsReversed;
        foreach (var region in _regions)
            if (!region.IsVoid)
                foreach (var shell in region.Shells)
                    foreach (var use in GetShell(shell).Faces)
                        material[use.Face.Index] = true;
        for (var i = 0; i < outward.Length; i++)
            // Sheets have no material side. The record query reads their last stored shell use.
            if (!material[i] || outward[i] is null)
                outward[i] = shellUse[i];
        return outward;
    }

    private OutlineFace ReadOutlineFace(BrepEdgeUseReference use, bool?[] sides)
    {
        var face = GetFace(use.Face);
        if (sides[use.Face.Index] is not { } reversed)
            throw new NotSupportedException($"Outline face {use.Face.Index} has no oriented shell use.");
        var trim = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
        return new(face.NurbsForm, face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.NurbsForm, relativeTolerance: 0),
            trim.ParameterCurve, reversed);
    }

    private static void CollectOutlineEdge(ImmutableArray<BrepOutlineStretch>.Builder output, BrepEdgeId id, BrepEdge edge,
        OutlineFace first, OutlineFace? second, Vector3d view, double size, double tolerance, CancellationToken cancellationToken)
    {
        var interval = edge.Interval;
        if (!(interval.Length > 0 && double.IsFinite(interval.Length)))
            throw new NotSupportedException($"Outline edge {id.Index} has no finite positive interval.");
        try
        {
            var previous = interval.Min;
            var facing = State(previous);
            double? start = facing ? previous : null;
            for (var i = 1; i <= OutlineSamples; i++)
            {
                var parameter = i == OutlineSamples ? interval.Max : interval.Evaluate(i / (double)OutlineSamples);
                var next = State(parameter);
                if (next != facing)
                {
                    var transition = Bisect(previous, parameter, facing);
                    if (start is { } a)
                    {
                        Add(a, transition);
                        start = null;
                    }
                    else
                        start = transition;
                }
                (previous, facing) = (parameter, next);
            }
            if (start is { } tail)
                Add(tail, interval.Max);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException)
        {
            throw new NotSupportedException($"Outline edge {id.Index} or its incident surface cannot be evaluated.", error);
        }

        bool State(double t)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var jet = edge.Curve.EvaluateJet(t, t == interval.Max ? SplineKnotSide.Left : SplineKnotSide.Right);
            if (!jet.Position.IsFinite || !jet.FirstDerivative.IsFinite)
                throw new ArithmeticException("The edge position or tangent is nonfinite.");
            var a = FaceFront(first, jet, (t - interval.Min) / interval.Length, view, size * 1e-5, tolerance);
            return second is null ? a :
                a != FaceFront(second, jet, (t - interval.Min) / interval.Length, view, size * 1e-5, tolerance);
        }

        double Bisect(double low, double high, bool lowState)
        {
            for (var i = 0; i < 60; i++)
            {
                var mid = low + (high - low) * .5;
                if (mid == low || mid == high)
                    break;
                if (State(mid) == lowState)
                    low = mid;
                else
                    high = mid;
            }
            return low + (high - low) * .5;
        }

        void Add(double a, double b)
        {
            var hair = interval.Length * 1e-5;
            if (a - interval.Min <= hair)
                a = interval.Min;
            if (interval.Max - b <= hair)
                b = interval.Max;
            var whole = a == interval.Min && b == interval.Max;
            var p = edge.Curve.Evaluate(a, a == interval.Max ? SplineKnotSide.Left : SplineKnotSide.Right);
            var q = edge.Curve.Evaluate(b, b == interval.Max ? SplineKnotSide.Left : SplineKnotSide.Right);
            if (!whole && q.OffsetFrom(p).Length <= size * 1e-9 && b - a < interval.Length * 1e-6)
                return;
            output.Add(new(id, new(a, b), p, q, whole));
        }
    }

    private static bool FaceFront(OutlineFace face, CurveDerivatives3d jet, double fraction, Vector3d view,
        double step, double tolerance)
    {
        if (face.Plane is { } plane)
        {
            var normal = plane.Normal;
            if (Math.Abs(jet.Position.OffsetFrom(plane.Origin).Dot(normal)) > tolerance)
                throw new ArithmeticException("The edge point departs from its plane.");
            return normal.Dot(view) * (face.Reversed ? -1 : 1) > OutlineFacing;
        }

        var surface = face.Surface;
        var domain = surface.ActiveSurfaceBounds;
        var uv = face.Trim is { } trim ? EvaluateUv(trim, fraction) : (Point2d?)null;
        var point = jet.Position;
        if (uv is not { } seed || !domain.Contains(seed) || surface.Evaluate(seed.X, seed.Y).OffsetFrom(point).Length >
            1e-13 * (1 + point.OffsetFrom(default).Length))
        {
            if (!TryDropOnSpline(surface, domain, point, uv, out var drop) || drop.Distance > tolerance)
                throw new ArithmeticException("The edge point has no matching surface position.");
            uv = drop.Parameters;
        }
        if (!surface.TryEvaluateNormal(uv.Value.X, uv.Value.Y, out var natural))
            throw new ArithmeticException("The incident surface has no normal at the edge.");
        var oriented = face.Reversed ? natural.Scale(-1) : natural;
        var facing = oriented.Dot(view);
        if (Math.Abs(facing) > OutlineEdgeOn)
            return facing > OutlineFacing;
        if (!oriented.Cross(jet.FirstDerivative).TryNormalizeDirection(out var across))
            return false;

        Probe(step);
        Probe(-step);
        return facing > OutlineFacing;

        void Probe(double distance)
        {
            if (!TryDropOnSpline(surface, domain, point.Along(across, distance), uv, out var near) ||
                near.Distance > tolerance + .1 * step ||
                !surface.TryEvaluateNormal(near.Parameters.X, near.Parameters.Y, out var n))
                return;
            var lean = n.Dot(view) * (face.Reversed ? -1 : 1);
            if (Math.Abs(lean) > Math.Abs(facing))
                facing = lean;
        }
    }

    private sealed record OutlineFace(BSplineSurface Surface, PlanarSurface3d? Plane, ICurve3d? Trim, bool Reversed);
}
