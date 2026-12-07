// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's solidcore-ops/src/form_match.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

/// <summary>Portable source and target coordinates for one boundary adjustment station.</summary>
/// <param name="Station">The source chart direction and active constraints.</param>
/// <param name="Target">The target boundary position and support.</param>
/// <param name="Original">The original source differential.</param>
/// <param name="Current">The source differential at the current iteration.</param>
public readonly record struct BoundaryMatchSampleRecord(BoundaryMatchStation Station, BoundaryMatchTargetRecord Target,
    SurfaceDerivativesRecord Original, SurfaceDerivativesRecord Current);

/// <summary>Measures and solves boundary matching conditions in portable geometry coordinates.</summary>
public static class FormBoundaryMatchOperations
{
    /// <summary>Measures the requested residuals from portable source and target evaluations.</summary>
    public static bool TryMeasureResidual(SurfaceDerivativesRecord source, BoundaryMatchTargetRecord target,
        BoundaryMatchContinuity continuity, double diagonal, out BoundaryMatchResidual residual) =>
        FormBoundaryMatch3d.TryMeasureResidual(ToKernel(source), ToKernel(target), continuity, diagonal, out residual);

    /// <summary>Solves a damped adjustment and returns the portable displacement of each control.</summary>
    /// <param name="samples">The input boundary stations in solver order.</param>
    /// <param name="influences">The station-major control response rows.</param>
    /// <param name="controlCount">The number of inputs in each response row.</param>
    /// <param name="continuity">The requested match order.</param>
    /// <param name="curvatureTolerance">The relative tolerance used to omit existing qualified curvatures.</param>
    /// <param name="diagonal">The model extent used for curvature normalization.</param>
    /// <param name="displacements">The ordered portable displacement vectors on success.</param>
    /// <param name="mirror">The optional reflection mapping of the controls.</param>
    public static BoundaryMatchSolveStatus SolveStep(ReadOnlySpan<BoundaryMatchSampleRecord> samples,
        ReadOnlySpan<BoundaryMatchInfluence> influences, int controlCount, BoundaryMatchContinuity continuity, double curvatureTolerance,
        double diagonal, out ImmutableArray<Coordinate3> displacements, BoundaryMatchMirror? mirror = null)
    {
        displacements = [];
        if (samples.Length is < 1 or > 256)
            return BoundaryMatchSolveStatus.InvalidInput;
        var kernel = new BoundaryMatchSample[samples.Length];
        for (var i = 0; i < kernel.Length; i++)
        {
            var sample = samples[i];
            kernel[i] = new(sample.Station, ToKernel(sample.Target), ToKernel(sample.Original), ToKernel(sample.Current));
        }
        var status = FormBoundaryMatch3d.SolveStep(kernel, influences, controlCount, continuity, curvatureTolerance, diagonal,
            out var solution, mirror);
        if (status != BoundaryMatchSolveStatus.Success)
            return status;
        var builder = ImmutableArray.CreateBuilder<Coordinate3>(solution.Length);
        foreach (var delta in solution)
            builder.Add(Write(delta));
        displacements = builder.MoveToImmutable();
        return status;
    }

    private static SurfaceDerivatives3d ToKernel(SurfaceDerivativesRecord record) =>
        new(Read(record.Position), ReadVector(record.U), ReadVector(record.V), ReadVector(record.UU), ReadVector(record.UV), ReadVector(record.VV));

    private static BoundaryMatchTarget ToKernel(BoundaryMatchTargetRecord record) =>
        new(Read(record.Position), ReadVector(record.Tangent), ReadVector(record.Normal), ToKernel(record.Support), record.IsCorner);
}
