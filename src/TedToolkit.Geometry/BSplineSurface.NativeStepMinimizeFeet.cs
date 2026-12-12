// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/surface_point_solve/p2.rs::{solve_body,refine_guess,check_seams} for the temporary STEP provider carrier.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal bool TryReadNativeStepMinimizeFeet(Point3d target, Bounds2d chart, double callerZone,
        bool providerHasRationalNet, out Point2d[] orderedFeet)
    {
        orderedFeet = [];
        if (IsClosed(SurfaceParameterAxis.V, chart))
            return false;
        var closedU = IsClosed(SurfaceParameterAxis.U, chart);
        var rough = ReadNativeImportMinimumGuess(target, chart, callerZone, providerHasRationalNet);
        var seed = RefineNativeStepPointGuess(target, chart, SurfacePointQuery.Closest, Brep.DefaultTolerance, rough.Parameters);
        if (!closedU || !TryReadNativeStepMinimumAtIterationLimit(target, chart, seed, callerZone, out var parameter))
        {
            if (!TrySolvePointFromSeed(target, seed, SurfacePointQuery.Closest, callerZone, chart, out var local))
                return false;
            parameter = local.Parameters;
        }
        var evaluation = ReadRegularClippedPoint(target, parameter, SplineKnotSide.Right);
        if (!evaluation.IsRegular)
            return false;
        orderedFeet = closedU
            ? ReadNativeClippedUSeamFeet(target, chart, parameter, evaluation, SurfacePointQuery.Closest,
                ClippedSeedZero * (1 + target.MaximumMagnitude))
            : [parameter];
        return true;
    }
}
