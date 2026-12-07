// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/edgeuse/p1.rs::FindStepOff and topology/edgeuse/p2.rs::evaluate_binormal_step_off.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Evaluates an edge's binormal after stepping into the selected side of its face.</summary>
    /// <param name="edgeUse">The occurrence in the face's natural loop order.</param>
    /// <param name="edgeParameter">The finite parameter in the edge's original units.</param>
    /// <param name="faceUse">The face and its oriented side.</param>
    /// <param name="distance">The finite nonnegative step distance in model units.</param>
    /// <param name="result">The step-off evaluation, or the edge evaluation if the step fails after reaching the edge.</param>
    /// <param name="center">The center of the sphere and the section plane's origin. Null uses the surface point at the edge.</param>
    /// <param name="planeNormal">The nonzero normal of the section plane. Null uses the edge tangent.</param>
    /// <param name="projectWhenTrimMissing">Whether to project the edge point directly if the UV trim is missing.</param>
    /// <param name="cancellationToken">Cancels the local solve.</param>
    /// <returns>True when the step can be evaluated in the face's UV domain.</returns>
    /// <remarks>Steps below 1e-12 return the edge evaluation. The local solve starts on the inward side and intersects
    /// the surface, sphere, and plane. When the solve does not converge the admissible seed is used. The step-off binormal
    /// is the raw cross product with the original edge tangent. The search is bounded by the face's UV rectangle.</remarks>
    /// <exception cref="ArgumentException">The occurrence or the section plane is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An ID, parameter, or distance is invalid.</exception>
    /// <exception cref="ArithmeticException">A required evaluation exceeds the available precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryGetEdgeUseBinormalStepOff(BrepEdgeUseReference edgeUse, double edgeParameter, BrepFaceUse faceUse,
        double distance, out BrepEdgeUseBinormal result, Point3d? center = null, Vector3d? planeNormal = null,
        bool projectWhenTrimMissing = false, CancellationToken cancellationToken = default)
    {
        if (!(distance >= 0 && double.IsFinite(distance)))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (center is { } origin && !origin.IsFinite)
            throw new ArgumentException("The step center must be finite.", nameof(center));
        if (planeNormal is { } axis && (!axis.IsFinite || axis == default))
            throw new ArgumentException("The plane normal must be finite and nonzero.", nameof(planeNormal));
        cancellationToken.ThrowIfCancellationRequested();
        if (!TryGetEdgeUseBinormal(edgeUse, edgeParameter, faceUse, out result, projectWhenTrimMissing: projectWhenTrimMissing))
            return false;
        if (distance < BinormalEffectiveZero)
            return true;

        var edgeSample = result;
        var face = GetFace(faceUse.Face);
        var surface = face.Surface;
        var bounds = surface.ActiveSurfaceBounds;
        var (surfacePoint, du, dv) = ReadPartialDerivatives(edgeSample.SurfaceParameters);
        var start = surfacePoint.Along(edgeSample.Binormal, distance);
        if (!start.IsFinite || !(planeNormal ?? edgeSample.Tangent).TryNormalizeDirection(out var normal))
            return false;

        var guess = edgeSample.SurfaceParameters;
        if (du.Length >= BinormalEffectiveZero && dv.Length >= BinormalEffectiveZero)
        {
            if (!SurfaceParameterDirections.TryResolveParameterDirection(du, dv, start.OffsetFrom(surfacePoint), out var offset))
                return false;
            guess = new(guess.X + offset.X, guess.Y + offset.Y);
        }
        if (!bounds.Contains(guess))
        {
            // A constrained closest point can be on a boundary even when the inward step leaves the chart.
            if (!TryDropStepSeed(out var drop) || !bounds.Contains(drop.Parameters))
                return false;
            guess = drop.Parameters;
        }

        var sphereCenter = center ?? surfacePoint;
        var solver = new LocalSolverNd(Equations, new ParameterDomain([bounds.U, bounds.V]), new()
        {
            BoundaryPolicy = LocalSystemBoundaryPolicy.TotalHits,
            MaximumTotalBoundaryHits = 3,
        });
        Span<double> solution = stackalloc double[2];
        var solve = solver.Solve([guess.X, guess.Y], 1e-9, solution);
        if (solve.Outcome == LocalSolveOutcome.EvaluationFailed)
            return false;
        var uv = solve.HasSolution ? new Point2d(solution[0], solution[1]) : guess;
        if (!bounds.Contains(uv) || !TryReadBinormalNormal(face, uv, faceUse.IsReversed, out var faceNormal))
            return false;
        var point = ReadPartialDerivatives(uv).Point;
        var binormal = faceNormal.Cross(edgeSample.Tangent);
        if (!binormal.IsFinite)
            return false;
        result = new(point, edgeSample.Tangent, faceNormal, binormal, uv, null);
        return true;

        (Point3d Point, Vector3d Du, Vector3d Dv) ReadPartialDerivatives(Point2d uv) =>
            ReadBoundaryPartials(face, uv, SplineKnotSide.Left);

        bool TryDropStepSeed(out SurfacePointDrop drop)
        {
            if (face.ProceduralBlend is not { } blend)
                return surface.TryDropPoint(start, out drop, bounds, SurfacePointDropMode.Normal, Tolerance);
            drop = default;
            return surface.TryDropPoint(start, out var seed, bounds) &&
                TryRefineProceduralFoot(blend, bounds, start, seed.Parameters, Tolerance, false, out drop, cancellationToken);
        }

        bool Equations(ReadOnlySpan<double> variables, Span<double> values, DenseMatrix? jacobian, ParameterDomain? domain,
            out LocalSystemEvaluation evaluation)
        {
            cancellationToken.ThrowIfCancellationRequested();
            evaluation = default;
            var (position, tangentU, tangentV) = ReadPartialDerivatives(new(variables[0], variables[1]));
            if (tangentU.Length < BinormalEffectiveZero || tangentV.Length < BinormalEffectiveZero)
                return false;
            var delta = position.OffsetFrom(sphereCenter).Divide(distance);
            values[0] = delta.LengthSquared - 1;
            values[1] = delta.Dot(normal);
            if (jacobian is not null)
            {
                var u = tangentU.Divide(distance);
                var v = tangentV.Divide(distance);
                jacobian[0, 0] = 2 * u.Dot(delta);
                jacobian[0, 1] = 2 * v.Dot(delta);
                jacobian[1, 0] = u.Dot(normal);
                jacobian[1, 1] = v.Dot(normal);
            }
            return double.IsFinite(values[0]) && double.IsFinite(values[1]);
        }
    }
}
