// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts curve_curvature, edge_comb, iso_curvature, and iso_comb in SolidCore's query/continuity.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Evaluates the curvature vector of the edge's support in its original curve parameter.</summary>
    /// <param name="edge">The edge ID in this snapshot.</param>
    /// <param name="parameter">A finite parameter on the support curve.</param>
    /// <returns>The curvature sample, or null at a vanishing tangent or nonfinite result.</returns>
    public CurvatureSample3d? GetEdgeCurvature(BrepEdgeId edge, double parameter) =>
        RequireEdgeForQuery(edge).Curve.GetCurvature(parameter);

    /// <summary>Samples the curvature vector over the modeled interval of an edge.</summary>
    /// <param name="edge">The edge ID in this snapshot.</param>
    /// <param name="sampleCount">The requested number of stations before singular samples are omitted.</param>
    /// <returns>Samples in the intrinsic parameter order. An edge with the same start and end vertex includes its seam once.</returns>
    public CurvatureSample3d[] SampleEdgeCurvature(BrepEdgeId edge, int sampleCount)
    {
        var entity = RequireEdgeForQuery(edge);
        return entity.Curve.SampleCurvature(entity.Interval, sampleCount,
            entity.StartVertex.HasValue && entity.StartVertex == entity.EndVertex);
    }

    /// <summary>Evaluates the surface's normal curvature vector along one parameter direction of a face.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="parameters">A finite pair in the face support's UV chart.</param>
    /// <param name="axis">The parameter that varies along the isoparametric curve.</param>
    /// <returns>The sample, or null at a pole or nonfinite result.</returns>
    /// <remarks>Uses the face's support chart and the spans starting at interior knots. The vector is independent of face orientation.</remarks>
    public CurvatureSample3d? GetFaceIsoCurvature(BrepFaceId face, Point2d parameters, SurfaceParameterAxis axis)
    {
        if (!double.IsFinite(parameters.X) || !double.IsFinite(parameters.Y))
            throw new ArgumentOutOfRangeException(nameof(parameters));
        return EvaluateFaceIsoCurvature(RequireFaceForQuery(face), parameters, IsAlongU(axis));
    }

    /// <summary>Samples the normal curvature vector along an isoparametric line on the face support.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="axis">The varying parameter axis.</param>
    /// <param name="fixedParameter">The finite value on the other axis.</param>
    /// <param name="start">The first value on the varying axis.</param>
    /// <param name="end">The last value on the varying axis. The span may run in either direction.</param>
    /// <param name="sampleCount">The requested number of stations before singular samples are omitted.</param>
    /// <returns>Samples from start to end. Both ends are sampled when at least two stations are requested.</returns>
    public CurvatureSample3d[] SampleFaceIsoCurvature(BrepFaceId face, SurfaceParameterAxis axis,
        double fixedParameter, double start, double end, int sampleCount)
    {
        if (!double.IsFinite(fixedParameter))
            throw new ArgumentOutOfRangeException(nameof(fixedParameter));
        if (!double.IsFinite(start))
            throw new ArgumentOutOfRangeException(nameof(start));
        if (!double.IsFinite(end))
            throw new ArgumentOutOfRangeException(nameof(end));
        var alongU = IsAlongU(axis);
        var entity = RequireFaceForQuery(face);
        return CurvatureQueries.Sample(sampleCount, isClosed: false, fraction =>
        {
            var parameter = fraction switch { 0 => start, 1 => end, _ => start + (end - start) * fraction };
            var uv = alongU ? new Point2d(parameter, fixedParameter) : new(fixedParameter, parameter);
            return EvaluateFaceIsoCurvature(entity, uv, alongU);
        });
    }

    private static bool IsAlongU(SurfaceParameterAxis axis) => axis switch
    {
        SurfaceParameterAxis.U => true,
        SurfaceParameterAxis.V => false,
        _ => throw new ArgumentOutOfRangeException(nameof(axis)),
    };

    private static CurvatureSample3d? EvaluateFaceIsoCurvature(BrepFace face, Point2d uv, bool alongU)
    {
        var jet = face.Plane is { } plane
            ? SurfaceDifferentials.EvaluateJet(plane, uv)
            : face.Surface.EvaluateJet(uv.X, uv.Y);
        var tangent = alongU ? jet.DerivativeU : jet.DerivativeV;
        var bend = alongU ? jet.DerivativeUU : jet.DerivativeVV;
        var speedSquared = tangent.LengthSquared;
        var normal = jet.DerivativeU.Cross(jet.DerivativeV);
        if (!(speedSquared > 0) || !normal.TryNormalizeDirection(out var unit))
            return null;

        return CurvatureQueries.CreateSample(jet.Position, unit.Scale(unit.Dot(bend) / speedSquared));
    }
}
