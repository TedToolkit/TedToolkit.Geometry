// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/edgeuse/p3.rs::normalized_evaluate and normalized_evaluate_read_only.

namespace TedToolkit.Geometry;

/// <summary>The parameter-space evaluation of an oriented edge occurrence.</summary>
/// <param name="Point">The U and V coordinates on the occurrence's face.</param>
/// <param name="Tangent">The signed tangent in the evaluated curve's original parameter units, when requested.</param>
/// <param name="IsProjected">Whether the result was obtained by projecting a spatial edge point.</param>
public readonly record struct BrepEdgeUseUvSample(Point2d Point, Vector2d? Tangent, bool IsProjected);

public sealed partial class Brep
{
    /// <summary>Evaluates the spatial point and tangent at a fraction of the directed edge interval.</summary>
    /// <param name="use">The oriented edge use in this snapshot.</param>
    /// <param name="fraction">A fraction from the traversal start at zero to the end at one.</param>
    /// <returns>The point and the unnormalized tangent in the directed edge's original parameter units.</returns>
    /// <remarks>The tangent changes sign with the edge use. The fraction selects the location and the interval keeps its original units.
    /// An interior knot uses its right limit and each endpoint uses the limit from inside the edge interval.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID is invalid or the fraction is outside the unit interval.</exception>
    /// <exception cref="ArithmeticException">An evaluation exceeds double precision.</exception>
    public (Point3d Point, Vector3d Tangent) EvaluateEdgeUseWithTangent(BrepEdgeUse use, double fraction)
    {
        var parameter = DirectedFraction(use.IsReversed, fraction);
        return EvaluateSpatialEdgeTangent(RequireEdgeForQuery(use.Edge), parameter, use.IsReversed);
    }

    /// <summary>Evaluates the UV point and tangent at a fraction of a directed trim, including a singular trim.</summary>
    /// <param name="trim">A directed trim from a face loop.</param>
    /// <param name="fraction">A fraction from the traversal start at zero to the end at one.</param>
    /// <returns>The point and the tangent in the directed trim's original parameter units.</returns>
    /// <remarks>An interior knot uses its right limit and each endpoint uses its in-domain limit.</remarks>
    /// <exception cref="ArgumentException">The trim has no parameter curve.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The fraction is outside the unit interval.</exception>
    /// <exception cref="ArithmeticException">An evaluation exceeds double precision.</exception>
    public (Point2d Point, Vector2d Tangent) EvaluateParameterTrimWithTangent(BrepTrim trim, double fraction)
    {
        var curve = trim.ParameterCurve ?? throw new ArgumentException("The trim has no parameter curve.", nameof(trim));
        var parameter = DirectedFraction(trim.IsReversed, fraction);
        var sample = ReadEdgeUseUv(curve, parameter, trim.IsReversed, includeTangent: true);
        return (sample.Point, sample.Tangent!.Value);
    }

    /// <summary>Evaluates an oriented edge occurrence in the UV chart of its face.</summary>
    /// <param name="edgeUse">The occurrence in the face's natural loop order.</param>
    /// <param name="faceUse">The face and side determining the direction of traversal.</param>
    /// <param name="fraction">A fraction from the traversal start at zero to the end at one.</param>
    /// <param name="sample">The UV point and the optional directed tangent on success.</param>
    /// <param name="includeTangent">Whether to evaluate a tangent as well as a point.</param>
    /// <param name="recoverMissingTrim">Whether to try recovering a missing trim before projecting the spatial edge point.</param>
    /// <param name="cancellationToken">Cancels evaluation or recovery.</param>
    /// <returns>True when the occurrence can be evaluated on the face's support.</returns>
    /// <remarks>An existing trim retains its own chart and domain, including at a periodic seam. The snapshot retains its authored
    /// topology. A projected tangent is decomposed in the surface partials using the original spatial curve's parameter units.
    /// At a rank-deficient projection, the longer partial contributes a dot product and the other component is zero.</remarks>
    /// <exception cref="ArgumentException">The occurrence belongs to another face or has no spatial edge.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An ID, occurrence index, or fraction is invalid.</exception>
    /// <exception cref="ArithmeticException">An evaluation exceeds double precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryEvaluateEdgeUseUv(BrepEdgeUseReference edgeUse, BrepFaceUse faceUse, double fraction, out BrepEdgeUseUvSample sample,
        bool includeTangent = false, bool recoverMissingTrim = true, CancellationToken cancellationToken = default)
    {
        DirectedFraction(false, fraction);
        var (face, trim, edge) = RequireFaceEdgeUse(edgeUse, faceUse, fraction);
        cancellationToken.ThrowIfCancellationRequested();
        var reversed = trim.IsReversed != faceUse.IsReversed;
        var parameter = reversed ? 1 - fraction : fraction;
        if (trim.ParameterCurve is { } authored)
        {
            sample = ReadEdgeUseUv(authored, parameter, reversed, includeTangent);
            return true;
        }

        sample = default;
        if (face.ProceduralBlend is not null)
            return false;
        var surface = face.Surface;
        var tolerance = Math.Min(SurfaceParameterCurves.MaximumTolerance, Math.Max(1e-12, Math.Max(Tolerance, edge.Tolerance)));
        if (recoverMissingTrim && edge.Interval.Length > 0 && SurfaceParameterCurves.TryRecoverFittedEdge(surface,
                new(edge.Curve, edge.Interval, reversed), out var recovered, tolerance, surface.ActiveSurfaceBounds))
        {
            cancellationToken.ThrowIfCancellationRequested();
            sample = ReadEdgeUseUv(recovered, parameter, reversed, includeTangent);
            return true;
        }

        cancellationToken.ThrowIfCancellationRequested();
        var (point, tangent) = includeTangent ? EvaluateSpatialEdgeTangent(edge, parameter, reversed) :
            (edge.Curve.Evaluate(edge.Interval.Evaluate(parameter), EdgeUseEvaluationSide(parameter)), default);
        if (!surface.TryDropPoint(point, out var drop))
            return false;
        cancellationToken.ThrowIfCancellationRequested();
        if (!includeTangent)
        {
            sample = new(drop.Parameters, null, IsProjected: true);
            return true;
        }

        var (_, du, dv) = ((ISurface3d?)face.Plane ?? surface).EvaluateWithDerivatives(drop.Parameters.X, drop.Parameters.Y);
        if (!SurfaceParameterDirections.TryResolveParameterDirection(du, dv, tangent, out var coefficients))
        {
            coefficients = du.Length < dv.Length ? new(0, tangent.Dot(dv)) : new(tangent.Dot(du), 0);
            if (!double.IsFinite(coefficients.X) || !double.IsFinite(coefficients.Y))
                return false;
        }
        sample = new(drop.Parameters, coefficients, IsProjected: true);
        return true;
    }

    private static (Point3d Point, Vector3d Tangent) EvaluateSpatialEdgeTangent(BrepEdge edge, double fraction, bool reversed)
    {
        var (point, tangent) = ReadFirstCurveDerivative(edge.Curve, edge.Interval.Evaluate(fraction), EdgeUseEvaluationSide(fraction));
        return (point, reversed ? tangent.Scale(-1) : tangent);
    }

    private static BrepEdgeUseUvSample ReadEdgeUseUv(ICurve3d curve, double fraction, bool reversed, bool includeTangent)
    {
        if (curve is ICurve2d planar)
            return ReadEdgeUseUv(planar, fraction, reversed, includeTangent);
        if (!includeTangent)
            return new(EvaluateUv(curve, fraction), null, IsProjected: false);
        var (point, tangent) = ReadFirstCurveDerivative(curve, double.Lerp(curve.DomainStart, curve.DomainEnd, fraction),
            EdgeUseEvaluationSide(fraction));
        var sign = reversed ? -1 : 1;
        return new(new(point.X, point.Y), new Vector2d(sign * tangent.X, sign * tangent.Y), IsProjected: false);
    }

    private static BrepEdgeUseUvSample ReadEdgeUseUv(ICurve2d curve, double fraction, bool reversed, bool includeTangent)
    {
        var t = double.Lerp(curve.DomainStart, curve.DomainEnd, fraction);
        var side = EdgeUseEvaluationSide(fraction);
        if (!includeTangent)
            return new(curve.Evaluate(t, side), null, IsProjected: false);
        var (point, tangent) = curve.EvaluateWithDerivative(t, side);
        return new(point, reversed ? new Vector2d(-tangent.X, -tangent.Y) : tangent, IsProjected: false);
    }

    private static SplineKnotSide EdgeUseEvaluationSide(double fraction) =>
        fraction == 1 ? SplineKnotSide.Left : SplineKnotSide.Right;

    private static (Point3d Point, Vector3d Derivative) ReadFirstCurveDerivative(ICurve3d curve, double parameter, SplineKnotSide side)
    {
        switch (curve)
        {
            case BSplineCurve spline:
                return spline.EvaluateWithDerivative(parameter, side);
            case HomogeneousBSplineCurve homogeneous:
                return homogeneous.EvaluateWithDerivative(parameter, side);
            case CurveOnSurface trace:
                return trace.EvaluateWithDerivative(parameter, side);
            case OffsetCurve3d offset:
                return offset.EvaluateWithDerivative(parameter, side);
            default:
                var jet = curve.EvaluateJet(parameter, side);
                return (jet.Position, jet.FirstDerivative);
        }
    }
}
