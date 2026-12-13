// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/blend/fillet_section/setback_station.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A support foot at one edge station and its motion as the setback changes.</summary>
/// <param name="Parameters">The support parameters of the foot.</param>
/// <param name="Point">The foot in model coordinates.</param>
/// <param name="SetbackDerivative">The derivative of the foot position with respect to setback distance.</param>
public readonly record struct ChamferSetbackFoot(Point2d Parameters, Point3d Point, Vector3d SetbackDerivative);

public static partial class ExactRoundBuilder
{
    /// <summary>Finds the unit tangent across the edge on the support at one station.</summary>
    /// <param name="support">The support surface.</param>
    /// <param name="edgeParameters">The support parameters at the edge station.</param>
    /// <param name="edge">The edge jet at the station. Only its first derivative is used.</param>
    /// <param name="intoFace">A direction whose projection selects the tangent sense into the face.</param>
    /// <param name="tangent">The selected unit tangent on success.</param>
    /// <returns>True when the tangent is finite, nonzero, and its sense can be determined.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="support"/> is null.</exception>
    /// <remarks>Exceptions from evaluating <paramref name="support"/> propagate to the caller.</remarks>
    public static bool TryGetChamferSetbackTangent(ISurface3d support, Point2d edgeParameters, CurveDerivatives3d edge,
        Vector3d intoFace, out Vector3d tangent)
    {
        // SolidCore blend/fillet_section/setback_station.rs::setback_tangent.
        ArgumentNullException.ThrowIfNull(support);
        tangent = default;
        if (!edgeParameters.IsFinite || !edge.FirstDerivative.IsFinite || !intoFace.IsFinite)
            return false;

        var (_, u, v) = support.EvaluateWithDerivatives(edgeParameters.X, edgeParameters.Y);
        var across = u.Cross(v).Cross(edge.FirstDerivative);
        var length = Math.Sqrt(across.LengthSquared);
        if (!(length > 0 && double.IsFinite(length)))
            return false;

        var unit = across.Scale(1 / length);
        var side = unit.Dot(intoFace);
        if (!double.IsFinite(side) || side == 0)
            return false;

        tangent = side > 0 ? unit : unit.Scale(-1);
        return true;
    }

    /// <summary>Finds the first-order support parameters for starting a setback foot solve.</summary>
    /// <param name="support">The support surface.</param>
    /// <param name="edgeParameters">The support parameters at the edge station.</param>
    /// <param name="tangent">The direction across the edge. Use a unit vector for a distance-based displacement.</param>
    /// <param name="setback">The finite positive setback distance in model units.</param>
    /// <param name="seed">The estimated support parameters on success.</param>
    /// <returns>True when a nonsingular tangent system gives finite parameters.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="support"/> is null.</exception>
    /// <remarks>Exceptions from evaluating <paramref name="support"/> propagate to the caller.</remarks>
    public static bool TryGetChamferSetbackSeed(ISurface3d support, Point2d edgeParameters, Vector3d tangent,
        double setback, out Point2d seed)
    {
        // SolidCore blend/fillet_section/setback_station.rs::setback_start.
        ArgumentNullException.ThrowIfNull(support);
        seed = default;
        if (!edgeParameters.IsFinite || !tangent.IsFinite || !(setback > 0 && double.IsFinite(setback)))
            return false;

        var (_, u, v) = support.EvaluateWithDerivatives(edgeParameters.X, edgeParameters.Y);
        var uv = u.Dot(v);
        var rhs = new Vector2d(setback * u.Dot(tangent), setback * v.Dot(tangent));
        if (!TrySolveChamferSetbackSystem(new(u.Dot(u), uv), new(uv, v.Dot(v)), rhs, out var step))
            return false;

        var result = edgeParameters.Along(step, 1);
        if (!result.IsFinite)
            return false;
        seed = result;
        return true;
    }

    /// <summary>Finds a local setback foot in the section perpendicular to the edge tangent.</summary>
    /// <param name="support">The support surface.</param>
    /// <param name="edge">The edge jet at the station. Only its position and first derivative are used.</param>
    /// <param name="setback">The finite positive setback distance in model units.</param>
    /// <param name="seed">The initial support parameters on the desired side of the edge.</param>
    /// <param name="foot">The support parameters, position, and derivative on success.</param>
    /// <returns>True when the local Newton solve settles with a finite foot and derivative.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="support"/> is null.</exception>
    /// <remarks>
    /// The supplied seed selects the root reached within forty steps. The stopping criterion is the
    /// size of the parameter step. First-crossing guarantees require a separate enclosure proof.
    /// Exceptions from evaluating <paramref name="support"/> propagate to the caller.
    /// </remarks>
    public static bool TrySolveChamferSetbackFoot(ISurface3d support, CurveDerivatives3d edge, double setback,
        Point2d seed, out ChamferSetbackFoot foot)
    {
        // SolidCore blend/fillet_section/setback_station.rs::setback_foot and foot_at.
        const int maximumSteps = 40;
        const double stationStep = 1e-12;
        ArgumentNullException.ThrowIfNull(support);
        foot = default;
        if (!seed.IsFinite || !edge.Position.IsFinite || !edge.FirstDerivative.IsFinite ||
            !(setback > 0 && double.IsFinite(setback)))
            return false;
        var setbackSquared = setback * setback;
        if (!double.IsFinite(setbackSquared))
            return false;

        var parameters = seed;
        for (var i = 0; i < maximumSteps; i++)
        {
            var (point, u, v) = support.EvaluateWithDerivatives(parameters.X, parameters.Y);
            var delta = point.OffsetFrom(edge.Position);
            var rhs = new Vector2d(0.5 * (delta.LengthSquared - setbackSquared), delta.Dot(edge.FirstDerivative));
            if (!TrySolveChamferSetbackFootSystem(delta, edge.FirstDerivative, u, v, rhs, out var step))
                return false;

            parameters = parameters.Along(step, -1);
            if (!parameters.IsFinite)
                return false;
            if (Math.Abs(step.X) <= stationStep * (1 + Math.Abs(parameters.X)) &&
                Math.Abs(step.Y) <= stationStep * (1 + Math.Abs(parameters.Y)))
                return TryReadChamferSetbackFoot(support, edge, setback, parameters, out foot);
        }

        return false;
    }

    private static bool TryReadChamferSetbackFoot(ISurface3d support, CurveDerivatives3d edge, double setback,
        Point2d parameters, out ChamferSetbackFoot foot)
    {
        foot = default;
        var (point, u, v) = support.EvaluateWithDerivatives(parameters.X, parameters.Y);
        if (!point.IsFinite || !TrySolveChamferSetbackFootSystem(point.OffsetFrom(edge.Position), edge.FirstDerivative,
                u, v, new(setback, 0), out var change))
            return false;

        var derivative = u.Scale(change.X).Add(v.Scale(change.Y));
        if (!derivative.IsFinite)
            return false;
        foot = new(parameters, point, derivative);
        return true;
    }

    private static bool TrySolveChamferSetbackFootSystem(Vector3d delta, Vector3d edgeTangent, Vector3d u, Vector3d v,
        Vector2d rhs, out Vector2d solution) =>
        TrySolveChamferSetbackSystem(new(delta.Dot(u), delta.Dot(v)), new(u.Dot(edgeTangent), v.Dot(edgeTangent)),
            rhs, out solution);

    private static bool TrySolveChamferSetbackSystem(Vector2d first, Vector2d second, Vector2d rhs, out Vector2d solution)
    {
        // The native inverse accepts every nonzero finite determinant with a finite inverse.
        solution = default;
        var determinant = first.Cross(second);
        if (determinant == 0 || !double.IsFinite(determinant))
            return false;
        var inverseFirst = new Vector2d(second.Y / determinant, -first.Y / determinant);
        var inverseSecond = new Vector2d(-second.X / determinant, first.X / determinant);
        if (!double.IsFinite(inverseFirst.X) || !double.IsFinite(inverseFirst.Y) ||
            !double.IsFinite(inverseSecond.X) || !double.IsFinite(inverseSecond.Y))
            return false;
        var result = new Vector2d(inverseFirst.Dot(rhs), inverseSecond.Dot(rhs));
        if (!double.IsFinite(result.X) || !double.IsFinite(result.Y))
            return false;
        solution = result;
        return true;
    }
}
