// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the station equations and branch retry in SolidCore's blend/foot_blend.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>The location of one weld toe and the parameters used to track it along a support surface.</summary>
/// <param name="Point">The solved toe in model coordinates.</param>
/// <param name="Parameters">The support's parameters at the toe.</param>
/// <param name="RootParameters">The support's parameters at the joint root.</param>
public readonly record struct WeldBeadFoot(Point3d Point, Point2d Parameters, Point2d RootParameters);

/// <summary>The reason a weld toe station could not be found.</summary>
public enum WeldBeadFootRefusal
{
    /// <summary>The toe was found.</summary>
    None,
    /// <summary>The leg or projection tolerance is invalid.</summary>
    Leg,
    /// <summary>The root could not be located on the support.</summary>
    RootOffSupport,
    /// <summary>The joint tangent or the support's normal does not define a transverse direction.</summary>
    Direction,
    /// <summary>The station is singular, on the other side, or beyond the support's open boundary.</summary>
    NoToe,
    /// <summary>Newton iteration did not reach the station.</summary>
    DidNotConverge,
}

/// <summary>Finds weld toes on one oriented support surface.</summary>
public sealed class WeldBeadFootSolver
{
    private const int Iterations = 40;
    private readonly ISurface3d _support;
    private readonly SurfaceProjector _projector;
    private readonly bool _reverse;

    /// <summary>Gets the original support surface.</summary>
    public ISurface3d Support => _support;

    /// <summary>Gets whether the toe side opposes the surface normal crossed with the tangent.</summary>
    public bool ReverseSide => _reverse;

    /// <summary>Sets the support surface and the side on which to find the weld toe.</summary>
    /// <param name="support">A surface supported by <see cref="SurfaceProjector"/>.</param>
    /// <param name="reverseSide">True to search opposite to the surface normal crossed with the joint tangent.</param>
    /// <exception cref="ArgumentNullException">The support is null.</exception>
    /// <exception cref="NotSupportedException">The support has no projection domain.</exception>
    public WeldBeadFootSolver(ISurface3d support, bool reverseSide = false)
    {
        _projector = new(support);
        _support = support;
        _reverse = reverseSide;
    }

    /// <summary>Finds a toe at the specified distance from the root and in the transverse joint plane.</summary>
    /// <param name="root">A point at the joint on the support.</param>
    /// <param name="tangent">The oriented tangent along the joint.</param>
    /// <param name="leg">The positive, finite straight-line distance from the root to the toe.</param>
    /// <param name="foot">The position and parameters on success.</param>
    /// <param name="failure">The reason the station was refused.</param>
    /// <param name="previous">A nearby solved station, used to seed a retry if needed.</param>
    /// <param name="rootTolerance">The finite nonnegative distance allowed between the joint and its support.</param>
    /// <returns>True when a toe on the requested side meets the transverse plane and the leg distance.</returns>
    /// <exception cref="ArithmeticException">The support could not be evaluated within double precision.</exception>
    public bool TryFindFoot(Point3d root, Vector3d tangent, double leg, out WeldBeadFoot foot,
        out WeldBeadFootRefusal failure, WeldBeadFoot? previous = null, double rootTolerance = Brep.DefaultTolerance)
    {
        foot = default;
        failure = WeldBeadFootRefusal.Leg;
        if (!(leg > 0 && double.IsFinite(leg) && rootTolerance >= 0 && double.IsFinite(rootTolerance)))
            return false;
        failure = WeldBeadFootRefusal.Direction;
        if (!tangent.TryUnitize(out var axis))
            return false;
        failure = WeldBeadFootRefusal.RootOffSupport;
        if (!TryLocateRoot(root, rootTolerance, previous, out var nearest))
            return false;

        var (_, du, dv) = _support.EvaluateWithDerivatives(nearest.Parameters.X, nearest.Parameters.Y);
        failure = WeldBeadFootRefusal.Direction;
        if (!du.Cross(dv).TryUnitize(out var normal) || !normal.Cross(axis).TryUnitize(out var into))
            return false;
        if (_reverse)
            into = into.Scale(-1);
        var target = root.Along(into, leg);
        var tolerance = 1e-11 + 1e-11 * root.MaximumMagnitude + 1e-11 * leg;
        failure = WeldBeadFootRefusal.NoToe;
        if (target.IsFinite && _projector.TryProject(target, out var seed, hint: nearest.Parameters))
        {
            failure = Solve(root, axis, into, leg, tolerance, seed.Parameters, nearest.Parameters, out foot);
            if (failure == WeldBeadFootRefusal.None)
                return true;
        }
        if (previous is not { } near)
            return false;
        var retry = Solve(root, axis, into, leg, tolerance, near.Parameters, nearest.Parameters, out foot);
        if (failure != WeldBeadFootRefusal.NoToe || retry == WeldBeadFootRefusal.None)
            failure = retry;
        return failure == WeldBeadFootRefusal.None;
    }

    internal bool TryLocateRoot(Point3d root, double tolerance, WeldBeadFoot? previous, out SurfaceProjection nearest)
    {
        nearest = default;
        var hint = previous is { } known && IsFinite(known.RootParameters) ? known.RootParameters : (Point2d?)null;
        return root.IsFinite && tolerance >= 0 && double.IsFinite(tolerance) &&
            _projector.TryProject(root, out nearest, tolerance, hint);
    }

    internal double MeasureCurveDeviation(BSplineCurve curve, int divisions)
    {
        var worst = 0d;
        Point2d? previous = null;
        for (var i = 1; i < divisions; i++)
        {
            var parameter = double.Lerp(curve.DomainStart, curve.DomainEnd, i / (double)divisions);
            if (!_projector.TryProject(curve.Evaluate(parameter), out var projection, hint: previous))
                return double.PositiveInfinity;
            worst = Math.Max(worst, projection.Distance);
            previous = projection.Parameters;
        }
        return worst;
    }

    private WeldBeadFootRefusal Solve(Point3d root, Vector3d tangent, Vector3d into, double leg, double tolerance,
        Point2d parameters, Point2d rootParameters, out WeldBeadFoot foot)
    {
        foot = default;
        var previousParameters = parameters;
        for (var iteration = 0; iteration < Iterations; iteration++)
        {
            if (!IsFinite(parameters))
                return WeldBeadFootRefusal.DidNotConverge;
            parameters = _projector.NormalizeStationParameters(parameters);
            var (point, du, dv) = _support.EvaluateWithDerivatives(parameters.X, parameters.Y);
            var radial = point.OffsetFrom(root);
            var scaled = radial.Divide(leg);
            var axialError = radial.Dot(tangent);
            var legError = radial.Dot(scaled) - leg;
            if (Math.Abs(axialError) <= tolerance && Math.Abs(legError) <= tolerance)
            {
                if (radial.Dot(into) <= 0)
                    return WeldBeadFootRefusal.NoToe;
                foot = new(point, parameters, rootParameters);
                return WeldBeadFootRefusal.None;
            }
            if (iteration != 0 && parameters == previousParameters)
                return WeldBeadFootRefusal.NoToe;
            var a = du.Dot(tangent);
            var b = dv.Dot(tangent);
            var c = 2 * scaled.Dot(du);
            var d = 2 * scaled.Dot(dv);
            var determinant = a * d - b * c;
            if (!(Math.Abs(determinant) > (double.BitIncrement(1) - 1) * (Math.Abs(a) + Math.Abs(b)) * (Math.Abs(c) + Math.Abs(d))))
                return WeldBeadFootRefusal.NoToe;
            previousParameters = parameters;
            parameters = new(parameters.X - (axialError * d - legError * b) / determinant,
                parameters.Y - (a * legError - c * axialError) / determinant);
        }
        return WeldBeadFootRefusal.DidNotConverge;
    }

    private static bool IsFinite(Point2d parameters) => double.IsFinite(parameters.X) && double.IsFinite(parameters.Y);
}
