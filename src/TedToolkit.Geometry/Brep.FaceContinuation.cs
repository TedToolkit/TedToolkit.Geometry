// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's query/faces_continue.rs.

namespace TedToolkit.Geometry;

/// <summary>The certificate for two faces that share an edge.</summary>
public enum BrepFaceContinuation
{
    /// <summary>The faces continue one analytic definition with the same outward side.</summary>
    Proved,
    /// <summary>The available definitions or face sides do not establish continuation.</summary>
    Undecided,
}

public sealed partial class Brep
{
    private bool?[]? _outwardFaceSides;

    /// <summary>Determines whether two incident faces continue a single analytic surface.</summary>
    /// <param name="edge">The common edge in this snapshot.</param>
    /// <param name="first">The first incident face.</param>
    /// <param name="second">The other incident face.</param>
    /// <returns>The continuation decision.</returns>
    /// <remarks>Placement and analytic dimensions must agree exactly. A two-sided sheet uses
    /// its primary side. A material boundary uses the side facing out of material.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">An ID is invalid.</exception>
    /// <exception cref="ArgumentException">The two faces are the same or the edge does not bound both.</exception>
    public BrepFaceContinuation GetFaceContinuation(BrepEdgeId edge, BrepFaceId first, BrepFaceId second)
    {
        var a = RequireFaceForQuery(first);
        var b = RequireFaceForQuery(second);
        var uses = GetRadialEdgeUses(edge);
        if (first == second)
            throw new ArgumentException("The continuation requires two distinct faces.", nameof(second));

        var incidentA = false;
        var incidentB = false;
        foreach (var use in uses)
        {
            incidentA |= use.Face == first;
            incidentB |= use.Face == second;
        }
        if (!incidentA || !incidentB)
            throw new ArgumentException("The edge must bound both faces.", nameof(edge));

        if (!SameFaceDefinition(a, b))
            return BrepFaceContinuation.Undecided;
        var sides = LazyInitializer.EnsureInitialized(ref _outwardFaceSides, ReadOutwardSides);
        return sides[first.Index] is { } outward && sides[second.Index] == outward
            ? BrepFaceContinuation.Proved : BrepFaceContinuation.Undecided;
    }

    internal bool?[] ReadOutwardSides()
    {
        var present = new byte[_faces.Length];
        var material = new byte[_faces.Length];
        foreach (var region in _regions)
            foreach (var shell in region.Shells)
                foreach (var use in GetShell(shell).Faces)
                {
                    var side = use.IsReversed ? (byte)2 : (byte)1;
                    present[use.Face.Index] |= side;
                    if (!region.IsVoid)
                        material[use.Face.Index] |= side;
                }

        var result = new bool?[_faces.Length];
        for (var i = 0; i < result.Length; i++)
            if (present[i] == 3 && material[i] != 3)
                // The use points into its region. For one material side, take the opposite use.
                result[i] = material[i] == 0 ? _faces[i].FirstSideIsReversed : material[i] == 1;
        return result;
    }

    private static bool SameFaceDefinition(BrepFace first, BrepFace second)
    {
        if (first.ProceduralBlend is not null || second.ProceduralBlend is not null)
            return false;
        if (first.Plane is { } a && second.Plane is { } b)
            return a.Origin == b.Origin && SameDirection(a.AxisU, b.AxisU) && SameDirection(a.AxisV, b.AxisV);

        var label = first.SurfaceLabel;
        var other = second.SurfaceLabel;
        try
        {
            ISurface3d? analytic = (label, other) switch
            {
                (CylinderFaceLabel c, CylinderFaceLabel d)
                    when c.Frame == d.Frame && SameBits(c.Radius, d.Radius) => new CylinderSurface3d(c.Frame, c.Radius),
                (ConeFaceLabel c, ConeFaceLabel d)
                    when c.Frame == d.Frame && SameBits(c.RadiusAtOrigin, d.RadiusAtOrigin) &&
                        SameBits(c.HalfAngleRadians, d.HalfAngleRadians) => new ConeSurface3d(c.Frame, c.RadiusAtOrigin, c.HalfAngleRadians),
                (SphereFaceLabel c, SphereFaceLabel d)
                    when c.Frame == d.Frame && SameBits(c.Radius, d.Radius) => new SphereSurface3d(c.Frame, c.Radius),
                (TorusFaceLabel c, TorusFaceLabel d)
                    when c.Frame == d.Frame && SameBits(c.MajorRadius, d.MajorRadius) && SameBits(c.MinorRadius, d.MinorRadius) =>
                        new ToroidalSurface3d(c.Frame, c.MajorRadius, c.MinorRadius),
                _ => null,
            };
            return analytic is not null && first.Surface.LiesOnAnalyticSupport(analytic) && second.Surface.LiesOnAnalyticSupport(analytic) &&
                ReadAnalyticChart(first.Surface, analytic) is { } chart && ReadAnalyticChart(second.Surface, analytic) == chart;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            return false;
        }

        static bool SameBits(double x, double y) => BitConverter.DoubleToInt64Bits(x) == BitConverter.DoubleToInt64Bits(y);
        static bool SameDirection(Vector3d x, Vector3d y) =>
            x == y || x.TryNormalizeDirection(out var a) && y.TryNormalizeDirection(out var b) && a == b;
    }

    private static (bool AngularV, bool ReverseNormal)? ReadAnalyticChart(BSplineSurface spline, ISurface3d analytic)
    {
        var frame = analytic switch
        {
            CylinderSurface3d cylinder => cylinder.Frame,
            ConeSurface3d cone => cone.Frame,
            SphereSurface3d sphere => sphere.Frame,
            ToroidalSurface3d torus => torus.Frame,
            _ => throw new InvalidOperationException("Expected an analytic surface of revolution."),
        };
        var domain = spline.ActiveSurfaceBounds;
        // At a regular chart point exactly one parameter follows the angular
        // direction. The other follows the meridian. The sign of their normal
        // gives the sense of the oriented chart of the analytic surface.
        (bool AngularV, bool ReverseNormal)? chart = null;
        foreach (var u in new[] { .5, .25, .75 })
            foreach (var v in new[] { .5, .25, .75 })
            {
                var (point, du, dv) = spline.EvaluateWithDerivatives(domain.U.Evaluate(u), domain.V.Evaluate(v));
                var delta = point.OffsetFrom(frame.Origin);
                var axis = frame.ZAxis;
                var radial = delta.Subtract(axis.Scale(delta.Dot(axis)));
                if (!radial.TryNormalizeDirection(out var across) || !du.TryNormalizeDirection(out var forwardU) ||
                    !dv.TryNormalizeDirection(out var forwardV) || !forwardU.Cross(forwardV).TryNormalizeDirection(out var normal))
                    continue;
                var angular = axis.Cross(across);
                var uAngular = Math.Abs(forwardU.Dot(angular));
                var vAngular = Math.Abs(forwardV.Dot(angular));
                const double transverse = 1e-8;
                var alongU = uAngular > 1 - transverse && vAngular < transverse;
                var alongV = vAngular > 1 - transverse && uAngular < transverse;
                if (!alongU && !alongV)
                    return null;

                var reference = analytic switch
                {
                    ConeSurface3d cone => across.Subtract(axis.Scale(cone.Slope)),
                    SphereSurface3d => delta,
                    ToroidalSurface3d torus => TorusNormal(delta, across, torus.MajorRadius, torus.MinorRadius),
                    _ => across,
                };
                if (!reference.TryNormalizeDirection(out var unit) || Math.Abs(normal.Dot(unit)) <= 1 - transverse)
                    continue;
                var candidate = (alongV, normal.Dot(unit) < 0);
                if (chart is { } known && candidate != known)
                    return null;
                chart = candidate;
            }

        return chart;

        static Vector3d TorusNormal(Vector3d delta, Vector3d radial, double major, double minor)
        {
            var front = delta.Subtract(radial.Scale(major));
            var back = delta.Add(radial.Scale(major));
            return Math.Abs(front.Length - minor) <= Math.Abs(back.Length - minor) ? front : back;
        }
    }
}
