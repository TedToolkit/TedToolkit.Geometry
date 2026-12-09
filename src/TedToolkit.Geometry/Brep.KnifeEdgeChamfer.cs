// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the tangent plane/cylinder knife section and its width limit in SolidCore's fit_size.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>The distance limit of a knife-edge chamfer on a uniform prism.</summary>
/// <param name="EmptyAtDistance">The chamfer distance at which it removes the entire prism.</param>
/// <param name="SuggestedDistance">The smaller distance after applying the edge's fit margin.</param>
public readonly record struct KnifeEdgeChamferLimit(double EmptyAtDistance, double SuggestedDistance);

public sealed partial class Brep
{
    /// <summary>Creates the ruled chord between the two contacts of an equal-distance knife-edge chamfer.</summary>
    /// <param name="edge">A straight edge where a plane and cylindrical wall touch with coincident inward directions.</param>
    /// <param name="distance">The common positive distance, which is the radius of the ball defining the contacts.</param>
    /// <param name="surface">The chord swept along the edge on success.</param>
    /// <param name="tolerance">The positive finite model-space tolerance for identifying the tangent supports.</param>
    /// <returns>True when the plane and circular cylinder supply a regular contact section.</returns>
    /// <remarks>V runs from the planar contact at zero to the cylindrical contact at one. The section can lie beyond the face trims.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID, distance or tolerance is invalid.</exception>
    public bool TryCreateKnifeEdgeChamferSurface(BrepEdgeId edge, double distance,
        [NotNullWhen(true)] out BSplineSurface? surface, double tolerance = 1e-8)
    {
        ValidateKnifeChamferInputs(distance, tolerance);
        surface = null;
        if (!TryReadKnifeChamferSite(edge, tolerance, out var site) || site.ReadChord(distance) is not { } chord)
            return false;
        var a = site.Frame.ToWorld(new Point3d(chord.Plane.X, chord.Plane.Y, 0));
        var b = site.Frame.ToWorld(new Point3d(chord.Cylinder.X, chord.Cylinder.Y, 0));
        var along = site.Travel;
        if (!a.IsFinite || !b.IsFinite || !a.Along(along, 1).IsFinite || !b.Along(along, 1).IsFinite)
            return false;
        surface = new(1, 1, [a, b, a.Along(along, 1), b.Along(along, 1)], [0, 0, site.Length, site.Length], [0, 0, 1, 1]);
        return true;
    }

    /// <summary>Measures the knife-edge chamfer distance that just removes the whole prism.</summary>
    /// <param name="edge">The knife edge of a closed uniform extrusion with a straight and circular profile.</param>
    /// <param name="limit">The empty-part distance and the smaller suggested distance on success.</param>
    /// <param name="tolerance">The positive finite model-space tolerance for identifying the tangent supports.</param>
    /// <returns>True when the prism's profile stays on the knife's material side and supplies a finite limit.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID or tolerance is invalid.</exception>
    public bool TryGetKnifeEdgeChamferLimit(BrepEdgeId edge, out KnifeEdgeChamferLimit limit, double tolerance = 1e-8)
    {
        ValidateKnifeChamferInputs(1, tolerance);
        limit = default;
        return TryReadKnifeChamferSite(edge, tolerance, out var site) &&
            TryReadKnifeChamferPrism(site, tolerance, out _, out limit);
    }

    /// <summary>Clips a solid along the equal-distance chamfer chord at a knife edge.</summary>
    /// <param name="edge">The straight knife edge spanning the body along the cylinder's axis.</param>
    /// <param name="distance">The common positive chamfer distance in model units.</param>
    /// <param name="result">The retained solid with fresh topology IDs on success.</param>
    /// <param name="tolerance">The positive finite model-space tolerance for identifying the supports and joining the retained profile.</param>
    /// <returns>True when the cut divides the body and leaves a closed material boundary.</returns>
    /// <remarks>The chord can continue past the original support trims and clip neighboring walls. Use
    /// <see cref="TryFindKnifeEdgeChamferOverflow"/> for the fit diagnostic when it takes the entire body.
    /// A certified uniform line-and-arc prism is clipped in its profile. Other solids are split with a bounded planar tool.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID, distance or tolerance is invalid.</exception>
    public bool TryInsertKnifeEdgeChamfer(BrepEdgeId edge, double distance, [NotNullWhen(true)] out Brep? result,
        double tolerance = 1e-8)
    {
        ValidateKnifeChamferInputs(distance, tolerance);
        result = null;
        if (!TryReadKnifeChamferSite(edge, tolerance, out var site) || !IsManifoldSolid || site.ReadChord(distance) is not { } chord)
            return false;
        try
        {
            if (!TryReadKnifeChamferPrism(site, tolerance, out var prism, out var limit))
                return TrySplitKnifeChamferBody(site, chord, tolerance, out result);
            if (distance >= limit.EmptyAtDistance || !TryClipKnifeProfile(prism.Region.Outer, chord, tolerance, out var retained))
                return false;
            result = BrepPrimitives.CreateProfilePrism(new(retained, []), site.Frame, prism.Lower, prism.Upper,
                joinTolerance: tolerance, zoneTolerance: tolerance);
            return true;
        }
        catch (Exception error) when (IsPrismRefusal(error) || error is InvalidOperationException)
        {
            return false;
        }
    }

    private bool TrySplitKnifeChamferBody(KnifeChamferSite site, KnifeChord chord, double tolerance, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        if (KnifeChordDiscardsBody(site, chord, tolerance))
            return false;
        var frame = site.Frame;
        var origin = frame.ToWorld(new Point3d(chord.Pivot.X, chord.Pivot.Y, 0));
        var along = frame.ZAxis;
        var across = frame.XAxis.Scale(chord.Normal.Y).Subtract(frame.YAxis.Scale(chord.Normal.X));
        var tool = new PlanarSurface3d(origin, along, across);
        var height = site.Travel.Dot(along);
        var lower = Math.Min(height, 0);
        var upper = Math.Max(height, 0);
        var reach = Math.Max(Math.Max(tolerance, site.EdgeZone), Tolerance);
        var bounds = Bounds2d.Empty;
        foreach (var face in Faces)
        {
            var deviation = KnifeFaceDeviation(face);
            foreach (var point in face.Surface.ControlPoints)
            {
                var uv = tool.GetParameters(point);
                if (uv.X - deviation < lower - reach || uv.X + deviation > upper + reach)
                    return false;
                bounds = bounds.Include(new(uv.X - deviation, uv.Y - deviation));
                bounds = bounds.Include(new(uv.X + deviation, uv.Y + deviation));
            }
        }
        var margin = Math.Max(16 * reach, .01 * Math.Max(bounds.Width, bounds.Height));
        var domain = new Bounds2d(bounds.Min.X - margin, bounds.Min.Y - margin, bounds.Max.X + margin, bounds.Max.Y + margin);
        if (SplitBody(tool, domain) is not { } halves || ReferenceEquals(halves.Positive, this) || !halves.Positive.IsManifoldSolid)
            return false;
        result = halves.Positive;
        return true;
    }

    private static void ValidateKnifeChamferInputs(double distance, double tolerance)
    {
        if (!(distance > 0 && double.IsFinite(distance)))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
    }

    private bool TryReadKnifeChamferSite(BrepEdgeId id, double tolerance, out KnifeChamferSite site)
    {
        site = default;
        var uses = GetRadialEdgeUses(id);
        if (uses.Length != 2 || uses[0].Face == uses[1].Face ||
            !TryReadChamferFaceSides(uses[0].Face, uses[1].Face, out var first, out var second))
            return false;
        var guide = GetEdge(id);
        if (guide.StartVertex is not { } start || guide.EndVertex is not { } end || start == end)
            return false;
        try
        {
            var tip = guide.Curve.Evaluate(guide.Interval.Min);
            var travel = guide.Curve.Evaluate(guide.Interval.Max, SplineKnotSide.Left).OffsetFrom(tip);
            var length = travel.Length;
            var reach = Math.Max(tolerance, guide.Tolerance * .5);
            if (!(length > reach) || !travel.TryNormalizeDirection(out var along) ||
                !BrepCurveGeometry.ToBoundedSpline(guide, 0).TryReadOffsetLine(tolerance, out _))
                return false;
            var planeIsFirst = TryGetPrismPlane(GetFace(first.Face), out var plane, out _);
            var curved = GetFace(planeIsFirst ? second.Face : first.Face);
            if (!planeIsFirst && !TryGetPrismPlane(GetFace(second.Face), out plane, out _) || curved.ProceduralBlend is not null ||
                ReadKnifeCylinder(curved, tolerance) is not { } cylinder ||
                !(cylinder.Radius > reach) || along.Cross(cylinder.Frame.ZAxis).Length * length > reach ||
                Math.Abs(along.Dot(plane.ZAxis)) * length > reach ||
                Math.Abs(tip.OffsetFrom(plane.Origin).Dot(plane.ZAxis)) > reach)
                return false;

            var toward = cylinder.Frame.Origin.OffsetFrom(tip);
            toward = toward.Subtract(along.Scale(toward.Dot(along)));
            if (Math.Abs(toward.Length - cylinder.Radius) > reach || !toward.TryNormalizeDirection(out var inward) ||
                inward.Cross(plane.ZAxis).Length * cylinder.Radius > reach ||
                !TryGetEdgeUseBinormal(uses[0], guide.Interval.Midpoint, first, out var a) ||
                !TryGetEdgeUseBinormal(uses[1], guide.Interval.Midpoint, second, out var b) ||
                a.Binormal.Dot(b.Binormal) < Math.Cos(Math.PI / 360))
                return false;
            var direction = inward.Cross(along);
            if (direction.Dot(planeIsFirst ? a.Binormal : b.Binormal) < 0)
                direction = direction.Scale(-1);
            if (!Frame3d.TryReadOrthonormalAxes(tip, direction, inward, out var frame))
                return false;
            site = new(frame, travel, length, cylinder.Radius, guide.Tolerance,
                planeIsFirst ? first.Face : second.Face, planeIsFirst ? second.Face : first.Face);
            return true;
        }
        catch (Exception error) when (IsPrismRefusal(error))
        {
            return false;
        }
    }

    private static CylinderSurface3d? ReadKnifeCylinder(BrepFace face, double tolerance)
    {
        var cylinder = face.SurfaceLabel switch
        {
            CylinderFaceLabel label => new CylinderSurface3d(label.Frame, label.Radius),
            ConeFaceLabel { HalfAngleRadians: 0 } label => new CylinderSurface3d(label.Frame, label.RadiusAtOrigin),
            _ => null,
        };
        if (cylinder is not null && face.Surface.LiesOnAnalyticSupport(cylinder))
            return cylinder;
        return face.Surface.RecognizeAnalyticSupport(tolerance) as CylinderSurface3d;
    }

    private readonly record struct KnifeChamferSite(Frame3d Frame, Vector3d Travel, double Length, double Radius, double EdgeTolerance,
        BrepFaceId Plane, BrepFaceId Cylinder)
    {
        internal double EdgeZone => EdgeTolerance * .5;

        internal double FitMargin => GetChamferOpenFitMargin(EdgeTolerance);

        internal KnifeChord? ReadChord(double distance)
        {
            var ratio = Math.Sqrt(distance) / Math.Sqrt(Radius);
            var stem = Radius * ratio;
            var scale = 2 / (1 + ratio * ratio);
            var plane = new Point2d(2 * stem, 0);
            var curved = new Point2d(stem * scale, distance * scale);
            if (!plane.IsFinite || !curved.IsFinite || !(curved.Y > 0) || !new Vector2d(1, ratio).TryUnitize(out var normal))
                return null;
            return new(plane, curved, new(0, 2 * Radius), normal);
        }
    }

    private readonly record struct KnifeChord(Point2d Plane, Point2d Cylinder, Point2d Pivot, Vector2d Normal)
    {
        internal double SignedDistance(Point2d point) => point.OffsetFrom(Pivot).Dot(Normal);
    }
}
