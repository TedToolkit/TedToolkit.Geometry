// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/form_curves.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Specifies whether a reversed rim has a unique matching cyclic shift.</summary>
public enum RimPhaseStatus
{
    /// <summary>No shift matches the endpoint distances.</summary>
    Missing,
    /// <summary>Exactly one shift matches.</summary>
    Unique,
    /// <summary>Multiple shifts match the endpoint distances.</summary>
    Ambiguous,
}

/// <summary>Tests and transports directed guide curves and fitted chart stations.</summary>
public static partial class FormCurveGeometry3d
{
    private const double MachineEpsilon = 2.2204460492503131e-16;

    /// <summary>Moves an authored control by the difference between its ordinary and continued coefficients.</summary>
    public static Point3d ContinueControl(Point3d point, Point3d ordinary, Point3d continued) =>
        point.Along(continued.OffsetFrom(ordinary), 1);

    /// <summary>Tests whether two chart positions agree within the supplied distance.</summary>
    public static bool StationsAgree(Point3d first, Point3d second, double tolerance) =>
        first.OffsetFrom(second).Length <= tolerance;

    /// <summary>Evaluates a station in its rational surface parameter domain and places it in world coordinates.</summary>
    /// <returns>True when the parameter and the projected position are finite and the station is in the active domain.</returns>
    public static bool TryEvaluatePlacedStation(HomogeneousBSplineSurface surface, Point2d parameter, Transform3d placement,
        out Point3d station)
    {
        ArgumentNullException.ThrowIfNull(surface);
        station = default;
        var u = surface.DomainU;
        var v = surface.DomainV;
        if (surface.DegreeU is < 1 or > 16 || surface.DegreeV is < 1 or > 16 ||
            !(u.Start <= parameter.X && parameter.X <= u.End && v.Start <= parameter.Y && parameter.Y <= v.End))
            return false;
        try
        {
            var placed = placement.Transform(surface.EvaluateWithDerivatives(parameter.X, parameter.Y).Point);
            if (!placed.IsFinite)
                return false;
            station = placed;
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    /// <summary>Gets the unit direction of an authored segment longer than 1e-9.</summary>
    public static bool TryGetSegmentDirection(Vector3d segment, out Vector3d unit)
    {
        var length = Math.Sqrt(segment.LengthSquared);
        var regular = length > 1e-9 && double.IsFinite(length);
        unit = regular ? segment.Divide(length) : default;
        return regular;
    }

    /// <summary>Gets the sine of the angle between two regular chart directions.</summary>
    public static bool TryGetTransverseSine(Vector3d first, Vector3d second, out double sine)
    {
        sine = default;
        if (!TryGetSegmentDirection(first, out first) || !TryGetSegmentDirection(second, out second))
            return false;
        sine = first.Cross(second).Length;
        return true;
    }

    /// <summary>Carries an authored offset between guide frames and adds it to the new station.</summary>
    public static Point3d TransportDetail(Point3d origin, Vector3d offset, Frame3d before, Frame3d after) =>
        origin.Along(after.ToWorld(before.ToLocal(offset)), 1);

    /// <summary>Constructs a guide frame with X along the first tangent and Y in the plane of both tangents.</summary>
    public static bool TryCreateGuideFrame(Point3d origin, Vector3d tangent, Vector3d across, out Frame3d frame)
    {
        frame = default;
        return TryGetSegmentDirection(tangent, out var x) && TryGetSegmentDirection(x.Cross(across), out var z) &&
            Frame3d.TryReadOrthonormalAxes(origin, x, z.Cross(x), out frame);
    }

    /// <summary>Orients a boundary plane normal to the signed area swept by consecutive stations.</summary>
    public static Vector3d OrientWindingNormal(Point3d origin, Vector3d normal, ReadOnlySpan<Point3d> stations)
    {
        Vector3d area = default;
        for (var i = 1; i < stations.Length; i++)
            area = area.Add(stations[i - 1].OffsetFrom(origin).Cross(stations[i].OffsetFrom(origin)));
        return area.Dot(normal) < 0 ? normal.Scale(-1) : normal;
    }

    /// <summary>Returns the fraction and distance of the closest point on a regular boundary segment.</summary>
    public static bool TryGetSegmentProximity(Point3d point, LineSegment3d segment, out (double Fraction, double Distance) proximity)
    {
        proximity = default;
        var delta = segment.End.OffsetFrom(segment.Start);
        var squared = delta.LengthSquared;
        if (!(squared >= 1e-20 && double.IsFinite(squared)))
            return false;
        var fraction = Math.Clamp(point.OffsetFrom(segment.Start).Dot(delta) / squared, 0, 1);
        var distance = segment.Start.Along(delta, fraction).OffsetFrom(point).Length;
        if (!double.IsFinite(distance))
            return false;
        proximity = (fraction, distance);
        return true;
    }

    /// <summary>Finds the oriented normal of a regular differential independently of each derivative's magnitude.</summary>
    public static bool TryGetSelectionNormal(Vector3d du, Vector3d dv, out Vector3d normal)
    {
        normal = default;
        if (!du.TryNormalizeDirection(out var u) || !dv.TryNormalizeDirection(out var v))
            return false;
        var cross = u.Cross(v);
        return cross.LengthSquared > 1e-16 && cross.TryNormalizeDirection(out normal);
    }

    /// <summary>Builds an editing frame from an oriented normal and a direction projected into its tangent plane.</summary>
    public static bool TryCreateSelectionFrame(Point3d origin, Vector3d tangent, Vector3d normal, out Frame3d frame)
    {
        frame = default;
        if (!tangent.TryNormalizeDirection(out var x) || !normal.TryNormalizeDirection(out var z))
            return false;
        var projection = x.Subtract(z.Scale(x.Dot(z)));
        return projection.LengthSquared > 1e-16 && projection.TryNormalizeDirection(out x) &&
            z.Cross(x).TryNormalizeDirection(out var y) && Frame3d.TryReadOrthonormalAxes(origin, x, y, out frame);
    }

    /// <summary>Builds an editing frame at a surface differential using a directed vector in its UV parameter space.</summary>
    public static bool TryCreateSelectionFrame(Point3d origin, Vector3d du, Vector3d dv, Vector2d direction, out Frame3d frame)
    {
        frame = default;
        return double.IsFinite(direction.X) && double.IsFinite(direction.Y) &&
            TryGetSelectionNormal(du, dv, out var normal) &&
            TryCreateSelectionFrame(origin, du.Scale(direction.X).Add(dv.Scale(direction.Y)), normal, out frame);
    }

    /// <summary>Gets the first plane's normal when all oriented planes coincide within arithmetic roundoff.</summary>
    public static bool TryGetCoplanarNormal(ReadOnlySpan<Frame3d> planes, out Vector3d normal)
    {
        normal = default;
        if (planes.IsEmpty)
            return false;
        var first = planes[0];
        var direction = first.XAxis.Cross(first.YAxis);
        const double tolerance = 64 * MachineEpsilon;
        for (var i = 1; i < planes.Length; i++)
        {
            var plane = planes[i];
            var scale = Math.Max(first.Origin.OffsetFrom(default).Length, plane.Origin.OffsetFrom(default).Length);
            var height = Math.Min(tolerance * (1 + scale), 1e-7);
            if (!(direction.Subtract(plane.XAxis.Cross(plane.YAxis)).Length <= tolerance &&
                Math.Abs(plane.Origin.OffsetFrom(first.Origin).Dot(direction)) <= height))
                return false;
        }
        normal = direction;
        return true;
    }

    /// <summary>Computes two cap offsets and a sewing tolerance for a planar wall.</summary>
    /// <remarks>For symmetric walls the sign of the thickness is ignored. Otherwise thickness is measured from the original plane.</remarks>
    public static bool TryGetWallOffsets(Vector3d normal, double thickness, bool symmetric,
        out (Vector3d First, Vector3d Second, double SewingTolerance) result)
    {
        result = default;
        var magnitude = Math.Abs(thickness);
        if (!(magnitude > 1e-9 && double.IsFinite(magnitude)) || !normal.IsFinite)
            return false;
        var delta = normal.Scale(symmetric ? magnitude : thickness);
        if (!delta.IsFinite)
            return false;
        var start = symmetric ? delta.Scale(-.5) : default;
        result = (start, start.Add(delta), Math.Min(magnitude * .01, 1e-7));
        return true;
    }

    /// <summary>Builds the homogeneous strip between two translated copies of a trimmed boundary.</summary>
    /// <param name="curve">The rational boundary of degree one through sixteen.</param>
    /// <param name="interval">The positive interval inside the curve's active domain.</param>
    /// <param name="firstOffset">The translation of the first row.</param>
    /// <param name="secondOffset">The translation of the second row.</param>
    /// <param name="remainingWork">The remaining control budget, charged for source controls and both trimmed rows.</param>
    /// <param name="strip">The surface on success, with U along the translation and V retaining the original trim interval.</param>
    public static bool TryCreateSweptTrim(HomogeneousBSplineCurve curve, ParameterInterval interval, Vector3d firstOffset,
        Vector3d secondOffset, ref int remainingWork, [NotNullWhen(true)] out HomogeneousBSplineSurface? strip)
    {
        ArgumentNullException.ThrowIfNull(curve);
        strip = null;
        if (curve.Degree is < 1 or > 16 || remainingWork < curve.ControlPoints.Length)
            return false;
        remainingWork -= curve.ControlPoints.Length;
        if (!(curve.DomainStart <= interval.Min && interval.Min < interval.Max && interval.Max <= curve.DomainEnd) ||
            !firstOffset.IsFinite || !secondOffset.IsFinite)
            return false;
        HomogeneousBSplineCurve trimmed;
        try
        {
            trimmed = curve.Extract(interval);
        }
        catch (ArithmeticException)
        {
            return false;
        }
        var source = trimmed.ControlPoints;
        if (source.Length > remainingWork / 2)
            return false;
        remainingWork -= 2 * source.Length;
        var rows = new HomogeneousPoint3d[2 * source.Length];
        for (var i = 0; i < source.Length; i++)
        {
            var control = source[i];
            var first = control.Numerator.Add(firstOffset.Scale(control.Weight));
            var second = control.Numerator.Add(secondOffset.Scale(control.Weight));
            if (!first.IsFinite || !second.IsFinite)
                return false;
            rows[i] = new(first, control.Weight);
            rows[i + source.Length] = new(second, control.Weight);
        }
        strip = new(1, curve.Degree, rows, [0, 0, 1, 1], trimmed.Knots);
        return true;
    }
}
