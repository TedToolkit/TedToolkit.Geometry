// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/helix.rs::place_helix and solidcore-ops/src/curve.rs::helix.

namespace TedToolkit.Geometry;

/// <summary>The quantities supplied to determine the height and winding.</summary>
public enum HelixInput
{
    /// <summary>Snap the requested turns to the end direction and use the available height.</summary>
    Turns,
    /// <summary>Fit the pitch to the available height or choose the nearest turns to an end point.</summary>
    Pitch,
    /// <summary>The snapped turns and requested pitch fix the height.</summary>
    TurnsAndPitch,
}

/// <summary>A helix condition given by an angle in degrees or a point in model space.</summary>
/// <param name="AngleDegrees">Angle from the least aligned world axis projected perpendicular to the support axis.</param>
/// <param name="Point">If present, supplies the axial station and radial direction in place of the angle.</param>
public readonly record struct HelixEnd(double AngleDegrees = 0, Point3d? Point = null);

/// <summary>Winding and end conditions on a circular cylinder or cone.</summary>
/// <param name="Input">Which of the turn count and pitch to use.</param>
/// <param name="Turns">Requested turn count in (0, 10000], including any fractional turn.</param>
/// <param name="Pitch">Requested positive rise per turn in model units.</param>
/// <param name="Start">The start condition. The default is zero degrees.</param>
/// <param name="End">The end condition. The default is zero degrees.</param>
/// <param name="RightHanded">Whether the angle increases about the directed axis from start to end.</param>
public readonly record struct HelixRequest(HelixInput Input, double Turns = 0, double Pitch = 0,
    HelixEnd Start = default, HelixEnd End = default, bool RightHanded = true);

/// <summary>Reasons a winding cannot be placed on the selected support.</summary>
public enum HelixRefusal
{
    /// <summary>The support or its extent is unavailable.</summary>
    Surface,
    /// <summary>The requested or derived turn count is outside the placement range.</summary>
    Turns,
    /// <summary>The requested pitch must be finite and positive.</summary>
    Pitch,
    /// <summary>A station point lacks a usable radial direction.</summary>
    PointOnAxis,
    /// <summary>An angular condition is nonfinite.</summary>
    Angle,
    /// <summary>An end station would overdetermine the height.</summary>
    EndPointWithTurnsAndPitch,
    /// <summary>The two levels cannot provide a positive rise at this scale.</summary>
    NoHeight,
    /// <summary>The winding reaches or passes the cone tip.</summary>
    Apex,
    /// <summary>The shortest winding to the requested angle exceeds the available rise.</summary>
    PitchPastFace,
}

/// <summary>A helix positioned about the directed Z axis of its start frame.</summary>
/// <param name="Frame">The axis origin at the start station, with X pointing toward the start.</param>
/// <param name="Height">The positive rise in model units.</param>
/// <param name="StartRadius">The support radius at the start.</param>
/// <param name="EndRadius">The support radius at the end.</param>
/// <param name="Turns">The number of turns after snapping to the end direction.</param>
/// <param name="RightHanded">Whether the curve winds toward local Y from local X.</param>
/// <param name="Start">The start on the support.</param>
/// <param name="End">The end on the support.</param>
public sealed record HelixPlacement(Frame3d Frame, double Height, double StartRadius, double EndRadius,
    double Turns, bool RightHanded, Point3d Start, Point3d End)
{
    private const double WholeTurn = 1e-9;

    /// <summary>Gets the realized rise per turn in model units.</summary>
    public double Pitch => Height / Turns;

    /// <summary>Gets the fit tolerance, one millionth of the largest dimension with a floor of 1e-6.</summary>
    public double Tolerance => Math.Max(1, Math.Max(Height, Math.Max(StartRadius, EndRadius))) * 1e-6;

    /// <summary>Places a helix on a cylindrical or conical support over a generator's axial extent.</summary>
    /// <param name="surface">A cylinder or cone. A cone's axis points from the apex into the positive-radius side.</param>
    /// <param name="extent">The axial interval in model units from the cylinder origin or cone apex, along that axis.</param>
    /// <param name="request">The winding and station conditions. Angles are degrees about the support axis.</param>
    /// <param name="placement">The solved winding, or null on refusal.</param>
    /// <returns>Null on success, otherwise the reason for refusal.</returns>
    /// <remarks>World X, Y, Z break ties in that order for the least aligned reference axis.
    /// A point specifies height and bearing. It need not have the support radius. The height may
    /// extend beyond the face when both pitch and turns are specified.</remarks>
    public static HelixRefusal? Place(ISurface3d surface, ParameterInterval extent, HelixRequest request,
        out HelixPlacement? placement)
    {
        placement = null;
        if (!ReadSupport(surface, out var origin, out var axis, out var radius, out var slope) ||
            !(double.IsFinite(extent.Min) && double.IsFinite(extent.Max) && extent.Min <= extent.Max) ||
            !Enum.IsDefined(request.Input))
            return HelixRefusal.Surface;
        if (request.Input != HelixInput.Pitch && !(request.Turns > 0 && request.Turns <= 10000))
            return HelixRefusal.Turns;
        if (request.Input != HelixInput.Turns && !(request.Pitch > 0 && double.IsFinite(request.Pitch)))
            return HelixRefusal.Pitch;
        if (request.Input == HelixInput.TurnsAndPitch && request.End.Point.HasValue)
            return HelixRefusal.EndPointWithTurnsAndPitch;

        var low = extent.Min;
        var high = extent.Max;
        var size = Math.Max(Math.Max(1, high - low), Math.Max(Math.Abs(Radius(low)), Math.Abs(Radius(high))));
        var tiny = size * 1e-9;
        var reference = Reference(axis);
        var transverse = axis.Cross(reference);
        if (ReadEnd(request.Start, out var x, out var start) is { } startFailure)
            return startFailure;
        if (ReadEnd(request.End, out var direction, out var end) is { } endFailure)
            return endFailure;

        var first = start ?? (end is { } e ? Far(e) : low);
        var far = Far(first);
        var available = Math.Abs(far - first);
        var up = (end ?? far) >= first;
        var z = up ? axis : axis.Scale(-1);
        var y = z.Cross(x);
        var sweep = Math.Atan2(direction.Dot(y), direction.Dot(x));
        var part = (request.RightHanded ? sweep : -sweep) / Math.Tau;
        if (part < 0)
            part += 1;
        if (part < WholeTurn || part > 1 - WholeTurn)
            part = 0;
        var height = end is { } stop ? Math.Abs(stop - first) : available;
        var target = request.Input == HelixInput.Pitch ? height / request.Pitch : request.Turns;
        var fit = request.Input == HelixInput.Pitch && end is null;
        var count = fit ? Math.Floor(target - part + WholeTurn) : Math.Round(target - part, MidpointRounding.AwayFromZero);
        var turns = count + part;
        var least = part == 0 ? 1 : part;
        if (turns < least - WholeTurn)
            turns = least;

        if (fit || request.Input == HelixInput.TurnsAndPitch)
            height = turns * request.Pitch;
        if (fit)
        {
            var reach = Math.Sqrt(origin.OffsetFrom(default).LengthSquared) + Math.Max(Math.Abs(low), Math.Abs(high)) + size;
            if (height > available * (1 + WholeTurn) + 16 * 2.2204460492503131e-16 * reach)
                return HelixRefusal.PitchPastFace;
        }
        if (!(double.IsFinite(height) && height > tiny))
            return HelixRefusal.NoHeight;
        if (!(turns > 0 && turns <= 10001))
            return HelixRefusal.Turns;
        var last = up ? first + height : first - height;
        var r0 = Radius(first);
        var r1 = Radius(last);
        if (!(r0 > tiny && r1 > tiny))
            return HelixRefusal.Apex;
        var center = origin.Along(axis, first);
        var from = center.Along(x, r0);
        var to = origin.Along(axis, last).Along(direction, r1);
        if (!from.IsFinite || !to.IsFinite || !Frame3d.TryCreate(center, x, y, out var frame))
            return HelixRefusal.Surface;
        placement = new(frame, height, r0, r1, turns, request.RightHanded, from, to);
        return null;

        double Radius(double station) => radius + slope * station;
        double Far(double station) => Math.Abs(station - low) >= Math.Abs(station - high) ? low : high;

        HelixRefusal? ReadEnd(HelixEnd condition, out Vector3d radial, out double? level)
        {
            radial = default;
            level = null;
            if (condition.Point is { } point)
            {
                var delta = point.OffsetFrom(origin);
                var station = delta.Dot(axis);
                var perpendicular = delta.Subtract(axis.Scale(station));
                if (!point.IsFinite || Math.Sqrt(perpendicular.LengthSquared) <= tiny ||
                    !perpendicular.TryNormalizeDirection(out radial))
                    return HelixRefusal.PointOnAxis;
                level = station;
                return null;
            }
            if (!double.IsFinite(condition.AngleDegrees))
                return HelixRefusal.Angle;
            var (sin, cos) = Math.SinCos(condition.AngleDegrees % 360 * (Math.PI / 180));
            radial = reference.Scale(cos).Add(transverse.Scale(sin));
            return null;
        }
    }

    internal static bool ReadSupport(ISurface3d surface, out Point3d origin, out Vector3d axis, out double radius, out double slope)
    {
        origin = default;
        axis = default;
        radius = slope = 0;
        if (surface is CylinderSurface3d tube)
        {
            origin = tube.Frame.Origin;
            axis = tube.Frame.ZAxis;
            radius = tube.Radius;
        }
        else if (surface is ConeSurface3d cone)
        {
            slope = Math.Abs(cone.Slope);
            axis = cone.Frame.ZAxis.Scale(Math.Sign(cone.Slope));
            origin = cone.Frame.Origin.Along(axis, -cone.RadiusAtOrigin / slope);
        }
        else
            return false;

        // The normalization routine clears its out argument before reading its receiver.
        var direction = axis;
        return origin.IsFinite && direction.TryNormalizeDirection(out axis);
    }

    private static Vector3d Reference(Vector3d axis)
    {
        var world = new Vector3d(1, 0, 0);
        if (Math.Abs(axis.Y) < Math.Abs(axis.X))
            world = new(0, 1, 0);
        if (Math.Abs(axis.Z) < Math.Abs(world.Dot(axis)))
            world = new(0, 0, 1);
        var projection = world.Subtract(axis.Scale(world.Dot(axis)));
        return projection.Divide(Math.Sqrt(projection.LengthSquared));
    }

    /// <summary>Fits the positioned helix as a cubic spline on [0, 1] at the placement tolerance.</summary>
    /// <param name="curve">The fitted curve on success, otherwise null.</param>
    /// <returns>The fit status. The curve constructor accepts up to 124 turns and dimensions up to 1e9.</returns>
    public HelixFitStatus Fit(out BSplineCurve? curve)
    {
        curve = null;
        if (!(Turns <= 124 && Height <= 1e9 && StartRadius <= 1e9 && EndRadius <= 1e9))
            return HelixFitStatus.InvalidInput;
        var status = BSplineCurve.FitHelix(default, Height, StartRadius, EndRadius, Turns, RightHanded, Tolerance, out var local);
        if (status != HelixFitStatus.Success || local is null)
            return status;
        var poles = local.ControlPoints.ToArray();
        for (var i = 0; i < poles.Length; i++)
        {
            poles[i] = Frame.ToWorld(poles[i]);
            if (!poles[i].IsFinite)
                return HelixFitStatus.NumericalFailure;
        }
        curve = new BSplineCurve(3, poles, local.Knots);
        return HelixFitStatus.Success;
    }
}
