// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts planning and profile operations in solidcore-ops/src/shaft_spline.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

/// <summary>Plans a portable shaft spline and produces the profile sections that a caller can use for forming or cutting.</summary>
public static class ShaftSplineOperations
{
    /// <summary>Plans the shaft and hub geometry from the portable inputs.</summary>
    /// <returns>True when a plan is available. Otherwise the refusal contains the failed check and parameter when known.</returns>
    public static bool TryCreatePlan(ShaftSplineParametersRecord input, [NotNullWhen(true)] out ShaftSplinePlanRecord? plan,
        [NotNullWhen(false)] out ShaftSplineRefusalRecord? refusal)
    {
        ArgumentNullException.ThrowIfNull(input);
        return Try(() => ShaftSplineConverter.ToRecord(ShaftSplinePlanner.CreatePlan(ShaftSplineConverter.ToKernel(input))), out plan, out refusal);
    }

    /// <summary>Fits an omitted or nearly matching major size to the shaft radius, preserving the other input values.</summary>
    public static ShaftSplineParametersRecord FitToShaft(ShaftSplineParametersRecord input, double radius)
    {
        var fitted = ShaftSplinePlanner.FitToShaft(ShaftSplineConverter.ToKernel(input), radius);
        return input with { Module = fitted.Module, MajorDiameter = fitted.MajorDiameter };
    }

    /// <inheritdoc cref="ShaftSplinePlanner.GetModuleForMajorRadius"/>
    public static double? GetModuleForMajorRadius(double toothCount, double addendum, double profileShift, double radius) =>
        ShaftSplinePlanner.GetModuleForMajorRadius(toothCount, addendum, profileShift, radius);

    /// <inheritdoc cref="ShaftSplinePlanner.GetSameSizeTolerance"/>
    public static double GetSameSizeTolerance(double radius) => ShaftSplinePlanner.GetSameSizeTolerance(radius);

    /// <inheritdoc cref="ShaftSplinePlanner.GetToolMargin"/>
    public static double GetToolMargin(double depth) => ShaftSplinePlanner.GetToolMargin(depth);

    /// <summary>Gets the cutter radius or returns the required diameter threshold in a refusal.</summary>
    public static bool TryGetCutterRadius(double diameter, double rootRadius, double outerReach, double margin, out double radius,
        [NotNullWhen(false)] out ShaftSplineRefusalRecord? refusal) =>
        Try(() => ShaftSplinePlanner.GetCutterRadius(diameter, rootRadius, outerReach, margin), out radius, out refusal);

    /// <summary>Extracts the floor of the space after the tooth top nearest to the requested angle.</summary>
    public static bool TryGetSpaceSection(ToothOutlineRecord outline, double toothAngleRadians, double outerRadius,
        [NotNullWhen(true)] out ToothSpaceSectionRecord? section, [NotNullWhen(false)] out ShaftSplineRefusalRecord? refusal)
    {
        ArgumentNullException.ThrowIfNull(outline);
        if (Try<ToothSpaceSectionRecord>(() => ShaftSplineConverter.ToRecord(ToothOutline.GetSpaceSection(outline.ToothCount,
            ShaftSplineConverter.ReadOutlinePieces(outline.Pieces), outline.MaximumRadius, toothAngleRadians, outerRadius), outline.Tolerance),
            out var computed, out refusal))
        {
            section = computed;
            return true;
        }
        section = null;
        refusal = WithRadiusRange(refusal, outerRadius, outline.MaximumRadius);
        return false;
    }

    /// <summary>Samples the directed outline without repeating the initial point, with an optional rotation about the tooth axis.</summary>
    public static bool TryGetOutlinePoints(ToothOutlineRecord outline, double rotationRadians, out ImmutableArray<Coordinate2> points,
        [NotNullWhen(false)] out ShaftSplineRefusalRecord? refusal)
    {
        ArgumentNullException.ThrowIfNull(outline);
        return Try(() => ToothOutline.SamplePoints(outline.ToothCount, ShaftSplineConverter.ReadOutlinePieces(outline.Pieces).AsSpan(),
            outline.Tolerance, rotationRadians).Select(Write).ToImmutableArray(), out points, out refusal);
    }

    /// <summary>Extracts a polynomial tooth spline's Bézier control polygons in parameter order.</summary>
    public static bool TryGetBezierControlSpans(int degree, ImmutableArray<double> knots, ImmutableArray<Coordinate2> controls,
        out ImmutableArray<ImmutableArray<Coordinate2>> spans, [NotNullWhen(false)] out ShaftSplineRefusalRecord? refusal) =>
        Try(() => new ToothSplineCurve(degree, controls.IsDefaultOrEmpty ? [] : [.. controls.Select(Read)], knots.AsSpan())
            .GetBezierControlSpans().Select(span => span.Select(Write).ToImmutableArray()).ToImmutableArray(), out spans, out refusal,
            ShaftSplineRefusalKindRecord.InvalidSpline);

    /// <summary>Builds the exact planar profile of the whole outline with its piece and joint mapping.</summary>
    public static bool TryCreateProfileLoop(ToothOutlineRecord outline, double rotationRadians,
        [NotNullWhen(true)] out ToothProfileLoopRecord? loop, [NotNullWhen(false)] out ShaftSplineRefusalRecord? refusal)
    {
        ArgumentNullException.ThrowIfNull(outline);
        return Try(() => ShaftSplineConverter.ToRecord(ToothProfileSections.CreateLoop(outline.ToothCount, outline.PitchRadians,
            ShaftSplineConverter.ReadSectionPieces(outline.Pieces).AsSpan(), outline.MaximumRadius, rotationRadians, outline.Tolerance)),
            out loop, out refusal, ShaftSplineRefusalKindRecord.InvalidSpline);
    }

    /// <inheritdoc cref="ToothProfileSections.FindToothAt"/>
    public static int FindToothAt(int toothCount, double toothZeroAngleRadians, double angleRadians) =>
        ToothProfileSections.FindToothAt(toothCount, toothZeroAngleRadians, angleRadians);

    /// <summary>Builds the cutter section of a portable tooth space.</summary>
    /// <returns>True with a null section when the space is too wide for one cutter. False indicates an invalid space or an unproved profile.</returns>
    public static bool TryCreateCutterSection(ToothSpaceSectionRecord space, double rootRadius, double cutterRadius, double outerReach,
        out ToothCutterSectionRecord? section, [NotNullWhen(false)] out ShaftSplineRefusalRecord? refusal)
    {
        ArgumentNullException.ThrowIfNull(space);
        return Try(() => ToothProfileSections.CreateCutterSection(ShaftSplineConverter.ReadSectionPieces(space.Floor).AsSpan(),
            Read(space.EndCorner), Read(space.StartCorner), rootRadius, cutterRadius, outerReach, space.Tolerance) is { } kernel
            ? ShaftSplineConverter.ToRecord(kernel) : null, out section, out refusal, ShaftSplineRefusalKindRecord.InvalidSpline);
    }

    /// <summary>Builds the profile of a tooth space closed with a radial arc.</summary>
    public static bool TryCreateRadialSection(ToothSpaceSectionRecord space, double outerRadius,
        [NotNullWhen(true)] out ToothRadialSectionRecord? section, [NotNullWhen(false)] out ShaftSplineRefusalRecord? refusal)
    {
        ArgumentNullException.ThrowIfNull(space);
        if (Try<ToothRadialSectionRecord>(() => ShaftSplineConverter.ToRecord(ToothProfileSections.CreateRadialSection(
            ShaftSplineConverter.ReadSectionPieces(space.Floor).AsSpan(), Read(space.EndCorner), Read(space.StartCorner), outerRadius, space.Tolerance)),
            out var computed, out refusal, ShaftSplineRefusalKindRecord.InvalidSpline))
        {
            section = computed;
            return true;
        }
        section = null;
        if (refusal.ParameterName == nameof(outerRadius))
        {
            var lowerBound = Math.Max(double.Hypot(space.StartCorner.X, space.StartCorner.Y), double.Hypot(space.EndCorner.X, space.EndCorner.Y));
            refusal = WithRadiusRange(refusal, outerRadius, lowerBound);
        }
        return false;
    }

    /// <summary>Builds the cutter polygon for a shaft end or bore entry.</summary>
    public static bool TryCreateEndChamfer(EndChamferRecord chamfer, double margin, bool outside,
        [NotNullWhen(true)] out EndChamferSectionRecord? section, out EndChamferRefusalRecord refusal)
    {
        var success = ShaftSplineConverter.ToKernel(chamfer).TryCreateSection(margin,
            outside ? ToothMaterialSide.Inside : ToothMaterialSide.Outside, out var kernel, out var reason);
        section = kernel is null ? null : ShaftSplineConverter.ToRecord(kernel);
        refusal = ShaftSplineConverter.ToRecord(reason);
        return success;
    }

    /// <summary>Places a chamfer's section through the axis of a portable end plane.</summary>
    public static FrameRecord GetChamferPlacement(FrameRecord plane, double inward, double seamRadians)
    {
        var radialFrame = new Transform3d(CoordinateConversion.Read(plane.Origin), ReadVector(plane.XAxis), ReadVector(plane.YAxis));
        var placed = EndChamfer.GetSectionPlacement(radialFrame, inward, seamRadians);
        return new(CoordinateConversion.Write(placed.Origin), CoordinateConversion.Write(placed.XAxis), CoordinateConversion.Write(placed.YAxis));
    }

    private static bool Try<T>(Func<T> create, [MaybeNullWhen(false)] out T result, [NotNullWhen(false)] out ShaftSplineRefusalRecord? refusal,
        ShaftSplineRefusalKindRecord invalid = ShaftSplineRefusalKindRecord.InvalidGeometry)
    {
        try
        {
            result = create();
            refusal = null;
            return true;
        }
        catch (ShaftSplinePlanException error) { refusal = ShaftSplineConverter.ToRecord(error); }
        catch (ToothSectionException error) { refusal = ShaftSplineConverter.ToRecord(error); }
        catch (ToothOutlineException error)
        {
            var kind = error.Reason switch
            {
                ToothOutlineRefusal.ChordUnproved or ToothOutlineRefusal.CrossingCheckTooIntricate => ShaftSplineRefusalKindRecord.GeometryUnproved,
                ToothOutlineRefusal.NonfiniteToothAngle => ShaftSplineRefusalKindRecord.Nonfinite,
                ToothOutlineRefusal.TopsMeet => ShaftSplineRefusalKindRecord.CoincidentCornerAngles,
                _ => ShaftSplineRefusalKindRecord.InvalidGeometry,
            };
            var parameter = error.Reason == ToothOutlineRefusal.NonfiniteToothAngle ? "toothAngleRadians" : null;
            refusal = new(kind, parameter, double.IsFinite(error.ReachedBound) ? error.ReachedBound : null, Detail: error.Reason.ToString());
        }
        catch (ArgumentOutOfRangeException error)
        {
            var value = error.ActualValue switch { double number when double.IsFinite(number) => number, int integer => integer, _ => (double?)null };
            refusal = new(ShaftSplineRefusalKindRecord.OutOfRange, error.ParamName, value);
        }
        catch (ArgumentException error) { refusal = new(invalid, error.ParamName, Detail: error.Message); }
        catch (ArithmeticException error) { refusal = new(ShaftSplineRefusalKindRecord.GeometryUnproved, Detail: error.Message); }
        result = default;
        return false;
    }

    private static Point2d Read(Coordinate2 coordinate) => new(coordinate.X, coordinate.Y);
    private static Coordinate2 Write(Point2d point) => new(point.X, point.Y);

    private static ShaftSplineRefusalRecord WithRadiusRange(ShaftSplineRefusalRecord refusal, double outerRadius, double minimum) =>
        refusal is { Kind: ShaftSplineRefusalKindRecord.OutOfRange, ParameterName: nameof(outerRadius) }
            ? refusal with { Value = double.IsFinite(outerRadius) ? outerRadius : null, Minimum = minimum, Maximum = ToothOutline.MaximumLength }
            : refusal;
}
