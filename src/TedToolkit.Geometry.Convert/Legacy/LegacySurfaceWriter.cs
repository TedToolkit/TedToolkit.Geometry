// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the native B-spline surface and plane writers.

using static TedToolkit.Geometry.Convert.LegacyGeometryFormat;

namespace TedToolkit.Geometry.Convert;

/// <summary>Writes surface records in the legacy SolidCore database layout.</summary>
public static partial class LegacySurfaceWriter
{
    private const long SurfaceInVolumeType = 15218;
    private const long AffineTransformVolumeType = 22008;
    private const long BendVolumeType = 22006;
    private const long UnbendVolumeType = 22010;
    private const long TwistVolumeType = 22011;

    /// <summary>Writes a stored surface or a curve-bounded surface, including its object type header.</summary>
    /// <param name="surface">The geometry to encode.</param>
    /// <param name="version">The database version of the enclosing format.</param>
    /// <param name="encoding">The requested text or binary encoding.</param>
    /// <returns>The complete typed surface record.</returns>
    /// <remarks>A standalone surface in a volume supports a full clamped Cartesian spline chart with
    /// affine, bend, twist, and unbend maps. Imported analytic planes retain their stored spline cache.
    /// Binary volume surfaces use a textual input-space flag. Certified ball patches retain their sphere definition and spline.
    /// Version 42 supports standalone re-export of imported second-order blends with stored plane and cylinder supports.</remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The encoding is invalid.</exception>
    /// <exception cref="NotSupportedException">The surface type or degree is unavailable in the legacy layout.</exception>
    /// <exception cref="ArithmeticException">A coordinate cannot be represented in the database.</exception>
    public static byte[] Write(ISurface3d surface, ulong version, LegacyDatabaseEncoding encoding)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (!Enum.IsDefined(encoding))
            throw new ArgumentOutOfRangeException(nameof(encoding));
        var writer = new LegacyDatabaseWriter(encoding);
        WriteSurface(writer, surface, version, depth: 0);
        return writer.ToArray();
    }

    /// <summary>Writes a planar chart over the supplied finite UV domain.</summary>
    /// <param name="plane">An affine plane with its original parameter axes.</param>
    /// <param name="domain">A positive-area domain in the plane's UV chart.</param>
    /// <param name="version">The database version of the enclosing format.</param>
    /// <param name="encoding">The requested text or binary encoding.</param>
    /// <returns>The complete typed surface record.</returns>
    /// <exception cref="ArgumentNullException">The plane is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The domain or encoding is invalid.</exception>
    /// <exception cref="ArithmeticException">A coordinate cannot be represented in the database.</exception>
    /// <remarks>Skew parameter axes use the equivalent bilinear spline record.</remarks>
    public static byte[] Write(PlanarSurface3d plane, Bounds2d domain, ulong version, LegacyDatabaseEncoding encoding)
    {
        ArgumentNullException.ThrowIfNull(plane);
        var patch = plane.CreatePatch(domain);
        _ = plane.AxisU.TryGetLengthAndDirection(out var scaleU, out var axisU);
        _ = plane.AxisV.TryGetLengthAndDirection(out var scaleV, out var axisV);
        if (!double.IsFinite(scaleU) || !double.IsFinite(scaleV) ||
            Math.Abs(axisU.Dot(axisV)) > 1e-14 || !Frame3d.TryCreate(plane.Origin, axisU, axisV, out var frame))
            return Write(patch, version, encoding);
        return Write(new LegacyPlanarSurface(frame, new(scaleU, scaleV), domain, patch), version, encoding);
    }

    /// <summary>Writes a power-basis surface with the supplied parameter bounds as knot metadata.</summary>
    /// <param name="surface">The polynomial or rational coefficient net, in its original UV units.</param>
    /// <param name="domain">Finite, positive-area metadata for the surface.</param>
    /// <param name="version">The database version, which must be greater than 32.</param>
    /// <param name="encoding">The requested text or binary encoding.</param>
    /// <returns>The complete typed surface record.</returns>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The domain or encoding is invalid.</exception>
    /// <exception cref="NotSupportedException">The target version or surface degree cannot represent the coefficient net.</exception>
    /// <exception cref="ArithmeticException">A coefficient cannot be written in the legacy format.</exception>
    public static byte[] Write(PowerBasisSurface3d surface, Bounds2d domain, ulong version, LegacyDatabaseEncoding encoding)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (!domain.IsValid || !(domain.Width > 0 && domain.Height > 0) ||
            !double.IsFinite(domain.Width) || !double.IsFinite(domain.Height))
            throw new ArgumentOutOfRangeException(nameof(domain));
        if (surface.DegreeU is < 1 or > MaximumSplineDegree || surface.DegreeV is < 1 or > MaximumSplineDegree)
            throw new NotSupportedException("The surface degree is outside the legacy database limit.");
        var u = MakeKnots(surface.DegreeU, domain.U);
        var v = MakeKnots(surface.DegreeV, domain.V);
        return Write(new LegacyPowerBasisSurface(surface, surface.DegreeU, surface.DegreeV, u, v, knotType: 1), version, encoding);

        static double[] MakeKnots(int degree, ParameterInterval interval)
        {
            var order = degree + 1;
            var knots = new double[2 * order];
            knots.AsSpan(0, order).Fill(interval.Min);
            knots.AsSpan(order).Fill(interval.Max);
            return knots;
        }
    }

    internal static void WriteSurface(LegacyDatabaseWriter writer, ISurface3d surface, ulong version, int depth,
        bool nativeBrepSurface = false)
    {
        if (depth >= MaximumNesting)
            throw new ArgumentOutOfRangeException(nameof(surface), "The legacy geometry nesting limit was exceeded.");
        switch (surface)
        {
            case SurfaceInVolume3d embedded when depth == 0:
                WriteVolumeSurface(writer, embedded, version, depth);
                break;
            case BallPatchSurface3d ballPatch:
                WriteBallPatch(writer, ballPatch, version);
                break;
            case ProceduralBlendSurface3d blend when depth == 0:
                WriteProceduralBlend(writer, blend, version, depth);
                break;
            case BSplineSurface or HomogeneousBSplineSurface or LegacyUnclampedSurface or LegacyPowerBasisSurface:
                writer.WriteObjectType(SplineSurfaceType);
                WriteSpline(writer, surface, version);
                break;
            case LegacyPlanarSurface plane:
                WritePlane(writer, plane, version);
                break;
            case LegacyExtrusionSurface extrusion:
                writer.WriteObjectType(ExtrusionSurfaceType);
                writer.Vector(extrusion.Origin.OffsetFrom(default));
                writer.Vector(extrusion.TranslationPerUnit);
                writer.Domain(extrusion.AnalyticDomain);
                writer.LongField((long)extrusion.GeneratorOrientation);
                writer.FlagField(extrusion.SwapsSplineAxes, nativeBrepSurface);
                writer.Vector(extrusion.GeneratorPoint.OffsetFrom(default));
                writer.Vector(extrusion.GeneratorDirection);
                writer.Text(" SmSurfOfExtrusion->GenCurve\n"u8);
                LegacyCurveWriter.WriteCurve(writer, extrusion.Generator, version, depth + 1, nativeBrepSurface,
                    nativeBrepSurface ? extrusion.GeneratorSplineMetadata : null);
                WriteSpline(writer, extrusion.StoredSpline, version, extrusion.SplineForm, extrusion.SplineKnotType);
                break;
            case LegacyRevolutionSurface revolution:
                WriteRevolution(writer, revolution, version, depth, nativeBooleanOrder: nativeBrepSurface,
                    nativeNestedBooleanOrder: nativeBrepSurface);
                break;
            case CurveBoundedSurface3d bounded:
                writer.WriteObjectType(CurveBoundedSurfaceType);
                writer.LongField(bounded.SpatialBoundaries.Count);
                writer.LongField(bounded.ParameterBoundaries.Count);
                writer.FlagField(bounded.ImplicitOuterBoundary);
                writer.Text(" SmCurveBoundedSurface->BasisSurface\n"u8);
                WriteSurface(writer, bounded.BasisSurface, version, depth + 1);
                foreach (var boundary in bounded.SpatialBoundaries)
                    LegacyCurveWriter.WriteCurve(writer, boundary, version, depth + 1);
                foreach (var boundary in bounded.ParameterBoundaries)
                    LegacyCurveWriter.WriteParameterBoundary(writer, boundary, version, depth + 1);
                break;
            case LegacyOffsetSurface offset:
                WriteOffset(writer, offset.Basis, offset.Distance, offset.AllowsExtension, offset.PeriodicU, offset.PeriodicV,
                    offset.ExtendedBasis, version, depth);
                break;
            case OffsetSurface3d { Basis: BSplineSurface spline, BasisExtension: null } offset
                when LegacySurfaceEvaluation.HasClampedDomain(spline):
                WriteOffset(writer, spline, offset.Distance, allowExtension: false, spline.IsPeriodic(SurfaceParameterAxis.U),
                    spline.IsPeriodic(SurfaceParameterAxis.V), extended: null, version, depth);
                break;
            case LegacyStepSurface step:
                writer.WriteObjectType(StepSurfaceType);
                writer.Text(" SmSTEPSurface->baseSurface\n"u8);
                WriteSurface(writer, step.Basis, version, depth + 1);
                break;
            default:
                throw new NotSupportedException($"The legacy database cannot represent {surface.GetType().Name}.");
        }
    }

    private static void WriteBallPatch(LegacyDatabaseWriter writer, BallPatchSurface3d patch, ulong version)
    {
        if (!LegacySurfaceEvaluation.HasClampedDomain(patch.Spline))
            throw new NotSupportedException("A legacy ball patch requires a clamped spline chart.");
        writer.WriteObjectType(BallPatchType);
        var center = patch.Label.Center;
        foreach (var value in new[] { center.X, center.Y, center.Z, patch.Label.Radius })
        {
            writer.WriteDouble(value);
            writer.Text(" "u8);
        }
        writer.Text(" SmBallPatch centre, radius\n"u8);
        WriteSpline(writer, patch.Spline, version);
    }

    private static void WriteVolumeSurface(LegacyDatabaseWriter writer, SurfaceInVolume3d surface, ulong version,
        int depth)
    {
        var basis = surface.Source switch
        {
            BSplineSurface chart when surface.Domain == chart.ActiveSurfaceBounds &&
                LegacySurfaceEvaluation.HasClampedDomain(chart) => chart,
            PlanarSurface3d when LegacySurfaceReader.TryGetStoredVolumePlane(surface, out var plane) => (ISurface3d)plane,
            _ => throw new NotSupportedException("A legacy volume surface requires the full stored chart."),
        };
        var stages = surface.Volume.StoredStages;
        if (stages.IsEmpty)
        {
            var maps = surface.Volume.Stages;
            var authored = new VolumeMap3d.StoredStage[maps.Length];
            for (var i = 0; i < maps.Length; i++)
            {
                var map = maps[i];
                authored[i] = new(map, map.Frame == Frame3d.Identity ? null : Transform3d.FromFrame(map.Frame));
            }
            stages = authored;
        }
        WriteVolumeSurfaceHeader(writer, surface.InputSpace, basis, version, depth);
        WriteVolumeMap(writer, stages, depth + 1);
    }

    private static void WriteVolumeSurfaceHeader(LegacyDatabaseWriter writer, VolumeInputSpace inputSpace,
        ISurface3d basis, ulong version, int depth)
    {
        writer.WriteObjectType(SurfaceInVolumeType);
        writer.Text(" SrfInVolume->BaseSurface \n"u8);
        WriteSurface(writer, basis, version, depth + 1);
        // This one flag is textual in both encodings.
        writer.WriteByte(inputSpace == VolumeInputSpace.Parameters ? (byte)'1' : (byte)'0');
        writer.AppendRecord(" InParamSpace: 0=Curve in Volume's ParamSpace, 1=Curve in InSpace\n"u8);
        writer.Text(" SrfInVolume->Volume \n"u8);
    }

    private static void WriteVolumeMap(LegacyDatabaseWriter writer, ReadOnlySpan<VolumeMap3d.StoredStage> stages, int depth)
    {
        var stage = stages[0];
        if (depth >= MaximumNesting || stage.Orientation.HasValue && depth + 1 >= MaximumNesting)
            throw new ArgumentOutOfRangeException(nameof(stages), "The legacy geometry nesting limit was exceeded.");
        switch (stage.Map)
        {
            case AffineVolume affine:
                WriteAffineVolume(writer, affine.Transform);
                break;
            case BendVolume bend:
                WriteDeformation(BendVolumeType, bend.NeutralRadius, bend.SingularityTolerance,
                    "BendVolume Bend NeutralDistance \n"u8,
                    "BendVolume SingularityTol: min legal distance from singularity at U = 0\n"u8);
                break;
            case UnbendVolume unbend:
                WriteDeformation(UnbendVolumeType, unbend.NeutralRadius, unbend.SingularityTolerance,
                    "UnbendVolume Unbend NeutralDistance \n"u8,
                    "UnbendVolume SingularityTol: min legal distance from singularity at U = 0\n"u8);
                break;
            case TwistVolume twist:
                WriteDeformation(TwistVolumeType, twist.PeriodDistance, twist.MinimumPeriodDistance,
                    "TwistVolume Twist NeutralDistance \n"u8,
                    "TwistVolume SingularityTol: min legal distance from singularity at U = 0\n"u8);
                break;
            default:
                throw new NotSupportedException($"The legacy database cannot represent {stage.Map.GetType().Name}.");
        }

        // The native base record serializes the successor first and derives the inverse orientation on read.
        WriteNextMapFlag(writer, stages.Length > 1);
        if (stages.Length > 1)
            WriteVolumeMap(writer, stages[1..], depth + 1);
        WriteOrientMapFlag(writer, stage.Orientation.HasValue);
        if (stage.Orientation is { } orientation)
        {
            WriteAffineVolume(writer, orientation);
            WriteNextMapFlag(writer, false);
            WriteOrientMapFlag(writer, false);
        }

        void WriteDeformation(long type, double first, double second, ReadOnlySpan<byte> firstLabel, ReadOnlySpan<byte> secondLabel)
        {
            writer.WriteObjectType(type);
            writer.WriteDouble(first);
            writer.Text(firstLabel);
            writer.WriteDouble(second);
            writer.Text(secondLabel);
        }
    }

    private static void WriteNextMapFlag(LegacyDatabaseWriter writer, bool value) =>
        WriteVolumeFlag(writer, value, " : 1 = with NextMap, 0 = without \n"u8);

    private static void WriteOrientMapFlag(LegacyDatabaseWriter writer, bool value) =>
        WriteVolumeFlag(writer, value, " : 1 = with OrientMap, 0 = without \n"u8);

    private static void WriteVolumeFlag(LegacyDatabaseWriter writer, bool value, ReadOnlySpan<byte> label)
    {
        if (writer.IsAscii)
        {
            writer.WriteFlag(value);
            writer.Text(label);
            return;
        }
        WriteNativeBoolean(writer, value);
    }

    private static void WriteNativeBoolean(LegacyDatabaseWriter writer, bool value)
    {
        writer.FlagField(value, nativeOrder: true);
    }

    private static void WriteAffineVolume(LegacyDatabaseWriter writer, Transform3d transform)
    {
        writer.WriteObjectType(AffineTransformVolumeType);
        Span<double> rows = stackalloc double[16];
        transform.CopyRowVectorMatrixTo(rows);
        WriteRow(rows[..4], " Transform X row \n"u8);
        WriteRow(rows[4..8], " Transform Y row \n"u8);
        WriteRow(rows[8..12], " Transform Z row \n"u8);
        WriteRow(rows[12..], " Transform Disp row \n"u8);
        void WriteRow(ReadOnlySpan<double> values, ReadOnlySpan<byte> label)
        {
            for (var i = 0; i < values.Length; i++)
            {
                if (i != 0)
                    writer.Text(" "u8);
                writer.WriteDouble(values[i]);
            }
            writer.Text(label);
        }
    }

    private static void WritePlane(LegacyDatabaseWriter writer, LegacyPlanarSurface plane, ulong version,
        bool useStoredSplineMetadata = false)
    {
        writer.WriteObjectType(PlaneType);
        writer.Vector(plane.Frame.Origin.OffsetFrom(default));
        writer.Vector(plane.Frame.XAxis);
        writer.Vector(plane.Frame.YAxis);
        writer.Domain(plane.AnalyticDomain);
        writer.Reals([plane.Scales.X, plane.Scales.Y]);
        WriteSpline(writer, plane.StoredSpline, version, form: useStoredSplineMetadata ? plane.SplineForm : 0,
            knotType: useStoredSplineMetadata ? plane.SplineKnotType : 1);
    }

    private static void WriteRevolution(LegacyDatabaseWriter writer, LegacyRevolutionSurface surface, ulong version, int depth,
        bool nativeBooleanOrder = false, bool nativeNestedBooleanOrder = false)
    {
        writer.WriteObjectType(surface.Kind switch
        {
            LegacyRevolutionKind.Cone => ConeType,
            LegacyRevolutionKind.Cylinder => CylinderType,
            LegacyRevolutionKind.Sphere => SphereType,
            LegacyRevolutionKind.Torus => TorusType,
            _ => RevolutionSurfaceType,
        });
        if (surface.Kind != LegacyRevolutionKind.Revolution)
        {
            writer.Reals([surface.Radius]);
            if (surface.Kind != LegacyRevolutionKind.Sphere)
                writer.Reals([surface.RadialParameter]);
            WriteFlag(surface.IsInsideOut);
        }
        WriteFlag(surface.MakesGeneratorSpline);
        WriteFlag(surface.HasPlanarGenerator);
        writer.Vector(surface.Frame.Origin.OffsetFrom(default));
        writer.Vector(surface.Frame.XAxis);
        writer.Vector(surface.Frame.YAxis);
        writer.Domain(surface.StepDomain);
        WriteFlag(surface.SwapsSplineAxes);
        writer.Text(" SmSurfOfRevolution->GenCurve\n"u8);
        LegacyCurveWriter.WriteCurve(writer, surface.Generator, version, depth + 1, nativeNestedBooleanOrder,
            nativeNestedBooleanOrder ? surface.GeneratorSplineMetadata : null);
        writer.Text(" SmSurfOfRevolution->PolarConverter\n"u8);
        LegacyCurveWriter.WritePolarConversion(writer, surface.SweepConversion, version, depth, surface.SweepCurve,
            nativeNestedBooleanOrder);
        WriteSpline(writer, surface.StoredSpline, version, surface.SplineForm, surface.SplineKnotType);

        void WriteFlag(bool value)
        {
            if (nativeBooleanOrder && !writer.IsAscii)
                WriteNativeBoolean(writer, value);
            else
                writer.FlagField(value);
        }
    }

    private static void WriteOffset(LegacyDatabaseWriter writer, ISurface3d basis, double distance, bool allowExtension,
        bool periodicU, bool periodicV, ISurface3d? extended, ulong version, int depth)
    {
        writer.WriteObjectType(OffsetSurfaceType);
        writer.Reals([distance]);
        writer.FlagField(allowExtension);
        writer.FlagField(periodicU);
        writer.FlagField(periodicV);
        writer.FlagField(extended is not null);
        writer.Text(" OffsetSurface->BaseSurface\n"u8);
        WriteSurface(writer, basis, version, depth + 1);
        if (extended is null)
            writer.Text("Has No OffsetSurface->ExtendedSurface\n"u8);
        else
        {
            writer.Text(" OffsetSurface->ExtendedSurface\n"u8);
            WriteSurface(writer, extended, version, depth + 1);
        }
    }

    private static void WriteSpline(LegacyDatabaseWriter writer, ISurface3d surface, ulong version, long form = 9, long knotType = 1)
    {
        if (surface is LegacyUnclampedSurface unclamped)
            surface = unclamped.Spline;
        if (surface is LegacyPowerBasisSurface basis)
        {
            WritePowerBasis(writer, basis, version);
            return;
        }
        if (surface is BSplineSurface spline)
        {
            var rational = !spline.Weights.IsEmpty;
            WriteSplineHeader(writer, spline.DegreeU, spline.DegreeV, spline.KnotsU.Length, spline.KnotsV.Length, rational, version, form, knotType);
            if (rational)
            {
                var controls = new HomogeneousPoint3d[spline.ControlPoints.Length];
                for (var i = 0; i < controls.Length; i++)
                    controls[i] = HomogeneousPoint3d.FromCartesian(spline.ControlPoints[i], spline.Weights[i]);
                writer.HomogeneousControls(controls, 3);
            }
            else
                writer.CartesianControls(spline.ControlPoints);
            writer.Knots(spline.KnotsU);
            writer.Knots(spline.KnotsV);
        }
        else
        {
            var homogeneous = (HomogeneousBSplineSurface)surface;
            WriteSplineHeader(writer, homogeneous.DegreeU, homogeneous.DegreeV, homogeneous.KnotsU.Length, homogeneous.KnotsV.Length,
                rational: true, version, form, knotType);
            writer.HomogeneousControls(homogeneous.ControlPoints, 3);
            writer.Knots(homogeneous.KnotsU);
            writer.Knots(homogeneous.KnotsV);
        }
    }

    private static void WritePowerBasis(LegacyDatabaseWriter writer, LegacyPowerBasisSurface basis, ulong version)
    {
        if (version <= 32)
            throw new NotSupportedException("This database version has no power-basis surface form.");
        var surface = basis.Polynomial;
        WriteSplineHeader(writer, basis.DerivativeDegreeU, basis.DerivativeDegreeV, basis.KnotsU.Length, basis.KnotsV.Length,
            surface.IsRational, version, (long)PowerBasisSurfaceForm, (long)basis.KnotType);
        writer.HomogeneousControls(surface.Coefficients, dimension: 3, rational: surface.IsRational);
        writer.Knots(basis.KnotsU);
        writer.Knots(basis.KnotsV);
    }

    private static void WriteSplineHeader(LegacyDatabaseWriter writer, int p, int q, int knotsU, int knotsV,
        bool rational, ulong version, long form, long knotType = 1)
    {
        if (p is < 1 or > MaximumSplineDegree || q is < 1 or > MaximumSplineDegree)
            throw new NotSupportedException("The surface degree is outside the legacy database limit.");
        writer.LongPair(knotsU - p - 2, knotsV - q - 2);
        writer.ShortPair((short)p, (short)q);
        writer.ShortField(rational ? (short)1 : (short)0);
        if (version > 32)
        {
            writer.LongField(knotType);
            writer.LongField(form);
        }
    }
}
